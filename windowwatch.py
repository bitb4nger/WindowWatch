#!/usr/bin/env python3
"""WindowWatch: zone-based motion and dwell alerts for a Pi camera in a window.

Each zone is a polygon (normalized 0-1 coordinates) with its own background
model. A zone "triggers" when enough of it differs from the background for
trigger_s seconds (with gaps shorter than gap_s forgiven). Short trigger_s ==
motion alert (cars pulling in); long trigger_s + long history == dwell alert
(mail carrier parked at the cluster box for minutes).

Alerts go to ntfy (phone push) and/or an MQTT broker; with MQTT, Home Assistant
discovers each alert as a binary sensor plus a "last alert" camera image.
"""
import argparse
import datetime as dt
import json
import logging
import os
import sys
import threading
import time
import tomllib
import urllib.request
from pathlib import Path

import cv2
import numpy as np

log = logging.getLogger("windowwatch")


# --------------------------------------------------------------------------
# Frame sources
# --------------------------------------------------------------------------
class PiCameraSource:
    def __init__(self, cam_cfg):
        from picamera2 import Picamera2
        from libcamera import Transform

        w, h = cam_cfg.get("resolution", [1296, 972])
        flip = cam_cfg.get("rotate180", False)
        self.cam = Picamera2()
        config = self.cam.create_video_configuration(
            main={"size": (w, h), "format": "RGB888"},  # BGR order in memory -> OpenCV-ready
            transform=Transform(hflip=flip, vflip=flip),
            # Frame duration set explicitly: FrameRate alone left libcamera at
            # 33 ms frames, which would also cap night exposure at 33 ms.
            controls={"FrameDurationLimits": (int(1e6 / float(cam_cfg.get("fps", 4))),) * 2},
        )
        self.cam.configure(config)
        self.cam.start()

        # Software auto-exposure. The stock AE on some OV5647 modules badly
        # overexposes, so by default we drive shutter/gain ourselves: slow,
        # small steps that the background models can absorb.
        self.ae = None
        self.ae_changed_at = -1e9
        if cam_cfg.get("exposure", "software") == "software":
            fps = float(cam_cfg.get("fps", 4))
            self.ae = {
                "exp": float(cam_cfg.get("start_shutter_us", 4000)),
                "gain": 1.0,
                "max_exp": min(float(cam_cfg.get("max_shutter_us", 200000)), 1e6 / fps * 0.95),
                "max_gain": float(cam_cfg.get("max_gain", 8.0)),
                "target": float(cam_cfg.get("target_brightness", 100)),
                "region": cam_cfg.get("meter_region", [0.0, 0.4, 1.0, 1.0]),
                "every": max(1, int(float(cam_cfg.get("ae_interval_s", 2)) * fps)),
                "n": 0,
            }
            self._apply_ae()
        time.sleep(2)  # settle

    def _apply_ae(self):
        a = self.ae
        self.cam.set_controls({"AeEnable": False, "ExposureTime": int(a["exp"]),
                               "AnalogueGain": float(a["gain"])})

    def _update_ae(self, frame):
        a = self.ae
        a["n"] += 1
        if a["n"] % a["every"]:
            return
        h, w = frame.shape[:2]
        x0, y0, x1, y1 = a["region"]
        roi = frame[int(y0 * h):int(y1 * h):4, int(x0 * w):int(x1 * w):4]  # sparse sample
        mean = float(cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).mean())
        if abs(mean - a["target"]) < 8:
            log.debug("AE: mean=%.0f ok (shutter=%dus gain=%.2f)", mean, a["exp"], a["gain"])
            return
        ratio = min(1.15, max(0.87, a["target"] / max(mean, 1.0)))  # <=15% per step
        total = a["exp"] * a["gain"] * ratio
        if total <= a["max_exp"]:
            a["exp"], a["gain"] = max(100.0, total), 1.0
        else:
            a["exp"], a["gain"] = a["max_exp"], min(a["max_gain"], total / a["max_exp"])
        self._apply_ae()
        self.ae_changed_at = time.monotonic()  # zones relearn briefly after a step
        log.debug("AE: mean=%.0f -> shutter=%dus gain=%.2f", mean, a["exp"], a["gain"])

    def read(self):
        frame = self.cam.capture_array("main")
        if self.ae:
            self._update_ae(frame)
        return frame

    def close(self):
        self.cam.stop()


class FileSource:
    """Video file or image for testing on a PC: --source clip.mp4"""

    def __init__(self, path, fps):
        self.cap = cv2.VideoCapture(path)
        if not self.cap.isOpened():
            raise SystemExit(f"Can't open {path}")
        self.ae_changed_at = -1e9

    def read(self):
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        self.cap.release()


# --------------------------------------------------------------------------
# Zones
# --------------------------------------------------------------------------
def parse_hours(spec):
    """'09:00-18:00' -> (start_minutes, end_minutes)"""
    a, b = spec.split("-")
    to_min = lambda s: int(s.split(":")[0]) * 60 + int(s.split(":")[1])
    return to_min(a), to_min(b)


DAY_NAMES = ["mon", "tue", "wed", "thu", "fri", "sat", "sun"]


class Zone:
    def __init__(self, name, cfg, frame_shape, fps):
        self.name = name
        self.cfg = cfg
        self.title = cfg.get("title", name)
        self.message = cfg.get("message", f"Activity in {name}")
        self.alert = bool(cfg.get("alert", True))  # False = only used by [sequences]
        h, w = frame_shape[:2]

        pts = np.array([[x * w, y * h] for x, y in cfg["polygon"]], dtype=np.float32)
        self.poly_full = pts.astype(np.int32)
        x0, y0, bw, bh = cv2.boundingRect(self.poly_full)
        pad = int(cfg.get("pad_px", 0))
        x0, y0 = max(0, x0 - pad), max(0, y0 - pad)
        x1, y1 = min(w, x0 + bw + 2 * pad), min(h, y0 + bh + 2 * pad)
        self.crop = (x0, y0, x1, y1)

        # Process at reduced size if the crop is wide (keeps the Zero 2 W happy);
        # small, distant zones keep native resolution.
        pw = int(cfg.get("process_width", 320))
        self.scale = min(1.0, pw / max(1, x1 - x0))
        sw = max(1, int((x1 - x0) * self.scale))
        sh = max(1, int((y1 - y0) * self.scale))
        self.size = (sw, sh)

        local = (pts - [x0, y0]) * self.scale
        self.mask = np.zeros((sh, sw), np.uint8)
        cv2.fillPoly(self.mask, [local.astype(np.int32)], 255)
        self.mask_px = max(1, int(np.count_nonzero(self.mask)))

        history_s = float(cfg.get("history_s", 60))
        self.mode = cfg.get("mode", "motion")
        if self.mode not in ("motion", "presence"):
            raise SystemExit(f"zone {name}: mode must be 'motion' or 'presence'")
        # Every zone gets a MOG2 motion model. Presence zones use it only to
        # check that something actually *arrived* before a dwell can start.
        self.bg = cv2.createBackgroundSubtractorMOG2(
            history=max(10, int((history_s if self.mode == "motion" else 30) * fps)),
            varThreshold=float(cfg.get("motion_sensitivity", cfg.get("sensitivity", 25))
                               if self.mode == "motion" else cfg.get("motion_sensitivity", 25)),
            detectShadows=True,
        )
        if self.mode == "presence":
            # Reference image: follows lighting quickly where the zone looks normal,
            # but only absorbs an object that has sat there for ~history_s.
            self.ref = None
            self.diff_thresh = float(cfg.get("sensitivity", 20))
            self.a_clear = 1.0 / max(1.0, float(cfg.get("adapt_s", 30)) * fps)
            self.a_object = 1.0 / max(1.0, history_s * fps)
            self.require_motion = bool(cfg.get("require_motion", True))
            self.onset_s = float(cfg.get("onset_s", 10))
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))

        self.min_area = float(cfg.get("min_area", 0.02))
        self.max_area = float(cfg.get("max_area", 0.85))
        self.trigger_s = float(cfg.get("trigger_s", 1.0))
        self.gap_s = float(cfg.get("gap_s", 2.0))
        self.cooldown_s = float(cfg.get("cooldown_s", 120))
        self.light_jump = float(cfg.get("light_jump", 0.08))
        self.hours = parse_hours(cfg["hours"]) if cfg.get("hours") else None
        self.days = {DAY_NAMES.index(d.lower()[:3]) for d in cfg.get("days", DAY_NAMES)}
        self.inset = bool(cfg.get("inset", False))

        self.active_since = None
        self.last_active = 0.0
        self.triggered = False
        self.last_onset = None      # when the most recent triggering occupancy began
        self.last_alert = -1e9
        self.last_motion = -1e9
        self.relearn_until = -1e9
        self.level = None           # slow running mean brightness of the zone
        self.frac = 0.0
        self.fg = None

    def in_schedule(self, now_dt):
        if now_dt.weekday() not in self.days:
            return False
        if not self.hours:
            return True
        m = now_dt.hour * 60 + now_dt.minute
        a, b = self.hours
        return a <= m < b if a <= b else (m >= a or m < b)  # handles overnight ranges

    def _largest_blob(self, fg):
        """Fraction of the zone covered by the single largest connected blob.
        A car is one solid blob; branch shadows, rain and sensor noise are many
        small fragments that no longer add up to a false trigger."""
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, self.kernel)
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        fg = cv2.bitwise_and(fg, self.mask)
        n, _, stats, _ = cv2.connectedComponentsWithStats(fg, connectivity=8)
        biggest = int(stats[1:, cv2.CC_STAT_AREA].max()) if n > 1 else 0
        return biggest / self.mask_px, fg

    def _presence(self, gray):
        if self.ref is None:
            self.ref = gray.copy()
        # Gain-normalize to the reference (handles exposure steps and clouds,
        # which scale brightness rather than offset it).
        g = gray * (float(np.median(self.ref)) / max(float(np.median(gray)), 1.0))
        is_obj = np.abs(g - self.ref) > self.diff_thresh
        alpha = np.where(is_obj, self.a_object, self.a_clear).astype(np.float32)
        self.ref += alpha * (g - self.ref)
        return is_obj.astype(np.uint8) * 255

    def update(self, frame, now, relearn=False):
        """Returns True once per occupancy, when the zone has been active for
        trigger_s. Cooldowns and schedules are applied by the caller."""
        x0, y0, x1, y1 = self.crop
        roi = frame[y0:y1, x0:x1]
        if self.scale < 1.0:
            roi = cv2.resize(roi, self.size, interpolation=cv2.INTER_AREA)
        roi = cv2.GaussianBlur(roi, (5, 5), 0)  # softens haze and sensor noise
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(np.float32)

        # Lighting guard. The zone's MEDIAN brightness barely moves when a car
        # covers part of it, but jumps when the whole zone changes (sun out,
        # cloud, exposure step, room light reflecting off the glass). A jump
        # means "relearn quickly", not "something moved".
        med = max(float(np.median(gray[self.mask > 0])), 2.0)
        if self.level is None:
            self.level = med
        if abs(med - self.level) / max(self.level, 2.0) > self.light_jump:
            self.relearn_until = now + 2.0
        self.level += 0.05 * (med - self.level)
        relearn = relearn or now < self.relearn_until

        # Gain-normalize before the motion model so gradual, uniform brightness
        # drift (clouds) cancels out. Gain is limited so night noise isn't blown up.
        gain = min(2.0, max(0.5, 110.0 / med))
        roi_n = cv2.convertScaleAbs(roi, alpha=gain)
        motion = self.bg.apply(roi_n, learningRate=0.3 if relearn else -1)
        motion = cv2.threshold(motion, 200, 255, cv2.THRESH_BINARY)[1]  # drop shadows (127)
        motion_frac, motion_fg = self._largest_blob(motion)

        if self.mode == "motion":
            self.frac, self.fg = (0.0, motion_fg) if relearn else (motion_frac, motion_fg)
        else:
            pres = self._presence(gray)
            if not relearn and motion_frac >= self.min_area * 0.5:
                self.last_motion = now
            self.frac, self.fg = self._largest_blob(pres)
            # A dwell may only *start* if something moved in shortly before.
            # Slow shadow creep and lingering lighting changes never do.
            if (self.active_since is None and self.require_motion
                    and now - self.last_motion > self.onset_s):
                self.frac = 0.0

        active = self.min_area <= self.frac <= self.max_area
        if active:
            self.last_active = now
            if self.active_since is None:
                self.active_since = now
        elif self.active_since is not None and now - self.last_active > self.gap_s:
            self.active_since = None
            self.triggered = False

        if (self.active_since is not None and not self.triggered
                and now - self.active_since >= self.trigger_s):
            self.triggered = True
            self.last_onset = self.active_since
            return True
        return False


class Sequence:
    """Fires when zone `first` starts activity and then zone `then` starts
    within within_s seconds: e.g. gate -> lot = arriving, lot -> gate = leaving."""

    def __init__(self, name, cfg, zones_by_name):
        self.name = name
        self.title = cfg.get("title", name)
        self.message = cfg.get("message", name)
        try:
            self.first = zones_by_name[cfg["first"]]
            self.then = zones_by_name[cfg["then"]]
        except KeyError as e:
            raise SystemExit(f"sequence {name}: unknown zone {e}")
        self.within_s = float(cfg.get("within_s", 15))
        self.cooldown_s = float(cfg.get("cooldown_s", 60))
        self.last_alert = -1e9
        self.used_onset = None

    def check(self, now):
        a, b = self.first.last_onset, self.then.last_onset
        if a is None or b is None or b == self.used_onset:
            return False
        if not (0 < b - a <= self.within_s) or now - b > self.within_s:
            return False
        self.used_onset = b
        if now - self.last_alert < self.cooldown_s:
            return False
        self.last_alert = now
        return True


# --------------------------------------------------------------------------
# Snapshots + notifications
# --------------------------------------------------------------------------
def draw_zones(frame, zones, highlight=()):
    img = frame.copy()
    for z in zones:
        color = (0, 0, 255) if z in highlight else (0, 200, 255)
        cv2.polylines(img, [z.poly_full], True, color, 2)
        cv2.putText(img, z.name, tuple(int(v) for v in z.poly_full[0]),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return img


def make_snapshot(frame, zones, hot):
    img = draw_zones(frame, zones, highlight=hot)
    zone = hot[-1]
    if zone.inset:  # paste an enlarged crop of a distant zone in the top-right corner
        x0, y0, x1, y1 = zone.crop
        crop = frame[y0:y1, x0:x1]
        h, w = img.shape[:2]
        target_w = w // 3
        f = target_w / max(1, crop.shape[1])
        crop = cv2.resize(crop, (target_w, max(1, int(crop.shape[0] * f))),
                          interpolation=cv2.INTER_CUBIC)
        ch = min(crop.shape[0], h)
        img[0:ch, w - target_w:w] = crop[:ch]
        cv2.rectangle(img, (w - target_w, 0), (w - 1, ch - 1), (255, 255, 255), 2)
    stamp = dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    cv2.putText(img, stamp, (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (255, 255, 255), 2)
    return img


def save_snapshot(img, out_dir, name, masks=()):
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"{dt.datetime.now():%Y%m%d-%H%M%S}-{name}"
    path = out_dir / f"{stem}.jpg"
    cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    # What the detector saw: white = changed pixels. Send these along with a
    # false alert and it's obvious what tripped it.
    for z in masks:
        if z.fg is not None:
            cv2.imwrite(str(out_dir / f"{stem}-mask-{z.name}.png"), z.fg)
    return path


def prune_snapshots(out_dir, keep_days):
    if not out_dir.exists():
        return
    cutoff = time.time() - keep_days * 86400
    for p in list(out_dir.glob("*.jpg")) + list(out_dir.glob("*.png")):
        if p.stat().st_mtime < cutoff:
            p.unlink(missing_ok=True)


def notify(ntfy_cfg, title, message, jpeg_bytes=None):
    url = ntfy_cfg["server"].rstrip("/") + "/" + ntfy_cfg["topic"]
    headers = {"Title": title, "Tags": ntfy_cfg.get("tags", "camera")}
    if ntfy_cfg.get("priority"):
        headers["Priority"] = str(ntfy_cfg["priority"])
    if ntfy_cfg.get("token"):
        headers["Authorization"] = f"Bearer {ntfy_cfg['token']}"
    if jpeg_bytes:
        headers["Filename"] = "snapshot.jpg"
        headers["Message"] = message
        body = jpeg_bytes
    else:
        body = message.encode()
    req = urllib.request.Request(url, data=body, headers=headers, method="PUT")
    try:
        with urllib.request.urlopen(req, timeout=15) as r:
            log.info("ntfy: %s -> %s", title, r.status)
    except Exception as e:  # never let a network blip kill the watcher
        log.warning("ntfy failed: %s", e)


class MqttPublisher:
    """Publishes alerts to an MQTT broker, with Home Assistant discovery.

    Topics (base_topic defaults to "windowwatch"):
      windowwatch/status          online / offline (retained, offline via last will)
      windowwatch/<alert>/state   "ON" when that alert fires (HA turns it off after off_delay_s)
      windowwatch/event           JSON for every alert, for Node-RED or anything else
      windowwatch/snapshot        JPEG of the latest alert (retained)
    """

    def __init__(self, cfg, alerts, discovery=True):
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            raise SystemExit("[mqtt] is configured but paho-mqtt isn't installed: "
                             "sudo apt install python3-paho-mqtt")
        self.base = cfg.get("base_topic", "windowwatch").strip("/")
        self.prefix = cfg.get("discovery_prefix", "homeassistant").strip("/")
        self.node = cfg.get("node_id", "windowwatch")
        self.discovery = discovery and bool(cfg.get("discovery", True))
        self.send_snapshot = bool(cfg.get("send_snapshot", True))
        self.off_delay = int(cfg.get("off_delay_s", 60))
        self.alerts = alerts  # [(name, title), ...]
        self.status = f"{self.base}/status"
        self.connected = threading.Event()
        self.closing = False

        client_id = f"{self.node}-{os.getpid()}"
        try:
            self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        except AttributeError:  # paho-mqtt 1.x (older Raspberry Pi OS)
            self.c = mqtt.Client(client_id=client_id)
        if cfg.get("username"):
            self.c.username_pw_set(cfg["username"], cfg.get("password"))
        self.c.will_set(self.status, "offline", qos=1, retain=True)
        self.c.on_connect = self._on_connect
        self.c.on_disconnect = self._on_disconnect
        self.c.on_message = self._on_message
        self.c.reconnect_delay_set(1, 60)
        host, port = cfg.get("host", "localhost"), int(cfg.get("port", 1883))
        log.info("MQTT: connecting to %s:%d", host, port)
        # Async connect + background loop: a missing broker never blocks or
        # kills the watcher, and paho keeps retrying on its own.
        self.c.connect_async(host, port, keepalive=60)
        self.c.loop_start()

    def _on_connect(self, client, userdata, flags, rc, *extra):
        failed = rc.is_failure if hasattr(rc, "is_failure") else rc != 0
        if failed:
            log.warning("MQTT: connect refused (%s) - check username/password", rc)
            return
        log.info("MQTT: connected")
        client.publish(self.status, "online", qos=1, retain=True)
        if self.discovery:
            client.subscribe(f"{self.prefix}/status")  # HA restarted -> resend discovery
            self._publish_discovery()
        self.connected.set()

    def _on_disconnect(self, client, userdata, *args):
        if self.connected.is_set() and not self.closing:
            log.warning("MQTT: disconnected, will retry")
        self.connected.clear()

    def _on_message(self, client, userdata, msg):
        if msg.topic == f"{self.prefix}/status" and msg.payload == b"online":
            self._publish_discovery()

    def _publish_discovery(self):
        device = {"identifiers": [self.node], "name": "WindowWatch",
                  "model": "Pi camera window watcher", "manufacturer": "WindowWatch"}
        for name, title in self.alerts:
            cfg = {
                "name": title,
                "unique_id": f"{self.node}_{name}",
                "state_topic": f"{self.base}/{name}/state",
                "payload_on": "ON",
                "payload_off": "OFF",
                "off_delay": self.off_delay,
                "availability_topic": self.status,
                "device": device,
            }
            self.c.publish(f"{self.prefix}/binary_sensor/{self.node}/{name}/config",
                           json.dumps(cfg), qos=1, retain=True)
        if self.send_snapshot:
            cfg = {"name": "Last alert", "unique_id": f"{self.node}_snapshot",
                   "topic": f"{self.base}/snapshot", "availability_topic": self.status,
                   "device": device}
            self.c.publish(f"{self.prefix}/camera/{self.node}/snapshot/config",
                           json.dumps(cfg), qos=1, retain=True)
        log.info("MQTT: sent Home Assistant discovery for %d alert(s)", len(self.alerts))

    def publish_alert(self, name, title, message, fracs, jpeg_bytes=None):
        event = {"name": name, "title": title, "message": message,
                 "time": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
                 "zones": {k: round(v, 3) for k, v in fracs.items()}}
        # QoS 1: if the broker is briefly unreachable, paho resends on reconnect.
        self.c.publish(f"{self.base}/{name}/state", "ON", qos=1)
        self.c.publish(f"{self.base}/event", json.dumps(event), qos=1)
        if self.send_snapshot and jpeg_bytes:
            self.c.publish(f"{self.base}/snapshot", jpeg_bytes, qos=1, retain=True)
        log.info("MQTT: %s%s", name, "" if self.connected.is_set() else " (queued, not connected)")

    def close(self):
        self.closing = True
        if self.connected.is_set():
            self.c.publish(self.status, "offline", qos=1, retain=True).wait_for_publish(3)
        self.c.loop_stop()
        self.c.disconnect()


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-c", "--config", default="config.toml")
    ap.add_argument("--source", help="video/image file instead of the Pi camera (testing)")
    ap.add_argument("--snapshot", metavar="OUT.jpg",
                    help="save one frame with zones drawn on it, then exit")
    ap.add_argument("--test-notify", action="store_true", help="send a test ntfy alert and exit")
    ap.add_argument("--test-mqtt", action="store_true", help="send a test MQTT event and exit")
    ap.add_argument("--debug", action="store_true", help="log each zone's changed fraction")
    ap.add_argument("--no-notify", action="store_true", help="detect and save, but don't send")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if args.debug:
        log.setLevel(logging.DEBUG)  # only our own debug lines, not picamera2's
    logging.getLogger("picamera2").setLevel(logging.WARNING)
    cfg = tomllib.loads(Path(args.config).read_text())
    cam_cfg = cfg.get("camera", {})
    fps = float(cam_cfg.get("fps", 4))
    ntfy_cfg = cfg.get("ntfy")
    mqtt_cfg = cfg.get("mqtt")
    if not ntfy_cfg and not mqtt_cfg:
        raise SystemExit("Config needs an [ntfy] section, an [mqtt] section, or both")
    out_dir = Path(cfg.get("storage", {}).get("dir", "snapshots")).expanduser()
    keep_days = float(cfg.get("storage", {}).get("keep_days", 14))
    warmup_s = float(cfg.get("detect", {}).get("warmup_s", 30))
    save_masks = bool(cfg.get("storage", {}).get("save_masks", True))

    if args.test_notify:
        if not ntfy_cfg:
            raise SystemExit("No [ntfy] section in the config")
        notify(ntfy_cfg, "WindowWatch test", "Notifications are working.")
        return

    if args.test_mqtt:
        if not mqtt_cfg:
            raise SystemExit("No [mqtt] section in the config")
        mq = MqttPublisher(mqtt_cfg, [], discovery=False)
        if not mq.connected.wait(10):
            mq.close()
            raise SystemExit("MQTT: couldn't connect within 10 s - check host/port/login")
        mq.publish_alert("test", "WindowWatch test", "MQTT is working.", {})
        time.sleep(1)
        mq.close()
        log.info("Sent. Watch it with: mosquitto_sub -h <broker> -u <user> -P <pass> -t '%s/#' -v",
                 mq.base)
        return

    src = FileSource(args.source, fps) if args.source else PiCameraSource(cam_cfg)
    frame = src.read()
    if frame is None:
        raise SystemExit("No frame from source")
    zones = [Zone(name, zc, frame.shape, fps)
             for name, zc in cfg.get("zones", {}).items() if zc.get("enabled", True)]
    if not zones:
        raise SystemExit("No zones in config - draw some with tools/zones.html")
    by_name = {z.name: z for z in zones}
    seqs = [Sequence(name, sc, by_name)
            for name, sc in cfg.get("sequences", {}).items() if sc.get("enabled", True)]

    if args.snapshot:
        cv2.imwrite(args.snapshot, draw_zones(frame, zones))
        log.info("Saved %s", args.snapshot)
        src.close()
        return

    mq = None
    if mqtt_cfg and not args.no_notify:
        mq = MqttPublisher(mqtt_cfg, [(z.name, z.title) for z in zones if z.alert]
                           + [(q.name, q.title) for q in seqs])

    log.info("Watching zones: %s; sequences: %s", ", ".join(z.name for z in zones),
             ", ".join(f"{q.name} ({q.first.name}->{q.then.name})" for q in seqs) or "none")

    def send(title, message, hot, name):
        img = make_snapshot(frame, zones, hot)
        path = save_snapshot(img, out_dir, name, hot if save_masks else ())
        log.info("ALERT %s (%s) -> %s", name,
                 ", ".join(f"{z.name}={z.frac:.3f}" for z in hot), path)
        if args.no_notify:
            return
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        jpeg = jpg.tobytes() if ok else None
        if ntfy_cfg:
            notify(ntfy_cfg, title, message, jpeg)
        if mq:
            mq.publish_alert(name, title, message, {z.name: z.frac for z in hot}, jpeg)
    start = time.monotonic()
    period = 1.0 / fps
    last_prune = 0.0
    n = 0
    try:
        while True:
            t0 = time.monotonic()
            frame = src.read()
            if frame is None:
                break
            n += 1
            # Live: real clock. File test: simulated clock from frame count, so
            # trigger_s/dwell timings behave the same as on the Pi.
            now = t0 if not args.source else start + n / fps
            now_dt = dt.datetime.now()
            warming = now - start < warmup_s

            ae_step = time.monotonic() - src.ae_changed_at < 1.5
            fired = []
            for z in zones:
                if z.update(frame, now, relearn=ae_step):
                    fired.append(z)
                if args.debug:
                    log.debug("%-10s frac=%.3f active_for=%s%s", z.name, z.frac,
                              f"{now - z.active_since:.1f}s" if z.active_since else "-",
                              " (relearning)" if now < z.relearn_until or ae_step else "")

            if not warming:
                for z in fired:
                    if (z.alert and z.in_schedule(now_dt)
                            and now - z.last_alert >= z.cooldown_s):
                        z.last_alert = now
                        send(z.title, z.message, [z], z.name)
                if fired:
                    for q in seqs:
                        if q.check(now):
                            send(q.title, q.message, [q.first, q.then], q.name)

            if now - last_prune > 3600:
                prune_snapshots(out_dir, keep_days)
                last_prune = now

            if not args.source:
                time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        if mq:
            mq.close()


if __name__ == "__main__":
    main()
