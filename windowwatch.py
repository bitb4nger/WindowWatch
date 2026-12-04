#!/usr/bin/env python3
"""WindowWatch: zone-based motion and dwell alerts for a Pi camera in a window.

Each zone is a polygon (normalized 0-1 coordinates) with its own background
model. A zone "triggers" when enough of it differs from the background for
trigger_s seconds (with gaps shorter than gap_s forgiven). Short trigger_s ==
motion alert (cars pulling in); long trigger_s + long history == dwell alert
(mail carrier parked at the cluster box for minutes).
"""
import argparse
import datetime as dt
import logging
import os
import sys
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
        self.delay = 0.0  # run as fast as possible when testing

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
        if self.mode == "motion":
            # MOG2: great at moving things, but absorbs stopped objects in ~a minute.
            self.bg = cv2.createBackgroundSubtractorMOG2(
                history=max(10, int(history_s * fps)),
                varThreshold=float(cfg.get("sensitivity", 25)),
                detectShadows=True,
            )
        elif self.mode == "presence":
            # Reference image: follows lighting quickly where the zone looks normal,
            # but only absorbs an object that has sat there for ~history_s.
            self.ref = None
            self.diff_thresh = float(cfg.get("sensitivity", 20))
            self.a_clear = 1.0 / max(1.0, float(cfg.get("adapt_s", 30)) * fps)
            self.a_object = 1.0 / max(1.0, history_s * fps)
        else:
            raise SystemExit(f"zone {name}: mode must be 'motion' or 'presence'")
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))

        self.min_area = float(cfg.get("min_area", 0.02))
        self.max_area = float(cfg.get("max_area", 0.85))
        self.trigger_s = float(cfg.get("trigger_s", 1.0))
        self.gap_s = float(cfg.get("gap_s", 2.0))
        self.cooldown_s = float(cfg.get("cooldown_s", 120))
        self.hours = parse_hours(cfg["hours"]) if cfg.get("hours") else None
        self.days = {DAY_NAMES.index(d.lower()[:3]) for d in cfg.get("days", DAY_NAMES)}
        self.inset = bool(cfg.get("inset", False))

        self.active_since = None
        self.last_active = 0.0
        self.alerted = False
        self.last_alert = -1e9
        self.frac = 0.0

    def in_schedule(self, now_dt):
        if now_dt.weekday() not in self.days:
            return False
        if not self.hours:
            return True
        m = now_dt.hour * 60 + now_dt.minute
        a, b = self.hours
        return a <= m < b if a <= b else (m >= a or m < b)  # handles overnight ranges

    def _presence(self, roi):
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(np.float32)
        if self.ref is None:
            self.ref = gray.copy()
        delta = gray - self.ref
        delta -= np.median(delta)  # cancel whole-zone brightness shifts (clouds, dusk)
        is_obj = np.abs(delta) > self.diff_thresh
        alpha = np.where(is_obj, self.a_object, self.a_clear).astype(np.float32)
        self.ref += alpha * (gray - self.ref)
        return is_obj.astype(np.uint8) * 255

    def update(self, frame, now, learning):
        x0, y0, x1, y1 = self.crop
        roi = frame[y0:y1, x0:x1]
        if self.scale < 1.0:
            roi = cv2.resize(roi, self.size, interpolation=cv2.INTER_AREA)
        roi = cv2.GaussianBlur(roi, (5, 5), 0)  # softens screen-mesh haze and sensor noise
        if self.mode == "motion":
            fg = self.bg.apply(roi, learningRate=-1 if learning else 0)
            fg = cv2.threshold(fg, 200, 255, cv2.THRESH_BINARY)[1]  # drop shadows (127)
        else:
            fg = self._presence(roi)
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, self.kernel)
        fg = cv2.bitwise_and(fg, self.mask)
        self.frac = np.count_nonzero(fg) / self.mask_px

        active = self.min_area <= self.frac <= self.max_area
        if active:
            self.last_active = now
            if self.active_since is None:
                self.active_since = now
        elif self.active_since is not None and now - self.last_active > self.gap_s:
            self.active_since = None
            self.alerted = False

        return (
            self.active_since is not None
            and not self.alerted
            and now - self.active_since >= self.trigger_s
            and now - self.last_alert >= self.cooldown_s
        )


# --------------------------------------------------------------------------
# Snapshots + notifications
# --------------------------------------------------------------------------
def draw_zones(frame, zones, highlight=None):
    img = frame.copy()
    for z in zones:
        color = (0, 0, 255) if z is highlight else (0, 200, 255)
        cv2.polylines(img, [z.poly_full], True, color, 2)
        cv2.putText(img, z.name, tuple(int(v) for v in z.poly_full[0]),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return img


def make_snapshot(frame, zones, zone):
    img = draw_zones(frame, zones, highlight=zone)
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


def save_snapshot(img, out_dir, zone_name):
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"{dt.datetime.now():%Y%m%d-%H%M%S}-{zone_name}.jpg"
    cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return path


def prune_snapshots(out_dir, keep_days):
    if not out_dir.exists():
        return
    cutoff = time.time() - keep_days * 86400
    for p in out_dir.glob("*.jpg"):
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
    ntfy_cfg = cfg["ntfy"]
    out_dir = Path(cfg.get("storage", {}).get("dir", "snapshots")).expanduser()
    keep_days = float(cfg.get("storage", {}).get("keep_days", 14))
    warmup_s = float(cfg.get("detect", {}).get("warmup_s", 30))

    if args.test_notify:
        notify(ntfy_cfg, "WindowWatch test", "Notifications are working.")
        return

    src = FileSource(args.source, fps) if args.source else PiCameraSource(cam_cfg)
    frame = src.read()
    if frame is None:
        raise SystemExit("No frame from source")
    zones = [Zone(name, zc, frame.shape, fps)
             for name, zc in cfg.get("zones", {}).items() if zc.get("enabled", True)]
    if not zones:
        raise SystemExit("No zones in config - draw some with tools/zones.html")

    if args.snapshot:
        cv2.imwrite(args.snapshot, draw_zones(frame, zones))
        log.info("Saved %s", args.snapshot)
        src.close()
        return

    log.info("Watching %d zone(s): %s", len(zones), ", ".join(z.name for z in zones))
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

            for z in zones:
                fire = z.update(frame, now, learning=True)
                if args.debug:
                    log.debug("%-10s frac=%.3f active_for=%s", z.name, z.frac,
                              f"{now - z.active_since:.1f}s" if z.active_since else "-")
                if fire and not warming and z.in_schedule(now_dt):
                    z.alerted = True
                    z.last_alert = now
                    img = make_snapshot(frame, zones, z)
                    path = save_snapshot(img, out_dir, z.name)
                    log.info("ALERT %s (frac=%.3f) -> %s", z.name, z.frac, path)
                    if not args.no_notify:
                        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                        notify(ntfy_cfg, z.title, z.message, jpg.tobytes() if ok else None)

            if now - last_prune > 3600:
                prune_snapshots(out_dir, keep_days)
                last_prune = now

            if not args.source:
                time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        src.close()


if __name__ == "__main__":
    main()
