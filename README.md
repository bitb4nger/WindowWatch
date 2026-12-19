# WindowWatch

Phone alerts from a Raspberry Pi Zero 2 W camera sitting in an upstairs window:

- **Car arriving / Car leaving**: two zones along the aisle, `gate` (where cars enter the lot) and `lot` (in front of the spots). Gate then lot = arriving; lot then gate = leaving.
- **Mail's here**: something stays at the distant mailbox cluster for 40+ seconds during delivery hours. A neighbor grabbing mail takes ~30 seconds; the carrier filling every box takes longer, so dwell time tells them apart.

Each alert comes with a snapshot (mailbox alerts include a zoomed inset) via [ntfy](https://ntfy.sh). No accounts or cloud services are needed. Alerts can also go to an MQTT broker, where Home Assistant picks them up automatically (see [MQTT and Home Assistant](#mqtt-and-home-assistant)).

## Hardware

- Raspberry Pi Zero 2 W, 5V 2.5A supply in the **PWR IN** port
- OV5647 camera (v1.3-style) on a Zero ribbon cable (22-pin end into the Pi, contacts facing the board)
- Lens flat against the glass, inside a **black shroud** (foam, card or tape, a few cm around the lens) so room lights can't reflect off the window into it

## Setup

1. **Flash** Raspberry Pi OS Lite (64-bit) with Raspberry Pi Imager. In its settings, enable SSH and enter your Wi-Fi.
2. **Check the camera:**
   ```
   rpicam-hello --list-cameras     # should list ov5647
   ```
3. **Get the code and install:**
   ```
   git clone https://github.com/bitb4nger/WindowWatch.git
   cd WindowWatch
   ./install.sh
   ```
   This installs picamera2 and OpenCV from apt, creates `config.toml` with a random ntfy topic, and registers the systemd service.
4. **Phone:** install the ntfy app and subscribe to the topic printed by `install.sh`. Test it:
   ```
   python3 windowwatch.py --test-notify
   ```
5. **Take a test frame** with the camera mounted in the window:
   ```
   rpicam-still -o test.jpg --width 1296 --height 972
   ```
   Copy it to your PC (`scp pi@windowwatch.local:WindowWatch/test.jpg .`).
6. **Draw zones:** open `tools/zones.html` in any browser, load `test.jpg`, then click out the `arrival` and `mailbox` polygons. Paste the `polygon = ...` lines into `config.toml`.
7. **Check zone alignment:**
   ```
   python3 windowwatch.py --snapshot zones.jpg
   ```
8. **Start it:**
   ```
   sudo systemctl start windowwatch
   journalctl -u windowwatch -f
   ```

## MQTT and Home Assistant

Optional. Add an `[mqtt]` section to `config.toml` (the commented template is in `config.example.toml`):

```toml
[mqtt]
host = "192.168.0.167"
username = "jo"
password = "your-mqtt-password"
```

Install the client library if you set up before this existed (`install.sh` now includes it), then test and restart:

```
sudo apt install python3-paho-mqtt
python3 windowwatch.py --test-mqtt
sudo systemctl restart windowwatch
```

With Home Assistant's MQTT integration connected to the same broker, a **WindowWatch** device appears on its own under Settings → Devices & Services → MQTT, with:

- one binary sensor per alert (**Car arriving**, **Car leaving**, **Mail's here**) that turns on when the alert fires and off again after `off_delay_s`
- a **Last alert** camera showing the most recent snapshot

| Topic | Payload |
|---|---|
| `windowwatch/status` | `online` / `offline` (retained; `offline` is the last will) |
| `windowwatch/<alert>/state` | `ON` when that alert fires |
| `windowwatch/event` | JSON: `name`, `title`, `message`, `time`, `zones` (detected fraction per zone) |
| `windowwatch/snapshot` | JPEG of the latest alert (retained) |

ntfy and MQTT work independently: keep both, or remove `[ntfy]` to use only MQTT. `--no-notify` silences both.

## Tuning

Run in the foreground with `--debug --no-notify` to see each zone's changed fraction (`frac`) every frame:

```
sudo systemctl stop windowwatch
python3 windowwatch.py --debug --no-notify
```

| Symptom | Change |
|---|---|
| Arriving and leaving are swapped | Swap `first`/`then` in both `[sequences]` |
| Missed cars | Lower `min_area` on `gate`/`lot`, or raise `within_s` |
| Alerts when nothing's there | Check the `-mask-*.png` saved next to the snapshot: white is what tripped it. Raise `min_area`, or lower `light_jump` if it was a lighting change |
| Mail alert when a neighbor chats at the boxes | Raise `trigger_s` on `mailbox` |
| Missed mail | Lower `min_area`, widen `gap_s`, or check `hours`/`days` |
| Too many repeats | Raise `cooldown_s` |

### How false alerts are filtered

- **Largest blob, not total change.** `min_area` is the size of the single biggest changed region. A car is one solid blob; branch shadows, rain and sensor noise are lots of small fragments.
- **Lighting guard.** When a zone's median brightness jumps by more than `light_jump` (sun out, cloud, exposure step, a room light reflecting off the glass), the zone relearns for 2 s instead of reporting motion. Motion zones are also brightness-normalized, so gradual cloud drift cancels out.
- **Mail needs an arrival.** With `require_motion`, a mailbox dwell can only start if something moved in within `onset_s`. Slow shadow creep never counts.
- **Masks.** Every alert saves `...-mask-<zone>.png` next to the snapshot (`save_masks`), showing exactly what the detector saw.

### Zone modes

- `mode = "motion"`: MOG2 background subtraction. Good for things that move; anything that stops fades into the background within about a minute.
- `mode = "presence"`: compares against a reference image that follows lighting within ~`adapt_s` seconds, but absorbs a stopped object only after ~`history_s`. That's what lets a parked mail truck keep counting as "there."

## Testing on a PC

Point it at a recorded clip instead of the camera (time is simulated from the frame count, so dwell timers still behave):

```
pip install opencv-python numpy
python3 windowwatch.py --source clip.mp4 --no-notify --debug
```

## Files

| File | What it is |
|---|---|
| `windowwatch.py` | The detector |
| `config.example.toml` | Commented config template (`config.toml` is git-ignored because it holds your topic) |
| `tools/zones.html` | Browser zone editor |
| `install.sh` / `windowwatch.service` | Dependencies + systemd service |

## Exposure

Some OV5647 modules' built-in auto-exposure blows the picture out to almost pure white. By default (`exposure = "software"`) WindowWatch turns it off and sets the shutter and gain itself, metering the lower 60% of the frame so the sky doesn't count. It changes in small steps every couple of seconds, slow enough that the detectors don't mistake dusk for motion.

For a one-off test frame with `rpicam-still`, use a fixed exposure:

```
rpicam-still -o test.jpg --width 1296 --height 972 --shutter 4000 --gain 1
```
