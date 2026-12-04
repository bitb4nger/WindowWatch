# WindowWatch

Phone alerts from a Raspberry Pi Zero 2 W camera sitting in an upstairs window:

- **Car pulling in**: movement in the parking aisle in front of your spots.
- **Mail's here**: something stays at the distant mailbox cluster for 3+ minutes during delivery hours. A neighbor grabbing mail takes ~30 seconds; the carrier filling every box takes 5–15 minutes, so dwell time tells them apart.

Each alert comes with a snapshot (mailbox alerts include a zoomed inset) via [ntfy](https://ntfy.sh). No accounts or cloud services are needed.

## Hardware

- Raspberry Pi Zero 2 W, 5V 2.5A supply in the **PWR IN** port
- OV5647 camera (v1.3-style) on a Zero ribbon cable (22-pin end into the Pi, contacts facing the board)
- Lens pressed against the window **screen**, with a ring of black foam or tape around it to block reflections from the room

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

## Tuning

Run in the foreground with `--debug --no-notify` to see each zone's changed fraction (`frac`) every frame:

```
sudo systemctl stop windowwatch
python3 windowwatch.py --debug --no-notify
```

| Symptom | Change |
|---|---|
| Arrival alerts from wind, rain or headlight sweeps | Raise `min_area` or `trigger_s` on `arrival`, or tighten its polygon to the pavement |
| Missed arrivals | Lower `min_area` or `sensitivity` |
| Mail alert when a neighbor chats at the boxes | Raise `trigger_s` on `mailbox` |
| Missed mail | Lower `min_area`, widen `gap_s`, or check `hours`/`days` |
| Too many repeats | Raise `cooldown_s` |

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
