# SoundVision v1

A chest-worn device that warns white-cane users about obstacles the cane
misses: head- and chest-height obstacles, things moving toward them, steps and
traffic lights. It runs on a **Raspberry Pi 5 (1GB) with the Raspberry Pi AI HAT+
(13 TOPS, Hailo-8L)**. This is a full rewrite for the v1 hardware; the old Jetson
code stays in `soundvision-backend-v4`.

It follows the *SoundVision Product Design Document*: v1 includes everything in
its "core functions" list and nothing from "out of scope" (no OCR, voice control
or map navigation).

| Design document (v1) | Where it lives |
|---|---|
| Obstacle alerts with distance, incl. head/chest height | `perception.py`, `depth.py` (corridor check), `alerts.py` |
| Direction (left/ahead/right) and open space | `perception.py` (`free_sides`), `alerts.py` |
| Warnings for things moving toward the user (time to collision) | `tracker.py`, `perception.py` |
| Traffic light status ("appears red", never "safe to cross") | `modules/traffic_light.py` |
| Step detection, with obstacle masking | `modules/ground_patterns.py` |
| Zebra crossing | `modules/ground_patterns.py` |
| "Path clear" only when confident | `alerts.py` (`_path_clear`) |
| Newest-frame capture, no lag | `capture.py` |
| Tones for urgent, Piper speech for detail, panned left/right, urgent interrupts | `audio/` |
| View blocked, heat, frame rate, battery, crash watchdog | `monitors.py`, `watchdog.py`, `deploy/soundvision.service` |
| Tilt correction from the IMU, "adjust device" | `sensors/imu.py`, `monitors.py` |
| Buttons: what's ahead / battery / quiet mode | `sensors/buttons.py`, `alerts.py` |
| Rear radar (listed as v2; on/off switch) | `sensors/radar.py` |
| Forward ultrasonic (catches glass and poles) | `sensors/ultrasonic.py` |

## How it works

Each camera frame goes through:

1. **Capture** the newest frame (older ones are dropped).
2. **Detect** objects on the AI HAT+ (YOLO with NMS on the chip).
3. **Track** each object across frames.
4. **Distance**: where the object touches the ground, using camera height and
   the tilt sensor (`geometry` mode). Optionally, the AI HAT+ depth model,
   scaled to metres automatically from the ground (`hailo` mode).
5. **Walking corridor**: is it in the user's path, or crossing into it?
   In `hailo` depth mode this also catches things YOLO doesn't know (poles,
   barriers, signboards, branches).
6. **Ultrasonic** straight ahead, merged with the camera (glass doors). The
   sensor sends about 10 readings a second; every reading since the last
   frame is used, each at its own time, so at a slow frame rate none is lost.
7. **Time to collision** = distance ÷ closing speed. The growth of the box is
   also used, which still works when an object's feet are out of view.
8. **Specialist modules**: traffic light, zebra crossing, steps.
9. **Monitors**: view blocked, lens dirty, low light, heat, frame rate, battery, tilt.
10. **Alert engine**: picks what to say, removes repeats, interrupts for urgent.
11. **Audio**: tones and speech, panned left or right.

### What the user hears

| Priority | When | Sound | Example |
|---|---|---|---|
| Urgent | Collision likely within ~1.5 s | Sharp triple tone, then "stop"; interrupts everything | Bicycle closing fast |
| Warning | Obstacle in the walking corridor within 3 m | Beeps that speed up as it gets closer, panned to its side, plus a short phrase. The phrase is said again for the same object when it comes into a closer distance band, or after 6 s; not just because it moved from "ahead left" to "ahead" | "Person ahead left, near, space on right" |
| Warning | Something closing fast from behind (radar) | Low falling tone | "Approaching from behind" |
| System | Device status | Two falling notes, then speech | "View blocked", "Battery 15 percent", "Adjust device" |
| Info | Useful context | Calm speech | "Traffic light appears red", "Steps near", "Path clear" |

Distances are spoken as bands (very close < 1 m, near < 2 m, far) because
single-camera distances are approximate. Set `alerts.distance_style: metres`
to hear "about 2 metres" instead.

**Fewer repeats.** A tracked object keeps its side word until it is 0.10 m
past the left/ahead/right border (`alerts.side_hysteresis_m`), so something
on the border doesn't flip between "ahead left" and "ahead". A second "stop"
for the same object within 6 s needs it to be 0.15 m closer than at the last
one (`alerts.urgent_repeat_s`, `alerts.urgent_closer_m`). A new object, or
one that came closer, still gets "stop" at once.

**No "stop" from a camera track's first few frames.** The first few distances
of something far away jump by up to half a metre, and three of them can look
like 5 m/s: a "stop" for a person standing 7 m ahead. So a camera track's
closing speed only says "stop" once it is measured over 0.5 s
(`alerts.camera_stop_min_history_s`), or sooner when the box has been
growing fast since the track began (a bicycle riding at the user, tracked
from far away). Anything within 0.8 m still gets "stop" at once, and the
ultrasonic's "stop" is unchanged.

**Someone stepping out suddenly close.** Within 2.7 m (where "stop" comes
for something closing at 1.8 m/s), three boxes are enough. If the box's
height grows that fast, the track's closing speed is trusted at once, and
the box height also gives a time to contact. Up close, that is more reliable
than the distance from the feet while someone steps in sideways. Someone who
will cross the walking line before contact, within the 1.5 s "stop" time,
counts as coming into the path, even while the camera's side estimate
(a frame late) still puts them beside it. Four simulator scenarios check
this: a person steps out of a doorway 2.5 m or 1.5 m ahead and stands still,
steps out 2.5 m ahead and walks at the user at 1 m/s, or stands 0.5 m to the
side, where the ultrasonic beam misses them at first. They get "stop" in
time at 6.9-19.4 fps over 40 seeds, as soon as they would with the 0.5 s rule
off (docs/sudden_appear_progress.md).

**At start-up** it says "soundvision ready", or "soundvision restarted" only
when the service was started again after a crash or a freeze (not after
`sudo systemctl stop`, Ctrl+C or a run started by hand). A part that isn't
working is said once: "tilt sensor not working" (distances then use the
configured mount angle and may be off), "object detection not available".
"Camera not working" comes only if no picture arrives within 10 s of start,
or pictures stop for 1.5 s later. If the USB sound card isn't plugged in,
alerts are printed and it is looked for every 5 s; plugged in, it is used at
once and says "audio ready".

**"Path clear"** is only said after a warning, once the corridor has been
empty for 3 s, and only when a sensor that can see unknown objects vouches for
it (the ultrasonic sensor, or the depth model). If neither is working, the
device never says "path clear".

### Controls

| Button | Press | Hold |
|---|---|---|
| Round (GPIO 17) | What's ahead | Battery estimate |
| Square (GPIO 27) | Quiet mode on/off (warns only within 1.5 m) | 3 s: shut down |

Every press is confirmed by a click.

## Wiring

All parts connect to the Pi 5's 40-pin header (it passes through the AI HAT+'s
stacking header). Pin numbers are the physical pins; GPIO numbers are BCM.

| Part | Part pin | Pi pin |
|---|---|---|
| Camera Module 3 Wide, on its side (portrait) | Pi 5 camera cable (22-pin end at the Pi) | CAM/DISP 0 connector |
| AI HAT+ | PCIe ribbon + stacking header | PCIe connector, all 40 pins |
| Ultrasonic A02YYUW | VCC | 3.3 V (pin 1) |
| | GND | GND (pin 6) |
| | TX | GPIO 15 / RXD0 (pin 10) |
| | RX | leave unconnected (gives filtered readings) |
| Rear radar HLK-LD2450 | 5V | 5 V (pin 2) |
| | GND | GND (pin 9) |
| | TX | GPIO 5 / RXD2 (pin 29) |
| | RX | GPIO 4 / TXD2 (pin 7), optional |
| Tilt sensor GY-521 | VCC | 3.3 V (pin 17) |
| | GND | GND (pin 14) |
| | SDA | GPIO 2 (pin 3) |
| | SCL | GPIO 3 (pin 5) |
| Round button | one leg / other leg | GPIO 17 (pin 11) / GND (pin 20) |
| Square button | one leg / other leg | GPIO 27 (pin 13) / GND (pin 25) |
| Earpiece | 3.5 mm plug | USB-A sound card with one TRRS jack (e.g. UGREEN), any USB-A port |
| Power | built-in USB-C cable | UGREEN power bank to the Pi's USB-C |

Connectors: the A02YYUW ends in a PH2.0 4-pin plug and the LD2450 has a small
4-pin socket, so each needs an adapter cable to female jumper wires (or the
cable that comes with the part). The GY-521's header pins usually need soldering.

Check the wire colours against each part's own datasheet before powering up.
Every signal pin here is 3.3 V, and the Pi's pins are not 5 V tolerant.

### Power (the power bank)

From the Raspberry Pi documentation ("Power supplies", "get_throttled"):

* The Pi 5 is made for a **5 V, 5 A** supply (the official 27 W one). Most
  USB-C power banks offer 3 A at 5 V. The Pi then runs, but **limits all USB
  ports together to 600 mA**. That is fine here: only the USB sound card is on
  USB (about 100 mA); the sensors use the 40-pin header. Don't set
  `usb_max_current_enable=1` in `config.txt` to lift the limit unless the
  supply really gives 5 A.
* `python tools/check_hardware.py system` shows what the Pi agreed with the
  supply and the USB limit (or run `vcgencmd get_config usb_max_current_enable`).
* Below about 4.63 V the Pi reports **under-voltage** and may slow down.
  The 15-minute soak test (`check_hardware.py soak 15`, on the power bank)
  fails if that happens even once. If it does: use the short cable that came
  with the power bank or a 5 A (e-marked) USB-C cable, try the power bank's
  other USB-C port, charge it fully, and check it offers 5 V 3 A
  (15 W) or more. Then run the soak test again.

## Setting up the Pi

1. Flash **Raspberry Pi OS (64-bit) Lite**. Use the release that the Raspberry Pi
   AI HAT+ documentation lists as supported.
2. Clone this repo onto the Pi and run the installer:
   ```bash
   git clone https://github.com/JeremiahYao/soundvision
   cd soundvision
   bash deploy/install.sh
   sudo reboot
   ```
   This installs the Hailo software, camera, GPIO and audio packages, and
   enables I2C plus two UARTs (`dtparam=uart0=on` on GPIO 14/15 and
   `dtoverlay=uart2-pi5` on GPIO 4/5). It loads the `i2c-dev` module at every
   boot (`/etc/modules-load.d/i2c-dev.conf`): without it `/dev/i2c-1` doesn't
   exist and the tilt sensor can't be found. It also makes sure no serial
   console uses the sensors' pins. Then it creates a Python environment,
   downloads the Piper voice and sets SoundVision to start at boot. The
   installer is safe to run again: after `git pull`, run it again and reboot.
3. Check every part:
   ```bash
   ~/soundvision-venv/bin/python tools/check_hardware.py all
   ```
   `system` also checks that `/dev/i2c-1` (tilt sensor), `/dev/ttyAMA0`
   (ultrasonic) and `/dev/ttyAMA2` (radar) exist, with the command that fixes
   any that are missing.
   The individual checks are `system`, `camera`, `hailo`, `imu`, `ultrasonic`,
   `radar`, `buttons` and `audio`, plus `distance` (floor lines at 1-5 m),
   `soak 15` (15 minutes on the power bank), `lights 30` (traffic light zoom
   on vs off) and `radar 60 --log FILE` (then `tools/radar_report.py FILE`).
   **[docs/first-pi-test.md](docs/first-pi-test.md)** lists them in order for
   the first day, with what a good result looks like and a table to fill in.
4. **Fit it** (once per person):
   * Measure the lens height while standing and set `mount.camera_height_m`.
   * Run `tools/check_hardware.py imu`:
     * Tilt the unit nose-down: pitch should go up.
     * Lower its right side: roll should go up.
     * If either goes the wrong way, change `imu.axes` (e.g. `"x,-y,-z"`).
     * Then wear it, stand straight, and set `mount.imu_pitch_offset_deg` so the
       reading matches the camera's real tilt.
   * Run `tools/check_hardware.py camera` and open `camera_test.jpg`: the sky
     must be at the top. If it's upside down, set `camera.rotate_deg: 270`.
   * The casing sets the angles (see `tools/sweep_mount.py` for how they
     were chosen): camera on its side, **16 deg below horizontal** when standing
     straight (adjust the harness mount until `check_hardware.py imu` reads
     16, within 1 deg: 15-17 deg works for every body height tested),
     ultrasonic beam **5 deg above the camera** (11 deg below horizontal), and
     the rear radar pod **just below the base of the neck, aimed 5 deg up**.
     The ultrasonic then warns about glass, poles and overhangs from about
     1.45 m. Aimed higher it would reach further (2.4 m at 5 deg above
     horizontal) but it also hears door frames and walkway roofs, and the
     doorway and covered_walkway scenarios fail. If you mount it differently,
     set `ultrasonic.mount_pitch_deg` to its angle relative to the camera, and
     `ultrasonic.below_camera_m` to how far its centre sits below the lens
     (0.07 m in this casing).
   * If the device says "adjust device", the camera has been tilted less than
     10 deg or more than 22 deg for 3 s: the harness has slipped. Put it back
     to 16 deg.
5. Optional, but better distances near the picture edges:
   `tools/calibrate_camera.py --square-mm 25` with a printed chessboard.

### Models

* **Detector (default):** `/usr/share/hailo-models/yolov8s_h8l.hef`, installed by
  `hailo-all`. Any Hailo-8L **detection** HEF with NMS built in works, for example
  `yolov8n` or `yolov11n` from the Hailo Model Zoo (HAILO8L, object detection).
  Point `detector.hef_path` at it.
* **Depth model** (only for `depth.mode: hailo`): `deploy/install.sh` downloads
  `scdepthv3` compiled for HAILO8L into `models/scdepthv3.hef`. If that fails,
  get it from the Hailo Model Zoo yourself. `check_hardware.py hailo` shows its
  speed. Its input is landscape, so the portrait picture is padded rather than
  squeezed and the depth map is about 144 x 256.
* A HEF has to match the installed HailoRT version. If `check_hardware.py hailo`
  reports a version error, download the HEF from the Model Zoo release that
  matches `hailortcli --version`.

### Distance modes

| | `geometry` (default) | `hailo` |
|---|---|---|
| How | Where an object touches the ground, from camera height and tilt | Depth model, scaled to metres from the ground every frame |
| Catches things YOLO doesn't know | Only straight ahead, via ultrasonic | Yes, anywhere in the corridor, any height |
| "Space on left/right" | Not said (can't be sure) | Said |
| Speed | Fastest | Depth runs every 2nd frame |

Try both in testing. This answers the design document's open question about
replacing MiDaS.

## Running

```bash
sudo systemctl start soundvision           # what happens at boot
journalctl -u soundvision -f               # live log
~/soundvision-venv/bin/python -m soundvision --show   # by hand, with a debug window (needs a screen)
```

Every alert is written as text to `logs/alerts.log`. No images or video are
saved unless you ask for a recording (below); the camera test tools save one
picture, which you should delete.

### Recording a walk

```bash
python -m soundvision --record                       # on the Pi; off unless asked for
python -m soundvision --replay recordings/2026-12-16_101500   # on a laptop
```

`--record` saves a small video (180 x 320, 5 frames a second) and every
ultrasonic, radar and tilt reading, the detector's boxes and every alert
spoken, to `recordings/<date_time>/` (see `soundvision/recording.py`). It says
"recording on" at the start. One recording stops, saying "recording
stopped", at `record.max_mb` (300 MB, roughly 1.5 hours or more) or when the
SD card has less than `record.min_free_disk_mb` (1 GB) left, so it can't fill
the card.

`--replay FOLDER` runs the current code on the recorded boxes and readings
and prints what was said on the walk next to what is said now. A walk that
went wrong becomes a test with
`python tools/replay_to_test.py FOLDER NAME --from S --to S --say "stop"`:
it goes into `tests/replays/NAME/` without the video, and
`tests/test_replays.py` replays it from then on. (The replay uses camera
geometry for distances; the depth model is not replayed. Image checks such as
traffic light colour, steps and "view blocked" see the small video, or
nothing if the video was left out.)

**Recordings show people in public.** Look at them, then delete them from the
Pi and from your laptop. Don't share them or put them in the repository.

### Measuring speed on the Pi

`tools/time_pipeline.py` times every step of the pipeline for every frame on
the Pi with the AI HAT+: how long the AI chip works, how long the Python code
works, and how long it waits for the camera. Use it to decide whether
rewriting parts in C++ is worth it, and to check a change didn't slow things
down.

Day one, on the Pi, from the `soundvision` folder (each run takes about 3
minutes plus start-up):

```bash
sudo systemctl stop soundvision            # the tool needs the camera and AI chip to itself
~/soundvision-venv/bin/python tools/time_pipeline.py                       # camera, geometry mode
~/soundvision-venv/bin/python tools/time_pipeline.py --depth hailo         # camera, depth model on
~/soundvision-venv/bin/python tools/time_pipeline.py --video walk.mp4      # a recorded walk, geometry
~/soundvision-venv/bin/python tools/time_pipeline.py --video walk.mp4 --depth hailo
sudo systemctl start soundvision
```

For the camera runs, wear the device or point it along a pavement with people
and things in view: the detector's after-processing takes longer when it
finds more. `walk.mp4` can be any upright video of a walk (a phone video, or
`recordings/<date>/video.avi` from `--record`). Its frames are resized to the
camera's picture size and processed one after another, as fast as the
pipeline can, so every run sees exactly the same frames. Use the video runs
to compare before and after a change:

```bash
python tools/time_pipeline.py --compare logs/timing/<run A>/frames.csv logs/timing/<run B>/frames.csv
```

Add `--light-zoom` to time the traffic-light zoom as well (off in the default
settings). `--seconds 60` makes a shorter run. `--video-fps 19.4` plays a
video no faster than that, like the camera (use the fps measured on the Pi),
so the steps/zebra check and the alerts happen at the real pace. libcamera's
INFO and WARN lines are hidden in the app and the tools; `--verbose` shows
them. On a laptop, `--laptop` (and
`--laptop --video FILE`) runs the tool without any Pi parts, which is only good
for trying it out: the numbers mean nothing for the Pi.

Each run makes a folder in `logs/timing/` with `frames.csv` (one row per
frame, times in milliseconds; the first 30 frames are left out as warm-up),
`alerts.csv` (every spoken alert after the warm-up: time, priority, type, the
object's track and the words), `summary.md` and `config_used.json`.
**How to read `summary.md`:**

* **The first line is the answer:** "Python code takes X% of each frame. Even
  an infinitely fast C++ rewrite could save at most Y ms per frame (from A fps
  to B fps)." If B is not much more than A, a rewrite isn't worth it: the AI
  chip or the camera is the limit. Y is an upper bound: much of the "Python"
  time is OpenCV and numpy, which are C code already.
* **Warnings** appear when the frame rate is under 10 fps or the photo to
  sound time is over 0.5 s in 1 frame in 20 (our design targets).
* **"Where a frame's time goes"** splits each frame into AI chip, Python and
  waiting for the camera. If waiting for the camera is large, the pipeline is
  already faster than the camera.
* **"Each stage"** has the mean, median, 95th percentile (1 frame in 20 is
  slower than this) and worst time of each step, and its share of the frame.
  Stages marked * run on the AI chip; "prep" and "after-processing" around
  them are Python. The biggest Python lines are where a rewrite would help.
  On the device the steps and zebra check runs beside the main loop, so
  "Ground patterns" is only the hand-over (about 0.1 ms); the line under the
  table gives the check's own time ("Steps and zebra check, beside the main
  loop: N checks, X ms on average ..."). If N is much less than a third of the
  frames, the check can't keep up and is skipping frames.
* **"Alerts"** counts what was said: alerts per minute, by priority (URGENT,
  WARNING, SYSTEM, INFO) and in a table by type ("stop", "obstacle warning",
  "system: camera", "steps", ...). **Repeats** are alerts about a tracked
  object that came within 10 s of an earlier one about the same object. A
  person standing still in the path is said every 6 s, so it shows up as
  repeats too; many repeats with the object not getting closer means it's too
  noisy. Look in `alerts.csv` for what was said and when. On a desk (not worn,
  no tilt sensor) the distances are off, so expect more than when worn.
* **Photo to sound** is the frame's age when processing starts plus the step
  time, up to handing the sound to the sound card. The camera's exposure
  before that and the sound card and headphone delay after it are **not**
  included; in a video run the frame age is about zero.
* **Run details** record the Pi model, CPU temperature at the start and end,
  `vcgencmd get_throttled` (anything but `0x0` means the Pi slowed down for
  heat or low voltage: fix that first and run again), the git commit, depth
  mode and settings, so the run can be repeated.

**The simulator at the measured speed.** The simulator assumes the Pi handles
15 frames a second. `summary.md` ends with the command to run every scenario at
the speed just measured, for example:

```bash
python -m soundvision --sim all --fps 12.3
```

Scenarios that fail at the real speed but pass at 15 fps show where the Pi is
too slow to warn in time.

**How messy the real camera's boxes are.** The simulator's boxes are tidy;
the real detector's jump in size, flicker and merge (that is what crashed the
Pi on day one). Record them, then measure them:

```bash
~/soundvision-venv/bin/python tools/time_pipeline.py --save-boxes          # also writes boxes.csv
python tools/box_noise.py logs/timing/<run>/boxes.csv
```

`boxes.csv` has a row for every detection (time, frame, track, class, score,
box). `box_noise.py` says in plain words how much the boxes wobble, how often
a box's height jumps by more than 25% for a frame and by how much, how often
a box is seen, missed and seen again, and how often two boxes merge or a
track changes its number, and prints the matching simulator settings. Record
a few minutes of walking among people. The simulator's messy camera uses
guesses for now (`MESSY_CAMERA` in `soundvision/sim.py`): replace them with
the measured settings.

```bash
python -m soundvision --sim all --camera messy             # every scenario with messy boxes
python -m soundvision --sim all --camera messy --seed 3    # other random boxes
```

### Without the Pi

```bash
pip install -r requirements.txt
python -m soundvision --sim list           # simulated scenarios, no hardware at all
python -m soundvision --sim all
python -m soundvision --sim all --fps 12.3   # at the frame rate measured on the Pi
python -m soundvision --sim all --camera messy   # boxes that jump, flicker and merge, like the Pi's
python -m soundvision --sim bicycle_fast --show
python -m soundvision --laptop             # webcam + Ultralytics YOLO, debug window
python -m soundvision --video walk.mp4     # a video file
python -m soundvision --replay recordings/2026-12-16_101500   # a walk recorded with --record
python tools/check_hardware.py soak 1 --video walk.mp4        # the Pi checks, with fake sensors
python tools/check_hardware.py radar 30 --laptop --log radar.csv
python tools/time_pipeline.py --laptop --video walk.mp4 --seconds 20   # try the timing tool
python -m pytest                           # 455 tests (the 4 simulator app tests need Tk and a screen)
python -m pytest -m "not slow"             # without the two slow ones (every scenario x 5 seeds, both cameras)
python tools/bench_modules.py              # steps and traffic lights on harder cases
```

GitHub runs the same checks on every push and pull request
(`.github/workflows/tests.yml`): pyflakes, the tests, and every scenario with
the default settings and with `config.yaml`.

In the debug window: `w` = what's ahead, `b` = battery, `m` = quiet mode, `q` = quit.

### The simulator

`--sim` runs the real pipeline code in a simulated world built from the real
hardware specs (`SimSpecs` in `soundvision/sim.py`, plus `config.yaml`):

* **Camera:** Camera Module 3 Wide on its side: a 360×640 picture, 67° across and
  102° top to bottom, at your camera height and tilt.
* **Chest movement:** chest bounce while walking, and tilt-sensor noise.
* **Detector:** misses small, far objects more often, boxes jitter, and results
  arrive one frame late (like the Pi at 15 fps).
* **Ultrasonic sensor:** beam cone, a reading every 0.1 s at its own time
  (between frames too, as on the device), accuracy
  ±(1 cm + 0.3%), echoes off the ground. It reports the distance to the
  nearest point of an object inside the cone (not its centre), and the
  sensor bobs about 2 cm up and down while walking.
* **Radar:** 6 m range, ±60° sideways and ±35° up/down from where the pod is
  aimed, a report every 0.1 s at its own time, about 7 cm noise, and the
  user's own arms swinging behind them while walking.

Change a setting in `config.yaml` (e.g. `mount.camera_height_m`) and the
simulation changes with it. Every scenario also fails if a phrase is repeated
within 3 seconds, which catches audio spam.

`python tools/make_demo.py` renders a demo video with sound (needs ffmpeg).

### The simulator app (Windows, Mac or Linux)

A window where you change the hardware specs and watch the real pipeline run
live, with sound.

1. Install Python 3.10 or newer (on Windows, tick "Add Python to PATH").
2. In this folder, once: `py -m pip install -r requirements-sim.txt` (Windows)
   or `python3 -m pip install -r requirements-sim.txt` (Mac/Linux).
3. Double-click `run_simulator.bat` (Windows), or run `./run_simulator.sh`
   (Mac/Linux), or `python simulator.py`.

What it does:

* **Code folder:** the app runs whatever SoundVision code is in the folder you
  pick. Edit the code, press **Reload code**, press **Play**, and you hear the
  change straight away. No restart.
* **Scene:** pick one of the 42 scenarios and change it: walking speed, how far
  away the object starts, how fast it comes at you, how far to the side.
* **Hardware tabs:** camera resolution and lens, camera height and tilt, chest
  bounce, ultrasonic beam and range, radar range and noise, Pi frame rate and
  delay, YOLO detection rates, distance mode (geometry or Hailo depth), and the
  alert settings.
* **Play / Pause / Stop, speed 0.25x to 4x.** At 1x you hear what the user
  would hear (beeps on the left or right ear, speech).
* **Run all scenarios:** checks every scenario with your settings and prints
  PASS/FAIL, when the first warning came and how far away the object really was.
* **Export video:** saves the scene as an MP4 with sound, for slides or judges.
* **Save / Load config.yaml:** Save writes `config_sim.yaml` (your settings
  plus everything else from `config.yaml`, such as serial ports and model
  paths) and `sim_specs.yaml` (the simulated sensor specs). To use the same
  settings on the Pi: `python -m soundvision --config config_sim.yaml`.
* **Get natural voice:** downloads the Piper voice the Pi uses (about 60 MB).
  Without it the app uses your computer's built-in voice.

Settings apply from the next Play. The log under the picture shows every alert
in its colour: red URGENT, orange WARNING, blue SYSTEM, green INFO.

What it **can** check: geometry, timing, time to collision, alert wording,
priorities and repeats. What it **cannot** check: how well YOLO detects real
people, bikes and traffic lights in real light, glare, rain or at night. That
needs real recordings and real testing.

### Testing the exit check on photos

Before the Pi arrives, the camera exit check (see "Forehead-height obstacles"
under Known limits) can be tried on phone photos of real places. It is the
check that decides whether a lost echo was a post beside the path (no "stop")
or something at head height (keep "stop"), and so far it has only seen
simulated pictures. Photos of places where it gets it wrong are the most
useful thing the team can collect.

What to photograph (several of each, in sun, shade and at dusk):

* awnings and shop canopies over the walkway, including pale ones against a
  bright sky and dark ones in deep shade;
* hanging signs, especially narrow ones (20-30 cm) and ones next to a lamp
  post;
* branches across the path at head height, with the trunk beside the path;
* covered-linkway posts and lamp posts 0.5-0.7 m beside the walking line,
  with nothing overhead (these should get no "stop").

How to take each photo:

1. Hold the phone at your chest, at the height the device will be
   worn (about 1.3 m from the ground; measure it once). Use portrait
   orientation, back camera, no zoom (1x), no wide-angle or portrait mode.
2. Tilt the top of the phone away from you so it looks about 16 degrees
   down, like the device's camera. A spirit-level or angle app helps: on most
   phones the screen then reads 74 degrees from horizontal. Write down the
   angle if it is not 16.
3. Stand on the walking line, facing along the path, where the echo would be
   lost: about 1.0-1.2 m from an awning, sign or branch, about 0.9-1.3 m from
   a post beside the path.
4. With a tape measure, measure the straight-line distance from the phone's
   lens to the nearest point of the thing (the lower front edge of the
   awning, sign or branch; the nearest face of the post). Write it down next
   to the photo's file name, with the phone height and angle.
5. Look up the phone camera's field of view (the diagonal angle; about 75-80
   degrees for most main cameras). The device's camera is 79 degrees
   (`--fov 79`, the default).

Then run, for each photo:

```
python tools/exit_check_photo.py awning1.jpg --range 1.1 --height 1.3 --tilt 16 --fov 77
```

It prints the decision ("KEEP STOP" or "post beside the path: no stop") and
the two scores, and saves `awning1_exitcheck.jpg` with the strips it checked
drawn on: post strips in green (a clear post), yellow (weak) or red (none);
overhead pieces in blue, bright where an edge is strong enough to keep the
"stop"; the best of each drawn thick. A wrong decision on an awning, sign or
branch ("no stop") is a safety problem: send the photo, the marked copy and
the measurements to whoever maintains `soundvision/exitcheck.py`. A wrong
decision on a post ("KEEP STOP") is a false alarm, also worth sending.

## Settings

All settings and their defaults are in `soundvision/config.py`, with comments.
Change them in `config.yaml`, not in the code. The ones you are most likely to
tune after user testing:

* `alerts.urgent_ttc_s` (1.5): how early "stop" comes.
* `alerts.camera_stop_min_history_s` (0.5): how long a camera track's closing
  speed must be measured before it may say "stop" (0 turns this off).
* `alerts.warn_distance_m` (3.0): when the beeps start.
* `corridor.half_width_m` (0.45): how wide the walking corridor is.
* `detector.score_threshold` (0.35): lower means fewer misses but more false alarms.
* `monitors.average_power_w` (8.0): measure it so the battery estimate is right.
* `modules.light_zoom` (false): second look for far-away traffic lights.
* `radar.min_track_points` (3) and `radar.max_jitter_m` (0.25): a rear target
  must be seen 3 times and move smoothly before it can be warned about.
* `record.max_mb` (300) and `record.min_free_disk_mb` (1000): limits for `--record`.
* `ultrasonic.hold_s` (1.5): how long an obstacle that left the ultrasonic beam
  is still warned about.

## Known limits

* **Slow frames.** All simulator scenarios pass down to 6.9 fps (the slowest
  1% of frames with `--depth hailo` on the first Pi test), awning_high
  included: every ultrasonic reading is used, so even a slow frame rate
  gets the two readings needed to measure an awning's closing speed
  (docs/ultrasonic_readings_progress.md). Below that it is not tested.
* **Ultrasonic aim.** The casing aims the ultrasonic sensor 5 deg above the
  camera (11 deg below horizontal), and `ultrasonic.mount_pitch_deg: -5` tells
  the software so. That is the highest aim at which, in the simulator, door
  frames (2.05 m) and covered-walkway roofs (2.5 m) are not called obstacles;
  aimed 10 deg above the camera it would warn earlier (about 1.8 m instead of
  1.45 m) but calls every door frame an obstacle. Door side frames are now
  simulated (scenario doorway_frames: a warning, no "stop"); check doorways
  on the real device.
* **"Stop" is only for things in line with the body.** Something whose
  nearest edge is more than 0.28 m from the walking line
  (`corridor.stop_half_width_m`: half the shoulders plus 5 cm) gets a warning
  at most. An ultrasonic echo has no direction, so it always counts as straight
  ahead.
* **When "stop" comes.** The rule (`alerts.urgent_*`): time to contact under
  1.5 s, and either closing at 1.8 m/s or more, or 0.8 m away or less. For
  something standing still that the user walks toward at 0.6-1.4 m/s, that
  means at 0.8 m: 1.3 s before contact at 0.6 m/s, 1.0 s at 0.8 m/s, 0.57 s
  at 1.4 m/s. (It is not 1.2 m at 0.8 m/s: the 0.8 m limit applies too.) A
  person or bicycle the camera tracks in the path gets "stop" earlier as it
  closes faster (`alerts.urgent_blend_from_mps`): a person walking toward a
  walking user (1.8 m/s together) at about 2.3-2.5 m, 1.3-1.4 s before
  contact: still about 0.2 s later than the 1.5 s rule, because the camera's
  speed estimate lags. In the simulator (5 runs each at 0.6, 0.8, 1.0 and
  1.4 m/s, both depth modes), every awning, sign, branch, pole and glass door
  gets "stop" no later than one processed frame after the 0.8 m point (at
  0.73-1.02 m), with two exceptions: the high awning below, and the low
  awning (bottom at 1.40 m), which stays in the beam and gets "stop" from its
  echo at 0.74 m when walking at 0.6 m/s (0.1 s late) and, in 1 run of 5,
  at 0.67 m at 1.4 m/s. The echo reads a few cm long for it and comes every
  other frame. Raising the 0.8 m limit for echoes would fix that, but at
  0.86 m a post 0.5 m beside the path gets "stop" again (10 of 10 runs at
  1.0 m/s), so the limit stays.
* **Forehead-height obstacles** (an awning, a low sign, a branch). The top
  edge of the ultrasonic beam passes under them about 1 m before the user
  reaches them. So something that was coming closer when it left the beam is
  kept for up to 1.5 s (`ultrasonic.hold_s`), moving closer at the walking
  speed (at least 0.8 m/s, `ultrasonic.hold_min_walk_mps`), and gets "stop".
  The echo counts as lost at once when the reading becomes the ground echo,
  when readings stop coming for 0.3 s (`ultrasonic.lost_after_s`; some
  sensors send nothing when no echo comes back), or when a new echo is
  clearly further away than the tracked one should be by now
  (`ultrasonic.exit_jump_m`): a lamp post beside a sign, or the trunk of a
  tree whose branch crosses the path, still echoes after the sign or branch
  has left the beam. Each reading is used once, with its own time, and so
  is every reading that came between two frames (below 10 fps there can be
  several): a duplicate or out-of-order reading is dropped.
  The sensor can't tell whether it left the beam upward or sideways, so the
  camera decides (`ultrasonic.exit_check`), and only when the echo has
  really gone (not when another echo carries on, such as the lamp post next
  to a sign). The hold is dropped only for a clear post (an edge over at
  least 70% of the post line) standing where it would leave the side of the
  beam, with clearly no overhead edge: the overhead edge is looked for in
  12 cm pieces across 0.9 m, and any piece with an edge over 30% of it keeps
  the hold, so a 20 cm sign or a 5 cm branch is enough. An awning that shows
  no edge (as bright as the sky, or dark in deep shadow) has no post either,
  so it keeps "stop". If the picture is dark, blurred or unclear, the hold is
  kept, because that is the safer mistake. When the echo was lost on a
  reading taken before the picture, the post is looked for where it is in
  the picture, the distance walked since then closer (the overhead edge
  both there and where it was). To try the check on real photos,
  see "Testing the exit check on photos" below. In
  `hailo` mode the depth map can also drop the hold, but only where the camera
  sees up to head height. This check is tuned on simulated pictures only:
  on the real device an awning with a faint edge next to a post or door
  frame could lose its "stop", and a post in front of a busy background could
  still get one. Test both (docs/first-pi-test.md).
* **An awning just above head height (1.75 m) in `geometry` mode** gets
  "stop" only when walking slowly (0.6-0.8 m/s). It is nearer than the ground
  echo for only about 0.2 m of walking, so at 1 m/s and faster the sensor
  gets at most one usable reading of it. `hailo` mode gets it at every speed
  (at 0.86-1.02 m).
* **Posts and door frames beside the path.** In the simulator (5 runs, both
  depth modes): posts 0.9 m or more beside the walking line (centre to
  centre) and the posts of a covered linkway walked along the middle get no
  warning at all. Posts 0.5-0.7 m beside the line, door side frames, and
  linkway posts 0.3 m from the shoulder get "obstacle ahead" (the beam is 60
  deg wide and the echo has no direction) but not "stop". A post whose face
  is within about 10 cm of the shoulder still gets "stop", from the echo
  while it is in the beam: the software can't tell it from a glass door
  in its frame (scenario glass_door_framed), which must get "stop".
* **1 GB of RAM is untested.** To save memory, the voice unloads after 60 s
  unused (saved phrases such as "stop" still play; a new phrase reloads it,
  about a second's delay), and `install.sh` turns on compressed memory (zram).
  `check_hardware.py system` reports free memory, the log records it after
  start-up, and `check_hardware.py soak 15` logs it every 5 s. When memory
  runs short, extras go first and obstacle warnings last
  (`monitors.mem_warn_mb`, 60 MB): below 120 MB free the traffic light zoom
  stops and the Piper voice stays unloaded (saved phrases still play; new
  ones use the small espeak voice); below 60 MB the device says "memory
  low, obstacle warnings only" and stops traffic lights, steps, zebra
  crossings and the depth model; below 30 MB only the essential phrases stay
  in memory (the rest are read back from the SD card when needed). If SoundVision is killed
  anyway, systemd restarts it and it says "soundvision restarted". Use
  Raspberry Pi OS Lite (no desktop).
* **Battery level is an estimate.** The power bank can't report its charge to the
  Pi, so the estimate assumes a full charge at start-up and uses
  `monitors.average_power_w`. Warnings come at 30%, 15% and 5% of that estimate.
* **Steps** are found by fitting a staircase model (riser height, tread depth
  and a small tilt-sensor error) to straight edges on the ground, at any angle
  up to 35 degrees. Riser bottoms and tops must alternate light/dark, which
  paving lines don't. On the harder test bench (`tools/bench_modules.py steps`:
  faint concrete, narrow flights, stairs met at an angle, nosing strips, tilt
  error, blur) all 160 staircases are announced, at a median of 1.9 m, and none
  of 160 flat look-alikes (paving, tactile dots, railing shadows, kerbs, drain
  grates) are called steps. That is simulation: test on real stairs, with a
  spotter. Going-down steps and kerbs are not detected (design doc: v2).
* **Zebra crossing** detection is tuned on simulated scenes only.
* **Ultrasonic range is short:** the lower edge of the beam hits the ground
  about 1.9 m ahead (sensor 1.23 m up, 72 mm below the lens, beam 11 deg down
  and 30 deg either side). Every reading from 0.25 m short of that onward
  (`ultrasonic.ground_echo_margin_m`), so from about 1.6 m, is ignored, because
  it could be the ground. The ultrasonic sensor therefore only reports things
  closer than about 1.6 m. The camera still sees things further away that YOLO
  knows, and in `hailo` mode anything in the path. The simulator shows ignored
  readings as "ignored: could be the ground".
* **The traffic light** is read by colour and needs several frames to agree. It
  never says it is safe to cross, and never says green while red was seen in
  the last 3 frames. The lamp is found by its colour (lit LEDs often record as
  a white core with a coloured ring), background colours at the box edges are
  ignored, and the colour must match where the lamp sits (red top, green
  bottom). On 1,484 real traffic light crops it reads 90% correctly and says
  "unclear" for the rest; it never named a wrong colour.
* **Far-away traffic lights:** across a 15-20 m road a pedestrian signal is
  only about 5 x 9 pixels in the 360 x 640 picture, too small for
  YOLO. `modules.light_zoom: true` adds a second, enlarged look above the
  horizon every few frames. In the simulator (`tools/bench_modules.py
  lights`) it finds a far light 12-25 m earlier, but the colour is read from
  the same small picture, so only "traffic light unclear" comes earlier; the
  colour is said at the same distance either way, and never wrongly. It costs
  a third more detector runs. It stays off until `check_hardware.py lights`
  and a walk on the Pi show the colour earlier too.
* **The rear radar** has not yet been checked outdoors (see
  docs/first-pi-test.md, step 6). Targets seen fewer than 3 times, or jumping
  about, are ignored as ghosts. In the simulator, with 6 m of range, it warns
  1.5 s ahead of a jogger (3.5 m/s), 1.0 s ahead of a bicycle at 5 m/s and
  0.5 s at 7 m/s. The design document asks for at least 1 s for a bicycle.
* **YOLO licence:** YOLOv8/YOLO11 weights are AGPL-3.0. That's fine for research
  and competitions; get a licence or switch models before selling.
* **What v1 can't do:** it can't see past a person standing right in front, and
  it doesn't decide when to cross. It supplements the cane and never replaces it.

## Project layout

```
soundvision/
  app.py            entry point, live loop, simulator runner
  pipeline.py       one frame through every stage
  config.py         all settings with defaults
  geometry.py       camera model, ground plane, bird's-eye view
  capture.py        Picamera2 / OpenCV, newest frame only
  detector.py       Hailo and Ultralytics detectors
  hailo_runtime.py  shared HailoRT device and output parsing
  depth.py          depth model, ground-plane scaling, corridor scan
  tracker.py        tracking, closing speed, looming time to collision
  perception.py     obstacles from camera + depth + ultrasonic + radar
  alerts.py         what to say and when
  monitors.py       view, heat, frame rate, battery, tilt
  timing.py         per-frame stage timer (off unless tools/time_pipeline.py turns it on)
  audio/            tones, speech cache (Piper / espeak-ng), mixer
  sensors/          ultrasonic, radar, IMU, buttons
  modules/          traffic light, zebra crossing, steps
  live.py           starts every part for the live loop
  recording.py      --record and --replay
  soak.py, lightcheck.py, distancecheck.py, radarlog.py   the first-day checks
  fakes.py          fake sensors for laptop runs and tests
  sim.py            simulated world, hardware specs and scenarios
  simscenes.py      harder stairs, look-alikes and traffic light crops for testing
  simsession.py     runs one scenario step by step and measures it
  viz.py            camera view, top-down map and captions for the simulator
  simapp.py         the simulator app window
  hud.py            debug window
simulator.py        starts the simulator app (run_simulator.bat / .sh)
tools/              check_hardware.py, calibrate_camera.py, make_demo.py, bench_modules.py,
                    exit_check_photo.py, sweep_mount.py, radar_report.py, replay_to_test.py,
                    time_pipeline.py, box_noise.py
docs/               first-pi-test.md: the first day's checks on the Pi
casing/             3D-printed casing: STL files to print, STEP, drawing, and the
                    build123d source with fit checks (see casing/README.md)
deploy/             install.sh, soundvision.service
tests/              unit tests and every simulated scenario
```
