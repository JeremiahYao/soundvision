# First day on the Pi

The checks to run, in order, the first time SoundVision runs on the real
device. Each has a command, what a good result looks like, and a row to fill
in. Everything here has also been run on a laptop with fake sensors or a
simulator video (`--laptop` / `--video FILE`), so the tools work; what only
the Pi can tell is whether the **numbers** are good.

Run the commands from the `soundvision` folder on the Pi with the Python
environment from `deploy/install.sh`:

```bash
cd ~/soundvision
source ~/soundvision-venv/bin/activate
sudo systemctl stop soundvision        # the checks need the camera and sensors to themselves
```

You need: a helper (for the walking tests and as a spotter), a sighted person
to wear the device for step 12, a tape measure and masking tape, a door frame,
a glass door, a covered linkway with posts, a soft board (cardboard or foam,
about 0.5 x 0.5 m), an open outdoor space at least
10 m long, a traffic light you can stand 20-40 m from, and the power bank
fully charged.

Pictures and recordings the checks save can show people: delete them once
you have looked at them.

---

## 1. System

```bash
python tools/check_hardware.py system
```

Good:
* `300+` MB free before SoundVision starts, zram `on`, 4+ GB free on the SD card.
* `OK` for `/dev/i2c-1` (tilt sensor), `/dev/ttyAMA0` (ultrasonic),
  `/dev/ttyAMA2` (radar) and "no serial console on the sensors' UARTs".
  A `FAIL` line says how to fix it: usually `bash deploy/install.sh` and
  `sudo reboot` (the installer now loads the `i2c-dev` module at every boot;
  before, `/dev/i2c-1` never appeared and the log said "IMU not available").
* On the **power bank**: `power supply offers ... A`, and `no under-voltage since boot`.
  `USB ports limited to 600 mA` is normal on a power bank and is enough
  (only the USB sound card draws from the USB ports). See README, *Power*.

| Date | Free MB | zram | SD free GB | Supply A | USB limit | Under-voltage | i2c-1 / ttyAMA0 / ttyAMA2 | OK? | Notes |
|---|---|---|---|---|---|---|---|---|---|
| | | | | | | | | | |

## 2. Camera (and which way up)

```bash
python tools/check_hardware.py camera
```

Open `camera_test.jpg`. Good: the sky is at the **top** and the picture is
360 wide by 640 tall; 15+ fps. If it is upside down, set
`camera: rotate_deg: 270` in `config.yaml` and run it again.

| Date | fps | Size | Sky at top? | rotate_deg | OK? | Notes |
|---|---|---|---|---|---|---|
| | | | | | | |

## 3. Distance lines on the floor

First set up the tilt sensor (README, *Fit it*): `python tools/check_hardware.py imu`,
check pitch and roll go the right way, and set `mount.imu_pitch_offset_deg`.
Measure the lens height standing and set `mount.camera_height_m`.

Then put tape across the floor at 1, 2, 3, 4 and 5 m in front of the wearer's
toes (measured from the point on the floor straight under the camera). The
wearer stands straight:

```bash
python tools/check_hardware.py distance
```

Open `distance_check.jpg`. Good: each piece of tape lies **between the red
ticks** of its yellow line (the ticks are +-10 %). The check prints how many
pixels each line may be off, and what to change:
* All tapes off by the same share (all beyond their lines, say): the height
  is wrong. Set `camera_height_m = camera_height_m x real distance / line distance`.
* The 1 m line fits but the further lines are off more and more: the tilt is
  wrong (1.3 deg of tilt error already moves the 5 m line by 10 %). Fix
  `mount.imu_pitch_offset_deg`.
* Lines fit in the middle but not at the sides, or are bent: run
  `tools/calibrate_camera.py` with the printed chessboard.

At the default 1.30 m height and 16 deg tilt the 1 m line is near the bottom
of the picture (row 521 of 640) and the 5 m line at row 313, with only about
6 pixels to spare: check the far lines carefully.

| Date | Height m | Tilt deg | 1 m | 2 m | 3 m | 4 m | 5 m | Changed | OK? |
|---|---|---|---|---|---|---|---|---|---|
| | | | | | | | | | |

## 4. AI HAT+ (Hailo)

```bash
python tools/check_hardware.py hailo
```

Good: the detector HEF loads, has one output (NMS built in), and runs in
under about 60 ms a frame (the camera gives 15 frames a second). With depth mode `hailo`, the depth HEF loads too.

| Date | Detector ms | Depth ms | OK? | Notes |
|---|---|---|---|---|
| | | | | |

## 5. Ultrasonic: door frame and glass door

```bash
python tools/check_hardware.py ultrasonic 60
```

Readings should arrive about 10 times a second. Then run the whole device and
walk (with a spotter):

```bash
python -m soundvision --record
```

* Walk at normal speed **through a door frame** (no door). Good: no "stop".
  "Obstacle ahead" may be said for a narrow door (under about 1 m): the frame
  sides are inside the 60 deg ultrasonic beam. Step 12 records this walk with
  a sighted wearer.
* Walk slowly **toward a closed glass door**. Good: "obstacle ahead" at 1 m or
  more before it, then "stop" before you reach it.

The recording is in `recordings/`: if something went wrong, see step 11.

| Date | Readings/s | Door frame: anything said? | Glass door: first warning at m | "stop"? | OK? |
|---|---|---|---|---|---|
| | | | | | |

## 6. Rear radar range, outdoors, through the pod

Outdoors, wearer standing still. A helper starts right behind the wearer,
walks straight back to 8 m, and walks back. Do it twice: pod lid **on**, then
pod lid **off**.

```bash
python tools/check_hardware.py radar 60 --log radar_lid_on.csv
python tools/check_hardware.py radar 60 --log radar_lid_off.csv
python tools/radar_report.py radar_lid_on.csv radar_lid_off.csv
```

Good:
* **Farthest a target was followed**: 6 m or more with the lid on. The
  device warns out to `radar.max_range_m` = 6 m, and the simulator assumes the
  radar sees that far: then a bicycle at 5 m/s is warned about 1.0 s before it
  reaches the wearer, at 7 m/s about 0.5 s. Every metre less costs a bicycle
  0.2 s of warning. Note how much the lid costs.
* **Gaps in the reports**: none (gaps mean wiring or the sensor).
* **Gaps in tracking** only while the helper turns round at 8 m.
* **Short-lived targets** (ghosts): few. Ghosts within 0.6 m are probably the
  wearer's arm swinging; the device ignores targets seen fewer than 3 times or
  jumping about.

| Date | Lid | Farthest m | Report gaps | Tracking gaps | Ghosts | OK? |
|---|---|---|---|---|---|---|
| | on | | | | | |
| | off | | | | | |

## 7. Buttons

```bash
python tools/check_hardware.py buttons
```

Press the round button, hold it, then press the square button. Good: three
different events printed.

| Date | Events seen | OK? |
|---|---|---|
| | | |

## 8. Audio

```bash
python tools/check_hardware.py audio
```

Good: "obstacle ahead left" in the left ear, "obstacle ahead right" in the
right, then the urgent tone and "stop". Speech engine `piper`.

| Date | Left/right right way? | Engine | Loud enough outdoors? | OK? |
|---|---|---|---|---|
| | | | | |

## 9. 15 minutes on the power bank

On the power bank, worn or on a table, camera looking at a busy scene:

```bash
python tools/check_hardware.py soak 15
```

A row every 5 s goes to `logs/soak_<date>.csv` (free memory, SoundVision's
own memory, zram, temperature, under-voltage and throttling flags, fps).
Good at the end, and it prints PASS:
* lowest free memory above `monitors.mem_warn_mb` (60 MB), ideally above
  twice that (below 120 MB the traffic light zoom and the voice cache are
  switched off to save memory),
* **no under-voltage**,
* highest temperature below `monitors.temp_warn_c` (80 C),
* lowest frame rate at or above `monitors.min_fps` (6 fps),
* SoundVision's own memory not growing all the time.

If it shows under-voltage: README, *Power*.

| Date | Lowest free MB | SoundVision MB (start-end) | zram MB | Max temp C | Under-voltage | Lowest fps | PASS? |
|---|---|---|---|---|---|---|---|
| | | | | | | | |

### 9b. The same in `hailo` depth mode (can `hailo` be the default?)

`hailo` mode runs a depth model on the AI HAT+ as well as the detector. In the
simulator it handles posts beside the path and awnings at least as well as
`geometry` mode, and it can also tell the path is clear. It is not the default
only because nobody knows yet whether a 1 GB Pi has the memory and speed for
it. Make a copy of the settings with the depth mode changed, and run the same
15 minutes:

```bash
sed 's/^  mode: geometry/  mode: hailo/' config.yaml > config-hailo.yaml
grep "mode: hailo" config-hailo.yaml          # must print one line
python tools/check_hardware.py soak 15 --config config-hailo.yaml
```

Good, and `hailo` can become the default (`depth.mode: hailo` in
`config.yaml`): it prints PASS, lowest free memory stays above 120 MB, and the
lowest frame rate is at or above 6 fps. If it only just passes, keep
`geometry` and note the numbers here.

| Date | Lowest free MB | SoundVision MB (start-end) | zram MB | Max temp C | Lowest fps | PASS? | Make hailo default? |
|---|---|---|---|---|---|---|---|
| | | | | | | | |

## 10. Traffic light zoom, on vs off

Stand 20-40 m from a pedestrian traffic light, camera pointing at it:

```bash
python tools/check_hardware.py lights 30
```

It runs the detector on the same frames with and without the zoom, prints the
frame rate and how many lights each way found, and saves `light_zoom.jpg`
(the zoomed area, lights boxed). Then walk toward the light twice, once with
`modules.light_zoom: true` in `config.yaml` and once with `false`, with
`--record`, and note where "traffic light ..." is first said.

Good (to turn the zoom on): far lights found with the zoom that are missed
without it, frame rate still 6+ fps, and the colour said correctly. In the
simulator the zoom found far lights about 12-25 m earlier but only said
"traffic light unclear" earlier: the colour came at the same distance. So
the zoom stays off unless the Pi shows the colour earlier too.

| Date | fps off | fps on | Lights found off | on | Colour first said at m (off / on) | Turn on? |
|---|---|---|---|---|---|---|
| | | | | | | |

## 11. One recorded walk

```bash
python -m soundvision --record
```

Walk a usual route for 10 minutes with a spotter. Then on a laptop (copy the
folder from `recordings/` over):

```bash
python -m soundvision --replay recordings/<date_time>
```

It prints what was said on the walk next to what is said now. Good: the same.
If the walk had a missed or a false warning, note the time and turn it into a
test (no video, so nobody in it is shown):

```bash
python tools/replay_to_test.py recordings/<date_time> <short_name> --from <s> --to <s> --say "stop" --note "what went wrong"
```

Then **delete the recording** from the Pi and the laptop.

| Date | Minutes | Size MB | Replay same? | Missed / false warnings (time, what) | Tests made |
|---|---|---|---|---|---|
| | | | | | |

## 12. Sighted wearer: posts, doorway, forehead-height board

A sighted person wears the device, **eyes open**, so nobody walks into
anything. These walks check the "stop" decision for things that leave the
ultrasonic beam: an awning must still get "stop" after its echo is lost, and
a post beside the path must not (README, *Known limits*). The camera check
behind it (`ultrasonic.exit_check`) has only been tuned on simulator pictures,
so this is the test that matters. Record every walk:

```bash
python -m soundvision --record
```

Do each walk 3 times at normal walking speed, then the same in `hailo` mode
(`python -m soundvision --record --depth hailo`):

1. **Covered linkway, close to the posts.** Walk along a covered linkway with
   your shoulder about 0.3 m from a row of posts (measure it once with the
   tape). Good: no "stop". "Obstacle ahead" near a post is allowed.
2. **Linkway middle.** Walk along the middle of the same linkway. Good:
   nothing about the posts (no "obstacle ahead").
3. **Doorway.** Walk through the middle of an open doorway (about 0.9 m
   wide). Good: no "stop".
4. **Soft board at forehead height.** The helper holds a soft board
   (cardboard or foam) flat, facing the wearer, with its bottom edge at the
   wearer's eyebrows, in the middle of the path, and stands still. The wearer
   walks toward it and stops when it is about to touch. Good: "stop" before
   the board touches the forehead, ideally at 0.5 m or more. Try it twice
   more with the board in front of a wall or a post, so its bottom edge is
   hard to see against what is behind it.

Copy the recordings to a laptop and replay them (step 11) to see what was
said when. Any "stop" next to a post, or a missed "stop" at the board, is the
most important thing to report: turn it into a test with
`tools/replay_to_test.py`.

| Date | Walk | Depth mode | Runs | "stop"? (each run) | Other warnings | Board: "stop" at m | OK? |
|---|---|---|---|---|---|---|---|
| | Linkway, 0.3 m from posts | geometry | 3 | | | - | |
| | Linkway middle | geometry | 3 | | | - | |
| | Doorway | geometry | 3 | | | - | |
| | Board at forehead | geometry | 3 | | | | |
| | Linkway, 0.3 m from posts | hailo | 3 | | | - | |
| | Linkway middle | hailo | 3 | | | - | |
| | Doorway | hailo | 3 | | | - | |
| | Board at forehead | hailo | 3 | | | | |

## 13. Speed and alert count (the timing tool)

Twice, camera pointed at a busy scene (or worn), 3 minutes each:

```bash
python tools/time_pipeline.py
python tools/time_pipeline.py --depth hailo
```

Each prints `summary.md` and saves it, with `frames.csv` and `alerts.csv`,
in `logs/timing/<date>_<mode>/`. README, *Measuring speed on the Pi*,
explains every part. What to look at:

* **Frame rate and photo to sound** (top). First test, before these fixes:
  19.4 fps average, 9.0 in the slowest 1%, photo to sound 106 ms in 95%
  of frames (normal mode); 14.9 fps / 6.9 / 139 ms with `--depth hailo`.
  The steps/zebra check (about 90 ms every 3rd frame) now runs beside the
  main loop, so the slowest frames should be faster.
* **"Ground patterns"** in the stage table should be about 0.1 ms, and the
  line under the table gives the background check's own time and count.
* **"Alerts"**: alerts per minute, by priority and type, and **repeats**
  (alerts about the same tracked object within 10 s). The first test had
  about 80 alerts in 3 minutes, including about 25 "stop". On a desk the
  distances are off (not at chest height, no tilt sensor), so compare runs
  on the same scene. In `alerts.csv`, the key of each "stop" says what made
  it: `urgent:camera:N` (camera track N), `urgent:ultrasonic:...` or
  `urgent:depth:...`. A camera track's closing speed now says "stop" only
  once it is measured over 0.5 s (or its box has been growing fast since it
  appeared), so "stop"s from camera tracks a few frames old should be gone.
* **Start-up**: no "camera not working" (unless there really is no
  picture), "soundvision ready" (not "restarted") after `sudo systemctl
  stop soundvision`, and "tilt sensor not working" once while the GY-521
  isn't connected. With no USB sound card the alerts are printed and the log
  says once that it is looked for every 5 s. Plug it in: "audio ready".
* No libcamera INFO/WARN lines (add `--verbose` to see them).

| Date | Mode | fps avg | fps slowest 1% | Photo to sound p95 ms | Ground patterns ms | Background check ms (n) | Alerts/min | URGENT | Repeats | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| | geometry | | | | | | | | | |
| | hailo | | | | | | | | | |
