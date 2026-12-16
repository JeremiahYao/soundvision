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

You need: a helper (for the walking tests and as a spotter), a tape measure
and masking tape, a door frame, a glass door, an open outdoor space at least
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
* On the **power bank**: `power supply offers ... A`, and `no under-voltage since boot`.
  `USB ports limited to 600 mA` is normal on a power bank and is enough
  (only the USB sound card draws from the USB ports). See README, *Power*.

| Date | Free MB | zram | SD free GB | Supply A | USB limit | Under-voltage | OK? | Notes |
|---|---|---|---|---|---|---|---|---|
| | | | | | | | | |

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

* Walk at normal speed **through a door frame** (no door). Good: no "obstacle"
  and no "stop".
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
