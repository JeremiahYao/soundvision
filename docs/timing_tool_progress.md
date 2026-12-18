# Timing tool: progress

This file lets any session carry on where the last one stopped. Start at the
first unticked item; don't redo ticked ones. After each item: tick it, add one
line saying what was done, commit, push.

## Task (as given)

TASK: Build a timing tool for SoundVision (repo JeremiahYao/soundvision). It measures how long each step of the pipeline takes for every frame on the Raspberry Pi 5 + AI HAT+. We will run it the day the Pi arrives to decide whether a C++ rewrite is worth it. Python only: do NOT write any C++.

STEP 0 - RESUME CHECK (do this first, every time you start or are told to continue)
- Fetch the repo. If branch `timing-tool` exists and has `docs/timing_tool_progress.md`, check out that branch, read the file, and carry on from the first unticked item. Do not redo ticked items.
- If not, create `timing-tool` from main and create `docs/timing_tool_progress.md` containing this whole task text plus the checklist below, all unticked. Commit and push.
- After finishing EACH checklist item: tick it, add one line saying what you did, commit, push. Never have more than one item's work uncommitted. If you get cut off (credits run out), the next session must be able to carry on from this file alone.

RULES
- Do not change detection, tracking, distances, alert rules, thresholds or config defaults. With timing off, everything behaves exactly as before.
- Do not touch casing/.
- No new heavy dependencies.

When everything is ticked, finish with a short plain-English message for a student: what you built, the exact commands to run on the Pi on day one, and how to read the table.

## Checklist

- [x] 1. Map the time. Read pipeline.py, detector.py, hailo_runtime.py, depth.py, capture.py, app.py, live.py, fakes.py. Write a short map in the progress file of every stage a frame goes through and which parts run on the AI chip vs in Python.
- [x] 2. Stage timer. Add soundvision/timing.py: a small timer using time.perf_counter that records named stages per frame. OFF by default. When off it must cost nothing and change nothing. When on, overhead under 0.5 ms per frame.
- [x] 3. Wire it in. Time these stages separately for each frame:
    - frame age: from when the camera captured the frame (capture.py timestamps) to when step() starts
    - detector, split into 3: prep (resize/convert, Python), AI chip (only the Hailo infer call), after-processing (decoding boxes and masks, NMS, Python)
    - traffic-light zoom (second detector call, if it runs), split the same way
    - tracker; depth (geometry mode, or hailo mode split into prep / AI chip / after-processing); ultrasonic + radar reads; scene build; traffic light module; ground patterns module; monitors; alert engine; audio hand-off (only the time to hand the sound over, not playback)
    - total step time, and loop time between frames (gives FPS)
- [x] 4. tools/time_pipeline.py. Runs the real pipeline and writes results.
    - Options: --seconds (default 180), --video FILE (same footage every run, for fair before/after comparisons), --depth geometry|hailo, --laptop (no Pi, for testing now), --out FOLDER (default logs/timing/), --compare A.csv B.csv (two runs side by side).
    - Throw away the first 30 frames (warm-up).
    - Save one CSV row per frame, plus a summary.md.
    - Summary table: each stage's mean, median, 95th percentile and max in ms, and % of frame time. Group totals: AI chip, Python, waiting for camera. FPS (average and worst 1%). Photo-to-sound time (frame age + step time; say clearly that headphone/sound-card delay is not included).
    - One plain-English verdict line: "Python code takes X% of each frame. Even an infinitely fast C++ rewrite could save at most Y ms per frame (from A fps to B fps)."
    - Flag in the summary if FPS < 10 or photo-to-sound > 0.5 s (our design targets).
    - Also record: Pi model, CPU temperature at start and end, `vcgencmd get_throttled`, git commit, depth mode, config used, duration, so the run can be repeated. Skip Pi-only items gracefully on a laptop.
- [x] 5. Simulator speed. The simulator assumes 15 frames/s (SimSpecs.process_fps). run_scenario() already takes fps. Add a command-line flag so it can be run at the measured speed, e.g. `python -m soundvision --sim all --fps 12.3`. Do not change the default 15. The timing summary must print this exact command with the measured FPS filled in.
- [x] 6. Tests: tests/test_timing.py.
    - Run a sim scenario with timing on and off: the alerts, their times and the distances must be identical.
    - Stage times add up to no more than the total.
    - CSV has the expected columns; the summary maths is right on a small made-up CSV.
    - The tool runs end to end for a few seconds without any hardware (fakes or laptop mode).
- [x] 7. README: add a short section "Measuring speed on the Pi" in plain English: the exact commands for day one (one run on the camera, one on a recorded video, geometry and hailo modes), how to read the table, and how to rerun the simulator at the measured FPS.
- [x] 8. Run the whole existing test suite: everything must pass. Open a PR to main titled "Timing tool: measure each pipeline step on the Pi". Do not merge it.

## Map of one frame (item 1)

Main loop: `app.run_live` (parts built by `live.Live`). Per loop:

| # | Stage | Where | Runs on |
|---|---|---|---|
| 0 | Camera thread reads a frame, flips/rotates it upright, stamps it with `time.monotonic()` and overwrites the single "newest frame" slot | `capture.LatestFrameCamera._loop` (PiCamera: Picamera2 `capture_array`; laptop/video: OpenCV) | own thread; ISP + Python (cv2 rotate) |
| 1 | Main loop waits for a frame newer than the last one | `camera.latest()` in `app.run_live` | waiting |
| 2 | Pose from the IMU, ground model updated | `Pipeline.step`: `pose_source.get`, `ground.set_pose` | Python |
| 3 | Monitors note the frame | `monitors.frame` | Python |
| 4 | Detector (every `detector.every_n_frames`, default 1): BGR→RGB + letterbox resize | `detector.HailoDetector.detect` | Python (OpenCV, C inside) |
| 5 | … Hailo inference of YOLO, **NMS on the chip** | `hailo_runtime.HailoModel.infer` | **AI chip** (+ PCIe copy) |
| 6 | … decode the NMS-by-class output, map boxes back to frame pixels, score filter | `parse_nms_by_class` + loop in `detect` | Python |
| 7 | Traffic-light zoom (only if `modules.light_zoom`, default off; every `light_zoom_every`): crop above the horizon, then stages 4-6 again on the crop | `pipeline.zoom_lights` | Python / **AI chip** / Python |
| 8 | Merge zoom lights into detections; tracker update | `merge_light_detections`, `Tracker.update` | Python |
| 9 | Depth, only in `hailo` mode (every `depth.every_n_frames`, default 2; else last result): BGR→RGB + letterbox; Hailo infer of the depth model; post-process (sigmoid), crop padding, fit scale to the ground, depth points, corridor scan, body clearance | `depth.HailoDepthModel.relative_depth`, `DepthPipeline.process` | Python / **AI chip** / Python (numpy) |
| 10 | Ultrasonic + radar: read the latest readings (filled by their own serial threads) | `ultrasonic.reading_time/is_working/obstacle_distance`, `radar.obstacles` | Python |
| 11 | Scene build: distances (geometry or depth), corridor, time to collision, ultrasonic hold and camera exit check | `perception.SceneBuilder.build` | Python |
| 12 | Traffic-light module (colour of tracked lights) | `TrafficLightModule.update` | Python |
| 13 | Ground patterns module (steps, zebra crossings: edges + model fit) | `GroundPatternModule.update` | Python (OpenCV) |
| 14 | Monitors (fps, memory, camera, battery…) | `Monitors.update` | Python |
| 15 | Alert engine (+ button events) | `AlertEngine.update`, `on_button` | Python |
| 16 | Audio hand-off: `audio.play` puts the alert on a queue (urgent cached phrases go straight to the mixer), `set_beep` | `AudioSystem.play/set_beep` | Python (speech is composed in the `audio-compose` thread and played by the sound card callback, not in the loop) |
| 17 | Hooks, watchdog ping, optional debug window | `run_live` | Python |

In `geometry` mode the only AI-chip work is stage 5 (and 7 when the zoom is on). In `hailo` mode the depth model's infer (stage 9) is added; the two models share one device through the HailoRT scheduler (round robin), so one can wait for the other. Other threads compete with the loop for the CPU and the Python GIL: the camera thread, ultrasonic/radar serial readers, IMU, the audio compose thread and the sound callback.

Note for frame age: the camera stamp is taken after `capture_array` returns and the frame is turned upright, not at exposure. So "frame age" is from "frame ready in Python" to `step()`; the sensor exposure and Picamera2 buffering before that (typically one frame period, about 33 ms at 30 fps) are not included.

## Log

- Item 1: read the eight files and wrote the map above.
- Item 2: added soundvision/timing.py (TIMER, off by default; stage/sub/group context managers, one row per frame). Measured here: off 0.002 ms per frame for 19 stages, on 0.012 ms.
- Item 3: stage marks in Pipeline.step (pose, tracker, sensors, scene, lights, patterns, monitors, alerts, audio; groups detector/zoom/depth), prep/chip/post in HailoDetector.detect, the zoom crop, HailoDepthModel and DepthPipeline (post), Ultralytics as chip+post; run_live reports camera wait and frame age. Logic unchanged; existing suite passes (296 passed).
- Item 4: added tools/time_pipeline.py (runs app.run_live with the timer on; --video feeds every frame in order, looped; CSV after 30 warm-up frames, summary.md with stage table, groups, FPS, photo-to-sound, verdict, target flags, run details, config_used.json; --compare). run_live/Live got optional `camera=` and a hook `done` flag to stop (unchanged otherwise). Tried here with --laptop --video on a simulator video.
- Item 5: `python -m soundvision --sim all --fps N` (app.py: --fps passed to run_sim/run_scenario; default stays 15). The timing summary prints this command with the measured FPS (sim_command in tools/time_pipeline.py).
- Item 6: tests/test_timing.py (13 tests): timing on vs off gives identical alerts, times and obstacle distances (4 scenario/mode pairs); stage times <= step; off records nothing and costs < 5 us per stage, on < 0.5 ms per frame; detector prep/chip/post split with a fake Hailo model (main and zoom); CSV columns; summary maths and verdict on a made-up CSV; compare; --fps flag; the tool end to end with --laptop --video and no hardware.
- Item 7: README section "Measuring speed on the Pi" (day-one commands: camera and video, geometry and hailo; --compare; how to read summary.md; --sim all --fps), plus the command list, project layout and test count (315). Also: --video on the Pi now resizes frames to the camera's picture size so the work per frame matches the camera.
- Item 8: full suite 309 passed, 1 skipped (simulator app tests; pass under Python 3.12 + Tk), 2 xfailed; pyflakes clean; --sim all 38/38 with --config none and config.yaml. Opened https://github.com/JeremiahYao/soundvision/pull/9 (not merged). All items done.
- After item 8: CI failed 7 timing tests because the simulator app tests re-import the soundvision modules (simapp.py), leaving the tests holding an old TIMER. Tests and the tool now look the timer up at call time. With Tk (as on CI): 313 passed, 2 xfailed.
