# Use every ultrasonic reading: progress

A new session can carry on from this file alone: start at the first unticked
item, don't redo ticked ones. After each item: tick it, add a log line with
what was done and the numbers, commit, push.

## Task (as given)

TASK: Use every ultrasonic reading, not just the newest one per frame (repo JeremiahYao/soundvision; start from main after PR #13 "Fixes from the first Pi test" is merged).

PROBLEM: In the simulator at 6.9 fps (the Pi's slowest 1% of frames in --depth hailo mode), scenario awning_high gives no "stop". The A02YYUW sends a reading about every 100 ms, but the pipeline only uses the newest reading each frame. Below 10 fps, readings are dropped. With only one reading while the awning is in the beam, no closing speed is measured, so the hold and the "stop" never happen. It fails the same way on main before PR #13.

DO:
1. Create branch ultrasonic-all-readings from main. Keep docs/ultrasonic_readings_progress.md with this task and a checklist. Commit and push after each step, so a new session can continue from that file if credits run out.
2. Make the pipeline use every ultrasonic reading that arrived since the previous frame, each with its own timestamp, for the distance history and the closing-speed estimate. Check whether the radar has the same problem; fix it the same way if so, and say what you found.
3. Nothing may get worse. All tests pass. All 38 scenarios pass with both configs at 19.4, 14.9, 9.0 and 6.9 fps, and awning_high now gives "stop" at 6.9 fps. Report the "stop" distance for awning_high, doorway and covered_walkway at each speed, before and after. Compare every URGENT line in --sim all at the default speed, before and after: no new false "stop"s.
4. Add tests: several readings within one frame are all used; duplicate or out-of-order timestamps are handled; closing speed with readings between frames.
5. Don't change thresholds or config defaults. Don't touch casing/.
6. Open a PR titled "Use every ultrasonic reading". Don't merge it. Finish with a plain-English summary for a student, with the before/after numbers.

## Checklist

- [x] 1. Branch and this file.
- [x] 2a. Baseline (before): --sim all at 19.4/14.9/9.0/6.9 fps, both configs; "stop" distances for awning_high, doorway, covered_walkway; URGENT lines at the default speed.
- [x] 2b. Pipeline uses every ultrasonic reading since the previous frame (device and simulator).
- [x] 2c. Radar: same problem? Fix the same way if so.
- [ ] 3. After: everything in 2a again, compared; full test suite.
- [x] 4. Tests (several readings in one frame, duplicate/out-of-order timestamps, closing speed with readings between frames).
- [ ] 5. README/docs, PR "Use every ultrasonic reading" (not merged).

## Log

- Item 1: branch ultrasonic-all-readings from main at dfe1dbc (PR #13 merged).
- Item 2a (before = main at dfe1dbc): --sim all passes 38/38 at 19.4, 14.9 and 9.0 fps with both configs. At 6.9 fps 37/38: awning_high fails (no "stop") with both configs. At the default speed 38/38 with both. "Stop" distances (true distance when "stop" was said, from the simulator's report; doorway and covered_walkway must get none):

| Scenario | config | 19.4 fps | 14.9 fps | 9.0 fps | 6.9 fps |
|---|---|---:|---:|---:|---:|
| awning_high | none | 0.8 m (4.6 s) | 0.8 m (4.6 s) | 0.8 m (4.7 s) | no stop FAIL |
| awning_high | config.yaml | 0.8 m (4.6 s) | 0.8 m (4.6 s) | 0.8 m (4.7 s) | no stop FAIL |
| doorway | none | no stop | no stop | no stop | no stop |
| doorway | config.yaml | no stop | no stop | no stop | no stop |
| covered_walkway | none | no stop | no stop | no stop | no stop |
| covered_walkway | config.yaml | no stop | no stop | no stop | no stop |

  URGENT lines at the default speed (scenario: time), identical for both configs, 19 in all: approach_person: 6.60s; bicycle_fast: 1.80s; glass_door: 3.07s; awning: 4.60s; glass_door_framed: 3.07s; awning_with_pillars: 4.60s; sign_by_lamppost: 4.60s; awning_over_tactile_strip: 4.60s; awning_low: 4.67s; awning_high: 4.67s; sign_narrow: 4.60s; pole_in_path: 5.27s; person_walking_toward: 3.60s; branch_over_path: 4.60s; sign_020: 4.60s; sign_030: 4.60s; sign_020_by_lamppost: 4.60s; awning_like_sky: 4.60s; awning_in_shadow: 4.60s
- Item 2b: `Ultrasonic` keeps every reading with its own time (times always increase: a duplicate or out-of-order one is dropped; readings that arrive in one serial chunk get times 0.1 s apart, ending now). `Pipeline.step` passes the readings that came between the previous frame's newest reading and this frame's newest (`readings_between`) to `SceneBuilder.build(ultrasonic_earlier=...)`, which runs each through the same ultrasonic tracking at its own time before the newest, so the distance history, the closing speed and the hold see every reading. The simulator (`SimWorld.ultrasonic_readings`) now sends each reading at its own time, every 0.1 s, by winding the world back to that time (`_rewound`), instead of one reading per frame (which at 15 fps was really one every 0.133 s, and at 6.9 fps one every 0.145 s). awning_high at 6.9 fps: "stop" at 4.64 s, 0.8 m away (was: none). The full test suite passes (349 passed, 1 skipped, 2 xfailed). tests/test_recording.py's cut-replay test now cuts 4-8 s (the real "stop" at 6.6 s): it used to cut 1-4 s and passed only on a false "stop" at 1.2 s from a camera track that starts mid-walk with a noisy closing speed (main says it on that recording too; with the new simulator's recording it doesn't happen there, so the test failed).
- Item 2c: radar on the device has no such problem: `Radar.push` updates its tracks in the reader thread for every report, whatever the frame rate. Two small guards added as for the ultrasonic: reports in one serial chunk get times 0.1 s apart instead of one time, and a duplicate or out-of-order report is dropped. The simulator did have it: it made one radar report per frame and pushed it every frame, so below 10 fps reports were lost and above 10 fps the same report was pushed twice with two times. Now `SimWorld.radar_reports` sends each report once, at its own time.
- Item 2b, part 2 (found while measuring): with every reading used, at 6.9 fps doorway_frames got a false "stop". The echo of the door frame was lost on a reading taken between two frames, and the camera exit check (exitcheck.py) looked for the frame post where it was at that reading, in a picture taken up to a frame later (0.14 s, 0.11 m of walking). It didn't find it ("no clear post"), so the hold stayed. `classify_exit` now gets `walked_m` (hold speed x time from the lost reading to the picture): the post lines move that much closer, and the overhead edge is looked for both where it was and that much closer, so it can only keep the hold more for an awning. For a reading at the frame's own time walked_m is 0: unchanged. Also: the simulator's camera detections, ultrasonic noise and radar noise used one random stream, so any change in how often the sensors read reshuffled the camera's detections. They now have a stream each.
- Item 4: tests/test_ultrasonic_readings.py, 15 tests: every reading between two frames is used (3.3 fps, 3 readings a frame); readings_between bounds; duplicate and out-of-order readings dropped (sensor and SceneBuilder); a chunk of readings gets times 0.1 s apart; radar duplicates/out-of-order/chunks; closing speed from readings between frames (5 fps, 1.0 m/s); two readings in one 6.9 fps frame are enough for a hold (none with newest only); the simulator reads every 0.1 s at 6.9 and 15 fps and is put back exactly; a reading between frames sees the world as it was then; simulated radar reports once each; the exit check with walked_m finds the post and never cancels under an awning (walked 0-0.3 m); awning_high ("stop") and doorway_frames (no "stop") at 6.9 fps with both configs. On main 14 of 15 fail (doorway_frames at 6.9 passes there too). Full suite: 364 passed, 1 skipped, 2 xfailed.
