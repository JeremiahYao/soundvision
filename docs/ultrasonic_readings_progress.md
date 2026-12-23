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
- [ ] 2a. Baseline (before): --sim all at 19.4/14.9/9.0/6.9 fps, both configs; "stop" distances for awning_high, doorway, covered_walkway; URGENT lines at the default speed.
- [ ] 2b. Pipeline uses every ultrasonic reading since the previous frame (device and simulator).
- [ ] 2c. Radar: same problem? Fix the same way if so.
- [ ] 3. After: everything in 2a again, compared; full test suite.
- [ ] 4. Tests (several readings in one frame, duplicate/out-of-order timestamps, closing speed with readings between frames).
- [ ] 5. README/docs, PR "Use every ultrasonic reading" (not merged).

## Log

- Item 1: branch ultrasonic-all-readings from main at dfe1dbc (PR #13 merged).
