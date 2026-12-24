# No false stop from new camera tracks: progress

A new session can carry on from this file alone: start at the first unticked
item, don't redo ticked ones. After each item: tick it, add a log line with
what was done and the numbers, commit, push.

## Task (as given)

TASK: Stop false "stop"s from new camera tracks (repo JeremiahYao/soundvision; start from main after PR #14 "Use every ultrasonic reading" is merged).

EVIDENCE (found during PR #14):
- tests/test_recording.py: a replay of approach_person cut to 1-4 s said "stop" at 1.2 s, but the real "stop" in that walk is at 6.6 s. The cause noted was a camera track that starts mid-walk with a noisy closing speed. It happens on main too. The test was moved to 4-8 s instead of fixing the cause.
- person_walking_toward, seed 2 on main: a false "stop" 7.9 m away at 0.6 s (camera noise).
- In the Pi desk test there were about 25 "stop"s in 3 minutes; some may be the same thing.

DO:
1. Create branch early-track-stops from main. Keep docs/early_track_stops_progress.md with this task and a checklist. Commit and push after each step, so a new session can continue from that file if credits run out.
2. Reproduce both cases, and find exactly which rule makes the "stop": time to contact from a closing speed measured over too few frames, a jump in box size when a track starts, or something else.
3. Fix the cause, for example by not trusting a camera closing speed until a track has enough history and a steady trend. Anything already within urgent_distance_m must still get "stop" at once, and the ultrasonic's stop rules must not change.
4. Prove nothing got worse.
   - All tests pass. All 38 scenarios pass with both configs at 19.4, 14.9, 9.0 and 6.9 fps.
   - Use the many-seed comparison from PR #14: seeds 1-40, at the default speed and at 6.9 fps. Every scenario's pass rate must be the same or better. Real "stop"s must come no later than before: report the mean and worst distance per scenario. False "stop"s must go down: report the count before and after.
   - Add a regression test that reproduces an early-track false "stop" (for example a replay starting mid-walk) and passes only with the fix.
5. Don't change config defaults or thresholds, except a new setting the fix needs, backed by a test. Don't touch casing/.
6. Open a PR titled "No false stop from new camera tracks". Don't merge it. Finish with a plain-English summary for a student, with the before/after numbers.

## Checklist

- [x] 1. Branch and this file.
- [x] 2. Reproduce both cases; find the exact rule that says "stop".
- [ ] 3. Baseline (before): many-seed runs (seeds 1-40, 15 fps and 6.9 fps, all scenarios), --sim all at 4 speeds x 2 configs.
- [ ] 4. Fix the cause.
- [ ] 5. After: everything in 3 again, compared; full test suite; regression test.
- [ ] 6. README/docs, PR "No false stop from new camera tracks" (not merged).

## Log

- Item 1: branch early-track-stops from main at 1fc703e (PR #14 merged).
- Item 2: the "stop" rule (alerts.py, URGENT) fires when ttc <= urgent_ttc_s (1.5 s) and either closing >= urgent_moving_mps (1.8 m/s, "fast") or the object is within urgent_distance(o). For a camera track, perception.camera_obstacles takes closing = Track.closing_speed() (a least-squares slope of distance over the last 0.8 s; tracker.fit_slope needs only 3 points) and ttc = forward / closing, or the looming ttc from box growth (also 3 points) if that is shorter.
  - Case 1, the replay (approach_person recorded with the simulator before PR #14, cut 1-4 s; reproduced on main 1fc703e with both configs): the person track starts at 1.067 s about 7 m ahead. At 1.200 s it has three distance points, 7.06, 7.00, 6.42 m over 0.133 s (the ground-contact distance of a person 7 m away jumps by +-0.6 m from frame to frame). Their slope gives closing 4.78 m/s, ttc 1.41 s: "fast" and under 1.5 s, so "stop". Box growth played no part (looming ttc inf: the box is 17-19 px wide). One frame later the same fit says -2.0 m/s. So: a closing speed measured over too few frames (0.13 s), not a box-size jump.
  - Case 2, person_walking_toward seed 2: the 7.9 m "stop" was on main before PR #14. PR #14 gave the simulator's sensors their own random streams, which changed the camera noise; on main now seed 2 stops at 2.52 m, a real stop. The many-seed baseline (item 3) looks for false stops on main as it is now, with the cause of each.
  - Regression fixture: tests/replays/sim_person_mid_walk (the cut above, 28 kB, no video; expect: never "stop"). tests/test_replays.py replays it with both configs; it fails on main.
