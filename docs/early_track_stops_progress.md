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
- [ ] 2. Reproduce both cases; find the exact rule that says "stop".
- [ ] 3. Baseline (before): many-seed runs (seeds 1-40, 15 fps and 6.9 fps, all scenarios), --sim all at 4 speeds x 2 configs.
- [ ] 4. Fix the cause.
- [ ] 5. After: everything in 3 again, compared; full test suite; regression test.
- [ ] 6. README/docs, PR "No false stop from new camera tracks" (not merged).

## Log

- Item 1: branch early-track-stops from main at 1fc703e (PR #14 merged).
