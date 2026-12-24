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
- [x] 3. Baseline (before): many-seed runs (seeds 1-40, 15 fps and 6.9 fps, all scenarios), --sim all at 4 speeds x 2 configs.
- [x] 4. Fix the cause.
- [x] 5. After: everything in 3 again, compared; full test suite; regression test.
- [x] 6. README/docs, PR "No false stop from new camera tracks" (not merged).

## Log

- Item 1: branch early-track-stops from main at 1fc703e (PR #14 merged).
- Item 2: the "stop" rule (alerts.py, URGENT) fires when ttc <= urgent_ttc_s (1.5 s) and either closing >= urgent_moving_mps (1.8 m/s, "fast") or the object is within urgent_distance(o). For a camera track, perception.camera_obstacles takes closing = Track.closing_speed() (a least-squares slope of distance over the last 0.8 s; tracker.fit_slope needs only 3 points) and ttc = forward / closing, or the looming ttc from box growth (also 3 points) if that is shorter.
  - Case 1, the replay (approach_person recorded with the simulator before PR #14, cut 1-4 s; reproduced on main 1fc703e with both configs): the person track starts at 1.067 s about 7 m ahead. At 1.200 s it has three distance points, 7.06, 7.00, 6.42 m over 0.133 s (the ground-contact distance of a person 7 m away jumps by +-0.6 m from frame to frame). Their slope gives closing 4.78 m/s, ttc 1.41 s: "fast" and under 1.5 s, so "stop". Box growth played no part (looming ttc inf: the box is 17-19 px wide). One frame later the same fit says -2.0 m/s. So: a closing speed measured over too few frames (0.13 s), not a box-size jump.
  - Case 2, person_walking_toward seed 2: the 7.9 m "stop" was on main before PR #14. PR #14 gave the simulator's sensors their own random streams, which changed the camera noise; on main now seed 2 stops at 2.52 m, a real stop. The many-seed baseline (item 3) looks for false stops on main as it is now, with the cause of each.
  - Regression fixture: tests/replays/sim_person_mid_walk (the cut above, 28 kB, no video; expect: never "stop"). tests/test_replays.py replays it with both configs; it fails on main.
- Item 3 (before = main at 1fc703e). `--sim all` at 19.4/14.9/9.0/6.9 fps and the default, both configs: 38/38 everywhere (the runs recorded for PR #14 on the same code, docs/ultrasonic_readings_progress.md item 3). Many seeds: every scenario x seeds 1-40 (config none), with every "stop" logged with the true distance, the true time left and its cause (source, track age, points and time span of the distance fit, fit closing speed, looming ttc). A "stop" is counted false when nothing is in the walking path, more than 2.5 s really remain, or the scenario forbids "stop"; early when 1.6-2.5 s remain; real otherwise. Per scenario: pass rate, and the first real stop's mean and worst (nearest) true distance and the worst time left.

  At 15 fps:

| Scenario | pass before | real stops before | mean dist | worst dist | worst time left | false | early |
|---|---:|---:|---:|---:|---:|---:|---:|
| approach_person | 40/40 | 40 | 1.08 m | 1.00 m | 0.83 s | 1 | 0 |
| bicycle_fast | 40/40 | 40 | 5.63 m | 4.67 m | 0.93 s | 0 | 0 |
| glass_door | 40/40 | 40 | 0.78 m | 0.75 m | 0.93 s | 0 | 0 |
| awning | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| glass_door_framed | 40/40 | 40 | 0.78 m | 0.75 m | 0.93 s | 0 | 0 |
| awning_with_pillars | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_by_lamppost | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_over_tactile_strip | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_low | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_high | 40/40 | 40 | 0.83 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_narrow | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| pole_in_path | 40/40 | 40 | 0.79 m | 0.79 m | 0.98 s | 0 | 0 |
| person_walking_toward | 39/40 | 40 | 2.55 m | 2.40 m | 1.33 s | 1 | 1 |
| branch_over_path | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_020 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_030 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_020_by_lamppost | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_like_sky | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_in_shadow | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |

before: 1520 runs, 1519 passed, 2 false stops, 1 early stops. Scenarios with every run passing and no stop are not listed.

  At 6.9 fps:

| Scenario | pass before | real stops before | mean dist | worst dist | worst time left | false | early |
|---|---:|---:|---:|---:|---:|---:|---:|
| approach_person | 40/40 | 40 | 1.05 m | 0.65 m | 0.54 s | 0 | 0 |
| bicycle_fast | 40/40 | 40 | 5.27 m | 4.58 m | 0.92 s | 0 | 0 |
| glass_door | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 |
| awning | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| glass_door_framed | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_with_pillars | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_by_lamppost | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_over_tactile_strip | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_low | 40/40 | 40 | 0.71 m | 0.67 m | 0.84 s | 0 | 0 |
| awning_high | 40/40 | 40 | 0.78 m | 0.67 m | 0.84 s | 0 | 0 |
| sign_narrow | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| pole_in_path | 40/40 | 40 | 0.71 m | 0.71 m | 0.89 s | 0 | 0 |
| person_walking_toward | 40/40 | 39 | 2.51 m | 1.96 m | 1.09 s | 1 | 6 |
| branch_over_path | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_020 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_030 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_020_by_lamppost | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_like_sky | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_in_shadow | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |

before: 1520 runs, 1520 passed, 1 false stops, 6 early stops. Scenarios with every run passing and no stop are not listed.

  The false stops on main: approach_person seed 27 at 15 fps (8.2 m, 6.8 s left: 3 distance points over 0.13 s, fit 5.0 m/s), person_walking_toward seed 27 at 15 fps (7.8 m, 4.3 s left: 4 points over 0.20 s, 5.6 m/s; that run fails), person_walking_toward seed 5 at 6.9 fps (5.9 m, 3.3 s left: 4 points over 0.44 s, 4.3 m/s). All three: the fit closing speed of a track with under 0.5 s of distances. But real bicycle_fast stops also come from 3-4 points over 0.20-0.29 s (the bike is seen from 14 m, but distances are only kept within 9 m), so a history gate alone would make them later: the bike's box has been growing fast for over a second by then, the standing person's hardly at all (diag runs: box height 52.6 -> 65.9 px in 0.2 s for the bike, against growth explained by jitter for the person). The early stops (1.6-2.5 s left) come from established tracks (5-6 points over 0.73 s at 6.9 fps): a different, smaller effect, not this task's.
- Item 4: a camera track's closing speed may say "stop" for something beyond urgent_distance_m only when it is confirmed (Obstacle.closing_confirmed, set in perception.camera_obstacles, used by the URGENT rule in alerts.py): the estimate that gave the ttc (the distance fit, or the looming fit if that was shorter) covers at least the new setting alerts.camera_stop_min_history_s (0.5 s; 0 turns it off), or the box height, recorded for every frame since the track began (also while it is still too far for a distance; Track.sizes, Track.size_ttc), has grown over at least that long as fast as something reaching the user within 2 x urgent_ttc_s. Within urgent_distance_m the "stop" rule is unchanged ("stop" at once). The ultrasonic's own obstacles are always confirmed; when an echo merges into a camera object whose closing speed is not confirmed, the echo's own closing speed and ttc are used, so the ultrasonic's stop rules apply as before. Warnings are untouched (closing speed and ttc are still used for them). Checked on the cases: the replay fixture no longer says "stop" (both configs); approach_person seed 27, person_walking_toward seed 27 (15 fps) and seed 5 (6.9 fps) lose their false stop and keep their real one; bicycle_fast seeds 10, 11 (15 fps) and 1, 2, 5 (6.9 fps) stop at exactly the same distances. Tests: tests/test_early_track_stops.py (12) and the replay tests/replays/sim_person_mid_walk; on main 11 of these 13 fail (the two that pass check the ultrasonic is untouched).
- Item 5 (after = this branch at 113278c):
  - Full test suite: 376 passed, 1 skipped, 2 xfailed (13 new: tests/test_early_track_stops.py and the replay sim_person_mid_walk). The 4 Tk simulator-app tests pass.
  - `--sim all` at 19.4, 14.9, 9.0, 6.9 fps and the default, with `--config none` and `--config config.yaml`: 38/38 everywhere, and the whole output is identical to main's, line for line, in all 10 runs (so the URGENT lines at the default speed are identical too).
  - Many seeds (seeds 1-40, every scenario), before and after. At 15 fps:

| Scenario | pass before | real stops before | mean dist | worst dist | worst time left | false | early | pass after | real stops after | mean dist | worst dist | worst time left | false | early |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| approach_person | 40/40 | 40 | 1.08 m | 1.00 m | 0.83 s | 1 | 0 | 40/40 | 40 | 1.08 m | 1.00 m | 0.83 s | 0 | 0 |
| bicycle_fast | 40/40 | 40 | 5.63 m | 4.67 m | 0.93 s | 0 | 0 | 40/40 | 40 | 5.63 m | 4.67 m | 0.93 s | 0 | 0 |
| glass_door | 40/40 | 40 | 0.78 m | 0.75 m | 0.93 s | 0 | 0 | 40/40 | 40 | 0.78 m | 0.75 m | 0.93 s | 0 | 0 |
| awning | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| glass_door_framed | 40/40 | 40 | 0.78 m | 0.75 m | 0.93 s | 0 | 0 | 40/40 | 40 | 0.78 m | 0.75 m | 0.93 s | 0 | 0 |
| awning_with_pillars | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_by_lamppost | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_over_tactile_strip | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_low | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_high | 40/40 | 40 | 0.83 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.83 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_narrow | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| pole_in_path | 40/40 | 40 | 0.79 m | 0.79 m | 0.98 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.98 s | 0 | 0 |
| person_walking_toward | 39/40 | 40 | 2.55 m | 2.40 m | 1.33 s | 1 | 1 | 40/40 | 40 | 2.55 m | 2.40 m | 1.33 s | 0 | 1 |
| branch_over_path | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_020 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_030 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| sign_020_by_lamppost | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_like_sky | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_in_shadow | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.77 m | 0.96 s | 0 | 0 |

before: 1520 runs, 1519 passed, 2 false stops, 1 early stops.
after: 1520 runs, 1520 passed, 0 false stops, 1 early stops. Scenarios with every run passing and no stop are not listed.

  At 6.9 fps:

| Scenario | pass before | real stops before | mean dist | worst dist | worst time left | false | early | pass after | real stops after | mean dist | worst dist | worst time left | false | early |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| approach_person | 40/40 | 40 | 1.05 m | 0.65 m | 0.54 s | 0 | 0 | 40/40 | 40 | 1.05 m | 0.65 m | 0.54 s | 0 | 0 |
| bicycle_fast | 40/40 | 40 | 5.27 m | 4.58 m | 0.92 s | 0 | 0 | 40/40 | 40 | 5.27 m | 4.58 m | 0.92 s | 0 | 0 |
| glass_door | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 |
| awning | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| glass_door_framed | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 | 40/40 | 40 | 0.77 m | 0.77 m | 0.96 s | 0 | 0 |
| awning_with_pillars | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_by_lamppost | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_over_tactile_strip | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_low | 40/40 | 40 | 0.71 m | 0.67 m | 0.84 s | 0 | 0 | 40/40 | 40 | 0.71 m | 0.67 m | 0.84 s | 0 | 0 |
| awning_high | 40/40 | 40 | 0.78 m | 0.67 m | 0.84 s | 0 | 0 | 40/40 | 40 | 0.78 m | 0.67 m | 0.84 s | 0 | 0 |
| sign_narrow | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| pole_in_path | 40/40 | 40 | 0.71 m | 0.71 m | 0.89 s | 0 | 0 | 40/40 | 40 | 0.71 m | 0.71 m | 0.89 s | 0 | 0 |
| person_walking_toward | 40/40 | 39 | 2.51 m | 1.96 m | 1.09 s | 1 | 6 | 40/40 | 40 | 2.51 m | 1.96 m | 1.09 s | 0 | 6 |
| branch_over_path | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_020 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_030 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| sign_020_by_lamppost | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_like_sky | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |
| awning_in_shadow | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 | 40/40 | 40 | 0.79 m | 0.79 m | 0.99 s | 0 | 0 |

before: 1520 runs, 1520 passed, 1 false stops, 6 early stops.
after: 1520 runs, 1520 passed, 0 false stops, 6 early stops. Scenarios with every run passing and no stop are not listed.

  - Every "stop" compared one by one: of 762 (15 fps) and 760 (6.9 fps) before, the only differences are the three false ones. approach_person seed 27 and person_walking_toward seed 27 (15 fps) lose their false stop, which also makes person_walking_toward 40/40 (seed 27 failed before). person_walking_toward seed 5 (6.9 fps) loses its false stop at 5.87 m and gets its real one at 2.48 m with 1.38 s left (before, the false one used up the stop). Every other stop is at the same time and distance. Real stops: mean and worst distance identical in every scenario. False stops: 2 -> 0 (15 fps), 1 -> 0 (6.9 fps). The early stops (1.6-2.5 s left) are unchanged: 1 and 6, from established tracks.
- Item 6: README ("No \"stop\" from a camera track's first few frames", the new setting in the tuning list, test count 378) and docs/first-pi-test.md (how to read which sensor made each "stop" in alerts.csv). The only config change is the new setting alerts.camera_stop_min_history_s (0.5 s), tested in tests/test_early_track_stops.py; no other default or threshold changed; casing/ untouched. PR "No false stop from new camera tracks" opened, not merged.
