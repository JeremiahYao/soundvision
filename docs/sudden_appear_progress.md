# Scenarios: someone appears suddenly: progress

A new session can carry on from this file alone: start at the first unticked
item, don't redo ticked ones. After each item: tick it, add a log line with
what was done and the numbers, commit, push.

Note: the task says to start from main after PR #15 is merged. When this
branch was made PR #15 was still open, so it starts from PR #15's branch
(early-track-stops at 84a910c), which holds the 0.5 s rule being checked.
Merge PR #15 first; this branch then adds only its own commits.

## Task (as given)

TASK: Add simulator scenarios for something appearing suddenly close, to check that PR #15's 0.5 s rule (alerts.camera_stop_min_history_s) never delays a real "stop" (repo JeremiahYao/soundvision; start from main after PR #15 is merged).

1. Create branch sudden-appear from main. Keep docs/sudden_appear_progress.md with this task and a checklist. Commit and push after each step, so a new session can continue from that file if credits run out.
2. Add four scenarios, each of which must get "stop" in time (use the existing STOP_IN_TIME rule and report the distance and time left):
   (a) a person steps out of a doorway into the path 2.5 m ahead, then stands still;
   (b) the same, 1.5 m ahead;
   (c) a person steps out 2.5 m ahead and walks toward the user at 1 m/s;
   (d) like (a), but 0.5 m to the side of the path centre, so the ultrasonic beam misses them at first.
3. Run each with camera_stop_min_history_s = 0.5 (the default) and = 0, at 19.4, 14.9, 9.0 and 6.9 fps, with both configs and seeds 1-40. Report the "stop" distance and time left, mean and worst, for 0.5 against 0. If 0.5 makes any "stop" more than one frame later, or makes any run fail, find out why and fix it without bringing back the false stops. Rerun PR #15's 3,040-run comparison to prove they stay at 0.
4. All tests and all scenarios must pass. Don't touch casing/, and don't change any other defaults.
5. Open a PR titled "Scenarios: someone appears suddenly". Don't merge it. Finish with a plain-English summary for a student, with the numbers.

## Checklist

- [x] 1. Branch and this file.
- [x] 2. The four scenarios (a)-(d), stop_in_time; distance and time left reported.
- [x] 3. Seeds 1-40 x 4 speeds x 2 configs x min_history 0.5 / 0: mean and worst stop distance and time left; anything more than one frame later or failing explained and fixed.
- [x] 4. If anything was fixed: PR #15's 3,040-run comparison again (false stops stay 0). Full test suite, --sim all at 4 speeds x 2 configs.
- [x] 5. README/docs, PR "Scenarios: someone appears suddenly" (not merged).

## Log

- Item 1: branch sudden-appear from early-track-stops at 84a910c (PR #15, not yet merged).
- Item 2: four scenarios in sim.py (`_sudden_scenarios`, all in STOP_IN_TIME, user walking at 0.8 m/s): a person waits hidden in a doorway on the left (centre 0.95 m from the walking line), steps out sideways at 1.5 m/s from 1.0 s and stops. Each is "in the path" (body within 0.55 m of the walking line, as SimSession._truth counts it) 0.1 s later, at the given distance:
  - step_out_25: 2.5 m ahead, stands at 0.1 m;
  - step_out_15: 1.5 m ahead;
  - step_out_toward: 2.5 m ahead, walking toward the user at 1 m/s from the moment they step out;
  - step_out_side: 2.5 m ahead, stands 0.5 m left of the walking line (body edge 0.25 m from it).
  Two additions they needed:
  - (1) `Scenario.steps_in_at` and a cap in `SimSession.stop_deadline`. For step_out_toward (1.8 m/s together) the rule's own "stop" distance is 1.8 x 1.5 = 2.7 m, before the person even steps out, so the existing STOP_IN_TIME deadline could never be met. For something that steps in suddenly, the deadline is now at most where it is (detect_latency_frames + 3) frames after stepping into the path: a frame of detection delay, a second detection to make a track, three distances for a speed. Scenarios without steps_in_at are unchanged.
  - (2) Exact motion: `SimObject.moves`, a schedule of own speeds (from time, v_forward, v_lateral), which the world follows exactly, also between frames (`SimObject.own_move`, used by `SimWorld.step` and `_rewound`). A first version used scenario events to change the speeds, but an event only acts at the end of the frame step it falls in, so the person stopped a frame late (0.55 m beside the line instead of 0.5) and stepped in 0.11 m nearer than asked, by an amount that depended on the frame rate. Objects without `moves` are moved exactly as before. The distance when stepping in (`SimSession._d_in`) is taken at the step-in moment, not at the next frame.
  Seed 1, 15 fps, config none, with the default camera_stop_min_history_s 0.5:
  - step_out_25: "stop" at 0.8 m, 1.0 s left (PASS);
  - step_out_15: 0.8 m, 1.0 s (PASS);
  - step_out_side: 0.8 m, 1.0 s (PASS);
  - step_out_toward: 1.4 m, 0.8 s left, at 1.73 s: FAIL, 0.34 m late. With the rule off (0) it is at 1.33 s, 2.1 m away, 1.2 s left: PASS. Six frames later with the rule: item 3.
  In step_out_side the ultrasonic first sees the person at 2.6 s ("obstacle ahead near"), about 1.2 m away.
- Item 2, correction: the first numbers above and the first sweep (item 3) used the event version; the sweep is rerun with exact motion.
- Item 3 (cause and fix; numbers below when the runs finish). Sweep on the code before the fix (the scenarios of item 2 with PR #15's perception): step_out_25, step_out_15 and step_out_side behave the same with 0.5 and 0 (their "stop" is the 0.8 m "this close" one, which the 0.5 s rule doesn't hold back). step_out_toward is late for three reasons:
  1. **The 0.5 s rule (what the task asked about).** The person's box grows at 1.3-1.4 s to contact from the third box, but the box-growth exception of PR #15 needs 0.5 s of box history, and the track is 0.13 s old. Fix: for something within urgent_moving_mps x urgent_ttc_s (2.7 m, where the rule says "stop" for something closing at 1.8 m/s), three boxes of box-height growth are enough to confirm it (`SceneBuilder._near_size_ttc`). There the box is big (about 200 px at 2 m) and its distance precise; PR #15's false "stop"s all came from boxes of 55-80 px, 5.9-8.2 m away, which this doesn't reach.
  2. **The closing speed of a new track lags (also with the rule off).** The distance from the box's foot point reads 1.1-1.3 m/s for the first frames instead of 1.8 (stepping in sideways), and the width-based looming estimate is useless while they turn into the path (2.5-4 s). Fix: within 2.7 m, the box height also gives a time to contact, used like the looming one when it is shorter (closing = distance / that time). It fits a straight line through 1 / height (`Track.size_ttc_now`), exact for steady closing; a line through log(height), as PR #15's `size_ttc` uses, lags (1.4 s where it was 1.2 s). PR #15's far-range confirmation still uses `size_ttc` unchanged.
  3. **The side position lags (also with the rule off).** Detections arrive a frame late and the position is smoothed, so while the person steps in at 1.5 m/s the camera puts them 0.2-0.3 m further out than they are. Their box edge then looks 0.28 m or more beside the walking line, which is "beside the path, never stop". The existing crossing check (`will_cross`) looks only at where they will be at contact time; at 1.5 m/s sideways that is past the path on the other side. Fix: crossing the walking line before contact, when contact is within urgent_ttc_s (1.5 s), counts as coming into the path. Limited to 1.5 s so that lateral-speed noise can't pull in people standing beside the path.
  No setting or threshold changed. Tests: tests/test_sudden_appear.py (34; 11 of them fail on the code before the fix).
- Item 3 (numbers). The four scenarios x seeds 1-40 x 19.4, 14.9, 9.0, 6.9 fps x `--config none` and `config.yaml` x camera_stop_min_history_s 0.5 and 0: 2,560 runs on the code before the fix and 2,560 after. Both configs gave identical results in every run, so one row stands for both. "Stop distance" and "time left" are the true ones at the first "stop"; worst = nearest / least.

| Scenario | fps | before the fix: passed (0.5 / 0) | stop distance mean, worst (0.5) | (0) | after the fix: passed (0.5 / 0) | stop distance mean, worst (0.5) | (0) | time left mean, worst (0.5) | (0) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| step_out_25 | 19.4 | 40 / 39 | 0.78, 0.78 m | 0.82, 0.78 m | 40 / 39 | 0.78, 0.78 m | 0.82, 0.78 m | 0.98, 0.98 s | 1.03, 0.98 s |
| step_out_25 | 14.9 | 40 / 40 | 0.77, 0.75 m | 0.77, 0.75 m | 40 / 40 | 0.77, 0.75 m | 0.77, 0.75 m | 0.96, 0.94 s | 0.96, 0.94 s |
| step_out_25 | 9.0 | 40 / 40 | 0.75, 0.71 m | 0.75, 0.71 m | 40 / 40 | 0.75, 0.71 m | 0.75, 0.71 m | 0.93, 0.89 s | 0.93, 0.89 s |
| step_out_25 | 6.9 | 40 / 40 | 0.74, 0.71 m | 0.74, 0.71 m | 40 / 40 | 0.74, 0.71 m | 0.74, 0.71 m | 0.93, 0.89 s | 0.93, 0.89 s |
| step_out_15 | 19.4 | 40 / 40 | 0.78, 0.77 m | 0.78, 0.77 m | 40 / 40 | 0.78, 0.77 m | 0.78, 0.77 m | 0.97, 0.96 s | 0.97, 0.96 s |
| step_out_15 | 14.9 | 40 / 40 | 0.77, 0.77 m | 0.77, 0.77 m | 40 / 40 | 0.77, 0.77 m | 0.77, 0.77 m | 0.96, 0.96 s | 0.96, 0.96 s |
| step_out_15 | 9.0 | 40 / 40 | 0.78, 0.78 m | 0.78, 0.78 m | 40 / 40 | 0.78, 0.78 m | 0.78, 0.78 m | 0.98, 0.97 s | 0.98, 0.97 s |
| step_out_15 | 6.9 | 40 / 40 | 0.77, 0.76 m | 0.77, 0.76 m | 40 / 40 | 0.77, 0.76 m | 0.77, 0.76 m | 0.96, 0.95 s | 0.96, 0.95 s |
| step_out_toward | 19.4 | 0 / 14 | 1.60, 1.51 m | 1.85, 1.51 m | 40 / 40 | 2.31, 2.07 m | 2.31, 2.07 m | 1.29, 1.15 s | 1.29, 1.15 s |
| step_out_toward | 14.9 | 0 / 12 | 1.57, 1.46 m | 1.76, 1.46 m | 40 / 40 | 2.27, 1.94 m | 2.27, 1.94 m | 1.26, 1.08 s | 1.26, 1.08 s |
| step_out_toward | 9.0 | 0 / 1 | 1.48, 1.48 m | 1.48, 1.48 m | 40 / 40 | 2.04, 1.68 m | 2.04, 1.68 m | 1.14, 0.93 s | 1.14, 0.93 s |
| step_out_toward | 6.9 | 37 / 39 | 1.33, 1.09 m | 1.55, 1.09 m | 40 / 40 | 1.84, 1.35 m | 1.84, 1.35 m | 1.03, 0.75 s | 1.03, 0.75 s |
| step_out_side | 19.4 | 40 / 39 | 0.78, 0.74 m | 0.82, 0.74 m | 40 / 39 | 0.78, 0.74 m | 0.82, 0.74 m | 0.98, 0.93 s | 1.03, 0.93 s |
| step_out_side | 14.9 | 40 / 40 | 0.75, 0.75 m | 0.75, 0.75 m | 40 / 40 | 0.75, 0.75 m | 0.75, 0.75 m | 0.94, 0.94 s | 0.94, 0.94 s |
| step_out_side | 9.0 | 40 / 40 | 0.71, 0.71 m | 0.71, 0.71 m | 40 / 40 | 0.71, 0.71 m | 0.71, 0.71 m | 0.89, 0.89 s | 0.89, 0.89 s |
| step_out_side | 6.9 | 40 / 40 | 0.74, 0.71 m | 0.74, 0.71 m | 40 / 40 | 0.74, 0.71 m | 0.74, 0.71 m | 0.93, 0.89 s | 0.93, 0.89 s |

  - Before the fix: 438 of 2,560 runs failed. 0.5 made 136 "stop"s more than one frame later than 0, all in step_out_toward. With 0, step_out_toward also failed in 94 of 160 runs per config (with 0.5: 123 of 160; 2 x (123 + 94) + the 4 below = 438): the distance lag and the side-position lag (causes 2 and 3).
  - After the fix: all 1,280 runs with 0.5 pass. 0.5 and 0 give the same "stop" time in 1,276 of 1,280 pairs, so no "stop" is later with 0.5, by a frame or by anything.
  - The other 4 are seed 1 at 19.4 fps (step_out_25 and step_out_side, both configs). With 0 there is a false "stop" for the person standing 2.39 m ahead with 3.0 s left, from a 3-point distance fit over 0.10 s: exactly the noise PR #15 is for. It uses up the cooldown, so the real "stop" comes too late and those 4 runs fail with 0. With 0.5 they pass, with a stop at 0.78 m. These are the only failures after the fix, and the reason the "0" mean distances at 19.4 fps are 0.82 m instead of 0.78 m.
  - step_out_25, step_out_15 and step_out_side get the 0.8 m "this close" stop (0.71-0.78 m, 0.89-0.98 s left: the existing STOP_IN_TIME deadline, 0.8 m less one frame of walking and 2 cm). step_out_side's "stop" comes from the camera or from the ultrasonic once the beam finds the person, at the same distances as step_out_25.
- Item 4: PR #15's comparison on the final code (the 38 scenarios before this branch x seeds 1-40, config none, at 15 and 6.9 fps, 3,040 runs; the same scripts as PR #15):
  - All 3,040 pass; false "stop"s 0 and 0 (as with PR #15; main had 2 and 1); early "stop"s 1 and 6 (unchanged).
  - Of the 1,520 "stop"s, 1,519 are at the same moment and distance as with PR #15. The one that differs is approach_person seed 27 at 6.9 fps: 1.35 m with 1.12 s left, instead of 1.00 m with 0.83 s, so earlier (the box-height estimate near).
  - Real "stop" mean and worst distances per scenario: identical, except approach_person at 6.9 fps, whose mean goes from 1.05 to 1.06 m.
  - Full suite: 414 passed, 1 skipped, 2 xfailed. The 4 Tk simulator-app tests pass.
  - `--sim all` at 19.4, 14.9, 9.0, 6.9 fps and the default, both configs: 42/42 everywhere. For the 38 earlier scenarios, the output is identical to PR #15's line for line in all 10 runs.
- Item 5: README ("Someone stepping out suddenly close", 416 tests, 42 scenarios). No setting, default or threshold changed; casing/ untouched. PR "Scenarios: someone appears suddenly" opened, not merged. It is based on PR #15's branch, which was not yet merged.
