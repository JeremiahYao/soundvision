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
- [ ] 3. Seeds 1-40 x 4 speeds x 2 configs x min_history 0.5 / 0: mean and worst stop distance and time left; anything more than one frame later or failing explained and fixed.
- [ ] 4. If anything was fixed: PR #15's 3,040-run comparison again (false stops stay 0). Full test suite, --sim all at 4 speeds x 2 configs.
- [ ] 5. README/docs, PR "Scenarios: someone appears suddenly" (not merged).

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
