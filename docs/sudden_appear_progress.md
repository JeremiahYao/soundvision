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
- [ ] 2. The four scenarios (a)-(d), stop_in_time; distance and time left reported.
- [ ] 3. Seeds 1-40 x 4 speeds x 2 configs x min_history 0.5 / 0: mean and worst stop distance and time left; anything more than one frame later or failing explained and fixed.
- [ ] 4. If anything was fixed: PR #15's 3,040-run comparison again (false stops stay 0). Full test suite, --sim all at 4 speeds x 2 configs.
- [ ] 5. README/docs, PR "Scenarios: someone appears suddenly" (not merged).

## Log

- Item 1: branch sudden-appear from early-track-stops at 84a910c (PR #15, not yet merged).
