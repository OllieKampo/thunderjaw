# Plan: `claude/project-thread-v2ijy6`

**Status:** Agreed 2027-01-02

**Part of:** G20 of [0.2.0](../../milestones/0.2.md), phase 5 of the [app's roadmap](../../roadmaps/app.md)

## Objective

A recording can be listed and its scenario played anew, but nobody can see what happened in it. This branch adds the Replay view. A person plays a run back, goes to any moment of it, and sees the world and the values as they were.

## Scope

- **In:** [Replay](../../../docs/app.md#scenarios-and-replay) as it is [drawn](../../../docs/views.md#replay-in-020), for the run in World and for every recording. It builds on [reading a log back](../../../docs/sketches/04-simulator-scenarios.md#reading-a-log-back).
- **Out:**
  - Video export and the Lab (0.4.0), and the export to MCAP.
  - Changing anything in Replay. Settings and driving stay in World.
  - Logs that the app cannot show today either: those in `f32`, and those of a program without a scenario. They are refused, with the reason.

## Acceptance criteria

1. At every moment for which a log has the poses (every 20 ms), Replay gives what World showed at that step, to the last bit: pose, speed, orders, collisions, readings. In between, a robot is drawn at most 5 mm off in our four scenarios.
2. A moment looks the same whether it was played to or jumped to.
3. The tab, pressed in World, plays back the run that is there, up to the very step it is at, with World's camera, layers and selection. Going back finds the run at that step.
4. A recording opens in Replay from the lists, from the system's dialog and from the command line. One that was cut off or stopped plays as far as it goes, and says so. One that cannot be read says why, and leaves the run alone.
5. The timeline shows the selected robot's orders and collisions, and every pass condition with its result. Clicking close to a mark goes to the first moment that has it.
6. **Run again and compare** and **Compare with another log** give the answers of `thunderjaw-run --again` and `--compare`. The first step that differs is marked on the timeline, and one press goes there.
7. A recording of ten minutes opens within 0.5 s, and any moment of it is shown within 20 ms, in a release build.

## Approach

1. **The end of a log that still grows,** in `crates/thunderjaw-sim/src/record.rs` and `run.rs`. A log is written once a second, so the last moments of a run that goes on are missing. `Run::log_rest` gives what is not written yet, as bytes to put behind the rest. The log itself stays as it is. The comparison in World then also reaches the step on screen.
2. **A run played back,** in the new `apps/shell/src/past.rs`. It reads the log once as it opens. Meanwhile it keeps up to 256 copies of `Watch`, which is what World remembers of a run to draw it. To go anywhere, it takes the copy before and reads on from there. `Watch` takes each step from a log as from a run, so both views work out everything by the same code. Between two saved poses a robot goes in a straight line, and Replay only stands still on a saved one.
3. **Its messages,** in `feed.rs`, `stage.rs` and `frame.rs`. `Feed` shows a live run or one from the past. The stage of the second has the recording's facts and the marks of its timeline. Its dashed path is where the robots went, and its plots show the whole run with a line at the moment.
4. **Opening it,** in `library.rs` and `apps/desktop/src/main.rs`, with new commands to play back, to go to a moment and to compare.
5. **The view,** in `apps/ui`. The panels of World become one component that both views use, without the settings in Replay. `Timeline.tsx` and `Recording.tsx` are new. Space plays and pauses, the left and right arrows go one saved moment, and Home and End to the ends. The two buttons beside Play go to the mark before and the next one.
6. **Comparing,** in `compare.rs`, on a thread of its own, as in World.

## Commit points

- [x] `feat(sim): give the part of a log that is not written yet`: step 1
- [x] `feat(shell): play a log back from any moment`: steps 2 and 3
- [x] `feat(app): play a run back in Replay`: steps 4 and 5
- [x] `feat(app): show a recording on a timeline`: what happened in it, the rest of step 5
- [x] `feat(app): compare a recording`: step 6
- [ ] `docs: show how to play a run back`

## Checks

- In `just check`: criteria 1 to 7 as far as they need no window, on all four scenarios, with moments from a fixed seed.
- In `just check-app`: criteria 3 to 6 in the real window, each new button once.
- Measured again at the end: opening and jumping, for ten minutes and for an hour.

## Next step

The sixth commit point: the design, the decisions, the changelog and the `run-app` skill. Then all checks, the measurements, and the `finish-branch` skill.

## In progress

Nothing.

## Decisions

- 2027-01-02: the developer agreed the plan as it was, and with it the four lines below that were proposed.
- 2027-01-02, proposed: in World, the Replay tab plays back the run that is there, and stands at the moment that World shows. Any other recording opens from Scenarios. There, two presses on one now play it back, and its scenario can still be played anew.
- 2027-01-02, proposed: Replay stands still only on moments with saved poses, so what a person reads while it is paused is always from the log. While it plays, a robot goes straight from one to the next. Without this, slow motion at 0.1× would show five pictures a second. The alternative was to simulate the run again for the steps in between. That would show what this build does and not what the log holds, and could never work for a real robot.
- 2027-01-02, proposed: the buttons beside Play go to the mark before and the next one. In a recording of ten minutes, one pixel of the timeline is almost a second, so a mark needs a way to be met exactly.
- 2027-01-02, proposed: pass conditions show the result of the whole run and not how they stood at the moment, because the log has only the verdict.
- 2027-01-02, otherwise than in the drawing: the name in the top bar is no menu, as in World. "Recorded 28 Dec" is left out of the status bar, since a log does not say when it was made.
- 2027-01-02, otherwise than in the sketch: `Replay` in `sim` stays as it is. The sketch has no `Run::log_rest`.
- 2027-01-02, tried outside the repository, in a release build on a cloud machine with four cores, with 256 copies. Orders, collisions and readings were those of the live run at every step of all four scenarios, and the poses at every saved one. Jumping and playing gave the same to the last bit at 400 moments of each.

  | Recording | Opens in | Any moment, worst of 600 | Memory |
  | --- | --- | --- | --- |
  | 10 minutes, one robot, 40 MB | 0.1 s | 0.7 ms | 11 MB |
  | 10 minutes, three robots, 87 MB | 0.2 s | 1.5 ms | 33 MB |
  | 1 hour, one robot, 243 MB | 0.5 s | 3.6 ms | 11 MB |

- 2027-01-02, tried as well: between two saved poses the straight line is off by 0.1 mm at most, and by 3.3 mm in the step of a collision. With the rest of its log, a run can be read and run again up to each of its first 1,300 steps.

## Tried and dropped

Nothing.

## Open questions

None.
