# AI changelog

Every change an AI (Claude) made to this repo, so the engineering notebook can credit it.
Labels: [MINE] = Tele wrote it, [AI] = Claude wrote it, [TOGETHER] = both.

## 2026-12-01

- `include/test_session.hpp`, `src/main.cpp` [TOGETHER]
  Restored Tele's uncommitted edits that a `git pull` had stashed (start y 9.6, wheel diameter 2.01,
  odom-only pose, per-sensor LCD lines, 1 degree heading sigma, sensor ports 14/13). Committed as 80089b8.
  The edits themselves were Tele's [MINE]; Claude only recovered them from the git stash.

- `include/test_session.hpp`, `src/main.cpp` [AI]
  Refactor: `tick` split into `update()` (predict + sensor updates + recording, runs in a pros::Task every 10 ms)
  and `debugTick(controller)` (buttons + brain screen, called from opcontrol). Added a mutex, `pose()`,
  `setCommands()`, `setPoseListener()`, and `reset()`. The start pose is now an argument to `init()`, so the
  `kStartX/Y/HeadingDeg` constants moved from test_session.hpp to main.cpp (same values).
  Why: so the EKF also runs in autonomous and its pose can be read (and given to LemLib) from anywhere.
  main.cpp: skips chassis.calibrate() (Option B, flag `kDisableLemlibOdom`) and feeds the EKF pose to
  `chassis.setPose` through the pose listener.
  EKF math, sensor config, noise constants and calibrated numbers were not changed.

- `include/localizer.hpp`, `src/localizer.cpp`, `include/test_session.hpp`, `src/test_session.cpp`, `src/main.cpp` [AI]
  Split the header-only `test_session.hpp` (namespace `session`) into two modules, no logic changes:
  `localizer` (init, reset, pose, the 10 ms task, mutex, sensor config and wheel constants, now at the top of
  localizer.cpp) and `test_session` (buttons, brain screen, recording, CSV dump).
  The localizer saves a `Snapshot` every step and calls an optional step listener, which is how test_session
  records without the localizer knowing about recording. `setCommands` moved to test_session.
  main.cpp calls `localizer::` and `test_session::` instead of `session::`.
  Why: the file had grown (task, lock, shared state), so it is easier to read and study as header + cpp.

- `src/test_session.cpp`, `include/test_session.hpp`, `src/main.cpp` [AI]
  For the kS/kV/kA logs: the recording now has `voltL_mV`, `voltR_mV` columns (the voltage the motor groups are
  actually getting, averaged over each side), and `test_session::init` takes the two motor groups to read them.
  main.cpp: DOWN arrow toggles a linear test drive (same stick mapping as the arcade call, no drive curve, straight to
  `move()`), with a rumble and an LCD line 7 label.
  Why: `cmdL`/`cmdR` are raw sticks that `chassis.arcade` bends with a drive curve, so they are not proportional to voltage.
  Not touched: teammates' recorder.cpp/hpp, the EKF, the calibrated numbers.

## 2026-12-02

- `include/velocityController.hpp` [TOGETHER]
  Tele wrote the velocity controller (feedforward + velocity and position feedback); Claude reviewed and tested it.
  Claude replaced the final `std::fmin(..., 12)` line with an if statement that clamps to +/-12 V, at Tele's request.
- `src/main.cpp` [AI]
  Tele reversed the left motor ports and changed driver control to `arcade(leftY, rightX)` [MINE].
  Claude updated the linear test drive to match (`throttle = leftY`, `turn = rightX`).
- `src/localizer.cpp` [AI]
  Guard against a non-finite IMU reading: skip the EKF step and show it on the screen. Without this, an infinite
  reading makes wrapAngle() loop forever with the lock held, which freezes opcontrol. Added while diagnosing
  "controller stops responding"; cause not yet confirmed on the robot.
- `include/localizer.hpp`, `src/localizer.cpp`, `src/main.cpp` [AI]
  TEMPORARY freeze diagnostics: a watcher task prints loop counters and the localizer's current stage on LCD line 0
  (replaces the "Robot is running" print). Remove once the freeze is understood.
- `src/main.cpp` [AI]
  Freeze test: the diagnostic heartbeat now goes to the controller screen, and the LCD line 7 print is limited to
  10 Hz (all brain-screen printing now happens from opcontrol only, at 10 Hz). Hypothesis (unconfirmed): brain-screen
  printing is what freezes the program.
- `src/main.cpp`, `src/test_session.cpp` [AI]
  FREEZE FIX. `pros terminal` showed LVGL asserting "lv_inv_area ... Invalidate area is not allowed during rendering"
  at 2.264 s: printing through pros::lcd (LVGL) halted the program. Replaced pros::lcd with pros::screen (lines 1-8)
  and removed pros::lcd::initialize(). Not yet confirmed on the robot.
- `data/fit_ksvka.py` [AI], `data/drive_log_12_2.csv` [MINE: recorded by Tele on the robot, 8819 rows]
  Claude wrote the feedforward fit script (normal equations, columns v, a, sign(v), as Tele derived them; checked
  against a QR solve) and ran it. Result: kS = 0.738 V, kV = 0.1353 V/(in/s), kA = 0.0239 V/(in/s^2),
  RMSE 0.717 V, R^2 0.984, n = 2962 (wheel diameter 2.01 in, +/-100 ms smoothing, 20 ms voltage lag).
- `data/fit_ksvka.py` [AI]
  Smoothing window changed to +/-160 ms, lag 0, after held-out validation (5-fold on contiguous ~1.2 s blocks):
  validation MSE 0.473 V^2 (previous setting: 0.520). New result: kS = 0.745, kV = 0.1341, kA = 0.0295.
- `include/velocityController.hpp` [AI]
  Filled in the default gains at Tele's request: kS 0.745, kV 0.134, kA 0.030 (fitted); kPos 0.5, kVel 0.1 (guesses).
- `include/localizer.hpp`, `src/localizer.cpp` [AI]
  Added `Snapshot::distance` (in, since init/reset) and `Snapshot::velocity` (in/s, over the last 50 ms) for the
  velocity controller. Removed the temporary freeze diagnostics (also from `src/main.cpp`).

## 2026-12-03

- `src/motions.cpp` [TOGETHER]
  Tele wrote `straightDriveTo` and the heading helper, with Claude reviewing and suggesting fixes (some given as code:
  stop-short push, heading helper return, test button).
  Claude added the debug printing (brain lines 9-11 and a CSV-style printf) at Tele's request.
- `include/test_session.hpp`, `src/test_session.cpp`, `src/motions.cpp` [AI]
  Moved the brain screen printing into `test_session::printScreen()` (debugTick calls it) and called it from the
  motion's debug block; added EKF pose, uncertainty and per-sensor columns to the motion's terminal printout.
- `include/lift.hpp`, `src/lift.cpp`, `src/main.cpp` [AI]
  Stacking presets for the lift: `setSteps`, `stepUp`, `stepDown`, `level`, `moveToHeight`; R1/R2 in opcontrol.
  Disabled (`kHasLift = false`) until the lift is measured; all lift numbers in main.cpp are placeholders.
  The existing `Lift` class and `moveInches` were not changed.
- `include/motion_tests.hpp`, `src/motion_tests.cpp`, `src/main.cpp` [AI]
  Motion test routine on the LEFT arrow: drives a 24 x 24 in rectangle (LemLib turnToPoint + Tele's straightDriveTo),
  then UP runs forward-and-back drives of 12/24/36/50 in and reports the error; LEFT exits.
- `src/main.cpp` [AI]
  At Tele's request, the motion test now runs from `autonomous()` (replacing the single 24 in drive); removed the
  LEFT-arrow trigger from opcontrol.
- `src/main.cpp` [TOGETHER]
  Entered Tele's lift measurements: ports 20 / 11 (signs unverified), red cartridge, arms 12.5 and 13 in, gears 60:12
  (entered as 12/60, to be verified), rest angle -45 deg, held piece 1.875 in, stack step 9.75 in. Lift still disabled.
- `src/main.cpp` [AI]
  Tele confirmed the lift gearing (motor -> 12T -> 60T arm pivot), so 12/60 stands. Set kHasLift = true for the first
  test, with kMaxRise still 3.0 in. Motor signs still unverified.
  kMaxRise raised to 12.0 for testing (levels 1 and 2).
- `src/main.cpp` [AI] TEMPORARY lift diagnostics on brain lines 11-12 (target, actual degrees and current per motor).
- `src/main.cpp` [AI] Set lift motor encoder units to degrees explicitly (they were never specified). Suspected cause of the lift moving too little; not yet confirmed on the robot.
- `src/main.cpp` [AI]
  Lift confirmed working by Tele after the encoder-units fix; removed the temporary lift readout.
  `autonomous()` is now a LemLib turn-tuning test (`turnTest`: +90 deg and back; prints time, overshoot, final error).
- `src/main.cpp` [AI]
  Lift confirmed working by Tele after the encoder-units fix; removed the temporary lift readout.
  `autonomous()` is now a LemLib turn-tuning test (`turnTest`: +90 deg and back; prints time, overshoot, final error).
- `src/main.cpp` [AI] Turn tuning: first run gave overshoot 2.8 deg, final -1.7 deg at kP 2 / kD 10. Raised angular kD to 13; results moved to brain lines 9-10.
- Turn tuning result (measured by Tele) at kP 2 / kD 13: overshoot 0.5 and 1.1 deg, final error 0.2 deg both directions. Kept.
- `src/main.cpp`, `src/motion_tests.cpp`, `include/motion_tests.hpp` [AI] `autonomous()` now drives the 24 in square once (`runSquareTest`) and then raises the lift 18 in.

## 2026-12-04

- `src/main.cpp` [AI]
  Lift `kMaxRise` 12 -> 41 in (levels 1-5). Added a claw pneumatic: a separate task toggles it on L1.
  The solenoid port ('A') is a placeholder.
