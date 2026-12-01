# Push Back (2025–26), VEX U

University of Michigan VEX U team. Qualified for the 2026 VEX U World Championship; Amaze Award at the 2026 Slam & Jam Signature Event.

**Stack:** PROS kernel 4.1.2, LemLib 0.5.5, C++.

## Robot setup (from the code)
- 8-motor blue-cartridge drivetrain, 3.25" omni wheels, 450 rpm, 11.25" track width
- Odometry: vertical + horizontal 2" tracking wheels on rotation sensors, plus inertial sensor
- Intake motor group, indexer motor, optical colour sensor
- Pneumatics: hook, match loader, top/middle goal flaps, park

## Programs
| Folder | Purpose | Notes |
|---|---|---|
| [`HAIL_AWP_S`](HAIL_AWP_S/src/main.cpp) | Autonomous win-point routine | Middle goal, long goal from match loader, ends on the hook |
| [`HAIL_Q4_S`](HAIL_Q4_S/src/main.cpp) | Qualification-match variant | Shorter route from a different start pose |
| [`HAIL_ELIM`](HAIL_ELIM/src/main.cpp) | Elimination-match routine | Same opening as AWP with an extra long-goal pass and a run timer |
| [`HAIL_SKILL_B`](HAIL_SKILL_B/src/main.cpp) | Programming Skills | Longest route (~30 motion commands) |

## How each program is structured
- `initialize()` calibrates the chassis and starts a brain-screen task showing pose and motor temperatures.
- `intakeFunction()` runs as its own task: a small state machine (intake forward/back, middle goal, top goal) driven by atomic flags, so scoring logic never blocks driving.
- `autonomous()` sets the start pose, then runs a sequence of `moveToPoint` / `turnToHeading` commands with timeouts and pneumatic actions between them.
- `opcontrol()` maps controller buttons to the same flags with edge detection for pneumatic toggles.
