# High Stakes (2024–25), V5 High School

Ten Ton Academy. Think Award at the 2025 VEX Robotics World Championship; top 1% global Skills ranking; tournament champion/finalist and Build, Design and Create awards.

## Worlds autonomous routines ([`Worlds-Autons`](Worlds-Autons))
PROS + LemLib programs run at the 2025 World Championship, mirrored for each alliance colour.

| Routine | Red | Blue |
|---|---|---|
| Goal rush | [`Goal_Rush_RED`](Worlds-Autons/Goal_Rush_RED/src/main.cpp) | [`Goal_Rush_BLUE`](Worlds-Autons/Goal_Rush_BLUE/src/main.cpp) |
| Ring rush | [`Ring_Rush_RED`](Worlds-Autons/Ring_Rush_RED/src/main.cpp) | [`Ring_Rush_BLUE`](Worlds-Autons/Ring_Rush_BLUE/src/main.cpp) |
| Solo win point | [`Solo_WP_RED`](Worlds-Autons/Solo_WP_RED/src/main.cpp) | [`Solo_WP_BLUE`](Worlds-Autons/Solo_WP_BLUE/src/main.cpp) |
| Center (right) | [`Center_Right`](Worlds-Autons/Center_Right/src/main.cpp) | |

What runs inside each program:
- **Arm PID (`updateArm`)**: PID on a rotation sensor that holds the scoring arm at target angles, with a soft stop near the target.
- **Colour sorting (`color_sorting_task`)**: optical-sensor hue check that briefly stops the intake to throw out rings of the wrong colour.
- **Object detection (`object_detect_task`)**: distance sensor that stops the intake when a ring is held, so it does not over-feed.
- Tasks start at the beginning of `autonomous()` and run alongside LemLib path commands.

## Laser-cut parts ([`Laser-Cut-Parts`](Laser-Cut-Parts))
SVG cut files designed in Fusion 360.
- `Worlds-Robot/`: intake, intake ramp and guards, stake aligners, PTO, ring hook/block, tipper, drivetrain braces and main structure.
- `Worlds-Robot/Hang/`: tier-3 hang mechanism, including the pneumatic power take-off (PTO) gear and piston holders.
- `Early-Season-Robot/`: earlier versions of the intake, hang, lady-brown arm holders and stake aligners.
