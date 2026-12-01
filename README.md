# VEX Robotics: Autonomous Code and Mechanism Parts

Competition code and laser-cut mechanism parts from two VEX seasons. All code is C++ on the V5 brain using [PROS](https://pros.cs.purdue.edu/) and [LemLib](https://github.com/LemLib/LemLib) for odometry and motion control.

Portfolio pages: [VEX Robotics](https://simonhan897.github.io/) (Projects → VEX Robotics Competition)

| Season | Level | Folder | Highlights |
|---|---|---|---|
| Push Back (2025–26) | VEX U, University of Michigan | [`Push-Back-2025-26`](Push-Back-2025-26) | 4 match/skills programs; 2026 VEX U World Championship qualifier; 2026 Slam & Jam Amaze Award |
| High Stakes (2024–25) | V5 High School, Ten Ton Academy | [`High-Stakes-2024-25`](High-Stakes-2024-25) | 7 autonomous routines run at the 2025 World Championship; Think Award (2025 Worlds); top 1% global Skills ranking |

## What the code shows
- **Odometry:** two tracking wheels (vertical + horizontal rotation sensors) plus an IMU, fused by LemLib into a field pose (x, y, heading).
- **Motion control:** tuned lateral and angular PID controllers; point-to-point (`moveToPoint`, `turnToHeading`) paths written in field coordinates.
- **Custom PID:** a separate PID loop on a rotation sensor holds the High Stakes scoring arm at set angles.
- **Sensors and multitasking:** colour-sensor ring sorting, distance-sensor object detection, and mechanism control running as parallel PROS tasks next to the drive code.
- **Diagnostics:** live pose and motor temperatures printed to the brain screen.

## Building
Each program folder is a standalone PROS project. The PROS kernel and LemLib template folders (`firmware/`, `include/pros`, `include/lemlib`) are not committed. To build one:

```bash
cd Push-Back-2025-26/HAIL_AWP_S
pros c fetch LemLib@0.5.5   # once
pros c apply LemLib@0.5.5
pros make
```

## Credits
PROS (Purdue ACM SIGBots) and LemLib are third-party libraries under their own licenses. The robot designs were team efforts; this repo holds the programs and parts I wrote and designed.
