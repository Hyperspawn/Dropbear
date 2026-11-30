# Dropbear v1.1: the robot as built (2024-2026)

<p align="center"><img src="../../Media/Lab/lab.jpeg" width="45%" alt="Dropbear in the lab"></p>

The robot standing in the lab today. It follows the v1 CAD, except where the motors the CAD called for could not be
bought.

## What changed from v1

| Joint (count) | v1 CAD | **v1.1 robot** | Why |
|---|---|---|---|
| Hip roll (2) | X10-S2 1:35 | **not installed** | the butt is designed for a CEM-60; no motor is installed there yet |
| Hip pitch (2) | X10-S2 1:35 | **CEM-60** | MyActuator stopped offering the X10-S2 1:35 |
| Knee (2) | X10-S2 1:35 | **CEM-60** | same; drives the knee through a four-bar |
| Hip yaw, shoulder pitch (4) | X10 1:7 | X10 1:7 | |
| Ankles, shoulder roll, arm twist, elbow, wrist (12) | X8 Pro 1:9 | X8 Pro 1:9 | |
| Neck (6) | NEMA 17 + lead screws | same | |

Bought in 2024: 4 CEM-60, 4 X10 1:7, 12 X8 Pro.

## What the simulator found (and why v2 exists)

In the motor twin (dropbear-wbc), with the motion library and 1 kg hands:
- **Ankles:** the X8 Pro runs at 1.43x its rating on a typical clip and sits at its peak; while walking it is cut
  0.6-1.4 % of the time.
- **Knee and hip pitch (CEM-60):** at peak torque 13-16 % (knee) and 4-9 % (hip pitch) of the hardest motion. The
  CEM-60's own numbers do not add up: 60 N·m at 60 rpm is 377 W against a 330 W rating.
- **Hip yaw (X10 1:7):** reaches its 40 N·m peak once hands are on.
- **Arms (X8 Pro):** raising the arm sideways with a 1 kg hand needs 1.7x the shoulder roll's rating; the forearm alone
  needs 2.5x the elbow's, through its 4.8x linkage.

So v2 replaced every leg motor and most arm motors: [versions/v2](../v2/README.md).

## Known issues

- Hip roll is not powered.
- Ankle tie-rod tops are pins, not ball joints: they bind ankle roll at about ±8°.
- Some X8 Pro V2s on firmware 2023041301 are reported to buzz and stall-trip in motion mode (2022101701 is fine).

Firmware for this robot: [Control System/Low Level Control](../../Control%20System/Low%20Level%20Control) and
[dropbear_control](https://github.com/robit-man/dropbear_control).
