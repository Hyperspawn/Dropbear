# Dropbear v1: the 2025 CAD

<p align="center"><img src="../../Media/3D%20Design/Full-FrontView.jpeg" width="30%" alt="The v1 CAD, front"></p>

The original full assembly: a 1.86 m humanoid of 3D-printed parts on 20 × 20 mm aluminium extrusion, 56.2 kg in the
CAD. Its legs and arms run through linkages: four-bars at the knees and elbows, tie rods at the ankles, and a Stewart
platform for the head. That makes 27 closed kinematic loops, which no URDF can represent.

| Joint (count) | Motor |
|---|---|
| Hip roll, hip pitch, knee (6) | MyActuator RMD-X10-S2 1:35 (50 / 100 N·m) |
| Hip yaw, shoulder pitch (4) | RMD-X10 1:7 (15 / 40 N·m) |
| Ankles (4), shoulder roll, arm twist, elbow, wrist (8) | RMD-X8 Pro 1:9 (10 / 25 N·m) |
| Neck (6) | NEMA 17 steppers + lead screws |
| Hands | MG995 servo banks |

Where it is:
- the CAD: [CAD_Files](../../CAD_Files) here, and the master assembly in
  [dropbear_hardware](https://github.com/Hyperspawn/dropbear_hardware) (Fusion, STEP);
- the print files: [dropbear_printables](https://github.com/Hyperspawn/dropbear_printables);
- the simulation plant (the USD with all 27 loops): [dropbear-wbc](https://github.com/Hyperspawn/dropbear-wbc).

MyActuator no longer offers the X10-S2 1:35, so the robot was built with CEM-60s in the legs: [v1.1](../v1.1/README.md).
