# Dropbear versions

A hardware version is a set of parts that belong together: motors, brackets, printed parts, BOM and the robot models
built from them. Every hardware and simulation repository tags the same versions, and
[`dropbear.repos`](../dropbear.repos) clones the whole ecosystem at matching ones.

| | [v1](v1/README.md) | [v1.1](v1.1/README.md) | **[v2](v2/README.md)** |
|---|---|---|---|
| What it is | the 2025 CAD | the robot as built | the final actuators |
| Date | 2025 | 2024-2026 | November 2026 |
| Hip roll · hip pitch · knee | X10-S2 1:35 ×6 | not installed · CEM-60 · CEM-60 | **X8-120 · X8-120 · X10-200** |
| Hip yaw | X10 1:7 | X10 1:7 | **X8-120** |
| Ankles (2 per foot) | X8 Pro | X8 Pro | **X6-60** |
| Shoulder pitch · roll | X10 1:7 · X8 Pro | X10 1:7 · X8 Pro | **X10-200 · X8-120** |
| Upper-arm twist · elbow · wrist | X8 Pro | X8 Pro | X8 Pro · **X8-120** · X8 Pro |
| Actuated joints | 22 + 6 neck steppers | 20 powered + 6 neck | 22 + 6 neck steppers |
| Mass | 56.2 kg (CAD) | not weighed (estimated 60-65 kg) | 59.6 kg (sim, CAD + motor swaps) |
| Height | 1.86 m | 1.86 m | 1.86 m |
| Motors to buy | | | 10 X8-120, 4 X10-200, 4 X6-60 (~$12,000) |
| Status | design | on the bench | CAD and simulation done; parts to order |

How each version was decided, with the numbers and pictures, is in its folder. The engineering behind v2 is in
[dropbear_cad](https://github.com/Hyperspawn/dropbear_cad) and
[dropbear_actuators](https://github.com/Hyperspawn/dropbear_actuators).
