# Dropbear v2: the final actuators (November 2026)

<p align="center"><img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_cad/main/docs/images/review/motors_new_front.jpg" width="48%" alt="Which motor is where in v2">
<img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_cad/main/docs/images/review/motors_old_front.jpg" width="48%" alt="The motors in the v1 CAD"></p>

*Left: v2, coloured by motor type. Right: the same view with the motors of the v1 CAD.*

v2 gives every leg joint and most arm joints a MyActuator V4 planetary motor, sized from what 17 recorded motions ask
of each joint with 1 kg hands. Each motor was then fitted into the CAD properly: the manufacturer's own 3D model sits
on the joint axis, every bracket it touches is re-made as a solid, every changed printed part is checked with finite
elements, and the whole robot is run through the motions looking for collisions.

## Every joint: old motor, new motor, why

| Joint (count) | v1 CAD | v1.1 robot today | **v2** | Why |
|---|---|---|---|---|
| Hip roll (2) | X10-S2 1:35 | not installed | **X8-120** | one-leg stance and kicks |
| Hip yaw (2) | X10 1:7 | X10 1:7 | **X8-120** | the X10 1:7 reaches its 40 N·m peak in the motion library once hands are on |
| Hip pitch (2) | X10-S2 1:35 | CEM-60 | **X8-120** | squats and lunges; the CEM-60 sits at its peak 4-9 % of the hardest motion |
| Knee (2) | X10-S2 1:35 | CEM-60 | **X10-200** | the most loaded leg motor; the CEM-60 is at its peak 13-16 % of the hardest motion, the X10-200 1 % |
| Ankle (4) | X8 Pro | X8 Pro | **X6-60** | the X8 Pro is over its rating just walking (1.43x on a typical clip) |
| Shoulder pitch (2) | X10 1:7 | X10 1:7 | **X10-200** | reaching forward with a 1 kg hand needs the X10 1:7's whole rating |
| Shoulder roll (2) | X8 Pro | X8 Pro | **X8-120** | raising the arm sideways with a 1 kg hand needs 1.7x the X8 Pro's rating |
| Upper-arm twist (2) | X8 Pro | X8 Pro | X8 Pro (kept) | 0.45x its rating with a 1 kg hand |
| Elbow (2) | X8 Pro | X8 Pro | **X8-120** | the 4.8x elbow linkage multiplies the load: the forearm alone needs 2.5x the X8 Pro's rating |
| Wrist roll (2) | X8 Pro | X8 Pro | X8 Pro (kept) | about 0.1x its rating |
| Neck (6) | NEMA 17 + lead screws | same | same | |

Motor data (48 V, at the output shaft):

| Motor | Rated / peak torque | Rated / no-load speed | Mass | Size Ø × L | Market price |
|---|---|---|---|---|---|
| X8-120 V4 | 43 / 120 N·m | 127 / 158 rpm | 1.40 kg | 96 × 76 mm | $645 |
| X10-200 V4.1 | 60 / 170 N·m | 74 / 80 rpm | 1.64 kg | 124 × 63.5 mm | ~$899 |
| X6-60 V4 | 20 / 60 N·m | 153 / 176 rpm | 0.82 kg | 80 × 67.5 mm | $490 |
| X8 Pro 1:9 V2 (kept) | 10 / 25 N·m | 110 / 160 rpm | 0.71 kg | 98 × 51 mm | $470 |

Replay any motor in any joint against the recorded demand:
[dropbear_actuators](https://github.com/Hyperspawn/dropbear_actuators) (`python select_motor.py --joint knee`).

## What it costs

- **To buy:** 10 × X8-120, 4 × X10-200, 4 × X6-60: about **$12,000** at public market prices
  (10 × $645, 4 × ~$899, 4 × $490).
- **To machine:** the four ankle cranks and the four hip hubs (hip roll and hip pitch), in 7075 aluminium. The printed
  shape stays the same.
- **Freed:** 4 CEM-60, 4 X10 1:7 and 8 of the 12 X8 Pros, as spares or for the hands.
- **Mass:** 59.6 kg in simulation (CAD masses plus the motor swaps), against 54.9 kg for Build B and 56.2 kg for the v1
  CAD. The real robot will be heavier.
- **Bearings:** three leg pivots go past one 608's static rating in a lunge. Use two 608s per pivot, or a 6001 / 6201,
  with metal-sleeved seats.

Per-version parts lists are in [dropbear_bom](https://github.com/Hyperspawn/dropbear_bom).

## What changed in the CAD

<p align="center"><img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_cad/main/docs/images/closeups/_sheet.jpg" width="100%" alt="Close-ups of the re-made motor mounts"></p>

*Every re-made mount: motors by type, re-made printed parts amber, re-machined aluminium gold.*

- **The elbow motor is an X8-120, not an X10-200.** The X10-200's 124 mm housing runs into the arm-twist motor and a
  steel bearing in the upper arm.
- **The shoulder-pitch X10-200 sits 15.7 mm further out, with the whole arm**, to clear the neck's stepper motors.
- **Each motor bolts into a mount ring** with its real bolt circle, counterbores and locating-pin holes, fused into the
  bracket that held the old motor. The ring is cut clear of everything that turns with the joint.
- **Ankle motor B moved 10 mm outboard** on a printed standoff. The X6-60 is 16 mm longer than the X8 Pro, and its back
  hit the 290 mm tie rod while walking. It now keeps 3.6 mm or more through all 17 motions, and the linkage changes by
  at most 0.58° of motor angle.
- **Three printed parts became machined 7075 aluminium**, same shape: the ankle cranks (up to 49 N·m over a 40 mm arm
  bends PLA far past its limit) and the hip-roll and hip-pitch hubs (they carry the whole leg).
- **The hip-pitch mount's ring was restored** where an early pass had over-cut it: 1.2x → 2.3x on the conservative
  screen, 4.2x in the worst print direction.

## Strength and motion

<p align="center"><img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_cad/main/docs/images/review/fea_margins.jpg" width="49%" alt="Safety margin of every changed part">
<img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_cad/main/docs/images/review/ankle_gap.jpg" width="49%" alt="Ankle motor B against the tie rod through 17 motions"></p>

- Every changed printed part on the left side (the lunge loads it harder) has at least 2.3x on the conservative screen
  (von Mises against PLA's 25 MPa across layers). Every part has 3x or more printed as advised. The right elbow hub
  reads 1.7x on the screen because the simulated right elbow binds: a fault in the plant, not in the design. The 7075
  parts have 2.5x or more, under the fatigue limit.
- All 630 parts through 17 motions (3,074 frames): 27 overlapping pairs, none with new or changed hardware.

The full analysis, the tools and every number: [dropbear_cad](https://github.com/Hyperspawn/dropbear_cad)
(`docs/CAD_FINAL_HARDWARE.md`, `out/cad/REPORT.md`). The body panels regenerated on v2: Mk.16 "APEX" in
[dropbear_carapace](https://github.com/Hyperspawn/dropbear_carapace).

## Known issues and open questions

- **Nothing in v2 has run on the robot yet.** Every result here is simulation or CAD.
- **Policies:** the published walkers and trackers were trained on Build B without hands; the v2 retrain with hands is
  next ([dropbear-wbc](https://github.com/Hyperspawn/dropbear-wbc)).
- **Knee range:** the knee bends at most 47°, which caps squats, jumps and stairs above about 10 cm. Only a new knee
  linkage changes this.
- **Elbow linkage:** at about 1:1, an X6-60 would do the elbow with margin. As it is, the X8-120 holds a 1 kg hand at
  0.82x its rating in the worst pose.
- **Ankle tie-rod tops are pins, not ball joints.** The simulator assumes balls; pins bind ankle roll at about ±8°.
- **To confirm with MyActuator:** the CAN (`-C`) versions of the X10-200, X8-120 and X6-60 on the same bus as the X8 Pro
  wrists.
- **Weigh the robot.** The CAD says 56.2 kg; estimates are 60-65 kg.

Sources: dropbear-wbc [docs/ACTUATORS.md](https://github.com/Hyperspawn/dropbear-wbc/blob/main/docs/ACTUATORS.md) (the
evidence behind every pick) and [dropbear_cad](https://github.com/Hyperspawn/dropbear_cad) (the CAD work).
