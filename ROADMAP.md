# Roadmap

What comes next for Dropbear, in order. Each item says how we will know it is done. Results land in the repository
named, and a hardware version that changes is tagged across every repository at once.

## Now: v2 hardware

- [x] Pick the final actuators from recorded demand with 1 kg hands
      ([dropbear_actuators](https://github.com/Hyperspawn/dropbear_actuators)).
- [x] Fit them in the CAD: re-made brackets, finite elements, moving-parts check
      ([dropbear_cad](https://github.com/Hyperspawn/dropbear_cad)).
- [x] Body panels regenerated on v2: Mk.16 "APEX" ([dropbear_carapace](https://github.com/Hyperspawn/dropbear_carapace)).
- [ ] Order the motors; confirm the CAN versions speak one protocol on the bus.
- [ ] Machine the 7075 parts (ankle cranks, hip hubs); print the re-made brackets
      ([dropbear_printables](https://github.com/Hyperspawn/dropbear_printables)).
- [ ] A leg on the bench: measure the real torque curve, friction and command delay, so the motor twin matches the
      robot ([dropbear_sim2real](https://github.com/Hyperspawn/dropbear_sim2real)).
- [ ] Weigh the robot.

## Next: policies for v2

- [ ] Retrain the walker and the motion-library tracker on v2 with hands
      ([dropbear-wbc](https://github.com/Hyperspawn/dropbear-wbc)). Done when the push and terrain benchmark passes on
      v2 ([dropbear_testing](https://github.com/Hyperspawn/dropbear_testing)).
- [ ] Ankle roll with pinned tie-rod tops, or rod-end ball joints fitted.
- [ ] First steps on the real robot, on the crane ([dropbear_crane](https://github.com/Hyperspawn/dropbear_crane)).

## Later

- A new knee linkage: more than 47° of bend, for deep squats, jumps and stairs.
- An elbow linkage near 1:1.
- Full-body teleoperation on the real robot ([dropbear_teleop](https://github.com/Hyperspawn/dropbear_teleop)).
- Language to motion on the robot ([llm-control](https://github.com/Hyperspawn/llm-control)).
