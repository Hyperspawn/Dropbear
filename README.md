<p align="center">
  <img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_carapace/main/docs/images/mk16_hero.jpg" alt="Dropbear v2 wearing the Mk.16 APEX body panels" height="520">
  <img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_cad/main/docs/images/review/motors_new_front.jpg" alt="Which motor is where in Dropbear v2" height="520">
</p>

# Dropbear

### An open, 3D-printed humanoid. v2: final actuators, Nov 2026.

[![code: PolyForm Noncommercial](https://img.shields.io/badge/code-PolyForm%20Noncommercial%201.0-1f6feb)](LICENSE) [![assets: CC BY-NC-SA 4.0](https://img.shields.io/badge/assets-CC%20BY--NC--SA%204.0-8250df)](LICENSE-ASSETS)

Dropbear is a full-size humanoid robotics project by [Hyperspawn](https://hyperspawn.org) and [Pointblank](https://www.pointblankllc.com/). Mechanical designs, printable parts, robot models, and control research give you places to start across the whole robot—from a single assembly on your workbench to locomotion experiments in simulation.

The aim is to make building and using a humanoid feel approachable: find the parts, see how they fit, try a movement, understand what happened, and keep improving it. The [platform](https://hyperspawn.org/platform) brings the build and robot tools into one place.

**[Open the platform →](https://hyperspawn.org/platform)** · [Try the simulator](https://hyperspawn.org/sim) · [Explore the hardware](https://github.com/Hyperspawn/dropbear_hardware) · [Join the community](https://hyperspawn.org/community)

## Dropbear v2

v2 gives every leg joint and most arm joints a MyActuator V4 motor (10 X8-120, 4 X10-200, 4 X6-60), sized from what
17 recorded motions ask of each joint with 1 kg hands. Each motor sits in the CAD as the manufacturer's own model, with
every bracket it touches re-made and checked with finite elements, and the whole robot run through the motions for
collisions. Nothing in v2 has run on the robot yet: the results are CAD and simulation.

<p align="center">
  <img src="https://raw.githubusercontent.com/Hyperspawn/dropbear_cad/main/docs/images/closeups/_sheet.jpg" alt="Close-ups of the re-made motor mounts" width="100%">
</p>

| | v1 (2025 CAD) | v1.1 (robot today) | **v2** |
|---|---|---|---|
| Hip roll · hip pitch · knee | X10-S2 1:35 | not installed · CEM-60 · CEM-60 | **X8-120 · X8-120 · X10-200** |
| Hip yaw · ankles | X10 1:7 · X8 Pro | X10 1:7 · X8 Pro | **X8-120 · X6-60** |
| Shoulder pitch · roll · elbow | X10 1:7 · X8 Pro · X8 Pro | same | **X10-200 · X8-120 · X8-120** |
| Mass | 56.2 kg (CAD) | not weighed | 59.6 kg (sim) |

Every joint, old motor to new, with the reason, the numbers, the cost and the known issues:
**[versions/v2](versions/v2/README.md)** · [all versions](versions/README.md) · [roadmap](ROADMAP.md).

| Build it | Simulate it | Train it | Control it | Watch it |
|---|---|---|---|---|
| [dropbear_hardware](https://github.com/Hyperspawn/dropbear_hardware): CAD, [printables](https://github.com/Hyperspawn/dropbear_printables), [BOM](https://github.com/Hyperspawn/dropbear_bom), [the v2 engineering](https://github.com/Hyperspawn/dropbear_cad) | [dropbear_sim](https://github.com/Hyperspawn/dropbear_sim): Isaac, MuJoCo, Gazebo, RViz, URDF | [dropbear-wbc](https://github.com/Hyperspawn/dropbear-wbc): whole-body control, trained policies, [motions](https://github.com/Hyperspawn/dropbear_motions) | [myactuator-can](https://github.com/Hyperspawn/myactuator-can): motors, [firmware](https://github.com/Hyperspawn/dropbear_firmware), [teleop](https://github.com/Hyperspawn/dropbear_teleop) | [dropbear_media](https://github.com/Hyperspawn/dropbear_media): renders, films, [body panels](https://github.com/Hyperspawn/dropbear_carapace) |

Clone everything at matching versions: `pip install vcstool && vcs import < dropbear.repos`.

## Start with something you can do today

| I want to… | Start here | First step |
|---|---|---|
| Explore Dropbear | [Browser simulator](https://hyperspawn.org/sim) | Open the scene and explore the robot before setting up a development environment. |
| Build my own | [Build platform](https://hyperspawn.org/platform) | Open the Workshop, choose an assembly, and review its parts and prints. |
| Print a part or assemble a limb | [Printable parts](https://github.com/Hyperspawn/dropbear_printables) | Choose a subassembly and open its prepared `.3mf` plates or individual STL files. |
| Work on walking | [Locomotion](https://github.com/Hyperspawn/dropbear-locomotion) | Follow the setup guide, load a published checkpoint, and use the interactive viewer. |
| Observe connected controllers | [dropbear_control](https://github.com/robit-man/dropbear_control) | Run the local dashboard, open `/?live=1`, and use the Devices view for receive-only leg state and firmware diagnostics. |
| Change the mechanical design | [Hardware](https://github.com/Hyperspawn/dropbear_hardware) | Open the full assembly or a component in CAD. |

You can begin with a head, an arm, or a simulated robot. Each is a useful project in its own right.

## Connected robot control and firmware

Use [`robit-man/dropbear_control`](https://github.com/robit-man/dropbear_control) for the browser digital twin, live USB leg observation, raw serial diagnostics, controller health, and guarded firmware compilation/upload. Its physical command channel remains locked behind staged acknowledgements; live observation starts as receive-only.

```bash
git clone https://github.com/robit-man/dropbear_control.git
cd dropbear_control
python3 web/serve.py 8000
```

Open <http://localhost:8000/?live=1&renderer=swiftshader>. Select **Connected ESP32 devices** to inspect both leg streams, compile a trusted firmware source, or review an upload before its physical safety interlock is released.

The controller sources live in [`Control System/Low Level Control`](https://github.com/Hyperspawn/Dropbear/tree/main/Control%20System/Low%20Level%20Control):

| Firmware | Use |
|---|---|
| [`firmware_full_libs_neck.ino`](https://github.com/Hyperspawn/Dropbear/blob/main/Control%20System/Low%20Level%20Control/firmware_full_libs_neck.ino) | Recommended universal Behemoth image. One build supports left leg, right leg, center IMU, or head/neck roles, exposes the role-named captive portal, boots leg output stopped, and guards web motion with an expiring three-stage interlock. |
| [`esp32_devkitc_v4_hybrid.ino`](https://github.com/Hyperspawn/Dropbear/blob/main/Control%20System/Low%20Level%20Control/esp32_devkitc_v4_hybrid.ino) | Hybrid leg controller retained for existing PWM/CAN deployments. |
| [`esp32_devkit_v1_observation_safe.ino`](https://github.com/Hyperspawn/Dropbear/blob/main/Control%20System/Low%20Level%20Control/esp32_devkit_v1_observation_safe.ino) | Observation-only migration image. Motion commands stay disabled while five AS5600 and six motor-native CAN angles are reported. |
| [`esp32_devkit_v1.ino`](https://github.com/Hyperspawn/Dropbear/blob/main/Control%20System/Low%20Level%20Control/esp32_devkit_v1.ino) | Legacy/development leg controller. Keep it for compatibility and comparison; use Behemoth for new universal deployments. |

Read the [low-level firmware guide](https://github.com/Hyperspawn/Dropbear/blob/main/Control%20System/Low%20Level%20Control/README.md) and [Behemoth role/commissioning guide](https://github.com/Hyperspawn/Dropbear/blob/main/Control%20System/Low%20Level%20Control/BEHEMOTH.md) before selecting an image. The tracked [`partitions.csv`](https://github.com/Hyperspawn/Dropbear/blob/main/Control%20System/Low%20Level%20Control/partitions.csv) gives the application 2.5 MiB while retaining the Arduino default SPIFFS settings region at `0x290000`. The `dropbear_control` uploader reads the connected ESP32 partition table first and refuses a mismatched layout.

## From files to a robot on your workbench

The design is split into subassemblies so you can inspect, print, assemble, and revise one part at a time. The hardware repository includes full-robot STEP and Fusion archives, alongside separate arms, legs, head, pelvis, and torso designs. The print repository organizes parts and plates by assembly.

<p align="center">
  <a href="https://github.com/Hyperspawn/dropbear_hardware">
    <img src="https://media.githubusercontent.com/media/Hyperspawn/dropbear_hardware/main/Images/Right%20Arm.png" alt="CAD render of the Dropbear right arm assembly" width="280">
    <img src="https://media.githubusercontent.com/media/Hyperspawn/dropbear_hardware/main/Images/Right%20Leg.png" alt="CAD render of the Dropbear right leg assembly" width="280">
  </a>
</p>

*Right arm and right leg CAD renders from the hardware repository.*

1. **Choose your assembly.** Use the [Workshop](https://hyperspawn.org/platform/build) and [CAD files](https://github.com/Hyperspawn/dropbear_hardware) to understand the parts and how they connect.
2. **Plan the parts and prints.** Review the [bill of materials](https://github.com/Hyperspawn/dropbear_bom/blob/main/bom.md), then select the matching [print files and settings](https://github.com/Hyperspawn/dropbear_printables). You can print them yourself or use a print service.
3. **Assemble and document.** Follow the relevant [assembly documentation](https://github.com/Hyperspawn/dropbear_docs/tree/main/docs/03-assembly). Keep track of the design revision, substitutions, and anything the next builder should know.
4. **Bring up one subsystem at a time.** Review the [current low-level control source](https://github.com/Hyperspawn/Dropbear/tree/main/Control%20System/Low%20Level%20Control) and use [dropbear_control](https://github.com/robit-man/dropbear_control) for versioned observation, health, compile, and guarded upload. Establish wiring, joint directions, limits, and calibration before attempting coordinated motion.

Build files, documentation, and control software are evolving at different speeds. Match revisions across them before ordering parts or powering an assembly. Use the BOM to develop a budget for your chosen configuration and local suppliers.

## Walking you can inspect and reproduce

The [Dropbear locomotion project](https://github.com/Hyperspawn/dropbear-locomotion) publishes an Isaac Lab training environment, robot USD, policy checkpoints, evaluation reports, and an interactive viewer. You can load a policy, steer a simulated Dropbear, inspect its motion, and continue training.

[![Dropbear locomotion training shown in the interactive viewer](https://raw.githubusercontent.com/Hyperspawn/dropbear-locomotion/main/media/dropbear_train_live_domain_randomization.png)](https://github.com/Hyperspawn/dropbear-locomotion)

*Isaac Lab simulation, with a training environment mirrored into the live viewer.*

The published **v0.1.0 flat-ground policy completed 128 simulation trials with zero falls**: 32 each for forward, backward, left, and right commands. Each trial ran for 20 seconds on a plane, with pushes disabled and a commanded speed of 0.20 m/s. Backward and lateral speed tracking remain areas for improvement. [Read the evaluation results](https://github.com/Hyperspawn/dropbear-locomotion/blob/main/evaluation/cardinal_0.20_strict_128.json).

The **v0.2.0 terrain checkpoint is experimental**, adding terrain observations and low-obstacle training. These are simulation releases; physical walking and robustness require separate validation.

**[Run the locomotion quick start →](https://github.com/Hyperspawn/dropbear-locomotion#quick-start)**

## Find the part of the project you need

This repository is the project’s front door and contains the original hardware, software, and media. More focused work lives in the repositories below.

| Area | Repository | What you will find |
|---|---|---|
| Mechanical design | [dropbear_hardware](https://github.com/Hyperspawn/dropbear_hardware) | Full assembly CAD and mechanical subassemblies. |
| 3D printing | [dropbear_printables](https://github.com/Hyperspawn/dropbear_printables) | Prepared print plates, individual parts, and print guidance. |
| Parts and sourcing | [dropbear_bom](https://github.com/Hyperspawn/dropbear_bom) | Purchased components and assembly-level cost estimates. |
| Build documentation | [dropbear_docs](https://github.com/Hyperspawn/dropbear_docs) | Assembly guides and sections for electronics, calibration, testing, and operation. |
| Robot descriptions | [dropbear_urdf](https://github.com/Hyperspawn/dropbear_urdf) · [dropbear_mjcf](https://github.com/Hyperspawn/dropbear_mjcf) | Robot models and meshes for visualization and simulation. |
| Simulation workspace | [dropbear_sim](https://github.com/Hyperspawn/dropbear_sim) | Links and submodules for the simulation projects. |
| Locomotion research | [dropbear-locomotion](https://github.com/Hyperspawn/dropbear-locomotion) | Training, published policies, live viewing, and evaluations. |
| Embedded control | [Current low-level control](https://github.com/Hyperspawn/Dropbear/tree/main/Control%20System/Low%20Level%20Control) · [dropbear_control](https://github.com/robit-man/dropbear_control) | Versioned ESP32/CAN firmware plus the connected-robot dashboard, diagnostics, compile, and guarded upload workflow. |
| Motor tools | [myactuator-can](https://github.com/Hyperspawn/myactuator-can) | MyActuator driver and diagnostics work. |

<details><summary><b>Every Dropbear repository</b></summary>

**Dropbear**: The robot, its versions and where to start.

| Repo | What it is |
|---|---|
| [Dropbear](https://github.com/Hyperspawn/Dropbear) | An open, 3D-printed humanoid robot, from CAD to trained policies. |
| [dropbear_docs](https://github.com/Hyperspawn/dropbear_docs) | The Dropbear build guide and lab notebook: every part, every step, every version. |

**Hardware**: CAD, printed parts, BOM, electronics and firmware.

| Repo | What it is |
|---|---|
| [dropbear_hardware](https://github.com/Hyperspawn/dropbear_hardware) | Dropbear's master CAD: the full assembly and every subassembly, v2 in front, v1 behind. |
| [dropbear_cad](https://github.com/Hyperspawn/dropbear_cad) | The engineering pipeline behind Dropbear v2: fit any actuator, re-make its brackets, check strength and motion. |
| [dropbear_carapace](https://github.com/Hyperspawn/dropbear_carapace) | Generative body panels for Dropbear: four design languages, sixteen versions. |
| [dropbear_printables](https://github.com/Hyperspawn/dropbear_printables) | Every 3D-printed part of Dropbear, as STL and print plates, with print settings. |
| [dropbear_bom](https://github.com/Hyperspawn/dropbear_bom) | Bill of materials for each Dropbear version, with cost and sourcing. |
| [dropbear_electronics](https://github.com/Hyperspawn/dropbear_electronics) | Dropbear's power and communication: 48 V supply, battery, distribution, CAN buses and IDs. |
| [dropbear_firmware](https://github.com/Hyperspawn/dropbear_firmware) | Firmware for Dropbear's motor control boards: ESP32 CAN bridge and motor utilities. |
| [Dropbear-Neck-Assembly](https://github.com/Hyperspawn/Dropbear-Neck-Assembly) | Dropbear's six-axis Stewart-platform neck and head. |
| [dropbear-feet](https://github.com/Hyperspawn/dropbear-feet) | Dropbear's feet, with pressure sensing. |

**Actuators**: The motors: drivers, selection, benches.

| Repo | What it is |
|---|---|
| [myactuator-can](https://github.com/Hyperspawn/myactuator-can) | Drop-in driver and diagnostics toolkit for the MyActuator motors in Dropbear. |
| [dropbear_actuators](https://github.com/Hyperspawn/dropbear_actuators) | Which motor goes in which joint of Dropbear, and why: datasheets, models, recorded demand. |
| [actuator-testbench](https://github.com/Hyperspawn/actuator-testbench) | Bench tests for Dropbear's actuators: endurance, load and torque curves. |

**Simulation**: Robot models for Isaac Lab, MuJoCo, Gazebo, RViz and ROS 2.

| Repo | What it is |
|---|---|
| [dropbear_sim](https://github.com/Hyperspawn/dropbear_sim) | Every Dropbear simulation in one place: pick your simulator. |
| [dropbear_urdf](https://github.com/Hyperspawn/dropbear_urdf) | Dropbear robot descriptions (URDF) for every hardware version. |
| [dropbear_mjcf](https://github.com/Hyperspawn/dropbear_mjcf) | Dropbear in MuJoCo: models with datasheet motors, scenes and demos. |
| [dropbear_rviz](https://github.com/Hyperspawn/dropbear_rviz) | Dropbear in RViz: the robot model with joint sliders. |
| [dropbear_gazebo](https://github.com/Hyperspawn/dropbear_gazebo) | Dropbear in Gazebo with ros2_control. |
| [dropbear_ros](https://github.com/Hyperspawn/dropbear_ros) | The ROS 2 workspace for Dropbear: messages, hardware interface, control, safety. |
| [hyperspawn_isaacstack](https://github.com/Hyperspawn/hyperspawn_isaacstack) | The 2025 Isaac Sim stack for Dropbear. |
| [dropbear_isaac](https://github.com/Hyperspawn/dropbear_isaac) | Dropbear v1 training in Isaac Sim and Isaac Lab (2025). |
| [dropbear_rl](https://github.com/Hyperspawn/dropbear_rl) | Dropbear v1 reinforcement-learning experiments (2025). |

**Learning and control**: Training, policies, teleop and the control stack.

| Repo | What it is |
|---|---|
| [dropbear-wbc](https://github.com/Hyperspawn/dropbear-wbc) | Whole-body control for Dropbear: simulation, training and trained policies. |
| [dropbear_motions](https://github.com/Hyperspawn/dropbear_motions) | Dropbear's motion library and the tools that retarget human motion onto it. |
| [dropbear-locomotion](https://github.com/Hyperspawn/dropbear-locomotion) | COM-guided Dropbear locomotion in Isaac Lab. |
| [dropbear-research](https://github.com/Hyperspawn/dropbear-research) | Dropbear locomotion research: checkpoints, evaluation and reward design. |
| [dropbear_control](https://github.com/Hyperspawn/dropbear_control) | Dropbear's control stack: motor library, contracts, GR00T, Isaac Lab and Newton bridges. |
| [dropbear_teleop](https://github.com/Hyperspawn/dropbear_teleop) | Full-body teleoperation of Dropbear from a Meta Quest. |
| [dropbear_sim2real](https://github.com/Hyperspawn/dropbear_sim2real) | Dropbear's digital twin: motor models, calibration and every sim-to-real finding. |
| [dropbear_testing](https://github.com/Hyperspawn/dropbear_testing) | Benchmarks for Dropbear policies and builds: pushes, terrain, loads, motion fidelity. |
| [llm-control](https://github.com/Hyperspawn/llm-control) | Language to motion for Dropbear: type a sentence, the robot moves. |

**Media and lab**: 3D models, renders, films and lab equipment.

| Repo | What it is |
|---|---|
| [dropbear_crane](https://github.com/Hyperspawn/dropbear_crane) | A 200 kg rolling gantry that hangs Dropbear at chest height for testing. |
| [dropbear_media](https://github.com/Hyperspawn/dropbear_media) | The Dropbear press kit: renders, logos, films and review boards. |
| [dropbear_blender](https://github.com/Hyperspawn/dropbear_blender) | Dropbear's rigged 3D model, scenes and render scripts. |

</details>

[Browse all Hyperspawn repositories →](https://github.com/orgs/Hyperspawn/repositories)

## What we are working toward

We want a humanoid that people can understand well enough to repair, adapt, teach, and put to use. That means connecting the practical details—parts, wiring, calibration, and control—with simulation, teleoperation, and learned behavior.

The next steps include more complete build guidance, better locomotion across terrain, and bringing control and learning workflows onto physical hardware. Teleoperation and language-driven behavior are development directions; their integration into a dependable whole-robot system is ongoing.

The useful unit of progress is something another person can try: a better joint, a clearer assembly step, a reproducible policy, or a physical test with enough detail to repeat it.

## Build with us

Share a build photo, improve a part, reproduce an experiment, or fix the instruction that slowed you down. Small improvements travel a long way when the next person builds from the same files.

- **Building hardware?** Include the assembly revision, material, print settings, and photos of the fit or failure.
- **Working on software or policies?** Include the environment, configuration, and results; say whether the test ran in simulation or on hardware.
- **Improving documentation?** Show the missing step, the corrected part, or the explanation you wish you had.

Open an issue or pull request in the relevant repository. For general project questions, use [Dropbear issues](https://github.com/Hyperspawn/Dropbear/issues) or the [community](https://hyperspawn.org/community). The documentation project also has [contribution guidelines](https://github.com/Hyperspawn/dropbear_docs/blob/main/CONTRIBUTING.md).

## Credits and licensing

Dropbear is developed by **Hyperspawn and Pointblank**, with contributions from builders and researchers across the project. Locomotion training lineage and contributor credits are documented in the [locomotion repository](https://github.com/Hyperspawn/dropbear-locomotion#training-lineage-and-credits).

Code: [PolyForm Noncommercial 1.0.0](LICENSE). Everything else (CAD, models, docs, images, video, data): [CC BY-NC-SA 4.0](LICENSE-ASSETS). Noncommercial use, sharing and remixing are welcome; commercial use needs a license from [Hyperspawn](https://hyperspawn.co) (priyanshu@hyperspawn.co). "Dropbear" and "Hyperspawn" are trademarks: see [TRADEMARKS.md](TRADEMARKS.md). Files published here before 2026-11-30 keep the terms they were published under, the noncommercial [Hyperspawn License](LICENSE-2024). Contributors: [CONTRIBUTORS.md](CONTRIBUTORS.md).

---

[Start a build](https://hyperspawn.org/platform) · [Try the simulator](https://hyperspawn.org/sim) · [Meet the community](https://hyperspawn.org/community)
