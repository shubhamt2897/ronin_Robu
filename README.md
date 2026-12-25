<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/logo/ronin_logo_on_dark.svg">
    <img src="docs/logo/ronin_logo_on_light.svg" alt="Ronin" width="420">
  </picture>
</p>

<p align="center"><b>One modular robot that grows from a desk companion into a walking humanoid.</b><br>
3D printed, driven by low-cost serial bus servos, trained in simulation.</p>

<p align="center">
  <a href="#the-robots">Robots</a> &nbsp;·&nbsp;
  <a href="#learning-to-walk">Walking</a> &nbsp;·&nbsp;
  <a href="#try-it">Try it</a> &nbsp;·&nbsp;
  <a href="docs/bom/BOM_v0.12.3.md">Parts list</a> &nbsp;·&nbsp;
  <a href="docs/drawings/README.md">2D drawings</a> &nbsp;·&nbsp;
  <a href="docs/DESIGN.md">Design journey</a>
</p>

> **Status:** simulated, not built yet. Weights and friction are estimates.

## The robots

Every module locks onto the one below it with a twist-lock, so all robots share the same parts.

| Desk companion | Desk bimanual | Biped | Humanoid |
|:---:|:---:|:---:|:---:|
| ![Desk companion](docs/images/versions/v0.12.3/desk_companion.png) | ![Desk bimanual](docs/images/versions/v0.12.3/desk_bimanual.png) | ![Biped](docs/images/versions/v0.12.3/biped.png) | ![Humanoid](docs/images/versions/v0.12.3/humanoid.png) |
| Head on a desk dock | Head, torso and two arms on the dock | Legs and pelvis only, the first robot to train | Legs, torso, arms and head |
| 2 servos, 0.80 kg | 14 servos, 3.21 kg | 12 servos, 2.11 kg | 26 servos, 5.02 kg |

Both arms carry the same hand: a parallel jaw or an adaptive three-finger hand, on a quick-change wrist.
The biped has no chest, so its battery and electronics stay on the bench.

**Camera and display are open:** depth camera or Pi camera, round or flat display. The computer is a Jetson, other boards fit too. [Which part fits where](ronin_stacks/v0.12.1/README.md)

![Bays in the head and the chest](docs/images/versions/v0.12.1/electronics_bays.png)

**Control and power:** one program finds out which modules are plugged in and runs every robot. A Jetson is the only computer, in the chest or on the desk by USB cable. It runs from a wall supply first, the battery comes later. [Control and power](docs/control_and_power.md)

![Wiring of the whole humanoid](docs/images/versions/v0.12.3/wiring.png)

## Learning to walk

The walk is trained with reinforcement learning (trial and error in simulation) under the real torque limits of the servos.

**Biped, legs only**

[![Biped walking](learning/images/biped.gif)](learning/images/biped.mp4)

| Humanoid on flat floor | Humanoid over rough ground, steps and hills |
|:---:|:---:|
| [![Walk](learning/images/walk.gif)](learning/images/walk.mp4) | [![Terrain](learning/images/terrain.gif)](learning/images/terrain.mp4) |

| In simulation | Biped | Humanoid |
|---|---:|---:|
| Speed | up to 20 cm/s | up to 19 cm/s |
| Step length at 12 cm/s | 10.5 cm | 10.6 cm |
| Test runs without a fall | 158 of 175 | 152 of 175 |

Both handle slopes of 4 degrees, small steps of 10 mm, pushes and a weak battery. Road bumps and higher platforms are the next training stage.

Training scripts, live test window and all results: **[learning](learning/README.md)**.

## Movements and assembly

Filmed with v0.11, before the new hip and the shorter arms. The locks are the same.

| All movements | How the modules join |
|:---:|:---:|
| [![All movements](docs/images/versions/v0.11/movement_tests.gif)](docs/images/versions/v0.11/movement_tests.mp4) | [![How the modules join](docs/images/versions/v0.11/module_joints.gif)](docs/images/versions/v0.11/module_joints.mp4) |
| Head, squat, walk, hop, picking up 200 g ([video, 37 s](docs/images/versions/v0.11/movement_tests.mp4)) | Twist-locks and locking pins ([video, 25 s](docs/images/versions/v0.11/module_joints.mp4)) |

Waist, neck and desk dock all lock in the same way:

1. Lower the module turned 30 degrees.
2. Twist it until it hits the stop. It then faces forward.
3. Push the locking pin (one M3 x 25 screw) into the block at the back. An engraved arrow points to it.

![The locking pin goes into the block at the back](docs/images/versions/v0.11/locking_pin.png)

<details>
<summary><b>Close-ups</b></summary>

| Head and neck | Chest and shoulders | Back |
|:---:|:---:|:---:|
| ![Head and neck](docs/images/versions/v0.11/detail_neck.png) | ![Chest and shoulders](docs/images/versions/v0.11/detail_chest_shoulders.png) | ![Back](docs/images/versions/v0.11/detail_back.png) |
| Turns 90 degrees each way, nods 25 down and 20 up | Tapered chest, shoulder pods on bearings | Hatch with one screw, holes for switch, fuse and charge plug |

| Hip crank | Knee and ankle | Three-finger hand | Parallel jaw |
|:---:|:---:|:---:|:---:|
| ![Hip crank](docs/images/versions/v0.11/detail_hip_crank.png) | ![Knee and ankle](docs/images/versions/v0.11/detail_knee_ankle.png) | ![Three-finger hand](docs/images/versions/v0.11/detail_three_finger_hand.png) | ![Parallel jaw](docs/images/versions/v0.11/detail_parallel_jaw.png) |
| 2.1:1 crank from the same servo | STS3250 knee, two servos share the ankle | Opens 0 to 82 mm, wraps round objects | Opens 1 to 54 mm, same quick-change wrist |

</details>

## Build it

| | |
|---|---|
| [Parts list (BOM)](docs/bom/BOM_v0.12.3.md) | Printed and bought parts for each robot, with material and print settings ([spreadsheet](docs/bom/BOM_v0.12.3.csv)) |
| [2D drawings](docs/drawings/README.md) | 62 sheets with dimensions and hole tables, and a DXF of every printed part |
| [Print files](ronin_stacks/v0.12.3/meshes) | One STL per part. They are in metres, so scale them by 1000 if your slicer expects millimetres |
| [Wiring](docs/control_and_power.md) | Drawing, boards, fuses and power. Every cable [in 3D](docs/wiring_3d.html) (download, open in a browser) and as a [list](docs/wiring_v0.12.3_cables.csv) |

**Servos of the humanoid:** 22 x STS3215-C018 (12 V, 30 kg cm), 2 x STS3250 (12 V, 50 kg cm) in the knees, 2 x SCS0009 (6 V) in the neck.
Never connect the neck servos to 12 V. The USB hub with the fans (5 V) and the neck servos (6 V) each have their own regulator on the power tray.

## Try it

You need Python 3.10 or newer.

```bash
pip install -e .                       # mujoco, numpy
cd ronin_stacks
python jog.py                          # humanoid: move every joint with sliders
python jog.py biped                    # humanoid | biped | desk_bimanual | desk_companion
```

```bash
cd learning
pip install -r requirements.txt
python play.py                         # drive the trained humanoid, change the ground, push it
python play.py --robot biped           # the same with the legs only
```

If you open a scene file directly (`python -m mujoco.viewer --mjcf=...`), load keyframe 0 first (Simulation > Key > Load key).
Without it all servos go to zero and the robot falls over.

## Repository layout

| Folder | What is in it |
|---|---|
| [control](control/README.md) | One control program for all robots, tested in simulation |
| [ronin_stacks](ronin_stacks/README.md) | Robot files and print files, one folder for each version. Use **v0.12.3** |
| [learning](learning/README.md) | Training, trained walks and the live test window |
| [docs](docs) | Parts list, drawings, wiring, pictures, and the [design journey](docs/DESIGN.md) |
| [tools](tools) | Scripts that make the parts list, drawings, wiring, slideshow and logo again |
| [releases](releases) | Each version as a zip file, in the older folder layout |

## Licence

Copyright (c) 2026 Shubham Pradip Tangadpalliwar. All rights reserved. **This is not open source:** you may look, but not copy,
change, build or sell it without written permission. The full terms are in [LICENSE](LICENSE).

Parts from other projects keep their own Apache-2.0 licence, see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md):
the SO-101 arm by TheRobotStudio and collision shapes from Google DeepMind's MuJoCo Menagerie.
