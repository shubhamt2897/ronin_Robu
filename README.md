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
  <a href="#wiring-and-control">Wiring</a> &nbsp;·&nbsp;
  <a href="#learning-to-walk">Walking</a> &nbsp;·&nbsp;
  <a href="#try-it">Try it</a> &nbsp;·&nbsp;
  <a href="docs/bom/BOM_v0.12.3.md">Parts list</a> &nbsp;·&nbsp;
  <a href="docs/drawings/README.md">2D drawings</a> &nbsp;·&nbsp;
  <a href="docs/DESIGN.md">Design journey</a>
</p>

> **Status:** simulated, not built yet. Weights and friction are estimates.

## The robots

Every module locks onto the one below it with a twist-lock, so all robots share the same parts.

<table>
  <tr>
    <th align="center" width="25%">Desk companion</th>
    <th align="center" width="25%">Desk bimanual</th>
    <th align="center" width="25%">Biped</th>
    <th align="center" width="25%">Humanoid</th>
  </tr>
  <tr>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/desk_companion.png" alt="Desk companion"></td>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/desk_bimanual.png" alt="Desk bimanual"></td>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/biped.png" alt="Biped"></td>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/humanoid.png" alt="Humanoid"></td>
  </tr>
  <tr>
    <td align="center" width="25%">Head on a desk dock</td>
    <td align="center" width="25%">Head, torso and two arms on the dock</td>
    <td align="center" width="25%">Legs and pelvis, the first robot to train</td>
    <td align="center" width="25%">Legs, torso, arms and head</td>
  </tr>
  <tr>
    <td align="center" width="25%">2 servos<br>0.80 kg</td>
    <td align="center" width="25%">14 servos<br>3.21 kg</td>
    <td align="center" width="25%">12 servos<br>2.11 kg</td>
    <td align="center" width="25%">26 servos<br>5.02 kg</td>
  </tr>
</table>

Both arms carry the same hand: a parallel jaw or an adaptive three-finger hand, on a quick-change wrist.

**Configurable head:** it takes a depth camera or a Pi camera, and two round displays or one flat one. [Which part fits where](ronin_stacks/v0.12.1/README.md)

<table>
  <tr>
    <th align="center" width="50%">Two round displays</th>
    <th align="center" width="50%">One flat display</th>
  </tr>
  <tr>
    <td align="center"><img src="docs/images/versions/v0.12.3/head_round_display.png" alt="Head with a depth camera and two round displays"></td>
    <td align="center"><img src="docs/images/versions/v0.12.3/head_flat_display.png" alt="Head with a depth camera and one flat display"></td>
  </tr>
</table>

## Wiring and control

![Wiring of the whole humanoid](docs/images/versions/v0.12.3/wiring.png)

- **One computer:** a Jetson, in the chest or on the desk by USB cable. The biped has no chest, so its Jetson stays on the desk.
- **One program for every robot:** it finds out which modules are plugged in.
- **Arms:** one thin cable from servo to servo, as in the SO-101, with a 3 A fuse for each arm.
- **Legs:** their own 12 V cables with a 10 A fuse for each leg. One board in the pelvis drives both legs and reads the motion sensor.
- **Power:** wall supply first, the battery comes later.

More: [control and power](docs/control_and_power.md) · [how the boards stay in sync](docs/nodes_and_sync.md) · [all 52 cables](docs/wiring_v0.12.3_cables.csv) · [3D view](docs/wiring_3d.html) (download it and open it in a browser)

## Learning to walk

The walk is trained with reinforcement learning (trial and error in simulation) under the real torque limits of the servos.

<p align="center"><b>Biped, legs only</b><br><br>
<a href="learning/images/biped.mp4"><img src="learning/images/biped.gif" alt="Biped walking" width="560"></a></p>

| Humanoid on flat floor | Humanoid over rough ground, steps and hills |
|:---:|:---:|
| [![Walk](learning/images/walk.gif)](learning/images/walk.mp4) | [![Terrain](learning/images/terrain.gif)](learning/images/terrain.mp4) |

| In simulation | Biped | Humanoid |
|---|---:|---:|
| Speed | up to 20 cm/s | up to 19 cm/s |
| Step length at 12 cm/s | 10.5 cm | 10.6 cm |
| Test runs without a fall | 158 of 175 | 152 of 175 |

Both handle slopes of 4 degrees, small steps of 10 mm, pushes and a weak battery. Road bumps and higher platforms are the next training stage.

**In progress:** [getting up from the floor](learning/getup/README.md). From hands and feet it works in simulation, from any lying pose not yet.

Training scripts, live test window and all results: **[learning](learning/README.md)**.

## Movements and assembly

| All movements | How the modules join |
|:---:|:---:|
| [![All movements](docs/images/versions/v0.12.3/movement_tests.gif)](docs/images/versions/v0.12.3/movement_tests.mp4) | [![How the modules join](docs/images/versions/v0.12.3/module_joints.gif)](docs/images/versions/v0.12.3/module_joints.mp4) |
| Head, squat, walk, picking up 200 g ([video, 30 s](docs/images/versions/v0.12.3/movement_tests.mp4)) | Lower, twist, then lock with a pin ([video, 36 s](docs/images/versions/v0.12.3/module_joints.mp4)) |

Waist, neck and desk dock all lock in the same way:

1. Lower the module turned 30 degrees.
2. Twist it by 30 degrees until it hits the stop. It then faces forward, and only now the pin fits.
3. Push the locking pin (one M3 x 25 screw) into the block at the back. An engraved arrow points to it.

<p align="center"><img src="docs/images/versions/v0.12.3/locking_pin.png" alt="The locking pin goes into the block at the back" width="480"></p>

<details>
<summary><b>Close-ups</b></summary>

<table>
  <tr>
    <th align="center" width="33%">Head and neck</th>
    <th align="center" width="33%">Chest and shoulders</th>
    <th align="center" width="33%">Back</th>
  </tr>
  <tr>
    <td align="center" width="33%"><img src="docs/images/versions/v0.12.3/detail_neck.png" alt="Head and neck"></td>
    <td align="center" width="33%"><img src="docs/images/versions/v0.12.3/detail_chest_shoulders.png" alt="Chest and shoulders"></td>
    <td align="center" width="33%"><img src="docs/images/versions/v0.12.3/detail_back.png" alt="Back"></td>
  </tr>
  <tr>
    <td align="center" width="33%">Turns 60 degrees each way, nods 25 down and 20 up</td>
    <td align="center" width="33%">Tapered chest, shoulder pods on bearings</td>
    <td align="center" width="33%">Hatch with one screw, also as a version for the wall supply</td>
  </tr>
</table>

<table>
  <tr>
    <th align="center" width="25%">Hip crank</th>
    <th align="center" width="25%">Knee and ankle</th>
    <th align="center" width="25%">Three-finger hand</th>
    <th align="center" width="25%">Parallel jaw</th>
  </tr>
  <tr>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/detail_hip_crank.png" alt="Hip crank"></td>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/detail_knee_ankle.png" alt="Knee and ankle"></td>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/detail_three_finger_hand.png" alt="Three-finger hand"></td>
    <td align="center" width="25%"><img src="docs/images/versions/v0.12.3/detail_parallel_jaw.png" alt="Parallel jaw"></td>
  </tr>
  <tr>
    <td align="center" width="25%">2.1:1 crank from the same servo</td>
    <td align="center" width="25%">STS3250 knee, two servos share the ankle</td>
    <td align="center" width="25%">Opens 0 to 82 mm, wraps round objects</td>
    <td align="center" width="25%">Opens 1 to 54 mm, same quick-change wrist</td>
  </tr>
</table>

</details>

Parts list, print files, servos and wiring: **[build notes](docs/BUILD.md)**.

## Try it

With conda:

```bash
conda env create -f environment.yml    # once
conda activate ronin
```

Or without it, with Python 3.10 or newer: `pip install -e .` and `pip install -r learning/requirements.txt`.

```bash
cd ronin_stacks
python jog.py                          # humanoid: move every joint with sliders
python jog.py biped                    # humanoid | biped | desk_bimanual | desk_companion
```

```bash
cd learning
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
| [learning](learning/README.md) | Training with a planned walk, the trained walks and the live test window |
| [learning/learning_v2](learning/learning_v2/README.md) | Training from rewards alone, in four stages. Biped and humanoid are pretrained for the first one |
| [learning/getup](learning/getup/README.md) | Getting up from the floor, in progress |
| [docs](docs) | Parts list, drawings, wiring, pictures, and the [design journey](docs/DESIGN.md) |
| [tools](tools) | Scripts that make the parts list, drawings, wiring, films, slideshow and logo again |
| [releases](releases) | Versions v0.8 to v0.11 as zip files, in the older folder layout |

## Licence

Copyright (c) 2026 Shubham Pradip Tangadpalliwar. All rights reserved. **This is not open source:** you may look, but not copy,
change, build or sell it without written permission. The full terms are in [LICENSE](LICENSE).

Parts from other projects keep their own Apache-2.0 licence, see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md):
the SO-101 arm by TheRobotStudio and collision shapes from Google DeepMind's MuJoCo Menagerie.
