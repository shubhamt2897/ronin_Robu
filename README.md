# Ronin: a modular, stackable robot

Ronin is one robot that you build up in stages. Every module locks onto the one below it through a
twist-lock, so the same parts grow from a desk companion into a full humanoid. **Newest version: v0.11.**

> Copyright (c) 2026 Shubham Pradip Tangadpalliwar. All rights reserved. This is not open source: you may look, but not copy, change, build or sell it without written permission. See [LICENSE](LICENSE).

| Desk companion | Desk bimanual | Humanoid |
|:---:|:---:|:---:|
| ![Desk companion](docs/images/versions/v0.11/desk_companion.png) | ![Desk bimanual](docs/images/versions/v0.11/desk_bimanual.png) | ![Humanoid](docs/images/versions/v0.11/humanoid.png) |
| Robu head on the dock | + torso and two arms | legs + torso + arms + Robu |

## Videos

Both videos show v0.11, simulated in MuJoCo without balance control. Click one to open the full-quality file.

**1. All movements:** head, squat, walk from the side and the front, hop, and picking up 200 g.

[![All movements](docs/images/versions/v0.11/movement_tests.gif)](docs/images/versions/v0.11/movement_tests.mp4)

[Open the full video: movement_tests.mp4 (37 s)](docs/images/versions/v0.11/movement_tests.mp4)

**2. How the modules join**, and where every locking pin goes.

[![How the modules join](docs/images/versions/v0.11/module_joints.gif)](docs/images/versions/v0.11/module_joints.mp4)

[Open the full video: module_joints.mp4 (25 s)](docs/images/versions/v0.11/module_joints.mp4)

## Learning to walk

Ronin v0.11 trained with reinforcement learning, with the real torque limits of the servos. In simulation it walks at up to
14 cm/s on flat floor, slopes of 4 degrees, rough ground and small steps, and stays up in 146 of 155 test runs.
Training, live test window and results: [learning](learning/README.md).

| Flat floor | Small steps |
|:---:|:---:|
| [![Trained walk](learning/images/walk.gif)](learning/images/walk.mp4) | [![Small steps](learning/images/terrain.gif)](learning/images/walk.mp4) |

## Close-ups

| Head and neck | Chest and shoulders | Back |
|:---:|:---:|:---:|
| ![Head and neck](docs/images/versions/v0.11/detail_neck.png) | ![Chest and shoulders](docs/images/versions/v0.11/detail_chest_shoulders.png) | ![Back](docs/images/versions/v0.11/detail_back.png) |
| Turns 90 degrees each way, nods 25 down and 20 up | Tapered chest, shoulder pods on bearings | Hatch with one screw, holes for switch, fuse and charge plug |

| Hip crank | Knee and ankle | Three-finger hand | Parallel jaw |
|:---:|:---:|:---:|:---:|
| ![Hip crank](docs/images/versions/v0.11/detail_hip_crank.png) | ![Knee and ankle](docs/images/versions/v0.11/detail_knee_ankle.png) | ![Three-finger hand](docs/images/versions/v0.11/detail_three_finger_hand.png) | ![Parallel jaw](docs/images/versions/v0.11/detail_parallel_jaw.png) |
| 2.1:1 crank from the same servo | STS3250 knee, two servos share the ankle | Opens 0 to 82 mm, wraps round objects | Opens 1 to 54 mm, same quick-change wrist |

## How the modules join

Waist, neck and desk dock all lock in the same way.

1. Lower the module turned 30 degrees.
2. Twist it until it hits the stop. It then faces forward.
3. Push the locking pin (one M3 x 25 screw) into the block at the back. An engraved arrow points to it.

![The locking pin goes into the block at the back](docs/images/versions/v0.11/locking_pin.png)

## Project vision

- **One robot, three versions.** Robu, the companion head, sits on a desk dock. Add a torso with two arms
  and it becomes a bimanual desk assistant. Put it on legs and it becomes a full humanoid.
  Every stage reuses the modules of the stage before it.
- **Built from open, affordable hardware.** Every limb is an open-source SO-101 arm (TheRobotStudio,
  as used by LeRobot) driven by STS3215 servos. Legs are SO-101 arms with an ankle housing and a foot
  in place of the gripper. All custom parts are 3D printed.
- **Sim first.** Every stack ships as MJCF and URDF with realistic masses, servo models and
  whole-body collision. Behaviours, such as walking for the humanoid and manipulation for
  the bimanual stack, can be trained in simulation (MuJoCo / mjlab) before they run on the real robot.

> The vision above was drafted from the contents of this repo. Edit it to match your own wording and goals.

## What is new in v0.11

- Waist, neck and dock have the same locking pin at the back, with an arrow and an end stop.
- A proper walk: 550 mm in 7 s with 12 steps. The sideways sway drops from about 90 mm to 38 mm. The legs did not change, only the motion.
- In simulation the walk also survives 35 % weaker servos, half the floor grip, a 10 N push for 0.1 s and joint errors of 1 degree. It falls with errors of 2 degrees.
- The knee servos run about 1.2 times and the hip pitch servos about 1.3 times their rated load in a normal walk, so keep walks short.
- Same hand on both arms: use the `_jaw_scene.xml` or `_three_finger_scene.xml` robot files in `ronin_stacks`.
- Parts to print again: [notes](ronin_stacks/meshes/v0.11/VERSION.md)

## What was new in v0.10

- The head sits 25 mm lower and can now nod: 25 degrees down, 20 degrees up, and still 90 degrees left and right.
- Two bus servos with position feedback replace the 9 g neck servo and its gears.
- Lower inner shoulders on the chest and slanted lower sides on the head, so nothing touches over the whole range.
- Part list and neck assembly steps: [notes](ronin_stacks/meshes/v0.10/VERSION.md)

## What was new in v0.9.1

- The waist and neck screws can now be fitted. In v0.9 they were blocked.
- Lighter print settings for the hip yaw links and shoulder pods.
- Three versions instead of four. The biped is no longer a separate build.

Simulated movement, with no balance control ([video](docs/images/versions/v0.9.1/movement_tests.mp4)):

| Movement | Result |
|---|---|
| Squat 100 mm | stays up |
| Walk forward 210 mm in 12 s | stays up. Falls when stepping faster |
| Pick up, move and put down 200 g | works, also with 200 g in the other hand |
| Hop | about 13 mm at full servo strength, 5 mm at 90 %. Not usable with the 20 A converter |

## What was new in v0.9

- Hip crank, STS3250 knees, shoulder pods on bearings and a new chest with a rear hatch
- Adaptive three-finger hand and parallel jaw on the same quick-change wrist
- Cable list, plug pockets and a 12 V converter

### Simulated in MuJoCo

Humanoid, no balance control. Weights and friction are estimates, and nothing has been built yet.

| Test | v0.8 | v0.9 |
|---|---|---|
| Stand, squat 60 mm | stays up | stays up |
| Squat 100 mm | knee range too small | stays up |
| Stand on one foot, 2 s | stays up | stays up |
| Step in place, 4 s per two steps | stays up | stays up |
| Step in place, 2.8 s per two steps | falls | falls |

The v0.9 biped stands and squats 60 mm. It cannot yet reach a balanced one-foot pose, so it cannot step.

### Main bought parts (humanoid)

| Part | Quantity | Used for |
|---|---:|---|
| Feetech STS3215-C018, 12 V, 30 kg cm (not the 7.4 V C001) | 22 | all other joints and both hands |
| Feetech STS3250, 12 V, 50 kg cm | 2 | knees |
| Feetech SCS0009, 6 V, 2.3 kg cm (or Waveshare SC09) | 2 | neck: turn and tilt. Never connect them to 12 V |
| Bearing 6806-2RS, 30 x 42 x 7 mm | 5 | hips, shoulders, neck |
| Flanged bearing F694ZZ with M4 x 12 screw | 12 | ankles, hip roll |
| Bearing 693ZZ with M3 screw | 5 | hip crank links (M3 x 18), head tilt (M3 x 12) |
| M3 rod with two ball rod ends, 133 and 81.8 mm between centres | 2 + 2 | ankles |
| M3 x 25 screw | 2 | locking pins, waist and neck (the dock needs 1) |
| Extension spring, 1.1 N/mm, 40 mm free | 2 | shoulders |
| DC-DC converter, 9 to 13 V in, 12 V 20 A out | 1 | a full 3S pack (12.6 V) is above the 12 V limit of the STS3250 |
| 3S battery, Raspberry Pi 5, bus hub, ESP32, camera, round displays | 1 each | electronics |

Case screws differ: 2.0 mm self-tapping for the STS3215, M2 machine screws for the STS3250.
Cable list: [docs/wiring_v0.10.md](docs/wiring_v0.10.md). The Pi (5 V) and the neck servos (6 V) still need their own supplies, which have no place in the model yet.

## Design versions

Each design version has its own folder of parts in `ronin_stacks/meshes/`. Older versions are never overwritten.

| Version | Desk companion | Desk bimanual | Biped | Humanoid |
|:---:|:---:|:---:|:---:|:---:|
| **v0.11** | ![](docs/images/versions/v0.11/desk_companion.png) | ![](docs/images/versions/v0.11/desk_bimanual.png) | dropped | ![](docs/images/versions/v0.11/humanoid.png) |
| **v0.10** | ![](docs/images/versions/v0.10/desk_companion.png) | ![](docs/images/versions/v0.10/desk_bimanual.png) | dropped | ![](docs/images/versions/v0.10/humanoid.png) |
| **v0.9.1** | ![](docs/images/versions/v0.9.1/desk_companion.png) | ![](docs/images/versions/v0.9.1/desk_bimanual.png) | dropped | ![](docs/images/versions/v0.9.1/humanoid.png) |
| **v0.9** | ![](docs/images/versions/v0.9/desk_companion.png) | ![](docs/images/versions/v0.9/desk_bimanual.png) | ![](docs/images/versions/v0.9/biped.png) | ![](docs/images/versions/v0.9/humanoid.png) |
| **v0.8** | ![](docs/images/versions/v0.8/desk_companion.png) | ![](docs/images/versions/v0.8/desk_bimanual.png) | ![](docs/images/versions/v0.8/biped.png) | ![](docs/images/versions/v0.8/humanoid.png) |
| **v0.7.3r** (original) | ![](docs/images/desk_companion.png) | ![](docs/images/desk_bimanual.png) | ![](docs/images/biped.png) | ![](docs/images/humanoid.png) |

| Version | Parts | MuJoCo files | What changed |
|---|---|---|---|
| v0.11 | `meshes/v0.11/` | `ronin_<stack>_v0.11_scene.xml` | Same locking pin on every joint, stop on the dock ([notes](ronin_stacks/meshes/v0.11/VERSION.md)) |
| v0.10 | `meshes/v0.10/` | `ronin_<stack>_v0.10_scene.xml` | Shorter neck, head can nod, two bus servos in the neck ([notes](ronin_stacks/meshes/v0.10/VERSION.md)) |
| v0.9.1 | `meshes/v0.9.1/` | `ronin_<stack>_v0.9.1_scene.xml` | Waist and neck screws can be fitted, twist stops, lighter hip links and pods ([notes](ronin_stacks/meshes/v0.9.1/VERSION.md)) |
| v0.9 | `meshes/v0.9/` | `ronin_<stack>_v0.9_scene.xml` | Hip crank, STS3250 knees, new chest, shoulders and neck, adaptive hand, wiring and power ([notes](ronin_stacks/meshes/v0.9/VERSION.md)) |
| v0.8 | `meshes/v0.8/` | `ronin_<stack>_v0.8_scene.xml` | Hip yaw joint, narrower hips, two servos per ankle, knee and shoulder springs, new feet, quick-change hands ([notes](ronin_stacks/meshes/v0.8/VERSION.md)) |
| v0.7.3r | `meshes/*.stl` | `ronin_<stack>_scene.xml` | Original |

Open a version from inside `ronin_stacks/`, then load keyframe 0 (Simulation > Key > Load key):

```bash
python -m mujoco.viewer --mjcf=ronin_humanoid_v0.11_scene.xml
```

## Repository layout

```
ronin_stacks_urdf_mjcf/
├── README.md                      <- this file
├── LICENSE                        <- all rights reserved
├── THIRD_PARTY_NOTICES.md         <- parts from other projects (Apache-2.0)
├── pyproject.toml                 <- Python environment (dependencies)
├── docs/images/                   <- pictures used in this README
└── ronin_stacks/
    ├── ronin_<stack>.xml          original MJCF (only the soles collide)
    ├── ronin_<stack>.urdf         original URDF (full meshes as collision)
    ├── ronin_<stack>_scene.xml    MJCF with whole-body collision  <- use this for simulation
    ├── ronin_<stack>_collision.urdf  URDF with the same primitive collision shapes
    ├── mjlab/ronin_<stack>.xml    robot-only MJCF for mjlab (no floor, actuators or keyframes)
    ├── meshes/                    STL meshes (metres)
    ├── jog.py                     open a stack in the MuJoCo viewer to jog its joints
    ├── build_collision.py         regenerate the *_scene.xml, mjlab/ and *_collision.urdf files
    ├── render_images.py           regenerate docs/images
    ├── stack_builder.py           original CAD -> URDF/MJCF generator (needs the CAD sources)
    └── README.md                  module frames, twist-locks and conventions
```

`<stack>` is one of `humanoid`, `biped`, `desk_bimanual` or `desk_companion`.

## Setup

You need Python 3.10 or newer. All commands below are for a bash shell (Git Bash on Windows works too).

**Option A: new conda environment**

```bash
conda create -n ronin python=3.11 -y
conda activate ronin
cd "/d/New folder/ronin_stacks_urdf_mjcf"      # the folder that holds pyproject.toml
pip install -e .                               # mujoco, numpy
pip install -e ".[build]"                      # optional: trimesh, scipy, pillow (rebuild collision/images)
```

**Option B: uv**

```bash
cd "/d/New folder/ronin_stacks_urdf_mjcf"
uv venv --python 3.11
source .venv/Scripts/activate                  # Linux/macOS: source .venv/bin/activate
uv pip install -e ".[build]"
```

**Option C: an existing environment that already has MuJoCo** (for example `humanoid_locomotion`)

```bash
conda activate humanoid_locomotion
```

Check that it works:

```bash
python -c "import mujoco; print(mujoco.__version__)"
```

Run every command below from inside `ronin_stacks/`:

```bash
cd "/d/New folder/ronin_stacks_urdf_mjcf/ronin_stacks"
```

## Viewing a stack

```bash
python -m mujoco.viewer --mjcf=ronin_humanoid_scene.xml
python -m mujoco.viewer --mjcf=ronin_biped_scene.xml
python -m mujoco.viewer --mjcf=ronin_desk_bimanual_scene.xml
python -m mujoco.viewer --mjcf=ronin_desk_companion_scene.xml
```

**Important:** the plain viewer starts at the all-zero pose with every servo target at 0. The legs
fold and the humanoid falls over. Load the standing pose first: in the left panel open
**Simulation → Key**, pick keyframe 0 and press **Load key**. `jog.py` below does this for you.

## Jogging the joints: `jog.py`

`jog.py` opens a stack in the normal MuJoCo viewer, already in its standing pose. Move the joints
with the viewer's own **Control** sliders in the right-hand panel: there is one slider per joint
(the servo target, in radians). On the biped and humanoid, the pelvis is held in the air so the legs
can move freely. Add `--free` to stand it on the floor instead.

Each slider spans its joint's full range. Self-collision is on, so a few joints stop where the real
parts touch before the joint reaches its limit. Examples are a knee at about 57° in one direction,
the feet clashing when a hip pans inward, the upper arms hitting the torso or pelvis, and the
desk-mounted arms hitting the table.

```bash
python jog.py                     # humanoid
python jog.py biped
python jog.py desk_bimanual
python jog.py desk_companion
python jog.py humanoid --free     # pelvis not held: stands on the floor
```

## The stacks

> From here on, joint names, limits and collision shapes describe the original v0.7.3r files.

| Stack | Scene file | Base | Actuated joints | Keyframes |
|---|---|---|---|---|
| Desk companion | `ronin_desk_companion_scene.xml` | dock fixed to the world | 1 (neck yaw) | `home` |
| Desk bimanual | `ronin_desk_bimanual_scene.xml` | dock fixed to the world | 13 (2 × 6 arm + neck) | `work` |
| Biped | `ronin_biped_scene.xml` | floating pelvis | 13 (2 × 6 leg + neck) | `stance` |
| Humanoid | `ronin_humanoid_scene.xml` | floating pelvis | 25 (2 × 6 leg + 2 × 6 arm + neck) | `stance_walk_arms`, `stance_relaxed_arms` |

Joint names follow SO-101: `<limb><side>_shoulder_pan`, `_shoulder_lift`, `_elbow_flex`,
`_wrist_flex`, `_wrist_roll` and `_gripper`, plus `robu_neck_yaw`. On the legs, `elbow_flex` is the
knee, `wrist_flex`/`wrist_roll` are the ankle and `gripper` is the ankle roll. `limb` is `arm` or
`leg`; `side` is `L` or `R`. A left joint at q mirrors the right joint at −q.

Servos are modelled as STS3215: kp 998, kv 2.73, ±2.94 N·m, joint damping 0.6, friction loss
0.052 and armature 0.028.

## Collision model (physics only)

Collision shapes exist only for the physics engine. They are in geom group 3, which the viewer hides,
so you only ever see the visual meshes.

| Parts | Collision shapes |
|---|---|
| SO-101 links (shoulder, upper arm, lower arm, wrist) | official MuJoCo Menagerie `robotstudio_so101` primitives, unchanged (mirrored for the left limbs) |
| Arm grippers | official Menagerie gripper primitives (condim 6, higher friction) |
| Ronin custom parts (pelvis, hip pedestals, ankle housings, torso, shoulder armour, arm bases, Robu) | boxes/capsules fitted to each part's mesh; concave parts are split into several |
| Foot shells | collide only with the robot itself |
| Sole boxes (70 × 150 mm) | the only foot–ground contact, unchanged from the original model |

- Internal electronics (Pi 5, battery, hubs, IMU, camera, ESP32) have no collision.
- Self-collision is on. MuJoCo filters parent/child bodies by itself. On the desk stacks, which are
  fixed to the world, the excluded pairs are the arm base/shoulder and Robu body/head pairs.
  The humanoid and biped have no exclusions in their default pose.
- The humanoid's `stance_relaxed_arms` keyframe starts in contact: in the CAD, the hanging wrists and
  grippers pass through the thighs. Use `stance_walk_arms` as the default/training pose, or move the
  arms out a little in that keyframe.
- Collision costs little: 3 s of humanoid simulation runs in about 0.12 s (0.08 s without collision).

To regenerate everything after changing a model or mesh:

```bash
pip install -e ".[build]"
python build_collision.py                # all stacks
python build_collision.py humanoid       # one stack
python render_images.py                  # README pictures
```

## mjlab

`mjlab/ronin_<stack>.xml` is the robot-only model that mjlab expects: whole-body collision, joints with
their limits and servo damping/armature, but no floor, light, actuators or keyframes (mjlab adds
these from its Python config). Collision geoms are named `*_collision`, and the sole boxes are
`sole_L_collision` / `sole_R_collision`. mjlab loads MJCF (not URDF) and needs Linux with an NVIDIA GPU.

## License

Copyright (c) 2026 Shubham Pradip Tangadpalliwar. All rights reserved. No copying, changing, building,
selling or other use without written permission. The full terms are in [LICENSE](LICENSE).

The parts below come from other projects and keep their own Apache-2.0 licence. The list is in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Credits

- SO-101 arm: TheRobotStudio / SO-ARM100 (`so101_new_calib`), Apache-2.0.
- SO-101 collision primitives: Google DeepMind MuJoCo Menagerie (`robotstudio_so101`), Apache-2.0.
