# Ronin: a modular, stackable robot

Ronin is one robot that you build up in stages. Every module locks onto the one below it through a
twist-lock, so the same parts grow from a desk companion into a full humanoid:

| Desk companion | Desk bimanual | Biped | Humanoid |
|:---:|:---:|:---:|:---:|
| ![](docs/images/desk_companion.png) | ![](docs/images/desk_bimanual.png) | ![](docs/images/biped.png) | ![](docs/images/humanoid.png) |
| Robu head on the dock | + torso and two SO-101 arms | Robu on two SO-101 legs | legs + torso + arms + Robu |

## Project vision

- **One robot, four forms.** Robu, the companion head, sits on a desk dock. Add a torso with two arms
  and it becomes a bimanual desk assistant. Put it on legs and it becomes a biped, then a full humanoid.
  Every stage reuses the modules of the stage before it.
- **Built from open, affordable hardware.** Every limb is an open-source SO-101 arm (TheRobotStudio,
  as used by LeRobot) driven by STS3215 servos. Legs are SO-101 arms with an ankle housing and a foot
  in place of the gripper. All custom parts are 3D printed.
- **Sim first.** Every stack ships as MJCF and URDF with realistic masses, servo models and
  whole-body collision. Behaviours, such as walking for the biped and humanoid and manipulation for
  the bimanual stack, can be trained in simulation (MuJoCo / mjlab) before they run on the real robot.

> The vision above was drafted from the contents of this repo. Edit it to match your own wording and goals.

## Design versions

Each design version has its own folder of parts in `ronin_stacks/meshes/`. Older versions are never overwritten.

| Version | Desk companion | Desk bimanual | Biped | Humanoid |
|:---:|:---:|:---:|:---:|:---:|
| **v0.8** | ![](docs/images/versions/v0.8/desk_companion.png) | ![](docs/images/versions/v0.8/desk_bimanual.png) | ![](docs/images/versions/v0.8/biped.png) | ![](docs/images/versions/v0.8/humanoid.png) |
| **v0.7.3r** (original) | ![](docs/images/desk_companion.png) | ![](docs/images/desk_bimanual.png) | ![](docs/images/biped.png) | ![](docs/images/humanoid.png) |

| Version | Parts | MuJoCo files | What changed |
|---|---|---|---|
| v0.8 | `meshes/v0.8/` | `ronin_<stack>_v0.8_scene.xml` | Hip yaw joint, narrower hips, two servos per ankle, knee and shoulder springs, new feet, quick-change hands ([notes](ronin_stacks/meshes/v0.8/VERSION.md)) |
| v0.7.3r | `meshes/*.stl` | `ronin_<stack>_scene.xml` | Original |

Open a version from inside `ronin_stacks/`, then load keyframe 0 (Simulation > Key > Load key):

```bash
python -m mujoco.viewer --mjcf=ronin_humanoid_v0.8_scene.xml
```

## Repository layout

```
ronin_stacks_urdf_mjcf/
├── README.md                      <- this file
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

## Credits

- SO-101 arm: TheRobotStudio / SO-ARM100 (`so101_new_calib`), Apache-2.0.
- SO-101 collision primitives: Google DeepMind MuJoCo Menagerie (`robotstudio_so101`), Apache-2.0.
