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
    ├── joint_sliders.py           move every joint by hand with sliders
    ├── check_joints.py            sweep every joint through its range automatically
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
**Simulation → Key**, pick keyframe 0 and press **Load key**. The joint tools below do this for you.

Useful viewer keys: **3** shows or hides the collision geoms (group 3), **2** the visual meshes,
**Space** pauses, **Backspace** resets. Contact points and forces are under **Rendering**.

## Manual joint check: `joint_sliders.py`

A window with one slider per joint opens next to the 3D viewer. It works for every stack.

```bash
python joint_sliders.py                          # humanoid, pelvis pinned in the air
python joint_sliders.py --stack biped
python joint_sliders.py --stack desk_bimanual
python joint_sliders.py --stack desk_companion
python joint_sliders.py --stack humanoid --free  # standing on the floor with gravity
python joint_sliders.py --stack humanoid --raw   # original model (soles-only collision)
```

| Control | What it does |
|---|---|
| slider | servo target for that joint, in degrees, limited to the joint's range |
| number next to it | the measured joint angle; **red** means the joint is not reaching its target (blocked by a collision, a limit or gravity) |
| Keyframe + Load | jump to any keyframe of the stack |
| Zero all | every target to 0° |
| Mirror R→L | copy the right arm and leg onto the left (left q = −right q) |
| Pin base | hold the pelvis in place (floating stacks), so you can move the legs freely |
| Collision geoms / Contacts | show the collision shapes, and the contact points and forces |

The status line counts the contacts and the robot–robot (self-collision) contacts.

## Automatic joint sweep: `check_joints.py`

Moves every joint in turn from home to its maximum, then its minimum, then back. The terminal prints
each joint and warns when one lags its target by more than 5°.

```bash
python check_joints.py                               # humanoid, all 25 joints
python check_joints.py --stack desk_bimanual
python check_joints.py --joint legR_elbow_flex       # one joint
python check_joints.py --period 6                    # slower: 6 s per joint
python check_joints.py --free                        # not pinned
python check_joints.py --list --stack humanoid       # list joints and limits, then exit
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

## Collision model

| Shown in the collision view | Applies to | Source |
|---|---|---|
| ![](docs/images/humanoid_collision.png) | **green**: SO-101 links (shoulder, upper arm, lower arm, wrist) | official MuJoCo Menagerie `robotstudio_so101` primitives, unchanged (mirrored for the left limbs) |
| | **red**: arm grippers | official Menagerie gripper primitives (condim 6, higher friction) |
| | **green**: Ronin custom parts (pelvis, hip pedestals, ankle housings, torso, shoulder armour, arm bases, Robu) | boxes/capsules fitted to each part's mesh; concave parts are split into several |
| | **blue**: foot shells | robot-only (self-collision) |
| | sole boxes (70 × 150 mm) | the only foot–ground contact, unchanged from the original model |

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
