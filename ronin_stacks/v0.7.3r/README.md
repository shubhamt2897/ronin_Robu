# Ronin v0.7.3r, the original: URDF, MuJoCo and meshes

| Stack | URDF | MuJoCo | Root | Keyframes |
|---|---|---|---|---|
| Robu companion (Robu on dock) | ronin_desk_companion.urdf | ronin_desk_companion.xml | `dock` fixed to world | home |
| Upper body on dock (torso + 2 arms + Robu) | ronin_desk_bimanual.urdf | ronin_desk_bimanual.xml | `dock` fixed to world | work |
| Robu + legs | ronin_biped.urdf | ronin_biped.xml | `pelvis` (floating) | stance |
| Humanoid v0.7.3r | ronin_humanoid.urdf | ronin_humanoid.xml | `pelvis` (floating) | stance_walk_arms, stance_relaxed_arms |

Open in MuJoCo: `python ../jog.py humanoid --version v0.7.3r`, or `python -m mujoco.viewer --mjcf=ronin_humanoid_scene.xml`
and then load keyframe 0. Setup and all commands are in the top-level [README](../../README.md).
URDF meshes are referenced as `meshes/<name>.stl` (metres), relative to the URDF file.

## Modules and twist-locks
Each module is its own link, with its frame on its bottom twist-lock:
- `dock`: frame on the floor. The top lock is 50 mm up.
- `pelvis` (legs module): frame at floor level for the design height. The top lock is at (0, -11, 472.6) mm.
- `torso`: frame on its bottom lock. The top lock is 152 mm up. The arms mount from so101_placements.
- `robu_body`: frame on its bottom lock. `robu_neck_yaw` turns `robu_head` (pan servo -> pinion -> neck gear).
  Its range of ±90° is a placeholder: set it from your Robu firmware.

Modules join through fixed joints named `twistlock_<lower>_<upper>`, for example `twistlock_pelvis_torso`.
To restack, re-parent a twistlock joint and set its origin to the lower module's top lock.
In the MJCF, each lock is a site with the same name.

## Conventions
- SO-101 limbs use the official so101_new_calib model (TheRobotStudio/SO-ARM100, Apache-2.0).
  The left limbs are the right chain mirrored across x = 0, using the `_mir` meshes, so a left joint at q mirrors the right joint at -q.
- Legs are v0.7.3r: pelvis rear at y = 50 mm, and the stock hip pedestals (base_so101_v2) are printed with the pelvis.
  The legs use the official SO-101 inertia minus the pedestal's 89 g.
- Ankle roll (leg `gripper`) range is -14..+24 deg (mirrored on the left). At those angles the foot hits the ankle housing.
- Printed-part masses are volume x 1.24 g/cm3 x 0.583. That fill factor was matched to the README's 3.94 kg for v0.7.1.
  The electronics use typical masses.
- MuJoCo servo model: STS3215 joint damping, friction and armature, position gains kp 998 and kv 2.73,
  and a 2.94 N m (30 kg cm, 12 V stall) limit. In ronin_<stack>.xml only the soles (70 x 150 mm boxes) collide.
  For whole-body collision use ronin_<stack>_scene.xml (made by build_collision.py); see the collision section below.
- stack_builder.py regenerates everything. It needs the STEP tessellations and the SO-ARM100 repo, and its paths are hard-coded.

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
```

## mjlab

`mjlab/ronin_<stack>.xml` is the robot-only model that mjlab expects: whole-body collision, joints with
their limits and servo damping/armature, but no floor, light, actuators or keyframes (mjlab adds
these from its Python config). Collision geoms are named `*_collision`, and the sole boxes are
`sole_L_collision` / `sole_R_collision`. mjlab loads MJCF (not URDF) and needs Linux with an NVIDIA GPU.
