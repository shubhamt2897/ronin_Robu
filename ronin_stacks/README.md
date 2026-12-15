# Ronin stacks: URDF + MuJoCo + meshes

| Stack | URDF | MuJoCo | Root | Keyframes |
|---|---|---|---|---|
| Robu companion (Robu on dock) | ronin_desk_companion.urdf | ronin_desk_companion.xml | `dock` fixed to world | home |
| Upper body on dock (torso + 2 arms + Robu) | ronin_desk_bimanual.urdf | ronin_desk_bimanual.xml | `dock` fixed to world | work |
| Robu + legs | ronin_biped.urdf | ronin_biped.xml | `pelvis` (floating) | stance |
| Humanoid v0.7.3r | ronin_humanoid.urdf | ronin_humanoid.xml | `pelvis` (floating) | stance_walk_arms, stance_relaxed_arms |

Open in MuJoCo: `python joint_sliders.py --stack humanoid`, or `python -m mujoco.viewer --mjcf=ronin_humanoid_scene.xml`
and then load keyframe 0. Setup and all commands are in the top-level [README](../README.md).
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
  For whole-body collision use ronin_<stack>_scene.xml (made by build_collision.py); see ../README.md.
- stack_builder.py regenerates everything. It needs the STEP tessellations and the SO-ARM100 repo, and its paths are hard-coded.
