# Ronin v0.12

**Robot files**

| Robot | File |
|---|---|
| Biped, legs and pelvis only, the first training robot | `ronin_biped_v0.12_scene.xml` (made by `make_biped.py`) |
| Humanoid | `ronin_humanoid_v0.12_jaw_scene.xml` or `_three_finger_scene.xml` |
| Desk bimanual | `ronin_desk_bimanual_v0.12_jaw_scene.xml` or `_three_finger_scene.xml` |
| Desk companion | `ronin_desk_companion_v0.12_scene.xml` |

Files without a hand in the name have a jaw on one arm and a three-finger hand on the other. `matching_hands.py` makes the others from them.
Parts list: [BOM](../../docs/bom/BOM_v0.12.md). Drawings: [drawings](../../docs/drawings/README.md).

## What is new

- **Hip:** the leg joint moved 43 mm back and 8 mm down, so the leg stands under the weight. The robot is 8 mm taller.
- **Arms:** 36 instead of 42 cm from shoulder to fingertip. Upper arm 26 mm and forearm 35 mm shorter, all servo mounts unchanged.
- **No springs** on the robot any more.
- **Power:** places for a 5 V and a 6 V regulator (Pololu D36V50F5 and D36V50F6) on the electronics tray, two M2 screws each.
- **Elbow:** stops at 87 instead of 97 degrees on one side, because the parts touch there.

**New or changed prints:** `hip_fork`, `yaw_link`, `armr_upper_arm_upper_arm`, `armr_lower_arm_under_arm`, `armr_shoulder_motor_holder_base`
(the left ones too) and `chest_tray`.

**Print setting:** hip fork and hip yaw link lie **on their side** and are printed solid (6 walls, 100 % infill). Standing up they are much weaker.

## Test results (simulation and stress estimate, nothing built)

| | v0.11 | v0.12 |
|---|---:|---:|
| Hip pitch load at 12 cm/s, planned walk (1.0 is the long-time limit) | 1.09 | 0.72 |
| Knee load at 12 cm/s, planned walk | 1.22 | 0.94 |
| Knee load, repeated 100 mm squat | 1.13 | 0.87 |
| Shoulder load, arm straight out, empty hand | 1.04 | 0.80 |
| Shoulder load, arm straight out with 200 g | 1.82 | 1.47 |

| Weakest result, target 2 | Safety factor |
|---|---:|
| Hip fork: hard step, 3 times body weight | 2.7 |
| Hip fork: on the toes, 2 times body weight | 2.4 |
| Hip fork: pitch servo at full force | 4.8 |
| Hip yaw link: hard step | 3.8 |
| Forearm and upper arm, shoulder at full force (rough) | 6 and 16 |

- Hip pitch moves from 100 degrees forward to 20 back. At 30 back the thigh touches the fork.
- Smallest gaps in the hip: 1.8 mm between thigh and fork, 2.1 mm between crank and fork.
- Hold 200 g with a bent arm. With the arm straight out the shoulder servo overheats on a long hold.

**Still open:** a full wiring plan with a clear path for the shin cables.

Mass 4.69 kg with jaw hands (estimate). Nothing has been built. Have someone qualified check it before use.
