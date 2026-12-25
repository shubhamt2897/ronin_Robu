# Design journey

How Ronin got from the first idea to v0.11. If you only want to use or build the robot, the [main page](../README.md) is enough.

![Design journey from v0.7.3r to v0.11](images/design_journey.gif)

## All versions side by side

Each version has its own folder with its robot files, parts (`meshes/`) and notes. Older versions are never overwritten.

| Version | Humanoid | Desk bimanual | Desk companion | Biped | What changed |
|:---:|:---:|:---:|:---:|:---:|---|
| [**v0.11**](../ronin_stacks/v0.11/README.md) | ![](images/versions/v0.11/humanoid.png) | ![](images/versions/v0.11/desk_bimanual.png) | ![](images/versions/v0.11/desk_companion.png) | ![](images/versions/v0.11/biped.png) | Same locking pin on every joint, same hand on both arms, trained walk |
| [**v0.10**](../ronin_stacks/v0.10/README.md) | ![](images/versions/v0.10/humanoid.png) | ![](images/versions/v0.10/desk_bimanual.png) | ![](images/versions/v0.10/desk_companion.png) |  | Shorter neck, head can nod |
| [**v0.9.1**](../ronin_stacks/v0.9.1/README.md) | ![](images/versions/v0.9.1/humanoid.png) | ![](images/versions/v0.9.1/desk_bimanual.png) | ![](images/versions/v0.9.1/desk_companion.png) |  | Locking screws can be fitted, end stops |
| [**v0.9**](../ronin_stacks/v0.9/README.md) | ![](images/versions/v0.9/humanoid.png) | ![](images/versions/v0.9/desk_bimanual.png) | ![](images/versions/v0.9/desk_companion.png) | ![](images/versions/v0.9/biped.png) | Hip crank, stronger knees, new chest and shoulders, wiring |
| [**v0.8**](../ronin_stacks/v0.8/README.md) | ![](images/versions/v0.8/humanoid.png) | ![](images/versions/v0.8/desk_bimanual.png) | ![](images/versions/v0.8/desk_companion.png) | ![](images/versions/v0.8/biped.png) | Hip yaw, two servos per ankle, new feet, quick-change hands |
| [**v0.7.3r**](../ronin_stacks/v0.7.3r/README.md) | ![](images/versions/v0.7.3r/humanoid.png) | ![](images/versions/v0.7.3r/desk_bimanual.png) | ![](images/versions/v0.7.3r/desk_companion.png) | ![](images/versions/v0.7.3r/biped.png) | Original |

# What each version changed

Test results come from MuJoCo simulation with estimated weights and friction.
Print and assembly notes are in the README of each version folder.

## v0.11

- Waist, neck and dock have the same locking pin at the back, with an arrow and an end stop.
- Same hand on both arms: use the `_jaw_scene.xml` or `_three_finger_scene.xml` robot files.
- **Biped** as the first training robot: legs and pelvis without upper body and head, `ronin_biped_v0.11_scene.xml`.
- Trained walk for humanoid and biped, see [learning](../learning/README.md). The legs did not change, only the motion.
- Knee and hip pitch servos run above their rated load in faster walks, so keep those short.
- Parts list and 2D drawings.
- [Notes](../ronin_stacks/v0.11/README.md)

## v0.10

- The head sits 25 mm lower and can now nod: 25 degrees down, 20 degrees up, and still 90 degrees left and right.
- Two bus servos with position feedback replace the 9 g neck servo and its gears.
- Lower inner shoulders on the chest and slanted lower sides on the head, so nothing touches over the whole range.
- [Notes](../ronin_stacks/v0.10/README.md)

## v0.9.1

- The waist and neck screws can now be fitted. In v0.9 they were blocked.
- Lighter print settings for the hip yaw links and shoulder pods.
- [Notes](../ronin_stacks/v0.9.1/README.md)

Movement with no balance control ([video](images/versions/v0.9.1/movement_tests.mp4)):

| Movement | Result |
|---|---|
| Squat 100 mm | stays up |
| Walk forward 210 mm in 12 s | stays up. Falls when stepping faster |
| Pick up, move and put down 200 g | works, also with 200 g in the other hand |
| Hop | about 13 mm at full servo strength, 5 mm at 90 %. Not usable with the 20 A converter |

## v0.9

- Hip crank, STS3250 knees, shoulder pods on bearings and a new chest with a rear hatch.
- Adaptive three-finger hand and parallel jaw on the same quick-change wrist.
- Cable list, plug pockets and a 12 V converter.
- [Notes](../ronin_stacks/v0.9/README.md)

| Test, no balance control | v0.8 | v0.9 |
|---|---|---|
| Stand, squat 60 mm | stays up | stays up |
| Squat 100 mm | knee range too small | stays up |
| Stand on one foot, 2 s | stays up | stays up |
| Step in place, 4 s per two steps | stays up | stays up |
| Step in place, 2.8 s per two steps | falls | falls |

## v0.8

- Hip yaw joint, narrower hips, two servos for each ankle, knee and shoulder springs, new feet, quick-change hands.
- [Notes](../ronin_stacks/v0.8/README.md)

## v0.7.3r

- The original: four SO-101 arms as arms and legs, with the Robu desk robot as head.
- [Notes](../ronin_stacks/v0.7.3r/README.md)

# What comes next

Found by simulating v0.11, planned for v0.12:

- **New hip, layout A.** See below. No stronger hip servo and no second knee servo are needed then.
- **Shorter arms, 34 instead of 42 cm.** They need no shoulder spring, and the shoulder holds about 17 % less.
- **Places for the 5 V and 6 V supplies.**

## Hip redesign, 24 December 2026

**Problem:** the pitch servo hangs in front of the roll servo, so the leg starts 33 mm in front of the weight it carries.
Hip and knee fight that offset all the time.

Average load compared with the servo's rating (1.0), planned walk without RL, whole humanoid, same servos:

| Layout | Hip pitch, 8 cm/s | Knee, 8 cm/s | Hip pitch, 12 cm/s | Knee, 12 cm/s |
|---|---:|---:|---:|---:|
| v0.11 | 1.02 | 0.98 | 1.09 | 1.22 |
| **A.** pitch axis 43 mm back and 8 mm down | 0.53 | 0.67 | **0.76** | **0.93** |
| B. all three axes in one point | 0.42 | 0.62 | 0.58 | 0.85 |

- **Decision:** A first, B only if A does not work out.
- **Fit of A:** the pitch servo has 6.7 mm of space and the thigh at least 12.6 mm, over the full roll and pitch range. Without the 8 mm drop
  the servo hits the yaw link. The new fork that holds the servo is not drawn or strength-tested yet.
- **Hip width stays.** 10 mm more on each side raises hip roll from about 0.90 to 1.08 and the ankles from about 0.80 to 1.0.
- **Hip yaw range stays.** With both legs turning inward the feet nearly touch at about 6 degrees.
- **New parts for each leg:** only the hip fork. With the old thigh the robot stands 8 mm taller and the loads stay as low (0.72 and 0.92
  at 12 cm/s). First draft with a 3D comparison: [hip_redesign](hip_redesign/README.md).

Scripts: `tools/hip_test.py` (loads) and `tools/hip_fit.py` (space).

Looked at and dropped: a 1.5:1 gear on the knee. It did not lower the knee load, and the hip load went up.
