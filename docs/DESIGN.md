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

- **Hip pitch axis back over the ankle.** It sits 4 to 5 cm in front, which loads the hip servo all the time and makes the legs look bent.
- **STS3250 on hip pitch**, and possibly a second servo on each knee.
- **Shorter arms, 34 instead of 42 cm.** They need no shoulder spring, and the shoulder holds about 17 % less.
- **Places for the 5 V and 6 V supplies.**

Looked at and dropped: a 1.5:1 gear on the knee. It did not lower the knee load, and the hip load went up.
