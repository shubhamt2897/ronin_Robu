# Design journey

How Ronin got from the first idea to v0.12.3. If you only want to use or build the robot, the [main page](../README.md) is enough.

![Design journey from v0.7.3r to v0.11](images/design_journey.gif)

## All versions side by side

Each version has its own folder with its robot files, parts (`meshes/`) and notes. Older versions are never overwritten.

| Version | Humanoid | Desk bimanual | Desk companion | Biped | What changed |
|:---:|:---:|:---:|:---:|:---:|---|
| [**v0.12.3**](../ronin_stacks/v0.12.3/README.md) | ![](images/versions/v0.12.3/humanoid.png) | ![](images/versions/v0.12.3/desk_bimanual.png) | ![](images/versions/v0.12.3/desk_companion.png) | ![](images/versions/v0.12.3/biped.png) | Every servo and the Jetson can be put in |
| [**v0.12.2**](../ronin_stacks/v0.12.2/README.md) | ![](images/versions/v0.12.2/humanoid.png) | ![](images/versions/v0.12.2/desk_bimanual.png) | ![](images/versions/v0.12.2/desk_companion.png) | ![](images/versions/v0.12.2/biped.png) | Room for real cables, door for a wall supply |
| [**v0.12.1**](../ronin_stacks/v0.12.1/README.md) | ![](images/versions/v0.12.1/humanoid.png) | ![](images/versions/v0.12.1/desk_bimanual.png) | ![](images/versions/v0.12.1/desk_companion.png) | ![](images/versions/v0.12.1/biped.png) | Bays for a Jetson, a depth camera and different displays |
| [**v0.12**](../ronin_stacks/v0.12/README.md) | ![](images/versions/v0.12/humanoid.png) | ![](images/versions/v0.12/desk_bimanual.png) | ![](images/versions/v0.12/desk_companion.png) | ![](images/versions/v0.12/biped.png) | New hip under the weight, shorter arms, no springs, places for the power supplies |
| [**v0.11**](../ronin_stacks/v0.11/README.md) | ![](images/versions/v0.11/humanoid.png) | ![](images/versions/v0.11/desk_bimanual.png) | ![](images/versions/v0.11/desk_companion.png) | ![](images/versions/v0.11/biped.png) | Same locking pin on every joint, same hand on both arms, trained walk |
| [**v0.10**](../ronin_stacks/v0.10/README.md) | ![](images/versions/v0.10/humanoid.png) | ![](images/versions/v0.10/desk_bimanual.png) | ![](images/versions/v0.10/desk_companion.png) |  | Shorter neck, head can nod |
| [**v0.9.1**](../ronin_stacks/v0.9.1/README.md) | ![](images/versions/v0.9.1/humanoid.png) | ![](images/versions/v0.9.1/desk_bimanual.png) | ![](images/versions/v0.9.1/desk_companion.png) |  | Locking screws can be fitted, end stops |
| [**v0.9**](../ronin_stacks/v0.9/README.md) | ![](images/versions/v0.9/humanoid.png) | ![](images/versions/v0.9/desk_bimanual.png) | ![](images/versions/v0.9/desk_companion.png) | ![](images/versions/v0.9/biped.png) | Hip crank, stronger knees, new chest and shoulders, wiring |
| [**v0.8**](../ronin_stacks/v0.8/README.md) | ![](images/versions/v0.8/humanoid.png) | ![](images/versions/v0.8/desk_bimanual.png) | ![](images/versions/v0.8/desk_companion.png) | ![](images/versions/v0.8/biped.png) | Hip yaw, two servos per ankle, new feet, quick-change hands |
| [**v0.7.3r**](../ronin_stacks/v0.7.3r/README.md) | ![](images/versions/v0.7.3r/humanoid.png) | ![](images/versions/v0.7.3r/desk_bimanual.png) | ![](images/versions/v0.7.3r/desk_companion.png) | ![](images/versions/v0.7.3r/biped.png) | Original |

# What each version changed

Test results come from MuJoCo simulation with estimated weights and friction.
Print and assembly notes are in the README of each version folder.

## v0.12.3

![Neck, shin and chest](images/versions/v0.12.3/assembly.png)

- **Assembly check:** every servo slid out of its holder step by step. The turning servo of the neck, both ankle servos, the Jetson and one head bracket were trapped. All fixed.
- **Neck collar:** a new strength check found it too weak (0.63, target 2). Thicker wall and floor: 3.15.
- **Jetson is the only computer.** In the chest or on the desk with two USB cables. No Pi 5.
- **Left and right corrected** in the robot files and all programs, now the robot's own sides. The walk is the same to the last digit.
- **Wiring:** arms with one thin SO-101 chain and a 3 A fuse each, legs with their own 12 V cable. One board for each arm, one for both legs with the motion sensor, no hub in the pelvis. All 52 cables were laid [in the 3D model](wiring_3d.html).
- [Notes and assembly order](../ronin_stacks/v0.12.3/README.md), [wiring](control_and_power.md)

## v0.12.2

- **Neck:** the cable slots were 2.7 mm wide, too narrow for a round USB cable. A larger bearing (6808) makes room for a cable with its USB-C plug. The head turns 60 instead of 90 degrees to each side.
- **Shin:** a notch leads the cable past the bulkhead to the ankle servos.
- **Wall supply first:** a second back door with two 12 V plugs, a network opening and two fans. Battery and converter stay out.
- **Jetson on the desk:** a delay of 80 ms makes both robots fall, so walking stays on the robot and the Jetson only sends commands. In the closed chest it would also run too hot without fans.
- [Notes](../ronin_stacks/v0.12.2/README.md), [control and power](control_and_power.md)

## v0.12.1

- Computer, camera and display are not decided, so each has a bay that takes several types. The robot file shows the largest ones.
- **Chest:** a cradle holds a Jetson Orin Nano kit, an RK3588 board or a Pi 5 by its corners. Regulators and fuse block moved to a new power tray in front of the battery. The back door is 22 mm deeper for the plugs.
- **Head:** a window and a shelf for a 90 mm wide depth camera above the face, and a second face plate for a flat display.
- 0.3 kg heavier, so foot and shin got slightly thicker. Humanoid 151 of 175 tests without a fall. The hip roll servo is at its limit in slow walks (1.02).
- [Notes](../ronin_stacks/v0.12.1/README.md)

## v0.12

- **New hip, layout A:** two changed parts for each leg, fork and yaw link. Hip pitch load 1.09 to 0.72 and knee load 1.22 to 0.94 at 12 cm/s (planned walk).
- The first fork was too weak (safety factor 0.7 with the pitch servo at full force). Side cheeks, a thicker rear ring and printing on its side give 4.8.
  The yaw link failed too (0.8 in a hard step), as the leg now loads its rear end more. A thicker front wall, solid and printed on its side: 3.8.
- **Arms 36 instead of 42 cm.** 34 cm was the plan, but the hand would need a new design for the last 2 cm. No shoulder springs.
- **5 V and 6 V regulators** have a place on the electronics tray.
- The walk trained on v0.11 works without new training: humanoid 154 of 175 tests, biped 152 of 175.
- [Notes](../ronin_stacks/v0.12/README.md)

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

1. **Electronics round on the v0.12 body:** wiring with a clear path for the shin cables, power, onboard computer.
2. **Training on v0.12:** less side sway with quicker steps, then road bumps.
3. **v0.13:** a look at different servos, mainly for knee and hip.

## Hip redesign, 24 December 2026

**Problem:** the pitch servo hangs in front of the roll servo, so the leg starts 33 mm in front of the weight it carries.
Hip and knee fight that offset all the time.

Average load compared with the servo's rating (1.0), planned walk without RL, whole humanoid, same servos:

| Layout | Hip pitch, 12 cm/s | Knee, 12 cm/s | Tests without a fall | Height |
|---|---:|---:|---:|---|
| v0.11 | 1.09 | 1.22 | 121 of 140 | |
| **A.** new fork, pitch axis 43 mm back and 8 mm down | **0.72** | **0.94** | 122 of 140 | 8 mm taller |
| A with a 30 mm longer thigh | 0.64 | 0.92 | not finished | 38 mm taller |
| B. whole new hip, all three axes in one point | 0.68 | 0.92 | 123 of 140 | 22 mm shorter |
| B with a 30 mm longer thigh | 0.59 | 0.88 | 123 of 140 | 8 mm taller |

- **B costs more for almost the same result.** The pitch servo must stand upright, the roll unit moves 17 mm back and 8 mm down, so yaw link and
  fork are both new. In the block sketch the leg swings back about 14 degrees (A: 20) and both feet turn out about 20 degrees (A: 30).
- **Sideways (hip roll) servo:** same load in all layouts at 12 cm/s: 0.83 in v0.11, 0.84 in A, 0.83 in B.
- **Collision check with the moving crank and link, 25 December:** crank to fork was only 0.5 mm at 25 degrees outward tilt, in v0.11 and in the first draft of A.
  The second draft has 1.8 mm there and at least 2.0 mm to the thigh. In B the thigh hits the fork beyond about 80 degrees forward.
- **Decision:** A first, B only if A does not work out.
- **Fit of A:** the pitch servo has 6.7 mm of space and the thigh at least 12.6 mm, over the full roll and pitch range. Without the 8 mm drop
  the servo hits the yaw link. The new fork is strength-tested, see v0.12.
- **Hip width stays.** 10 mm more on each side raises hip roll from about 0.90 to 1.08 and the ankles from about 0.80 to 1.0.
- **Hip yaw range stays.** With both legs turning inward the feet nearly touch at about 6 degrees.
- **New parts for each leg:** the hip fork, and since the strength tests also the yaw link. With the old thigh the robot stands 8 mm taller and the loads stay as low (0.72 and 0.92
  at 12 cm/s). First draft with a 3D comparison: [hip_redesign](hip_redesign/README.md).

Scripts: `tools/hip_compare.py` (all layouts, loads and tests), `tools/hip_test.py` (loads) and `tools/hip_fit.py` (space).

Looked at and dropped: a 1.5:1 gear on the knee. It did not lower the knee load, and the hip load went up.
