# Ronin v0.12.3

[v0.12.2](../v0.12.2/README.md), corrected so that every servo and the Jetson can really be put in.

![Neck, shin and chest](../../docs/images/versions/v0.12.3/assembly.png)

## What was wrong

Every servo was slid out of its holder in the computer, in small steps and with tilting. These didn't work:

| Place | Mistake | Now |
|---|---|---|
| Turning servo of the neck | No way into the collar (since v0.12.2, before that only by many tilts) | Goes in from below through the lock, straight up onto its horn. Both screws from below |
| Both ankle servos | Their shafts stick out further than the gap between the shin plates | Grooves from the back edge let the shafts pass. The horns go on afterwards from outside |
| Jetson | Stood 14 mm higher than the rear opening | Opening 10 mm taller, tray 6 mm lower. Slides in on its tray |
| Head bracket on the tilt servo | Trapped between head and servo horn | Slides onto the horn from behind, two screws through small holes in the side of the head |
| Neck collar | Too weak: 0.63 for a 30 N push on the head, target 2 | Thicker wall and floor, smaller window: 3.15 |

## Order for the neck

1. ESP32 into the collar from above.
2. Neck ring, then the bearing, both from above. Three screws clamp the bearing.
3. Screw the round horn of the turning servo under the neck ball with two screws.
4. Tilt servo into the neck ball. Put its horn on.
5. Neck ball into the bearing. Turn it by 90 degrees and fix the ring from below, two screws, then the other side.
6. Turning servo from below, two screws.
7. Head from above over the ball. Both tilt brackets from behind, through the open back of the head.

## Changed prints

`collar`, `neck_yoke`, `tilt_horn`, head shell, `shin`, `chest`, `chest_hatch`, and in `options`: `chest_hatch_wall.stl`, `head_shell_pi_camera.stl`.
Everything else is the same as in v0.12.2. The horn screw holes and the servo ears are those of a usual 9 g servo, so measure yours first.

## Test results (simulation and stress estimate, nothing built)

- Mass 5.02 kg with jaw hands.
- Walking without new training: humanoid 152 of 175 tests without a fall, biped 158 of 175.
- All 30 strength tests reach their target. Closest: foot on the toes 2.04, target 2. Shin bends 3.95 mm, limit 4.

## Left and right

- **In the robot files** (joints, servos, bodies), left and right are the robot's own sides since 25 December 2026. Older versions have them the other way round. Servo IDs, shapes and the walk didn't change.
- **The STL files keep their old letters:** a part ending in `_r`, or beginning with `armr_`, belongs on the robot's own **left** side, `_l` on its right. This changes with the next design version, as the drawings show the same letters.

## Still open

- Cable plugs were not part of the check, only the servo bodies. Plug the cable into the turning servo before it goes in.
- The original SO-101 arm parts are taken as they are.
- Holders for the USB hub, both arm boards, the leg board and the motion sensor. They have a free place in the [3D wiring](../../docs/wiring_3d.html), but no screws yet.
- The front cable slot in the neck is only 2.7 mm wide, too narrow for the display cable unless it is split into thin single wires.
- The cables were laid with the robot standing still, not checked while the joints move.

Wiring and computers: [control and power](../../docs/control_and_power.md). Have someone qualified check it before use.
