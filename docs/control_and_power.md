# Control and power

Plan and simulation, nothing built or measured. Have someone qualified check the wiring before you switch it on.

![Wiring of the whole humanoid](images/versions/v0.12.3/wiring.png)

The same drawing to print: [wiring_v0.12.3.pdf](wiring_v0.12.3.pdf)

**In 3D:** download [wiring_3d.html](wiring_3d.html) and open it in a browser (needs internet for the 3D library). It shows every cable in the robot. All 52 cables with start, end, wire and length: [cable list](wiring_v0.12.3_cables.csv).

## Two kinds of limb wiring

| | Arms | Legs |
|---|---|---|
| Cable | one thin 3-pin chain from servo to servo, as in the SO-101 | one 12 V cable (2 x 18 AWG) with three taps, plus a chain for ground and signal |
| Fuse | 3 A for each arm | 10 A for each leg |
| Servo current goes through the board | yes | **no, never** |
| Board | one for each arm, in the chest | one for both legs, in the pelvis, also reads the motion sensor (IMU) |

The plug of the thin chain is rated 3 A.

- **Arms:** six servos at rated load would take 5.4 A, but they are not all at full load at once. The 3 A fuse protects the plug. Set the torque limits so that the arm stays below 3 A, or the fuse blows and the arm drops.
- **Legs:** walking takes about 3 to 3.5 A for each leg, with peaks of 8 to 9 A. That is too much for the thin chain. Groups: 21 to 23, 24, 25 to 26 (right leg 31 to 36). Between the groups the red wire is left out.

## The Jetson is the only computer

It runs everything: servos, balance, walking, camera and arm policies. A Pi 5 isn't needed. The robot is wired so that the Jetson can sit in two places:

| | Jetson in the chest | Jetson on the desk |
|---|---|---|
| Connection | 20 cm USB cables | two USB cables, 3 m: hub and camera |
| Good for | walking freely, later with a battery | first tests, the biped, heavy AI without heat in the chest |
| Reach it from the laptop | over Wi-Fi or network | over Wi-Fi or network |
| Needs | both fans | nothing extra |

All four boards (both arms, legs, head) hang on **one USB hub** in the chest, the camera has its own cable. So moving the Jetson means moving two plugs.

**Over Wi-Fi, with the Jetson on the desk:** Wi-Fi modules (ESP32) on the robot pass the commands to the servos. That suits the companion and the arms.
For walking, use the cable, because Wi-Fi pauses can make the robot fall.

How the boards stay in step with each other: [nodes and sync](nodes_and_sync.md).

## Why a long delay is a problem

Tested in simulation with an extra delay between feeling and reacting, 5 runs each, walking 8 cm/s:

| Extra delay | Biped, flat | Biped, side push 5 N | Humanoid, flat | Humanoid, side push 10 N |
|---:|---:|---:|---:|---:|
| 0 ms | 5 | 5 | 5 | 5 |
| 20 ms | 5 | 5 | 5 | 3 |
| 40 ms | 5 | 4 | 5 | 3 |
| 60 ms | 5 | 4 | 5 | 1 |
| 80 ms | 0 | 1 | 0 | 0 |

(Runs without a fall.) A USB cable adds only 1 to 2 ms, so the Jetson on the desk is fine by cable. Arm policies are less critical: LeRobot can even run them on another
computer ([remote inference](https://huggingface.co/docs/lerobot/main/en/remote_inference)).

## The same program for every robot

[`control/ronin_control.py`](../control/README.md) asks which servos answer and picks the robot. If one servo of a module is missing, it names it and doesn't start.

| Module | Connection | Servo IDs | Companion | Bimanual | Biped | Humanoid |
|---|---|---|:-:|:-:|:-:|:-:|
| Neck and face | ESP32, USB | 41, 42 | x | x | | x |
| Right arm | own ESP32 servo board, USB | 1 to 6 | | x | | x |
| Left arm | own ESP32 servo board, USB | 1 to 6 | | x | | x |
| Both legs | one ESP32 servo board with the IMU, USB | 21 to 26, 31 to 36 | | | x | x |

Changed from the first wiring plan: **each arm has its own board**, both with IDs 1 to 6. LeRobot's two-arm robot expects one port per arm, so
its recording and training tools should work without changes, once the board passes the messages through. This is not tested yet.

Unplug a module at its lock, and nothing else has to change. Left and right are the robot's own sides: left leg 21 to 26, right leg 31 to 36.

## Wall supply first, battery later

| Robot | Supply | Calculated current |
|---|---|---|
| Companion | supply of the Jetson kit, plus 6 V for the neck | |
| Bimanual | 12 V 21 A desktop supply (MEAN WELL GST280A12-C6P) | at most about 6 A, limited by the two 3 A fuses |
| Biped | the same | walking 6 to 7 A, peaks 17 to 19 A |
| Humanoid | two of them: legs, and arms with computer | walking 13 A, peaks 25 A, too much for one |

Currents are estimated from the servo torques in simulation. Servos that stall draw far more: up to 35 A for both legs.

- Set the torque limit of every servo, so that a jam doesn't switch the supply off and drop the robot.
- Cable: 3 m, 12 AWG, two wires, XT60. It loses about 0.4 V at 13 A. Strain relief on the back door.
- **Emergency stop** on the desk: a button that opens two car relays (12 V, 40 A), one in each servo supply. The computer has its own thin 12 V cable and stays on.
- With two supplies, join only the minus sides in the robot. **Never join the plus sides.**
- The battery converter isn't needed, 12 V goes straight to the fuses. Never plug in the wall supply and a battery together.
- Braking servos push current back, which a wall supply can't take. Let someone qualified choose the capacitor or clamp for that.
- **Biped:** Jetson and supply stay on the desk. Only the 12 V cable and the USB cable of the leg board go to the robot. Hang the robot on a safety line, not on its cable.

## Cooling

Rough estimate of the air in the closed chest, warmer than the room:

| In the chest | No fan | One 40 mm fan | Two fans |
|---|---:|---:|---:|
| Jetson at 25 W | 52 K | 15 K | 8 K |
| Jetson at 15 W | 34 K | 9 K | 5 K |

NVIDIA allows the Jetson kit 0 to 35 °C around it. So a Jetson in the chest needs both fans at full power, and still only fits a cool room.
On the desk it needs nothing. The fans blow in below and the air leaves through the vents above.

## Camera cable

The depth camera works with USB 2 as well: a RealSense D435i gives colour and depth at 640 x 480 and 30 pictures per second.
So take a thin, soft USB 2 cable (about 4 mm) from C to C, with an angled plug at the camera.
