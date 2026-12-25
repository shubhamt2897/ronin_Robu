# Nodes: how the Jetson and the motor boards work in sync

Plan and simulation, nothing built or measured.

![The four robots coloured by node, and one control step](images/nodes_and_sync.png)

A **node** is one small board (ESP32, a microcontroller with Wi-Fi) that drives the servos of one module. The Jetson is still the only computer: nodes don't decide anything, they read, wait for their moment and write.

| Node | Servos | Also connected | Companion | Bimanual | Biped | Humanoid |
|---|---|---|:-:|:-:|:-:|:-:|
| Head | 41, 42 (6 V) | displays | x | x | | x |
| Left arm | 1 to 6 | | | x | | x |
| Right arm | 1 to 6 | | | x | | x |
| Legs | 21 to 26, 31 to 36 | motion sensor (IMU) | | | x | x |

Left and right are the robot's own sides, as in the v0.12.3 robot files.

## Where the computer and the IMU sit

Only one robot is used at a time. It has one IMU, and the computer always sits in the same place.

Today's design already does most of this. The Jetson sits in the chest, 80 to 115 mm above the waist lock, and the chest is the same part in the bimanual robot and the humanoid. The IMU and the leg board sit in the pelvis, the same part in the biped and the humanoid.
Only the biped has no chest, so its Jetson stays on the desk with a cable. A separate waist module would only be needed for a biped that walks without a cable.

The Jetson stays the only planned computer. A Pi 5 in the head is a possibility if it is ever needed, not a decision.

**The IMU doesn't have to be at the centre of gravity.** The walking policy uses two things from it: how fast the body turns and which way is down. Both are the same everywhere on a stiff body.
The centre of gravity is not even in one place:

| | Biped | Humanoid |
|---|---:|---:|
| Mass | 2.11 kg | 5.02 kg |
| Centre of gravity above the floor | 254 mm, between the thighs | 428 mm, at the lower edge of the pelvis |
| Waist above the floor | 479 mm | 479 mm |

What matters is that it sits stiffly, in the same direction in both robots, and not in the head, which moves. Runs without a fall with an IMU mounted at an angle (15 each, 8 cm/s):

| IMU tilted by | Biped | Biped, pushed | Humanoid | Humanoid, pushed |
|---|---:|---:|---:|---:|
| 0 degrees | 15 | 13 | 15 | 12 |
| 2 degrees | 15 | 13 to 14 | 15 | 11 |
| 4 degrees | 15 | 13 to 14 | 14 to 15 | 7 to 8 |
| 6 degrees | 15 | 10 to 13 | 13 to 14 | 5 to 6 |

So measure the angle after mounting and correct it in the program, to within 2 degrees.

**If the biped ever carries the Jetson:** 0.2 to 0.8 kg at the waist gave no more falls (15 of 15, pushed 14 of 15). At 0.8 kg the knee load is 0.79, limit 1.0.

The biped and the humanoid keep their own walking policies: weight and centre of gravity differ too much for one.

## Three rules

1. **What must balance together shares one node.** Both legs and the IMU are on the leg node, so they can't drift apart.
2. **The Jetson gives the beat.** 50 times a second all nodes read at the same moment, and all write 10 ms later. That 10 ms is also what the walking simulation uses.
3. **Every node can miss a message.** It moves smoothly to its last target and holds. An old message that arrives late is thrown away.

## Messages

- **Hello:** node name, firmware version, servos that answer. The Jetson adds up the nodes and knows which robot it is. The name is stored in the node, so it doesn't matter which USB port it is plugged into.
- **Clock:** the Jetson measures the time offset of each node every second and uses the fastest replies.
- **State**, node to Jetson: step number, time of reading, position, speed, load, voltage, temperature. The leg node adds the IMU.
- **Command**, Jetson to node: step number, time to write, targets.

The messages are the same over USB and over Wi-Fi. Only the route changes.

## Is there enough time?

Calculated from the message sizes at 1 Mbit/s, for one reading and one writing. The time a servo takes to reply is assumed (0.05 to 0.25 ms):

| On one servo cable | Time | Share of a 20 ms step |
|---|---:|---:|
| 6 servos, one arm | 1.8 to 3.0 ms | 9 to 15 % |
| 12 servos, both legs | 3.4 to 5.8 ms | 17 to 29 % |
| 24 servos, all limbs | 6.6 to 11.4 ms | 33 to 57 % |

The nodes work at the same time, so the slowest one counts: the legs.

## How much can go wrong?

Walking at 8 cm/s for 12 s, 15 runs each, joints 1 degree off, with and without side pushes (biped 5 N, humanoid 10 N). Runs without a fall:

| Fault | Biped | Biped, pushed | Humanoid | Humanoid, pushed |
|---|---:|---:|---:|---:|
| None | 15 | 13 | 15 | 12 |
| One leg 20 ms later than the other | 15 | 14 | 15 | 14 |
| One leg 60 ms later | 15 | 11 | 14 | 9 |
| Both legs 20 ms later | 15 | 13 | 14 | 13 |
| Both legs 40 ms later | 15 | 11 | 15 | 10 |
| Both legs 60 ms later | 15 | 8 | 11 | 8 |
| Both legs 80 ms later | 14 | 8 | 11 | 4 |
| IMU 20 ms older than the joints | 15 | 11 | 15 | 11 |
| Again and again 100 ms without any message | 15 | 12 | 15 | 9 |
| Again and again 200 ms without any message | 15 | 10 | 14 | 7 |
| 10 % of all messages lost | 15 | 12 | 15 | 13 |
| Arms 400 ms late | | | 15 | 12 |

- Differences of 2 or 3 runs are chance.
- **Constant delay is worse than lost messages.** So: never queue, always use the newest.
- **The arms may lag.** This holds for swinging arms. Carrying something while walking is not tested.
- An earlier test with another program was stricter: at 80 ms both robots fell in all 5 runs. Until a real robot shows more, plan for at most 20 ms extra for the legs.

Test program: `learning/node_timing.py`.

## USB or Wi-Fi

| | USB | Wi-Fi |
|---|---|---|
| Head, arms | yes | yes, also while the legs walk on USB |
| Legs, standing or on a stand | yes | for tests |
| Legs, walking | **yes, only this** | no: pauses of over 300 ms are reported for ESP32 boards |

For Wi-Fi the Jetson opens its own 2.4 GHz network, power saving on the nodes is off, and messages are signed as in `control/ronin_control.py`.

## When a node goes silent

| Silent | What happens |
|---|---|
| up to 60 ms | nothing, the node finishes its move |
| arm or head, over 300 ms | that module holds still, the rest goes on. The Jetson stops walking if an arm is missing |
| legs, over 100 ms | the leg node holds its last position, the Jetson ends the walk and holds the arms. The robot can still fall, so use the safety line |
| Jetson itself | every node holds. After 5 s the arms sink down slowly, the legs keep holding |

The emergency stop stays separate: it cuts the 12 V of the servos and needs no software.

## The board

Checked in the v0.12.3 model, with 15 to 20 mm assumed height and without plugs:

| Board | Size | Pelvis | Two in the chest with battery | Wi-Fi |
|---|---|:-:|:-:|:-:|
| **Waveshare Servo Driver with ESP32** | 65 x 30 mm | yes, together with the IMU | yes | yes |
| Waveshare Bus Servo Adapter (A), the fallback | 42 x 33 mm | yes | yes | no |
| Waveshare Bus Servo Driver HAT (A) | 65 x 57 mm | no | no | yes |
| Waveshare General Driver for Robots, has an IMU | 65 x 65 mm | no | not checked | yes |

**In the wiring plan: Servo Driver with ESP32 for legs and both arms.** The leg node reads the IMU itself, so the plan has no hub in the pelvis and no extra USB board for the IMU. The hub in the chest stays. [Wiring drawing and 3D view](control_and_power.md).

- **Legs: the servo current must not go through the board.** A shop gives 5 A as its limit, both legs peak at 17 to 19 A. They have their own 12 V cables, the board only gets signal and ground from them.
- **Arms: the current goes through the board**, as in the SO-101, behind a 3 A fuse for each arm.
- It takes 6 to 12 V. A full 3S battery has 12.6 V, so it can't go straight onto the board.
- **LeRobot** talks to the servos directly. The node needs a pass-through mode for that, which has to be written. If it fails, the arms get the Adapter (A), which fits in the same place.

Test on one board and one servo before buying the rest: pass-through with LeRobot, running from USB alone, real height, free pins for the IMU.

## Order

1. Buy one board, test it with one servo.
2. Node program: hello, state, command, hold. The same program for all nodes.
3. `ronin_control.py` talks to simulated nodes, then to the real one.
4. One arm over USB, then over Wi-Fi.
5. Leg node with IMU, robot hanging. Walking last.
