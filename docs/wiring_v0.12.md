# Ronin v0.12 wiring, first plan

**Newer:** [control and power](control_and_power.md) with the wiring drawing of v0.12.3: wall supply, Jetson as the only computer, one board for each arm (both arms with IDs 1 to 6). **The arms now use the thin SO-101 chain with a 3 A fuse**, only the legs keep the thick 12 V cable. This page is the older plan with a battery.

Plan on paper, nothing built or measured. Lengths are estimates with slack. Have someone qualified check it before you connect a battery.

**Never connect the two neck servos to 12 V.** They run on 6 V only.

## What changed since v0.10

- **Power and data are split.** Before, one thin 3-pin chain carried the power of all 6 servos of a limb. Its plug (Molex 5264) is rated 3 A,
  but a leg takes 5.9 A with all servos at their rated load. Now every limb has a thick 12 V cable with taps.
- **Two servo buses** instead of one: arms and legs each have their own USB adapter (Waveshare Bus Servo Adapter (A), 42 x 33 mm).

## Servo groups

Inside a group the normal 3-pin servo cable is used. **Between groups the red wire is left out:** only ground and signal go on.

| Limb | Group | Servos | Rated current | All stalled |
|---|---|---|---:|---:|
| Leg | hip | yaw, roll, pitch | 2.7 A | 8.1 A |
| Leg | knee | knee (STS3250) | 1.4 A | 4.2 A |
| Leg | ankle | ankle A, ankle B | 1.8 A | 5.4 A |
| Arm | upper | pan, lift, elbow | 2.7 A | 8.1 A |
| Arm | lower | wrist flex, wrist roll, grip | 2.7 A | 8.1 A |

Per servo: STS3215-C018 0.9 A rated, 2.7 A stalled. STS3250 1.4 A rated, 4.2 A stalled.
Set the torque limit in every servo, so that a group never stays at stall current.

## Servo numbers (IDs)

| Limb | IDs, from the body outwards | Bus |
|---|---|---|
| Right arm | 1 to 6 | arm adapter |
| Left arm | 11 to 16 | arm adapter |
| Right leg | 21 to 26 (knee 24) | leg adapter |
| Left leg | 31 to 36 (knee 34) | leg adapter |
| Neck, turn and nod | 41, 42 | ESP32, 6 V |

## Power cables

| From | To | Length (mm) | Wire | Plug |
|---|---|---:|---|---|
| battery 3S | main fuse 20 A, then switch | 240 | 14 AWG | XT60 |
| switch | 12 V converter in | 160 | 14 AWG | XT60 |
| converter out | fuse block with 4 limb fuses | 100 | 14 AWG | XT60 |
| fuse block | 5 V regulator, then Pi 5 | 100 + 150 | 20 AWG | USB-C at the Pi |
| fuse block | 6 V regulator, then neck servo plug | 100 + 250 | 22 AWG | 2-pin |
| fuse block, 2 x 7.5 A | right and left arm | 240 | 18 AWG | XT30 |
| fuse block, 2 x 10 A | pelvis, right and left leg, through the lower lock | 350 | 18 AWG | XT30 |
| arm cable | tap at the shoulder, tap at the wrist | 150 / 400 | 18, taps 22 AWG | 5264, red and black only |
| leg cable | taps at hip, knee and ankle | 150 / 330 / 450 | 18, taps 22 AWG | 5264, red and black only |

## Data cables

| From | To | Length (mm) | Plug |
|---|---|---:|---|
| Pi 5 | arm adapter | 200 | USB-A to USB-C |
| Pi 5 | leg adapter in the pelvis, through the lower lock | 500 | USB-A to USB-C |
| Pi 5 | ESP32 in the neck, through the upper lock | 350 | USB |
| arm adapter | right and left shoulder pan | 240 | 5264, ground and signal |
| leg adapter | right and left hip yaw | 150 | 5264, ground and signal |
| ESP32 | neck turn, then nod | 100 + 200 | 3-pin, 6 V only |
| Pi 5 | head camera, through both locks | 500 | 22-pin flat cable |
| ESP32 | round displays | 320 | 8-pin |

## Computer, camera and display (v0.12.1)

None of them is decided yet. The power depends on the computer:

| Computer | Supply |
|---|---|
| Jetson Orin Nano Super kit, 7 to 25 W | 12 V straight from the fuse block, own 5 A fuse, to its round DC plug. It then doesn't need the 5 V regulator |
| RK3588 board (Radxa ROCK 5B+) | 5 V regulator, 5 V 5 A, USB-C |
| Raspberry Pi 5 | 5 V regulator, 5 V 5 A, USB-C |

- **Depth camera:** one USB 3 cable from the computer, through the upper lock and the neck ball, about 500 mm. It also carries the power (about 3 W on average, up to 6.5 W for the Orbbec cameras).
- **Round displays:** ESP32, as before. **Flat display:** depends on the model, usually HDMI plus USB, or a flat cable on a Pi.
- With a Jetson, plan about 2 A more from the 12 V converter.

## Still open

- Whether the camera cable and the other head cables fit the neck together. Since v0.12.2 a USB-C plug fits through its own slot.
- Places for the taps in the 3D model, and the way past the knee (the shin has a notch since v0.12.2). Fuse block, regulators and arm adapter have places since v0.12.1.
- Which motion sensor (IMU) sits in the pelvis, and how it talks to the Pi.
- Whether both locks have room for the thicker cables.
- Emergency stop: a switch that cuts only the 12 V of the servos, so the Pi stays on.
- Low battery cut-off.
