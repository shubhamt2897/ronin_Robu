# Parts list, Ronin v0.11

Quantities are counted from the robot files. The desk versions and the biped reuse the same parts as the humanoid.
The biped has no chest, so its battery and electronics stay on the bench and connect by cable.
Nothing has been built yet, so check each part before you order. The same table for a spreadsheet: [BOM_v0.11.csv](BOM_v0.11.csv). Drawings: [drawings](../drawings/README.md).

## Printed parts

Weights are estimates for the given print settings. **L** marks how many of the pieces are mirror images.
Both hands are always the same: print two jaw hands **or** two three-finger hands.

### Legs

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/pelvis.png" width="90"> | **Pelvis**<br>`pelvis.stl` | [RN-011-06](../drawings/ronin_v0.11_2_legs.pdf#page=1) | PETG | 5 / 60 % | 184 | 1 |  |  | 1 |
| <img src="img/hip_ring_r.png" width="90"> | **Hip bearing ring**<br>`hip_ring_r.stl` | [RN-011-07](../drawings/ronin_v0.11_2_legs.pdf#page=2) | PETG | 4 / 40 % | 13 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/yaw_link_r.png" width="90"> | **Hip yaw link**<br>`yaw_link_r.stl` | [RN-011-08](../drawings/ronin_v0.11_2_legs.pdf#page=3) | PETG | 4 / 25 % | 44 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/roll_cap_r.png" width="90"> | **Hip roll cap**<br>`roll_cap_r.stl` | [RN-011-09](../drawings/ronin_v0.11_2_legs.pdf#page=4) | PETG or PA12 SLS | 6 / 100 % | 3 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/roll_crank_r.png" width="90"> | **Hip roll crank**<br>`roll_crank_r.stl` | [RN-011-10](../drawings/ronin_v0.11_2_legs.pdf#page=5) | PETG or machined 6061-T6 | 6 / 100 % | 11 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/roll_link_r.png" width="90"> | **Hip roll link**<br>`roll_link_r.stl` | [RN-011-11](../drawings/ronin_v0.11_2_legs.pdf#page=6) | PETG or machined 6061-T6 | 6 / 100 % | 3 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/hip_fork_r.png" width="90"> | **Hip fork**<br>`hip_fork_r.stl` | [RN-011-12](../drawings/ronin_v0.11_2_legs.pdf#page=7) | PETG or PA12 SLS | 6 / 100 % | 110 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/thigh_r.png" width="90"> | **Thigh**<br>`thigh_r.stl` | [RN-011-13](../drawings/ronin_v0.11_2_legs.pdf#page=8) | PLA | 4 / 40 % | 49 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/shin_r.png" width="90"> | **Shin**<br>`shin_r.stl` | [RN-011-14](../drawings/ronin_v0.11_2_legs.pdf#page=9) | PETG | 6 / 100 % | 100 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/crank_a_r.png" width="90"> | **Ankle crank**<br>`crank_a_r.stl` | [RN-011-15](../drawings/ronin_v0.11_2_legs.pdf#page=10) | PETG | 6 / 100 % | 5 | 4 (2 L) |  |  | 4 (2 L) |
| <img src="img/cross_r.png" width="90"> | **Ankle cross**<br>`cross_r.stl` | [RN-011-16](../drawings/ronin_v0.11_2_legs.pdf#page=11) | PETG | 6 / 100 % | 15 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/foot_r.png" width="90"> | **Foot**<br>`foot_r.stl` | [RN-011-17](../drawings/ronin_v0.11_2_legs.pdf#page=12) | PETG | 5 / 70 % | 139 | 2 (1 L) |  |  | 2 (1 L) |
| <img src="img/foot_pad_r.png" width="90"> | **Foot pad**<br>`foot_pad_r.stl` | [RN-011-18](../drawings/ronin_v0.11_2_legs.pdf#page=13) | TPU or cut 2 mm rubber sheet | 3 / 100 % | 25 | 2 (1 L) |  |  | 2 (1 L) |

### Legs and arms

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/hip_clip_r.png" width="90"> | **Cable clip**<br>`hip_clip_r.stl` | [RN-011-19](../drawings/ronin_v0.11_2_legs.pdf#page=14) | PETG or TPU | 3 / 100 % | 1 | 8 (4 L) | 4 (2 L) |  | 4 (2 L) |

### Torso

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/chest.png" width="90"> | **Chest**<br>`chest.stl` | [RN-011-20](../drawings/ronin_v0.11_3_torso.pdf#page=1) | PETG | 5 / 25 % | 401 | 1 | 1 |  |  |
| <img src="img/chest_plate.png" width="90"> | **Chest front plate**<br>`chest_plate.stl` | [RN-011-21](../drawings/ronin_v0.11_3_torso.pdf#page=2) | PETG | 3 / 25 % | 41 | 1 | 1 |  |  |
| <img src="img/chest_hatch.png" width="90"> | **Rear hatch**<br>`chest_hatch.stl` | [RN-011-22](../drawings/ronin_v0.11_3_torso.pdf#page=3) | PETG | 3 / 25 % | 34 | 1 | 1 |  |  |
| <img src="img/chest_tray.png" width="90"> | **Electronics tray**<br>`chest_tray.stl` | [RN-011-23](../drawings/ronin_v0.11_3_torso.pdf#page=4) | PETG | 3 / 40 % | 23 | 1 | 1 |  |  |
| <img src="img/pod_r.png" width="90"> | **Shoulder pod**<br>`pod_r.stl` | [RN-011-24](../drawings/ronin_v0.11_3_torso.pdf#page=5) | PETG | 5 / 40 % | 62 | 2 (1 L) | 2 (1 L) |  |  |

### Arms

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/spindle_r.png" width="90"> | **Shoulder spindle**<br>`spindle_r.stl` | [RN-011-25](../drawings/ronin_v0.11_4_arms.pdf#page=1) | PETG or machined 6061-T6 | 6 / 100 % | 9 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/armr_shoulder_motor_holder_base.png" width="90"> | **Shoulder servo holder**<br>`armr_shoulder_motor_holder_base.stl` | [RN-011-26](../drawings/ronin_v0.11_4_arms.pdf#page=2) | PLA | 4 / 40 % | 12 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/armr_shoulder_rotation_pitch.png" width="90"> | **Shoulder pitch bracket (SO-101)**<br>`armr_shoulder_rotation_pitch.stl` | [RN-011-27](../drawings/ronin_v0.11_4_arms.pdf#page=3) | PLA | not fixed | 52 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/armr_upper_arm_upper_arm.png" width="90"> | **Upper arm**<br>`armr_upper_arm_upper_arm.stl` | [RN-011-28](../drawings/ronin_v0.11_4_arms.pdf#page=4) | PLA | 4 / 40 % | 49 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/arm_guard_r.png" width="90"> | **Spring guard**<br>`arm_guard_r.stl` | [RN-011-29](../drawings/ronin_v0.11_4_arms.pdf#page=5) | PETG or PA12 SLS | 3 / 100 % | 7 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/armr_lower_arm_under_arm.png" width="90"> | **Forearm (SO-101)**<br>`armr_lower_arm_under_arm.stl` | [RN-011-30](../drawings/ronin_v0.11_4_arms.pdf#page=6) | PLA | not fixed | 69 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/armr_lower_arm_motor_holder_wrist.png" width="90"> | **Wrist servo holder (SO-101)**<br>`armr_lower_arm_motor_holder_wrist.stl` | [RN-011-31](../drawings/ronin_v0.11_4_arms.pdf#page=7) | PLA | not fixed | 17 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/armr_wrist_wrist_roll_pitch.png" width="90"> | **Wrist bracket (SO-101)**<br>`armr_wrist_wrist_roll_pitch.stl` | [RN-011-32](../drawings/ronin_v0.11_4_arms.pdf#page=8) | PLA | not fixed | 34 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/hand_mount_r.png" width="90"> | **Quick-change wrist mount**<br>`hand_mount_r.stl` | [RN-011-33](../drawings/ronin_v0.11_4_arms.pdf#page=9) | PETG or PA12 SLS | 4 / 40 % | 26 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/hand_key_r.png" width="90"> | **Hand coupler**<br>`hand_key_r.stl` | [RN-011-34](../drawings/ronin_v0.11_4_arms.pdf#page=10) | PETG or PA12 SLS | 6 / 100 % | 2 | 2 (1 L) | 2 (1 L) |  |  |

### Jaw hand (for two hands)

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/jaw_palm.png" width="90"> | **Jaw palm**<br>`jaw_palm.stl` | [RN-011-35](../drawings/ronin_v0.11_5_jaw_hand.pdf#page=1) | PETG or PA12 SLS | 3 / 20 % | 27 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/jaw_cover.png" width="90"> | **Jaw cover**<br>`jaw_cover.stl` | [RN-011-36](../drawings/ronin_v0.11_5_jaw_hand.pdf#page=2) | PETG or PA12 SLS | 4 / 40 % | 2 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/jaw_a.png" width="90"> | **Jaw finger**<br>`jaw_a.stl` | [RN-011-37](../drawings/ronin_v0.11_5_jaw_hand.pdf#page=3) | PETG or PA12 SLS | 4 / 40 % | 18 | 4 (2 L) | 4 (2 L) |  |  |
| <img src="img/hand_gear_r.png" width="90"> | **Pinion, 16 teeth**<br>`hand_gear_r.stl` | [RN-011-38](../drawings/ronin_v0.11_5_jaw_hand.pdf#page=4) | PETG or PA12 SLS | 6 / 100 % | 7 | 2 (1 L) | 2 (1 L) |  |  |

### Three-finger hand (for two hands)

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/ada_palm.png" width="90"> | **Three-finger palm**<br>`ada_palm.stl` | [RN-011-39](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=1) | PETG or PA12 SLS | 3 / 15 % | 27 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/ada_cover.png" width="90"> | **Three-finger cover**<br>`ada_cover.stl` | [RN-011-40](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=2) | PETG or PA12 SLS | 5 / 50 % | 14 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/ada_rack_pair.png" width="90"> | **Rack for two fingers**<br>`ada_rack_pair.stl` | [RN-011-41](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=3) | PETG or PA12 SLS | 6 / 100 % | 7 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/ada_rack_single.png" width="90"> | **Rack for one finger**<br>`ada_rack_single.stl` | [RN-011-42](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=4) | PETG or PA12 SLS | 6 / 100 % | 6 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/hand_gear_l.png" width="90"> | **Pinion, 14 teeth**<br>`hand_gear_l.stl` | [RN-011-43](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=5) | PETG or PA12 SLS | 6 / 100 % | 6 | 2 (1 L) | 2 (1 L) |  |  |
| <img src="img/ada_a_near.png" width="90"> | **Finger, near link**<br>`ada_a_near.stl` | [RN-011-44](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=6) | PETG or PA12 SLS | 5 / 60 % | 4 | 6 (3 L) | 6 (3 L) |  |  |
| <img src="img/ada_a_tip.png" width="90"> | **Finger, tip link**<br>`ada_a_tip.stl` | [RN-011-45](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=7) | PETG or PA12 SLS | 6 / 100 % | 5 | 6 (3 L) | 6 (3 L) |  |  |
| <img src="img/ada_a_pad.png" width="90"> | **Fingertip pad**<br>`ada_a_pad.stl` | [RN-011-46](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=8) | TPU 95A | 3 / 40 % | 1 | 6 (3 L) | 6 (3 L) |  |  |
| <img src="img/ada_a_crank.png" width="90"> | **Finger crank**<br>`ada_a_crank.stl` | [RN-011-47](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=9) | PETG or PA12 SLS | 6 / 100 % | 3 | 6 (3 L) | 6 (3 L) |  |  |
| <img src="img/ada_a_rod.png" width="90"> | **Finger rod**<br>`ada_a_rod.stl` | [RN-011-48](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=10) | PETG or PA12 SLS | 5 / 100 % | 1 | 6 (3 L) | 6 (3 L) |  |  |
| <img src="img/ada_a_bar.png" width="90"> | **Finger parallel bar**<br>`ada_a_bar.stl` | [RN-011-49](../drawings/ronin_v0.11_6_three_finger_hand.pdf#page=11) | PETG or PA12 SLS | 5 / 100 % | 1 | 6 (3 L) | 6 (3 L) |  |  |

### Head

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/collar.png" width="90"> | **Neck collar**<br>`collar.stl` | [RN-011-50](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=1) | PETG | 4 / 25 % | 66 | 1 | 1 | 1 |  |
| <img src="img/neck_yoke.png" width="90"> | **Neck yoke**<br>`neck_yoke.stl` | [RN-011-51](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=2) | PETG | 4 / 40 % | 33 | 1 | 1 | 1 |  |
| <img src="img/neck_ring.png" width="90"> | **Neck bearing ring**<br>`neck_ring.stl` | [RN-011-52](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=3) | PETG | 4 / 100 % | 1 | 1 | 1 | 1 |  |
| <img src="img/tilt_horn.png" width="90"> | **Tilt bracket, servo side**<br>`tilt_horn.stl` | [RN-011-53](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=4) | PETG | 4 / 60 % | 11 | 1 | 1 | 1 |  |
| <img src="img/tilt_pivot.png" width="90"> | **Tilt bracket, bearing side**<br>`tilt_pivot.stl` | [RN-011-54](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=5) | PETG | 4 / 60 % | 10 | 1 | 1 | 1 |  |
| <img src="img/robu_head_robu_08_head.png" width="90"> | **Head shell**<br>`robu_head_robu_08_head.stl` | [RN-011-55](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=6) | PLA | not fixed | 102 | 1 | 1 | 1 |  |
| <img src="img/robu_head_robu_09_head_back_cover.png" width="90"> | **Head back cover**<br>`robu_head_robu_09_head_back_cover.stl` | [RN-011-56](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=7) | PLA | not fixed | 34 | 1 | 1 | 1 |  |
| <img src="img/robu_head_robu_10a_face_dual_round.png" width="90"> | **Face plate**<br>`robu_head_robu_10a_face_dual_round.stl` | [RN-011-57](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=8) | PLA | not fixed | 32 | 1 | 1 | 1 |  |
| <img src="img/robu_head_robu_11a_cam_carrier_picam.png" width="90"> | **Camera carrier**<br>`robu_head_robu_11a_cam_carrier_picam.stl` | [RN-011-58](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=9) | PLA | not fixed | 3 | 1 | 1 | 1 |  |
| <img src="img/robu_head_robu_12_crest.png" width="90"> | **Crest**<br>`robu_head_robu_12_crest.stl` | [RN-011-59](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=10) | PLA | not fixed | 3 | 1 | 1 | 1 |  |

### Dock

| | Part | Drawing | Material | Walls / infill | g each | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| <img src="img/dock.png" width="90"> | **Desk dock**<br>`dock.stl` | [RN-011-60](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=11) | PLA | not fixed | 185 |  | 1 | 1 |  |
| <img src="img/dock_sled.png" width="90"> | **Dock electronics sled**<br>`dock_sled.stl` | [RN-011-61](../drawings/ronin_v0.11_7_head_and_dock.pdf#page=12) | PLA | not fixed | 78 |  | 1 | 1 |  |

Filament with jaw hands, without supports: about 2.9 kg humanoid, 1.9 kg desk bimanual, 0.6 kg desk companion, 1.2 kg biped.

## Bought parts

### Servos

| Part | Used for | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---:|---:|---:|---:|
| Feetech STS3215-C018, 12 V, 30 kg cm (not the 7.4 V C001) | hips, ankles, arms, hands | 22 | 12 |  | 10 |
| Feetech STS3250, 12 V, 50 kg cm | knees | 2 |  |  | 2 |
| Feetech SCS0009 or Waveshare SC09, 6 V, 2.3 kg cm. Never on 12 V | neck: turn and nod | 2 | 2 | 2 |  |

### Bearings, rods and springs

| Part | Used for | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---:|---:|---:|---:|
| Bearing 6806-2RS, 30 x 42 x 7 mm | hip yaw, shoulders, neck | 5 | 3 | 1 | 2 |
| Flanged bearing F694ZZ, 4 x 11 x 4 mm | ankles, hip roll | 12 |  |  | 12 |
| Bearing 693ZZ, 3 x 8 x 4 mm | hip crank links, head nod | 5 | 1 | 1 | 4 |
| M3 rod with two ball rod ends, 133 mm between centres | ankle, long rod | 2 |  |  | 2 |
| M3 rod with two ball rod ends, 81.8 mm between centres | ankle, short rod | 2 |  |  | 2 |
| Extension spring, 1.1 N/mm, 40 mm free, with a wire hook | shoulders | 2 | 2 |  |  |

### Screws and inserts

| Part | Used for | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---:|---:|---:|---:|
| M3 x 25 screw | locking pins: waist, neck, dock | 2 | 2 | 1 |  |
| M4 x 12 screw | through the F694ZZ bearings | 12 |  |  | 12 |
| M3 x 18 screw | hip crank links | 4 |  |  | 4 |
| M3 x 12 screw | head nod bearing | 1 | 1 | 1 |  |
| M4 screw and brass insert, length not fixed yet | shoulder pods, six each | 12 | 12 |  |  |
| M4 brass insert | hip yaw link, front roll screw | 2 |  |  | 2 |
| M3 screw, length not fixed yet | rear hatch | 1 | 1 |  |  |
| M3 screw, length not fixed yet | tilt brackets to the head floor | 4 | 4 | 4 |  |
| M2.5 screw, length not fixed yet | neck bearing | 3 | 3 | 3 |  |
| M2 screw, length not fixed yet | neck ring | 4 | 4 | 4 |  |
| Case screw set STS3215: 2.0 mm self-tapping | one set for each servo | 22 | 12 |  | 10 |
| Case screw set STS3250: M2 machine screws | one set for each servo | 2 |  |  | 2 |

### Electronics

| Part | Used for | Humanoid | Desk bimanual | Desk companion | Biped (legs only) |
|---|---|---:|---:|---:|---:|
| Raspberry Pi 5 | main computer | 1 | 1 | 1 | 1 |
| ESP32 board | round displays and neck servos | 1 | 1 | 1 |  |
| Raspberry Pi Camera Module 3 | head camera | 1 | 1 | 1 |  |
| Pair of round displays | eyes | 1 | 1 | 1 |  |
| Serial bus servo board (USB) | servo chains | 1 | 1 |  | 1 |
| Bus board with IMU | pelvis | 1 |  |  | 1 |
| 3S battery, 35 x 25 x 106 mm bay | power | 1 | 1 |  | 1 |
| DC-DC converter, 9 to 13 V in, 12 V 20 A out | keeps a full pack (12.6 V) off the STS3250 | 1 | 1 |  | 1 |
| Fuse, switch and XT30 charge plug | back panel | 1 | 1 |  | 1 |
| 5 V 5 A supply for the Pi (no place in the model yet) | Pi 5 | 1 | 1 | 1 | 1 |
| 6 V supply for the neck servos (no place in the model yet) | neck | 1 | 1 | 1 |  |

### Three-finger hand, for each hand

| Part | Used for | Per hand |
|---|---|---:|
| Steel pin 3 x 18 mm | finger base | 3 |
| Steel pin 3 x 14 mm | knuckle | 3 |
| Steel pin 3 x 10 mm | finger foot | 3 |
| M3 x 8 screw | bars and rod | 9 |
| M3 x 6 screw | rod, top | 3 |
| NBR O-ring 22 x 1 mm | finger return | 3 |

Cables and plugs: [wiring list](../wiring_v0.10.md), still valid for v0.11.
