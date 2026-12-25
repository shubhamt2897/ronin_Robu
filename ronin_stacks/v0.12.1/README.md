# Ronin v0.12.1

Same robot as [v0.12](../v0.12/README.md), with bays for different computers, cameras and displays. None of the three is decided yet.

![Bays in the head and the chest](../../docs/images/versions/v0.12.1/electronics_bays.png)

## Pick your parts

| Bay | Drawn in the robot file | Also fits | Print instead |
|---|---|---|---|
| Computer | Jetson Orin Nano Super kit, 103 x 90.5 x 34.8 mm | RK3588 board, 100 x 75 mm (Radxa ROCK 5B+) | `options/cradle_rk3588_100x75.stl` |
| | | Raspberry Pi 5, 85 x 56 mm | `options/cradle_raspberry_pi_5_85x56.stl` |
| Camera | Depth camera, 90 x 25 x 30 mm (Orbbec Gemini 2 or 335), RealSense D435i is 5 mm shorter | Pi Camera Module 3 | `options/head_shell_pi_camera.stl` and `pi_camera_carrier.stl` |
| Display | Two round 1.28 inch displays | One flat display, window 74 x 49.5 mm, board up to 86 x 57 mm | `options/face_plate_flat_display.stl` |

The cradle holds a board by its corners, plus two straps through the slots, so the holes of the board don't matter.
In the 3D Builds design, the cradle and the flat face plate have sliders for other sizes.

## New or changed prints

- `cradle`, `power_tray`, `camera_shelf`: new.
- `chest_tray`: the computer cradle is screwed on top, converter and arm adapter hang below.
- `chest_hatch`: 22 mm deeper box for the plugs of the computer. Use angled plugs.
- `chest`: four pilot holes for the power tray, guide rails trimmed by 2 mm.
- `robu_head_robu_08_head`: window and room for the camera above the face. The crest sits 5 mm higher.
- `foot` and `shin`: slightly thicker, as the robot is 0.3 kg heavier.

## Test results (simulation and stress estimate, nothing built)

- Mass 4.98 kg with jaw hands (v0.12: 4.69).
- Walking without new training: humanoid 151 of 175 tests without a fall (v0.12: 154), biped 152 of 175. All flat walks stay up.
- Hip roll servo (sideways) is at its limit: 1.02 at 4 cm/s and 1.00 at 8 cm/s, where 1.0 is the long-time limit.
- All 30 strength tests reach their target. The closest ones: foot on the toes 2.04 and chest sideways 2.07, target 2.

## Still open

- Real models of the boards: the computer, camera and fuse block are plain boxes with the maker's outer size. Check the plugs before you print.
- The camera needs a USB 3 cable through both the upper lock and the neck ball.
- Cooling of the Jetson in the closed chest.

Have someone qualified check it before use.
