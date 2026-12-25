# 2D drawings, Ronin v0.12.3

A3 sheets in first-angle projection (top view below the front view), all sizes in mm.
Each part sheet has five views, a 3D view, the outer dimensions and a table of the round holes.

| Set | Sheets | File |
|---|---:|---|
| Whole robots, with joint heights and ranges | 5 | [robots](ronin_v0.12.3_1_robots.pdf) |
| Legs | 14 | [legs](ronin_v0.12.3_2_legs.pdf) |
| Torso | 7 | [torso](ronin_v0.12.3_3_torso.pdf) |
| Arms | 9 | [arms](ronin_v0.12.3_4_arms.pdf) |
| Jaw hand | 4 | [jaw hand](ronin_v0.12.3_5_jaw_hand.pdf) |
| Three-finger hand | 11 | [three-finger hand](ronin_v0.12.3_6_three_finger_hand.pdf) |
| Head and dock | 12 | [head and dock](ronin_v0.12.3_7_head_and_dock.pdf) |

![Drawing of the hip fork](preview.png)

- **DXF:** [dxf](dxf) has every printed part at 1:1, with the hole circles on their own layer.
- **Left parts** are mirror images of the right parts, so only the right one is drawn.
- **No tolerances are set.** The drawings are made from the STL files. Check bearing seats and screw holes on a test print.
- **SO-101 parts** (thigh, upper arm, forearm, brackets) come from coarser STL files. Their drawings show stray lines and some have
  no hole table. Use the original CAD files of TheRobotStudio for those.

Make them again after a design change: `python tools/drawings.py` in the main folder.
