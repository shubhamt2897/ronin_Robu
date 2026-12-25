# Hip redesign, layout A: draft of the new fork

- `index.html`: 3D comparison of the hip in v0.11, layout A and layout B, with walk, full swing, sideways and take-apart animations. Needs internet for three.js. Open it with a double click.
- `hip_fork_a_draft.stl` (mm) and `.part.txt` (CAD source, 3D Builds): final shape for v0.12, strength-tested in simulation. Print the one in `ronin_stacks/v0.12/meshes`.

Checked so far:
- The pitch servo fits in its pocket. The fork, servo and thigh clear the hip over the full roll range.
- Hip pitch from 100 degrees forward to 20 back, with at least 1.8 mm between fork and thigh. At 30 back they touch, as in v0.11.
- Fork and yaw link change for each leg. The thigh stays, the robot stands 8 mm taller. Load at 12 cm/s: hip 0.72, knee 0.94, sideways servo 0.84.
- Sideways drive (crank and link) over the full tilt, 25 degrees out to 12 in: the crank passes the fork with 2.1 mm. In v0.11 and in the first draft it was only 0.5 mm.
- Layout B, block sketch: the thigh hits the fork beyond about 80 degrees forward, and the fork still needs cut-outs for crank and link.
