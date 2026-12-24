# Ronin v0.10

**New neck**
- Head sits 25 mm lower. It now also nods: 25 degrees down, 20 degrees up, together with 90 degrees left and right.
- Two Feetech SCS0009 servos (also sold as Waveshare SC09). One turns the neck directly, so the old neck gear, pinion and bearing collar are gone. One tilts the head from inside.
- The neck is a ball centred on the tilt axis. Cables go through it.

**Print again:** `collar`, `chest` (lower inner shoulders), `robu_head_robu_08_head` (slanted lower sides, round opening).
**Print new:** `neck_yoke`, `neck_ring`, `tilt_horn`, `tilt_pivot`.
**No longer used:** `robu_05_bearing_collar`, `robu_06_neck_gear`, `robu_07_pan_pinion`.

**Assembly of the neck**
1. Put `neck_yoke` into the head from above, hub down, and screw the tilt servo to it.
2. Fix `tilt_horn` and `tilt_pivot` to the servo horn, the 693ZZ bearing and the head floor (four M3 screws from below).
3. Push the 6806 bearing onto the hub and screw `neck_ring` under it (four M2 screws).
4. Slide the turning servo into the collar through the rear window and screw its ears from below.
5. Lower the head into the collar, fix the bearing with three M2.5 screws, then the servo's centre screw from above.

**Power:** the SCS0009 takes 4 to 7.4 V. Never plug it into the 12 V servo chain. It needs its own 6 V supply, which has no place in the model yet.

**Before printing:** the ear and shaft positions of the SCS0009 are those of a usual 9 g servo. Measure yours first.

MuJoCo joints: `neck_yaw`, and `neck_tilt` (positive looks down). Mass 4.83 kg (estimate).
Nothing has been built. Have someone qualified check it before use.
