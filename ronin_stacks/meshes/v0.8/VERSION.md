# Ronin v0.8

One STL per part, in metres, in the part's own axes. `ronin_<stack>_v0.8_scene.xml` places them.

**Changed from the original (v0.7.3r, the files directly in `meshes/`)**
- Hips 45 mm from the centre line (was 63.3), with the foot yaw servo moved up to a hip yaw joint on a 6806 bearing.
- Two servos in each shin share ankle pitch and roll through pushrods.
- Springs at the knees (0.5 N/mm, 45 mm free) and shoulders (1.1 N/mm, 40 mm free).
- New feet, 76 x 150 mm sole.
- Quick-change wrist with a parallel jaw (right) and a simple three-finger hand (left).
- Katana left out. Robu's small arms are not placed in these files.

**Servos:** 24 x Feetech STS3215-C018 (12 V, 1:345, 30 kg cm stall, 10 kg cm rated).

**Simulated in MuJoCo (humanoid, no balance control, estimated masses and friction)**
- Stands, squats 60 mm, stands on one foot for 2 s, and steps in place at 4 s per two steps.
- Falls when stepping in place at 2.8 s per two steps.
- Cannot squat 100 mm: the knee stops at 75 degrees.

Nothing has been built. Have someone qualified check it before use.
