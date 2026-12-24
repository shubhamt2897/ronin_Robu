# Ronin v0.11

**Robot files**

| Robot | File |
|---|---|
| Biped, legs and pelvis only, the first training robot | `ronin_biped_v0.11_scene.xml` (made by `make_biped.py`) |
| Humanoid | `ronin_humanoid_v0.11_jaw_scene.xml` or `_three_finger_scene.xml` |
| Humanoid with 34 cm arms, simulation only, planned for v0.12 | `..._short_arms_scene.xml` |
| Desk bimanual | `ronin_desk_bimanual_v0.11_jaw_scene.xml` or `_three_finger_scene.xml` |
| Desk companion | `ronin_desk_companion_v0.11_scene.xml` |

Files without a hand in the name have a jaw on one arm and a three-finger hand on the other. `matching_hands.py` makes the others from them.
Parts list: [BOM](../../docs/bom/BOM_v0.11.md). Drawings: [drawings](../../docs/drawings/README.md).

**One clear place for every locking pin.** Waist, neck and dock now lock in the same way:
1. Lower the module turned 30 degrees.
2. Twist it until it hits the stop. It then faces forward. The dock has this stop now too.
3. Push the locking pin (one M3 x 25 screw) into the block at the back. An engraved arrow points to it.

**Print again if you printed an older version:** `chest`, `pelvis`, `collar`, `dock`.
**Print setting:** the chest now needs 5 walls and 25 % infill.

**Head:** two movements, as in v0.10. Turn 90 degrees each way (`neck_yaw`), nod 25 degrees down and 20 up (`neck_tilt`).
How to assemble the neck is in the [v0.10 notes](../v0.10/README.md).

**Walking:** the shape of the legs did not change. The older videos used a slow test motion that parked the body over one foot at a time. The new walk is planned like a normal walk and is about 4 times faster.
A trained walk replaces it since then, see [learning](../../learning/README.md). Knee and hip pitch servos run above their rated load in faster walks, so keep those short.

Mass 4.85 kg (estimate). Nothing has been built. Have someone qualified check it before use.
