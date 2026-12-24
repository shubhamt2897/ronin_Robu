# Ronin v0.9

One STL per part in `meshes/`, in metres, in the part's own axes. `ronin_<stack>_v0.9_scene.xml` places them.

**Changed from v0.8**
- Hip roll goes through a crank and link, about 2.1:1, from the same servo.
- Knees use a Feetech STS3250 and bend to 110 degrees. The knee springs are gone.
- Shoulders: a pod bolted to the chest side with six M4 screws, with a 6806 bearing at the pan joint.
- New tapered chest with front plate, rear hatch with one screw, electronics tray, round neck collar and skirted pelvis.
- Adaptive three-finger hand on the left arm. Same quick-change wrist.
- Cable clips, plug pockets at the twist-locks, bay for a 12 V converter.
- Stronger feet and shins, because the robot is heavier: 4.87 kg (v0.8: 4.28 kg).

**Shoulder pan zero has moved.** Zero is now the arm straight out to the side. Forward is -88.8 degrees (right) and +88.8 degrees (left).

**In the MuJoCo files** the three-finger hand is one rigid piece, the hip crank is a stronger joint (5.74 N m) rather than a moving link, and the biped has no battery.

Nothing has been built. Have someone qualified check it before use.
