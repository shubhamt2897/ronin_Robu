# Ronin v0.12.2

[v0.12.1](../v0.12.1/README.md) with room for the real cables, and a back door for running from a wall supply.

![Back door, neck and shin](../../docs/images/versions/v0.12.2/cables_and_wall_supply.png)

## New or changed prints

- `neck_yoke`, `neck_ring`, `collar`: larger neck bearing (6808, 40 x 52 x 7 mm) and one wide cable way. A USB-C plug of 6.5 x 11 mm fits through. The old slots were 2.7 mm wide, too narrow for any round USB cable. The head now turns 60 degrees to each side (before: 90), so that the thicker cable isn't pinched.
- `shin`: a notch at the back, 11 x 5 mm, leads the cable past the bulkhead to both ankle servos.
- `options/chest_hatch_wall.stl`: back door for the wall supply, instead of `chest_hatch`. Two XT60E panel plugs, an opening for a network cable, two 40 mm fans. The battery and the 12 V converter stay out.

Everything else, including the `options` for other computers, cameras and displays, is the same as in v0.12.1.
The robot files still carry the battery, as that is the heavier case.

## Test results (simulation and stress estimate, nothing built)

- Mass 5.00 kg with jaw hands.
- Walking without new training: humanoid 152 of 175 tests without a fall, biped 159 of 175.
- Hip roll servo at its limit in slow walks: up to 1.02, where 1.0 is the long-time limit.
- All 30 strength tests reach their target. The closest ones: foot on the toes 2.04, chest sideways 2.07 and shin 2.16, target 2. The neck is at 3.65 or better.

## Still open

- Measure the real plugs, fans and XT60E before printing. They are plain blocks in the design.
- Lead the cable past the knee on the outside, over the knee axis, with about 30 mm of slack. Not drawn yet.
- With two supplies the fuse block has to be split, or a second one is needed.
- A place for the second arm adapter when the battery and converter are back in.

How power, computers and software work together: [control and power](../../docs/control_and_power.md). Have someone qualified check it before use.
