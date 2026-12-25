# Training experiments

Results that are kept for the record but are not the default.

| Date | Run | Result |
|---|---|---|
| 24 Dec 2026 | Biped, `--stage obstacles`, 10 million steps from the supplied biped policy. Best checkpoint (9.5 million) | No gain, see below |

Runs without a fall, out of 12, at 6 to 11.5 cm/s:

| Obstacle | Supplied biped walk | After this training |
|---|---:|---:|
| Road bump 10 mm | 12 | 12 |
| Road bump 15 mm | 7 | 7 |
| Road bump 20 mm | 2 | 2 |
| Road bump 30 mm | 0 | 0 |
| Platform 10 mm | 11 | 10 |
| Platform 15 mm | 2 | 3 |
| Platform 20 mm | 0 | 0 |

**Why:** the steps are 7 to 10 cm long, but the foot is 15 cm long. It lands half on the edge and tips. The robot also cannot see the edge.
**Next idea:** let the robot measure the ground in front of it, and plan one longer, higher step that puts the whole foot on the obstacle.
