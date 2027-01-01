# Getting up from any lying pose

Simulation only, not solved yet. The robot is dropped in a random direction with every joint at a random angle and has to stand up. No planner, no recording of a person, no earlier network: points only for being upright, high up and standing still.

![film](getup_with_pull.mp4)

The film shows 20 drops chosen by lot, with an invisible pull that carries 70 % of the weight.

## State (256 new drops per test, real servo torque)
| Helping pull | 18 million steps (film) | 31 million | 36 million |
|---|---|---|---|
| 70 % of the weight | 237 | 213 | 233 |
| 60 % | 37 | 129 | 168 |
| 50 % | 0 | 0 | 1 |
| none | 0 | 0 | 0 |

The film shows the state at 18 million steps. With the pull the robot rises from the floor in under a second. That way up does not work without the pull: practised backwards from standing without pull, it only works from the last 0.2 seconds.

The pull is only there for learning and shrinks when more than 60 % stand up in a test without random tries, separately for back, front and side.

## What made the difference
- Random tries are large while lying and small near standing. With one size for all, even a standing robot fell within a second
- Fixed shares of practice, up to 36 million steps: 45 % drops, 30 % random poses let go in the air at any height, 15 % states it got into itself, 10 % standing
- Sitting on the floor earns little, weight on the feet earns more. Before, the robot sat upright and stayed there
- Lying and upright robots count alike, or falls from standing drown out every small step on the ground
- One learning rate per round

## What did not work
| Tried | Result |
|---|---|
| Less and less pull | stops at about 60 % of the weight |
| Practising from half-high poses without pull | 0 to 6 % stand up |
| Practising its own ways up backwards, without pull | works from 0.2 seconds before standing, about 20 % from 0.3 seconds, almost never earlier |

## Files
| File | |
|---|---|
| `world.py` | the task: physics, points, starts |
| `learn.py` | training (PPO) on the CPU |
| `pulls.py` | test on new drops, with and without the pull |
| `heights.py`, `points.py` | from which height it gets up without pull, and what each pose earns |
| `trace.py` | its own ways up, for practising backwards |
| `rests.py`, `lower.py` | half-high poses in which it rests by itself |
| `verify.py` | checks of the training code, each with a measurement |
| `check.py`, `film.py`, `to_npz.py` | test without pull, film, export |

```
python learn.py RUN --free --std .3 --std_max .32 --std_min .06 --entropy .001 --kl .02 --lr 5e-5 --gamma .99 --softer .2
python pulls.py runs/RUN/avg.pt
```
Runs on the CPU, about 2,000 steps per second. Trained networks are not in git. `film.py` still holds a folder path of the cloud machine.
