# Getting up from the floor

In simulation only, with the real servo torque. Goal: Ronin gets up by itself from any position it lands in. **Not solved yet.**

![film](from_drop/getup_with_pull.mp4)

Film: 20 random drops, with an invisible pull that carries 70 % of the weight. No planner.

## Status, 1 January 2027

| Way | From random drops | Needs |
|---|---|---|
| [Planner](#planner) | 0 of 3 finished runs at real torque, 2 of 2 at 2× torque | too slow for the robot |
| [Like a person](imitation/README.md) | gets up from hands and feet | a planner for the first part, recordings of people |
| [From hands and feet](discover/README.md) | 92 % from hands and feet, 78 % of the whole way | a planner for the first part |
| [**From any lying pose**](from_drop/README.md) | **without help 0 of 256**, with a pull of 60 % of the weight 168, of 70 % 233 | nothing else, one network |

The last one is the way to the goal: one network, no planner, no recordings. What is missing is getting up without the pull.

**What is known**
- From hands and feet, the robot can get up with its real servos
- With the pull, the network learned a way up that only works with the pull. Taking the pull away step by step stops at about 60 %
- Between 32 and 48 cm of torso height there is hardly any pose in which the robot can rest. It has to pass this part in one movement

**Next:** training without the pull, on a graphics card with many more robots at once.

Trained networks and movement files of the three learned ways are not in git.

## Planner

![film](getup_random_drops.mp4)

| Part | Real servo torque (1.0×) | More torque |
|---|---|---|
| Back → front (roll over) | works | |
| Front → kneeling | works | |
| Half kneel → standing | works | |
| Kneeling → standing | not yet | works at 2× (1 of 2 tries) |
| Random drops, runs that finished | 0 of 3 | 1.25×: 0 of 1, 1.5×: 1 of 1, 2×: 2 of 2 |
| Random drops, stopped by the time limit, result unknown | 1 | 1.5×: 3 |

At 2× it also gets up from the front (1 of 1), from the back not yet (0 of 1). So few runs show what is possible, not how reliable it is.

The best way it found: lean to the side, push up with **one arm**, put a foot under the body.

| File | What it does |
|---|---|
| `mpc.py` | the planner: 20 times a second it tries about 100 continuations and takes the best. Works from any position, too slow for the robot |
| `whole.py` | one run: `python whole.py random 2 4 out.npz` (start, torque, seed, file) |
| `show.py` | film of it: `MUJOCO_GL=egl python show.py out.mp4 out.npz` |
| `stage.py`, `roll.py`, `path.py`, `path_half.py` | fixed movements for single parts |
| `env.py`, `search.py` | the robot with all 20 leg and arm servos, start positions |
