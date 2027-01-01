# Standing up from hands and feet

![film](getup_20_poses.mp4)

In simulation only. **This is only the second half of getting up.** A planner first pushes the robot from lying into one fixed pose on hands and feet, which comes from the recording of a person. The network was first taught with tries of the earlier network (`../imitation`), which had learned from the same recording, and then went on with points for the goal. Without the planner it does not get up: 0 of 256 random drops. Getting up without planner and recording: `../from_drop`.

Film: 20 random drops, first try each, real servo torque, real speed.

## State
From lying to standing in two parts:

| Part | Time |
|---|---|
| 1. A planner brings the robot from lying to hands and feet | 2 to 7 s |
| 2. **This network** gets up | about 2 s |

Test: the robot is dropped in a random direction with every joint at a random angle. 20 new drops that were never used for anything before, 32 tries each, real servo torque:

| | |
|---|---|
| The planner reaches hands and feet | 17 of 20 |
| From there the network stands up | 92 % of the tries |
| Whole way, all 20 drops | 78 % |

On the 20 drops of the film (also never trained on) an earlier state stands up in 17 of 20 first tries. The film shows all of them, falls included: `getup_20_poses.mp4`.

Not good yet for the real robot: one gripper is loaded with about 45 N, and the servos turn close to their top speed.

## How it learned
1. It watched an earlier network (`../imitation`) to begin with something that works: `watch_teacher.py`
2. Then points for the goal only: `learn.py`. It starts close to standing, and lower and lower as it gets better. The starting places come from earlier stand-ups (`ladder2.py`, `ladder3.py`)
3. It practises from the states it is really handed over in (`ladder4.py`)
4. It repeats 254,000 moments from successful tries of 52 drops (`whole.py`, `teach.py`) and then goes on with points for the goal
5. The average of many training states is used, because single ones swing between good and bad
6. A pull upward helps some robots and shrinks to zero. The tests never use it

What did not work: outputs limited too tightly (the shoulders could not reach the pose of the foot step), starting from random drops only (it sits up and stays there), and moving both sides together (`possible.py`: at most 20 cm high).

## Files
| File | |
|---|---|
| `world.py` | the task: physics, points, starts |
| `learn.py` | training on the CPU |
| `gpu.py`, `drops.py` | the same task on mjlab for an NVIDIA GPU, with friction, weight, servo strength and delay varied |
| `steps.py`, `check.py`, `after_planner.py` | tests |
| `together.py` | the way before, with the earlier network for the foot step |
| `whole.py`, `teach.py`, `replay.py` | lesson from successful tries, and a test that the recorded outputs really lead there |
| `average.py` | average of several states of a network |
| `hint.py` | the foot step of the earlier network as a small extra signal |

```
python drops.py
python gpu.py --name getup_gpu --start kept/policy.npz --pull 0.3
python check.py runs/getup_gpu/policy.npz
```
The movement files (`.npz`) are not in git, because some come from recordings of people. `gpu.py` was only tried on a CPU with a few robots so far.

Points after the getup task of [mjlab playground](https://github.com/mujocolab/mjlab_playground) (Apache 2.0). Ideas from [HoST](https://arxiv.org/abs/2502.08378) (helping pull), [HumanUP](https://arxiv.org/abs/2502.12152) (first find a way, then clean it up) and [Unified Humanoid Get-Up](https://arxiv.org/abs/2512.12230) (both sides together).
