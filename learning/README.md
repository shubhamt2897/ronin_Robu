# Learning to walk

Trains and tests walking for Ronin **v0.11** in MuJoCo, with PPO from
[Stable-Baselines3](https://github.com/DLR-RM/stable-baselines3). Everything runs on the CPU.

| Flat floor | Small steps |
|:---:|:---:|
| ![Trained walk](images/walk.gif) | ![Small steps](images/terrain.gif) |

## Start

```
cd learning
pip install -r requirements.txt
python play.py          # live test window, uses the trained policy that comes with the repo
python evaluate.py      # 31 automatic tests and a report
python train.py --name walk1 --resume-pretrained      # fine-tune the supplied policy
```

[Full video](images/walk.mp4): side, front, small steps, rough ground, hills and speed changes.

`play.py` and `evaluate.py` only need mujoco, numpy, scipy and pillow. PyTorch and Stable-Baselines3 are only for training.

## Live test window: `play.py`

![Test window](images/window.png)

- **Walk:** drag the dot to drive, or use the sliders and speed buttons. The speeds are those of the whole robot.
  "Random velocity" gives it a new velocity to follow every 4 to 8 s, as in training. The graph compares asked and actual velocity.
- **Ground and pushes:** pushes from four sides, slopes, rough ground, small steps, hills, floor grip, battery power, extra
  weight, the hands (parallel jaw or three-finger, the same on both arms) and the arm length (42 or 34 cm).
- **Servos:** load of each leg servo. Switches for two servos on each knee, and for RL on or off.
- **Tests:** single test cases or all of them.
- **Keys in the MuJoCo window:** arrows change speed and turning, space pushes, backspace resets.

## Automatic tests: `evaluate.py`

```
python evaluate.py --run walk1              # your own training run
python evaluate.py --two-knee               # same policy with two servos on each knee
python evaluate.py --hands three_finger     # three-finger hands
python evaluate.py --short-arms             # 34 cm arms
python evaluate.py --plan-only              # planned gait without RL, for comparison
python evaluate.py --only slope --video     # some tests only, and save GIFs
```

The report is saved in `results/`.

## Results of the supplied policy

Stayed up in **146 of 155 runs** with the current 42 cm arms, and also in 146 of 155 with the shorter 34 cm arms.
The planned gait without RL managed 10 of 155.

| Ground (at 8 cm/s) | 42 cm arms | 34 cm arms |
|---|---:|---:|
| slope up 4 deg | 5/5 | 5/5 |
| slope down 4 deg | 5/5 | 5/5 |
| rough ground 5 mm | 5/5 | 5/5 |
| rough ground 10 mm | 5/5 | 5/5 |
| small steps 5 mm | 5/5 | 5/5 |
| small steps 10 mm | 3/5 | 3/5 |
| hills 20 mm | 4/5 | 5/5 |
| hills 40 mm | 2/5 | 0/5 |

- **Feet:** lifted about 28 to 35 mm. Each foot slides about 1 cm per 72 cm walked at 8 cm/s.
- **Weak points:** steps of 10 mm, steep hills (about 5 degrees), 2 degree errors in every joint, and sidestepping to the right,
  which is much slower than asked.

Average servo load compared with its rating (1.0), for the busiest leg, with 34 cm arms:

| Test | Knee, one servo | Knee, two servos | Hip pitch | Hip roll |
|---|---:|---:|---:|---:|
| slow walk 4 cm/s | 0.82 | 0.63 | 1.05 | 0.90 |
| walk 8 cm/s | 1.08 | 0.85 | 1.13 | 0.95 |
| walk 12 cm/s | 1.25 | 1.03 | 1.17 | 1.08 |
| fast walk 16 cm/s | 1.53 | 1.30 | 1.31 | 1.15 |

- One knee servo is enough to walk, but above about 4 cm/s it runs over its rating, so keep faster walks short.
- The hip pitch axis sits 4 to 5 cm in front of the ankle, so its servo is always busy.

## Training: `train.py`

```
python train.py --name walk1                       # from scratch
python train.py --name walk2 --resume walk1        # continue an earlier run
python train.py --name twoknee --two-knee --resume-pretrained
```

A new policy is saved after every 1 % of the run, so you can open `play.py --run walk1` while it is still training.
On 2 cloud CPU cores it did about 5,000 steps per second. More cores are faster.
The supplied policy took 48.5 million steps, including earlier versions of the gait. A copy is kept after every 10 % of a run,
because the last policy is not always the best one.

**How it works**

1. `make_reference.py` plans a natural walking cycle for each speed: body upright with a 4 degree lean, the standing knee almost
   straight (10 to 15 degrees), the swinging knee at 45, feet lifted 25 mm, arms swinging against the legs.
2. The policy adds small corrections to that plan 50 times per second. It sees only what the real robot can measure:
   IMU, servo angles and speeds, the command, the step clock and its own last outputs.
3. 256 robots practise at once with random ground, friction, weight, slope, pushes,
   arm length, servo strength, joint errors and signal delay.

**Rewards (`config.py`)** put style first: upright body, steady body, natural joint motion, left and right feet taking turns,
lifting the feet, flat landings and no crouching. Speed only has to be roughly right, and distance is not rewarded at all.
Jerky motion, slipping, hard landings and falls cost points.

**Torque limits are a hard gate, not a reward:** MuJoCo cuts every servo at its stall torque. Small extra costs keep the average load
down, because a servo overheats above its rated torque. `TORQUE_COSTS = False` in `config.py` trains without them.

## On an NVIDIA GPU: `mjlab_train.py`

The same task for [mjlab](https://github.com/mujocolab/mjlab), with 4096 robots at once. Linux, CUDA 12.4 or newer.

```
pip install -r requirements-mjlab.txt
python mjlab_train.py --name uni1 --pretrained     # start from the supplied policy
python mjlab_train.py --name uni1                  # from scratch
python mjlab_train.py --name uni2 --rough 4        # bumps up to 4 mm
```

Copy `runs/uni1/policy.npz` to your PC and run `python play.py --run uni1`. The script was started and compared with `train.py`
on a CPU only: with the same policy both give nearly the same speed, loads and rewards. A full GPU training has not been run yet.
If the GPU runs out of memory, use fewer robots, for example `--envs 2048`.

## Servo limits used

| Joint | Servo | Stall torque | Rated torque |
|---|---|---:|---:|
| Knee | STS3250 | 4.90 N m | 1.57 N m |
| All others | STS3215-C018 | 2.94 N m | 0.98 N m |
| Hip roll | STS3215-C018 with crank | 5.74 N m | 1.91 N m |

- Torque can never go above stall, and it drops as the servo turns faster.
- **Load** is the average torque compared with the rated torque. Above 1.0 the servo overheats in the long run.
- The servos use a quarter of the position gain in the robot file. Lower the servo's P setting on the real robot to match.

## Before using it on the real robot

- Nothing here has been tested on hardware. Hang the robot from a rope for the first tests and keep a power switch in reach.
- Gear play is not simulated, only fixed joint errors of 1 degree. Measure the play and the reaction time of one real leg, then set
  `joint_zero` and `delay` in `config.py` and train again.
- The robot file's `right_` parts are on the right when you look at the robot's face, so they are on its own left side.
