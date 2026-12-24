# Learning to walk

Trains and tests walking for Ronin **v0.11** in MuJoCo, with PPO from
[Stable-Baselines3](https://github.com/DLR-RM/stable-baselines3). Everything runs on the CPU.

![Trained walk](images/walk.gif)

## Start

```
cd learning
pip install -r requirements.txt
python play.py          # live test window, uses the trained policy that comes with the repo
python evaluate.py      # 25 automatic tests and a report
python train.py --name walk1 --resume-pretrained      # fine-tune the supplied policy
```

[Full video](images/walk.mp4): side, front, speed changes, a push and uneven ground.

`play.py` and `evaluate.py` only need mujoco, numpy, scipy and pillow. PyTorch and Stable-Baselines3 are only for training.

## Live test window: `play.py`

![Test window](images/window.png)

- **Walk:** drag the dot to drive, or use the sliders and speed buttons. The speeds are those of the whole robot.
  "Random velocity" gives it a new velocity to follow every 4 to 8 s, as in training. The graph compares asked and actual velocity.
- **Ground and pushes:** pushes from four sides, slopes, uneven ground, floor grip, battery power, extra weight, and the hands
  (parallel jaw or three-finger, the same on both arms).
- **Servos:** load of each leg servo. Switches for two servos on each knee, and for RL on or off.
- **Tests:** single test cases or all of them.
- **Keys in the MuJoCo window:** arrows change speed and turning, space pushes, backspace resets.

## Automatic tests: `evaluate.py`

```
python evaluate.py --run walk1              # your own training run
python evaluate.py --two-knee               # same policy with two servos on each knee
python evaluate.py --hands three_finger     # three-finger hands
python evaluate.py --plan-only              # planned gait without RL, for comparison
python evaluate.py --only slope --video     # some tests only, and save GIFs
```

The report is saved in `results/`.

## Results of the supplied policy

Stayed up in **123 of 125 runs** (planned gait without RL: 50 of 125). The two falls were with 2 degree errors in every joint.
With two knee servos: 125 of 125. Three-finger hands: 124 of 125.

Average servo load compared with its rating (1.0), for the busiest leg:

| Test | Knee, one servo | Knee, two servos | Hip pitch | Hip roll |
|---|---:|---:|---:|---:|
| slow walk 4 cm/s | 0.94 | 0.77 | 1.08 | 1.07 |
| walk 8 cm/s | 1.16 | 0.97 | 1.27 | 1.05 |
| walk 12 cm/s | 1.38 | 1.11 | 1.34 | 1.14 |
| fast walk 16 cm/s | 1.57 | 1.28 | 1.47 | 1.14 |

- **One knee servo is enough to walk**, but above about 4 cm/s it runs over its rating, so keep faster walks short.
- **The hip pitch servo is the busiest joint**, even when standing (1.08). The hip axis sits 4 to 5 cm in front of the ankle, with
  the body's weight behind it. A second knee servo does not help there.
- Standing leg: the knee stays at 11 to 15 degrees at 8 cm/s. The leg still slopes because of the hip position.


## Training: `train.py`

```
python train.py --name walk1                       # from scratch
python train.py --name walk2 --resume walk1        # continue an earlier run
python train.py --name twoknee --two-knee --resume-pretrained
```

A new policy is saved after every 1 % of the run, so you can open `play.py --run walk1` while it is still training.
On 2 cloud CPU cores it did about 5,000 steps per second. More cores are faster.
The supplied policy took 29 million steps, including earlier versions of the gait.

**How it works**

1. `make_reference.py` plans a natural walking cycle for each speed: body upright with a 4 degree lean, the standing knee almost
   straight (10 to 15 degrees), the swinging knee at 45, feet lifted 17 mm, arms swinging against the legs.
2. The policy adds small corrections to that plan 50 times per second. It sees only what the real robot can measure:
   IMU, servo angles and speeds, the command, the step clock and its own last outputs.
3. 256 robots practise at once with random friction, weight, slope, pushes, servo strength, joint errors and signal delay.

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
