# Learning to walk

Trains and tests walking for Ronin **v0.12.3** in MuJoCo: the **biped** (legs and pelvis only) and the whole **humanoid**.
It uses PPO, a standard trial-and-error learning method, from [Stable-Baselines3](https://github.com/DLR-RM/stable-baselines3).
Everything runs on the CPU. A version for NVIDIA graphics cards is included.

Training without a planned walk is in its own folder: [learning_v2](learning_v2/README.md).
Both methods explained, with rewards, formulas, graphs and results: [TRAINING.md](TRAINING.md).
Getting up from the floor: [getup](getup/README.md).

## Status, 1 January 2027

| Skill | State in simulation |
|---|---|
| Walking on flat ground | works. Newest: [version 7](VERSIONS.md#7--more-human-like-legs-better-on-uneven-ground), 155 of 175 tests |
| Walking on uneven ground | partly. Version 7: 47 of 90 runs without a fall |
| Getting up from hands and feet | works in 92 % of the tries |
| Getting up from any lying pose | not solved. With a helping pull of 70 % of the weight 233 of 256, without help 0 of 256. [More](getup/README.md) |
| On the real robot | nothing tested yet |

| Biped | Humanoid | Humanoid, uneven ground |
|:---:|:---:|:---:|
| [![Biped](images/biped.gif)](images/biped.mp4) | [![Walk](images/walk.gif)](images/walk.mp4) | [![Terrain](images/terrain.gif)](images/terrain.mp4) |

## Start

```
cd learning
pip install -r requirements.txt
python play.py                  # live test window, uses the trained policy that comes with the repo
python play.py --robot biped    # legs and pelvis only
python evaluate.py              # 35 automatic tests and a report
python train.py --name walk1 --resume-pretrained      # fine-tune the supplied policy
```

`play.py` and `evaluate.py` only need mujoco, numpy, scipy and pillow. PyTorch and Stable-Baselines3 are only for training.

## Compare the methods

Three ways of walking, in the same window and with the same tests. In the window: tab **Method**.

| `--method` | What moves the legs |
|---|---|
| `corrected` (default) | a planned walk, corrected by a trained policy |
| `planned` | the planned walk alone |
| `rewards` | a policy of [learning_v2](learning_v2/README.md): no plan, everything learned |

```
python play.py --robot biped --method rewards --speed 8
python play.py --robot biped --method planned --ground bumps --height 15 --speed 8
python play.py --robot biped --delay 40 --slope 3 --speed 8
python play.py --robot biped --test "road bump 20" --playback 0.5
python evaluate.py --robot biped --method rewards
```

| Option | Meaning |
|---|---|
| `--run NAME` | your own training run of the chosen method |
| `--speed`, `--side`, `--turn`, `--random` | velocity in cm/s, turning in degrees per second, or random |
| `--delay` | how late commands reach the servos, 0 to 100 ms |
| `--ground`, `--height` | flat, bumps, steps, hills, cobbles, road_bump, platform or course, height in mm |
| `--slope`, `--slope-side`, `--grip` | slope in degrees, floor grip 0.2 to 1.1 |
| `--power`, `--weight` | servo power in percent, extra weight in g |
| `--test`, `--playback` | a test case or `all`, 0.5 is slow motion |

`evaluate.py` knows `--method`, `--run` and `--delay`.

## Live test window: `play.py`

![Test window](images/window.png)

- **Walk:** drag the dot to drive, or use the sliders and speed buttons. The speeds are those of the whole robot.
  "Random velocity" gives it a new velocity to follow every 4 to 8 s, as in training. The graph compares asked and actual velocity.
- **Ground and pushes:** pushes from four sides, slopes, rough ground, small steps, hills, road bumps, a platform, a course
  with everything in one walk, floor grip, battery power, extra weight, biped or humanoid, the hands (parallel jaw or three-finger, the same on both arms).
- **Servos:** load of each leg servo. Switches for two servos on each knee, and for RL on or off.
- **Tests:** single test cases or all of them.
- **Keys in the MuJoCo window:** arrows change speed and turning, space pushes, backspace resets.

## Automatic tests: `evaluate.py`

```
python evaluate.py --robot biped            # legs and pelvis only
python evaluate.py --run walk1              # your own training run
python evaluate.py --two-knee               # same policy with two servos on each knee
python evaluate.py --hands three_finger     # three-finger hands
python evaluate.py --version v0.11           # the version before, with the old hip
python evaluate.py --method planned         # planned gait without RL, for comparison
python evaluate.py --only slope --video     # some tests only, and save GIFs
```

The report is saved in `results/`.

## Results on v0.12

v0.12.3 (newest): humanoid **152 of 175**, biped **158 of 175**.

v0.12.1 carries a Jetson and a depth camera (0.3 kg more): humanoid **151 of 175**, biped **152 of 175**, hip roll load up to 1.02 in slow walks.

The policies were trained on v0.11 and run on v0.12 **without new training**. The example walk was planned again for the new hip.

| | Biped | Humanoid |
|---|---:|---:|
| Stayed up, 35 tests x 5 | **152 of 175** | **154 of 175** |
| Fails | road bumps, platforms from 10 mm | road bumps, platform of 20 mm |
| Partly | hills 40 mm, joint errors of 2 degrees | hills 40 mm, rough ground 10 mm, joint errors of 2 degrees |

Average servo load compared with its rating (1.0), busiest leg:

| Test | Biped knee | Biped hip pitch | Humanoid knee | Humanoid hip pitch | Humanoid hip roll |
|---|---:|---:|---:|---:|---:|
| slow walk 4 cm/s | 0.50 | 0.42 | 0.58 | 0.70 | 0.99 |
| walk 8 cm/s | 0.66 | 0.60 | 0.70 | 0.70 | 0.99 |
| walk 12 cm/s | 0.84 | 0.72 | 0.77 | 0.76 | 0.88 |
| fast walk 16 cm/s | 1.15 | 1.07 | 0.95 | 0.89 | 0.87 |

The hip roll servo (sideways) is now the busiest in slow walks. Next training goal: quicker steps and less side sway.

## Results on v0.11

| | Biped | Humanoid, 42 cm arms | Humanoid, 34 cm arms |
|---|---:|---:|---:|
| Stayed up, 35 tests x 5 | **157 of 175** | **149 of 175** | **146 of 175** |
| Step length at 12 cm/s | 10.5 cm | | 10.6 cm |
| Step length at 20 cm/s | 15.2 cm | | 14.4 cm |

All runs on flat floor, on slopes, on a slippery floor, with pushes and with a weak battery stay up. Without RL, the planned gait of the
humanoid stays up in 97 of 175. Runs that stayed up, on uneven ground at 8 cm/s:

| Ground | Biped | Humanoid, 42 cm | Humanoid, 34 cm |
|---|---:|---:|---:|
| rough ground 5 mm | 5/5  | 5/5  | 5/5  |
| rough ground 10 mm | 5/5  | 2/5  | 2/5  |
| small steps 5 mm | 5/5  | 5/5  | 5/5  |
| small steps 10 mm | 5/5  | 2/5  | 2/5  |
| slope up 4 deg | 5/5  | 5/5  | 5/5  |
| slope down 4 deg | 5/5  | 5/5  | 5/5  |
| hills 20 mm | 5/5  | 5/5  | 3/5  |
| hills 40 mm | 3/5  | 2/5  | 1/5  |
| platform 10 mm | 5/5  | 5/5  | 5/5  |
| platform 20 mm | 0/5  | 0/5  | 0/5  |
| road bump 20 mm | 0/5  | 0/5  | 0/5  |
| road bump 30 mm | 0/5  | 0/5  | 0/5  |

- **Weak points:** road bumps, platforms of 20 mm, 10 mm rough ground with the whole humanoid, and errors of 2 degrees in every joint.
- **Feet:** lifted 30 to 35 mm. Each foot slides about 1 cm per 72 cm walked.
- The biped is pushed with 5 N instead of 10 N, because it weighs less than half.

Average servo load compared with its rating (1.0), busiest leg. Above 1.0 the servo overheats on a long walk:

| Test | Biped knee | Biped hip pitch | Humanoid knee | Humanoid hip pitch |
|---|---:|---:|---:|---:|
| slow walk 4 cm/s | 0.61 | 0.62 | 0.77 | 0.91 |
| walk 8 cm/s | 0.74 | 0.68 | 1.01 | 0.95 |
| walk 12 cm/s | 0.97 | 0.78 | 1.17 | 0.94 |
| fast walk 16 cm/s | 1.44 | 1.19 | 1.28 | 0.95 |

## Training stages

Start each stage from the result of the one before. That is what "pretrained" means here: the policy keeps what it already knows.

| Stage | Goal | State |
|---|---|---|
| 1 | Planned gait: a natural walking cycle from geometry, no learning | done |
| 2 | Flat floor, all speeds, pushes, model errors | done |
| 3 | Rough ground and small steps up to 5 mm, slopes up to 4 degrees, low hills | done. 10 mm needs more training |
| 3b | Rougher ground up to 25 mm and cobblestones: `--stage rough` | first run, see [TRAINING.md](TRAINING.md) |
| 4 | Road bumps and platforms, 20 to 30 mm | first try [brought no gain](pretrained/experiments/README.md). 10 mm works. Needs ground sensing and longer steps |
| 5 | Step up and down 40 to 60 mm | needs a camera or depth sensor that sees the step, and new foot planning |

```
python train.py --name obstacles1 --robot biped --stage obstacles --resume-pretrained
python evaluate.py --run obstacles1 --robot biped --stage obstacles
```

**How high can it climb?** Estimated from the leg geometry, with the whole weight on one bent knee:

| Step | Knee bend | Knee torque, share of its maximum |
|---:|---:|---:|
| 20 mm | 44 degrees | 47 % |
| 40 mm | 62 degrees | 64 % |
| 60 mm | 77 degrees | 76 % |
| 100 mm | 100 degrees | 92 % |

So bumps of 20 to 30 mm are realistic and steps of 40 to 60 mm are a hard but possible goal. A real stool (200 mm and more) is not:
the leg is only 30 cm long.

## Training: `train.py`

```
python train.py --name walk1                       # from scratch
python train.py --name walk2 --resume walk1        # continue an earlier run
python train.py --name legs1 --robot biped --resume-pretrained
python train.py --name twoknee --two-knee --resume-pretrained
```

A new policy is saved after every 1 % of the run, so you can open `play.py --run walk1` while it is still training.
On 2 cloud CPU cores it did about 5,000 steps per second. More cores are faster.
The supplied policies took about 53 million steps, including earlier versions of the gait. A copy is kept after every 10 % of a run,
because the last policy is not always the best one.

**How it works**

1. `make_reference.py` plans a natural walking cycle for each speed: body upright with a 4 degree lean, the standing knee almost
   straight (10 to 15 degrees), the swinging knee at 45, feet lifted 25 mm, slow steps of up to 0.9 s so that they are long, arms swinging against the legs.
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
python mjlab_train.py --name uni1 --robot biped --pretrained
python mjlab_train.py --name uni1                  # from scratch
python mjlab_train.py --name uni2 --rough 4        # bumps up to 4 mm
```

Copy `runs/uni1/policy.npz` to your PC and run `python play.py --run uni1`. The script was started and compared with `train.py`
on a CPU only: with the same policy both give nearly the same speed, loads and rewards. A full GPU training has not been run yet.
The road bumps and platforms of stage 4 are only in `train.py` so far. If the GPU runs out of memory, use fewer robots, for example `--envs 2048`.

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
- Left and right are the robot's own sides. Files before v0.12.3 have them the other way round, `side_names.py` translates them while loading.
