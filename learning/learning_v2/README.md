# Learning to walk from rewards

The second way of training. The walk is not planned: the robot gets a standing pose, a speed to follow and rewards, and finds the steps itself.
The first way, with a planned walk that is corrected, stays unchanged in [learning](../README.md). Its trained policies are the ones to beat.

> **State:** all four stages start and run. No full training on a graphics card has been done yet, so there is no trained policy here.

## Four stages, one script each

Each stage starts from the policy of the one before. A robot moves to harder ground only after it has walked the easier one without falling.

| Script | Ground, from easy to hardest | Foot lift wanted | Delay | Pushes |
|---|---|---:|---:|---:|
| `stage1_flat.py` | flat | 30 mm | 0 to 20 ms | none |
| `stage2_uneven.py` | rough 0 to 20 mm, waves 0 to 50 mm | 40 mm | 0 to 40 ms | 0.10 m/s |
| `stage3_terrain.py` | rough 25 mm, waves 60 mm, slopes 8 degrees, stairs of 25 mm up and down | 45 mm | 0 to 60 ms | 0.18 m/s |
| `stage4_obstacles.py` | blocks and stairs 5 to 40 mm, rough 25 mm | 60 mm | 0 to 60 ms | 0.18 m/s |

## On the graphics card

Linux, NVIDIA GPU, CUDA 12.4 or newer. From the main folder:

```bash
conda env create -f environment-gpu.yml
conda activate ronin-gpu
cd learning/learning_v2
python stage1_flat.py --envs 64 --iterations 5 --name try      # does it start?
python stage1_flat.py
python stage2_uneven.py
python stage3_terrain.py
python stage4_obstacles.py
```

- **Look at the progress:** `tensorboard --logdir runs`. `Mean episode length` should rise to 800 (16 s without a fall), then `follow_speed` and `one_foot` should rise.
- **Too little memory:** `--envs 2048`. **Whole humanoid:** `--robot humanoid` on every command.
- **Before the next stage:** `python watch.py --run biped_1_flat --test`. Only go on when it walks on flat ground at 40 ms.

## Watching, on any PC

Copy `runs/<name>/policy.npz` to the same folder on the PC.

```bash
conda activate ronin
cd learning/learning_v2
python watch.py --run biped_1_flat
python watch.py --run biped_1_flat --test
```

## What is given and what is learned

| | [learning](../README.md) | learning_v2 |
|---|---|---|
| Walk | planned for 11 speeds, the policy adds corrections | learned |
| Step clock | yes | no |
| The policy sees | the present moment, 60 values | the last 5 moments, 5 x 45 values |
| Delay | 0 to 20 ms | 0 to 60 ms, different for each robot and unknown to it |
| Body in training | v0.11 | v0.12.3 |

**Delay** belongs to the simulated servos, like friction. The policy is not told how late its commands arrive. It can notice it in the last five moments,
and rewards teach it to react. Measure the real delay on one servo before the first test on the robot, and set the range around it.

| File | What is in it |
|---|---|
| `ronin_task.py` | Rewards, servos with delay, what the robot sees, moving up to harder ground |
| `trainer.py` | PPO settings, saving |
| `config.py`, `robot_io.py`, `model.py` | Servo data, inputs and outputs of the policy, training robot |
| `watch.py` | Live window and tests in plain MuJoCo |
