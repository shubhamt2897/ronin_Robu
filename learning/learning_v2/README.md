# Learning to walk from rewards

The second way of training. The walk is not planned: the robot gets a standing pose, a velocity to follow and rewards, and finds the steps itself.
The first way, a planned walk with corrections, stays unchanged in [learning](../README.md). Its policies are the ones to beat.

**The whole way in one line:** pretraining on the CPU → stage 1 flat → stage 2 uneven → stage 3 slopes and stairs → stage 4 obstacles → look at it on your PC.

**State:** biped and humanoid are pretrained in simulation on flat ground (stage 1). The humanoid is also pretrained on uneven ground (stage 2) and loads its servos less than the
older method, but does not manage rough ground of 10 mm yet. The stages on the graphics card are ready but not trained yet. Results and formulas: [TRAINING.md](../TRAINING.md).

| Step | Where | What you do |
|---|---|---|
| [1](#1-get-the-code) | GPU computer | get the code |
| [2](#2-install) | GPU computer | install with conda |
| [3](#3-weights--biases-key-optional) | GPU computer | key for Weights & Biases (optional) |
| [4](#4-short-trial) | GPU computer | short trial, 2 minutes |
| [5](#5-train-the-four-stages) | GPU computer | train the four stages |
| [6](#6-is-it-going-well) | GPU computer | check the graphs after every stage |
| [7](#7-bring-the-policy-to-your-pc) | both | copy one small file |
| [8](#8-watch-and-compare) | your PC | watch, test, compare with the older method |

## 1. Get the code

The GPU computer needs Linux and an NVIDIA GPU with CUDA 12.4 or newer (`nvidia-smi` shows it at the top right).

```bash
git clone https://github.com/shubhamt2897/ronin_Robu.git
cd ronin_Robu
```

Later, for a newer version: `git pull`.

## 2. Install

```bash
conda env create -f environment-gpu.yml      # once
conda activate ronin-gpu                     # in every new terminal
python -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```

The last line must print `True` and the name of the GPU.

## 3. Weights & Biases key (optional)

Shows the training live in the browser. Git never carries the key, so it is set once **on each computer**. Choose one:

- **`wandb login`** and paste the key into the terminal. It is stored in your home folder.
- **A file `.env`** in the main folder with one line: `WANDB_API_KEY=your_key`. Git ignores this file.

On a shared computer, protect the file with `chmod 600 .env`, and delete it when you are done. Without a key, leave out `--wandb`: TensorBoard works too.

## 4. Short trial

```bash
cd learning/learning_v2
python stage1_flat.py --pretrained --envs 64 --iterations 5 --name trial
```

It ends with `Saved in .../runs/trial`.

## 5. Train the four stages

```bash
python stage1_flat.py --pretrained --wandb    # continues from the CPU pretraining
python stage2_uneven.py --wandb               # continues from stage 1 by itself
python stage3_terrain.py --wandb
python stage4_obstacles.py --wandb
```

Training stops when the terminal closes. To keep it running: `tmux new -s ronin`, start the stage, then press `Ctrl+B` and `D`. Back again: `tmux attach -t ronin`.

| Script | Ground, from easy to hardest | Delay | Pushes |
|---|---|---:|---:|
| `stage1_flat.py` | flat | 0 to 20 ms | none |
| `stage2_uneven.py` | rough 0 to 20 mm, cobblestones 0 to 12 mm, waves 0 to 50 mm | 0 to 40 ms | 0.10 m/s |
| `stage3_terrain.py` | rough 25 mm, cobblestones 12 mm, waves 60 mm, slopes 8 degrees, stairs of 25 mm | 0 to 60 ms | 0.18 m/s |
| `stage4_obstacles.py` | blocks and stairs 5 to 40 mm, rough 25 mm | 0 to 60 ms | 0.18 m/s |

A robot moves to harder ground only after it has walked the easier one without falling.

| Option | Use |
|---|---|
| `--envs 2048` | fewer robots at once, if the GPU runs out of memory |
| `--iterations 6000` | train longer |
| `--name NAME` | another folder in `runs/`, to try something without losing the first run |
| `--from NAME` | continue from any other run |
| `--scratch` | start without any earlier policy |
| `--delay 10 50` | another range of delay in ms |
| `--robot humanoid` | the whole robot, for example `python stage1_flat.py --robot humanoid --pretrained --wandb`. Add it to every stage |

## 6. Is it going well?

```bash
python graphs.py --run biped_1_flat           # saves runs/biped_1_flat/graphs.png
python watch.py --run biped_1_flat --test     # falls and speed at 0, 20, 40 and 60 ms delay
tensorboard --logdir runs                     # live, without W&B
```

| Look at | Good | If not |
|---|---|---|
| Time without a fall | rises to 16 s | train longer, or continue from the stage before |
| Forward speed in the test | close to the speed asked for | raise `follow_speed` in `ronin_task.py` |
| Reward `one_foot` | rises: it steps and does not slide | raise `one_foot` |
| Ground level (stages 2 to 4) | rises above 4 | train this stage longer before the next one |
| Costs `heat` and `strain` | get smaller | raise `strain`, otherwise the servos run hot |

**Check after stage 1:** slow and backward walking (`python ../evaluate.py --robot biped --method rewards --run biped_1_flat`, rows 2 and 6). The first CPU runs forgot both, because of a fault in the CPU trainer that is fixed now.
If the GPU run does too, raise `follow_speed` in `ronin_task.py` and train stage 1 again.

**Go on to the next stage** when `watch.py --test` shows no falls while walking on flat ground at 40 ms.

**Numbers to beat.** The biped policy in `pretrained/`, trained on flat ground only, in the same test (4 runs each, 8 cm/s on uneven ground, runs without a fall):

| Delay | 0 ms | 20 ms | 40 ms | 60 ms |
|---|---:|---:|---:|---:|
| flat, 10 cm/s | 4 | 4 | 4 | 1 |
| flat, 15 cm/s | 4 | 1 | 1 | 1 |
| rough 10 mm | 3 | 4 | 3 | 1 |
| rough 20 mm | 2 | 2 | 0 | 0 |
| steps 25 mm | 2 | 2 | 2 | 0 |
| bumps 20 mm | 0 | 0 | 0 | 0 |

The humanoid, same test:

| Delay | 0 ms | 20 ms | 40 ms | 60 ms |
|---|---:|---:|---:|---:|
| flat, 5 cm/s | 4 | 3 | 1 | 1 |
| flat, 10 cm/s | 4 | 4 | 4 | 4 |
| flat, 15 cm/s | 4 | 4 | 4 | 4 |
| rough 10 mm | 2 | 1 | 1 | 1 |
| rough 20 mm | 0 | 0 | 0 | 0 |
| steps 25 mm | 1 | 0 | 0 | 1 |
| bumps 20 mm | 0 | 0 | 0 | 0 |

## 7. Bring the policy to your PC

Only `policy.npz` is needed, a small file. On your PC, in the main folder (PowerShell, your own user and computer name):

```powershell
mkdir learning\learning_v2\runs\biped_2_uneven
scp user@gpu-computer:ronin_Robu/learning/learning_v2/runs/biped_2_uneven/policy.npz learning\learning_v2\runs\biped_2_uneven\
```

To continue training from a run on another computer, copy its newest `model_*.pt` as well.

## 8. Watch and compare

No graphics card needed. Environment: `conda env create -f environment.yml` once, then `conda activate ronin`.

```bash
cd learning
python play.py --robot biped --method rewards --speed 8                             # the pretraining that comes with the repo
python play.py --robot biped --method rewards --run biped_2_uneven --ground bumps --height 15 --speed 8
python play.py --robot biped --method corrected --ground bumps --height 15 --speed 8     # the older method, same ground
python evaluate.py --robot biped --method rewards --run biped_2_uneven              # 35 tests and a report
```

All options: [learning, compare the methods](../README.md#compare-the-methods).

## CPU pretraining

Stage 1 without a graphics card, as a head start. `pretrained/` holds the policy, the checkpoint for the GPU and the history.

1. **Copy, 8 minutes.** From rewards alone it only shuffled at 3 cm/s after 18 minutes, too slow for a CPU. So the older policy first shows its walk, and the new network
   learns to do the same without the plan and the step clock. This version is in `pretrained/`.
2. **Rewards alone, 18 minutes.** It lifts its feet higher by itself and gets over bumps of 30 mm, but it forgets slow and backward walking. So this version is not used. It was made before a fault in the CPU trainer was fixed, see [TRAINING.md](../TRAINING.md).

![History of the CPU pretraining](pretrained/pretraining.png)

| Same 35 tests, 5 runs each, at 10 ms delay | Runs without a fall | Asked 4 / 8 / -4 cm/s | Foot lift at 8 cm/s | Over a 20 / 30 mm bump |
|---|---:|---|---:|---|
| Older method, plan and corrections | 158 of 175 | 4.0 / 9.3 / -4.7 | 24.5 mm | no / no |
| **After copying, in `pretrained/`** | 164 of 175 | 4.3 / 9.1 / -4.8 | 26 mm | yes / no |
| After 18 more minutes on rewards alone | 157 of 175 | 0.1 / 6.1 / 0.0 | 38 mm | yes / yes |

The humanoid on flat ground got only the copying step. Its version for uneven ground went on with rewards for about 60 million steps, see [TRAINING.md](../TRAINING.md):

| Same 35 tests, 5 runs each, at 10 ms delay | Runs without a fall | Asked 4 / 8 / -4 cm/s | Foot lift at 8 cm/s | 10 mm platform |
|---|---:|---|---:|---|
| Older method, plan and corrections | 152 of 175 | 2.6 / 7.2 / -7.3 | | 5 of 5 |
| **After copying, in `pretrained/`** | 143 of 175 | 2.5 / 7.1 / -7.6 | 22 mm | 0 of 5 |

It is as steady as the older one on flat ground and slopes, and weaker on rough ground and edges. Its sideways hip servo runs at 1.1 times its rated load (older: 1.03).

None of the policies climbs a 20 mm platform. The biped's rewards run in the graph started from an earlier copy of the same walk, and the run from nothing used an earlier version of the rewards.

```bash
python pretrain_cpu.py --minutes 60             # the same again: copy, then rewards. Replaces the policy in pretrained/ with the new copied walk
python pretrain_cpu.py --minutes 60 --teach 0   # from nothing
python pretrain_cpu.py --minutes 60 --resume    # carry on
python pretrain_cpu.py --minutes 30 --uneven    # stage 2: rough ground, steps, hills and cobblestones
python graphs.py                                # draw the graphs above
python upload_wandb.py                          # put its history into Weights & Biases
```

## What is given, what is learned

| | [learning](../README.md) | learning_v2 |
|---|---|---|
| Walk | planned for 11 speeds, the policy corrects it | learned |
| Step clock | yes | no |
| Foot lift | 25 mm planned | found by the policy. Given is only that a travelling foot must not scrape (10 mm gap) |
| The policy sees | this moment, 60 values | the last 5 moments, 5 x 45 values |
| Body in training | v0.11 | v0.12.3 |

The leg can lift a flat foot 85 mm under the hip and 130 mm when it is 10 cm ahead (joint limits only, without balance and servo torque).

**Delay** belongs to the simulated servos, like friction. The policy is not told how late its commands arrive. It can notice it in the last five moments,
and rewards teach it to react. Measure the real delay on one servo before the first test on the robot, and set the range around it.

**Servo load:** MuJoCo cuts every servo at its stall torque and measures the torque. `heat` counts the torque squared, as the warmth in a motor does. `strain` counts what is asked
beyond the limit. The hip roll servo reaches its limit at an error of 0.3 degrees, and there `heat` alone no longer shows which way is better. It is not a temperature model.

## Files

| File | Change it when |
|---|---|
| `ronin_task.py` | you want other rewards (`REWARDS`) or other inputs |
| `stage1_flat.py` to `stage4_obstacles.py` | you want other ground, delay, speed or pushes |
| `trainer.py` | you want other PPO settings (PPO: the trial-and-error learning method) |
| `config.py` | the servos change |
| `watch.py`, `graphs.py`, `upload_wandb.py` | looking at results |
| `ground.py`, `cobbles.py` | you want other cobblestones |
| `robot_io.py`, `model.py`, `side_names.py`, `secret.py` | normally never |
