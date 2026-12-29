# How Ronin learns to walk

Two methods, trained and tested on the same robot (v0.12.3) in simulation. Nothing here has run on a real robot yet.

**In short:** both methods walk safely on flat floor, slopes, in curves and at changing speed. The new method (2) loads the servos less.
Rough ground of 10 mm and more is not solved yet. That needs much longer training on a graphics card.

- [The two methods](#the-two-methods)
- [The rewards side by side](#the-rewards-side-by-side)
- [The total reward](#the-total-reward)
- [How the training went](#how-the-training-went)
- [Results](#results)
- [How the robot notices rough ground](#how-the-robot-notices-rough-ground)
- [Train it yourself](#train-it-yourself)
- [Every version in pictures](VERSIONS.md)

## The two methods

![Both methods](images/training_two_methods.png)

| | 1. Plan and corrections | 2. From rewards |
|---|---|---|
| Folder | [learning](README.md) | [learning_v2](learning_v2/README.md) |
| Idea | A walk is planned from geometry. The policy adds small corrections | No plan. The policy moves the legs by itself |
| Given | planned walk for each speed, step clock, 25 mm foot lift | standing pose, speed to follow |
| The policy sees | this moment: IMU, 12 servo angles and speeds, command, clock, last outputs (60 values) | the last 5 moments of IMU, servo angles and speeds, command, last output (5 x 45 = 225 values) |
| The policy gives | 12 corrections, added to the plan | 12 servo targets, added to the standing pose |
| Network | 60 → 256 → 128 → 12 | 225 → 512 → 256 → 128 → 12 |
| How it learned | PPO from the start | copied method 1 for a few minutes, then PPO |
| Strength | needs little training, predictable steps | can find its own steps and foot lift |
| Weakness | can't step differently from the plan | needs much more training, so a graphics card |

**PPO** (proximal policy optimization) is the learning method of both: hundreds of simulated robots try slightly different movements, and movements that earned more reward than
expected become more likely. A second network, the **critic**, estimates the expected reward. It is used only in training.

**Copying** (imitation learning, DAgger): the new policy moves the robot, and method 1 says at every moment what it would have done. The new policy learns to give the same answer,
but without the plan and the clock. It minimises

$$L = \frac{1}{12}\sum_{j=1}^{12}\left(a^{new}_j - a^{teacher}_j\right)^2$$

## The rewards side by side

The reward is the only description of good walking. A plus earns points, a minus costs points. The number is the weight.

| What it is about | 1. Plan and corrections | 2. From rewards |
|---|---|---|
| **Follow the speed** | `speed` +2.0 | `follow_speed` +4.0 |
| **Follow the turn** | `turning` +0.7 | `follow_turn` +1.0 |
| **Body straight up** | `upright` +2.0 | `upright` +2.5 |
| **Calm body** | `steady_body` +0.6 | `bounce` -0.2 |
| **Joint motion** | `natural_joints` +2.0, close to the plan | `posture` +0.6, near the standing pose, loose while walking |
| **Taking steps** | `step_timing` +1.2, by the clock | `one_foot` +2.0, balance on one foot for up to 0.25 s |
| **Standing instead of walking** | by the clock | `stuck` -3.0 |
| **Foot lift** | `foot_clearance` +1.0, reach the planned 25 mm | `foot_drag` -3.0, only do not scrape. No height given |
| **Flat feet, body height, staying up** | `feet_flat` +0.4, `height` +0.5, `alive` +0.5 | none |
| **Sliding foot** | `foot_slip` -1.8 | `foot_slip` -1.0 |
| **Hard landing** | `hard_landing` -0.3 | `hard_landing` -0.3 |
| **Feet too close** | `feet_close` -1.0 | `feet_close` -1.0 |
| **Servo load** | `overload` -1.2, `heat` -0.2, `near_stall` -0.5 | `heat` -0.05, `strain` -0.2 |
| **Relaxed standing** | none, the plan stands | `relax` -3.0 |
| **Jerky output** | `jerky` -0.06, `correction` -0.015, `joint_shake` -0.003 | `jerky` -0.05 |
| **Fall** | -100, once | -20, once |

The weights of the two columns can't be compared directly, because the functions behind them differ. Weights: [`config.py`](config.py) and [`ronin_task.py`](learning_v2/ronin_task.py).

## The total reward

Every 20 ms the robot gets one number.

**Method 1**

$$R_t = 0.05\left[\max\left(0,\ \sum_i w_i\, r_i\right) - 100\cdot \text{fell}\right]$$

The `max` keeps the sum at 0 or above while the robot stands, so falling early can never pay off.

**Method 2**

$$R_t = 0.02\sum_i w_i\, r_i \qquad\text{and once } -20 \text{ at a fall}$$

**What PPO makes as large as possible** is not the reward of one moment but the sum of all that follow, with later ones counting a little less:

$$G_t = R_t + \gamma R_{t+1} + \gamma^2 R_{t+2} + \dots \qquad \gamma = 0.985 \text{ (method 1)},\ 0.99 \text{ (method 2)}$$

That is why a policy accepts a small cost now, such as lifting a foot, to avoid a fall later.

### The functions of method 1

Symbols: $v$ speed, $\omega$ turning speed, $g$ direction of gravity seen by the body, $q$ servo angles, $a$ policy output, $\tau$ servo torque, $F$ force on a foot. A star means wanted.

| Term | Function $r_i$ |
|---|---|
| `speed` | $\exp\left(-(\Delta v_x/0.025)^2-(\Delta v_y/0.025)^2\right)$, averaged over 0.8 s |
| `turning` | $\exp\left(-(\Delta\omega/0.12)^2\right)$ |
| `upright` | $\exp\left(-\lvert g_{xy}-g^{\ast}_{xy}\rvert^2/0.08^2\right)$ |
| `steady_body` | $\exp\left(-(v_z/0.12)^2-\omega_x^2-\omega_y^2\right)$ |
| `natural_joints` | $\exp\left(-\overline{(q-q^{plan})^2}/0.09^2\right)$ |
| `step_timing` | share of feet that are on the ground or in the air when the clock says so |
| `foot_clearance` | reached foot height divided by planned height, 0 to 1 |
| `feet_flat` | $\exp\left(-(\text{foot tilt}^2+0.5\,\text{foot turn}^2)/0.15^2\right)$, both feet |
| `height` | $\exp\left(-(\Delta z/0.020)^2\right)$ |
| `alive` | 1 |
| `overload` | $\tfrac14\sum\max(\lvert\tau\rvert/\tau_{rated}-1,\ 0)$ |
| `heat` | $\tfrac14\sum(\tau/\tau_{rated})^2$ |
| `near_stall` | servos above 97 % of their greatest torque |
| `jerky` | $\sum(a_t-a_{t-1})^2+\tfrac12\sum(a_t-2a_{t-1}+a_{t-2})^2$ |
| `correction`, `joint_shake` | $\sum a^2$ and $\sum\dot q^2$ |

### The functions of method 2

| Term | Function $r_i$ |
|---|---|
| `follow_speed` | $\max\left(-1,\ 1-\lvert v-v^{\ast}\rvert/\max(\lvert v^{\ast}\rvert,\ 0.03)\right)$, averaged over 1 s. 1 at the right speed, 0 for standing still, below 0 for the wrong way |
| `follow_turn` | $\exp\left(-(\Delta\omega/0.2)^2\right)$ |
| `upright` | $\exp\left(-\lvert g_{xy}\rvert^2/0.08^2\right)$ |
| `posture` | $\exp\left(-\overline{((q-q^{stand})/\sigma)^2}\right)$, $\sigma$ = 0.08 standing, 0.15 to 0.50 walking |
| `one_foot` | time balanced on one foot divided by 0.25 s, up to 1. When asked to stand: 1 with both feet down |
| `stuck` | 1 when asked to walk, but both feet have been down for more than 0.5 s |
| `foot_drag` | $\sum_{\text{feet in the air}}\max(0,\ 1-h/10\,\text{mm})\cdot\min(v_{foot}/0.10,\ 2)$ |
| `heat` | $\sum(\tau/\tau_{rated})^2$ |
| `strain` | $\sum\max(\lvert\tau_{asked}\rvert/\tau_{max}-1,\ 0)$, up to 10 per servo. The asked torque is servo stiffness times angle error |
| `relax` | $\sum a^2$ when asked to stand, otherwise 0 |
| `jerky` | $\sum(a_t-a_{t-1})^2$ |
| `bounce` | $(v_z/0.12)^2+\omega_x^2+\omega_y^2$ |

### The same in both

| Term | Function $r_i$ |
|---|---|
| `foot_slip` | $\sum_{\text{feet on the ground}}\min(v_{foot}/0.05,\ 2)$ |
| `hard_landing` | $\sum\max(F_{max}/\text{weight}-1.5,\ 0)$ |
| `feet_close` | $(86\,\text{mm}-\text{gap})/10\,\text{mm}$, between 0 and 2 |

**Not a reward:** the greatest torque of a servo. MuJoCo simply cuts it off, as the real servo does.

## How the training went

### Flat ground, method 2

![CPU pretraining on flat ground](learning_v2/pretrained/pretraining.png)

Copying takes a few minutes. Rewards alone from nothing gave only a 3 cm/s shuffle on the CPU. After copying, rewards alone raised the foot lift without being told a height,
but the biped forgot slow and backward walking. So the copied walk is the start for the graphics card.

### Rough ground and cobblestones, humanoid, both methods

![Training on rough ground](images/training_rough.png)

The ground: rough up to 25 mm, small steps up to 20 mm, hills up to 50 mm, and cobblestones: rows of 15 cm stones whose tops differ by up to 12 mm. Their joints are at most 1 cm wide.
The 15 cm long sole passes over them, so the simulation contains only the different heights.

| | Method 1 | Method 2 |
|---|---|---|
| Start | its walk for flat and slightly uneven ground | copied method 1 on uneven ground |
| Training | PPO, 9 million steps | PPO, about 60 million steps on 2 CPU cores |
| Kept | `--stage rough` | `pretrained/humanoid_2_uneven` |

**What changed the result of method 2:**

| Problem | Cause | Solution |
|---|---|---|
| It forgot slow walking | standing was cheaper than slow steps | cost `stuck` |
| It did not learn from falls | fault in the CPU trainer: the last moment before a fall was wiped. The GPU trainer never had it | fixed |
| While standing, both hip roll servos pushed outwards with full torque, 3 times the rated value | The servo is so stiff that an error of 0.3 degrees gives full torque. Beyond that the torque, and with it the cost, stays the same. PPO could not see which way was better | cost `strain` on the **asked** torque, which keeps growing |
| It rolled 13 degrees from side to side | rolling cost only about 0.2 of 6 points and saved hip torque | `upright` as strict as in method 1, started again from the copied walk: 3 degrees, [version 6](VERSIONS.md) |
| Load costs came mostly from the random tries of PPO | tries of 1.4 degrees are large for such stiff servos | half as large, a fifth for the hip roll |

After the last two changes the standing load fell from 3.0 to 0.56 times the rated torque within 17 million steps.

**What is varied in training (domain randomisation):** friction, stiffness and strength of the servos, centre of mass, delay of the commands, wrong zero positions, sensor noise, pushes and the
ground. Extra weight is added from stage 3 on. Gear play and friction inside the servos are not varied yet.

## Results

All in simulation, 5 runs per test, commands 10 ms late. The tests differ only in the policy.

| Policy | 35 tests of 12 s, runs without a fall | Asked 4 / 8 / 16 / -4 cm/s |
|---|---:|---|
| **Biped** | | |
| Method 1 | 158 of 175 | 4.0 / 9.3 / 17.6 / -4.7 |
| Method 2, copied | **164 of 175** | 4.3 / 9.1 / 17.8 / -4.8 |
| **Humanoid** | | |
| Method 1, `--stage rough` | **154 of 175** | 4.1 / 8.1 / 14.4 / -4.2 |
| Method 2, copied on flat ground | 143 of 175 | 2.5 / 7.1 / 16.1 / -7.6 |
| Method 2, copied on rough ground | 148 of 175 | 4.5 / 8.0 / 14.8 / -4.3 |
| Method 2, after rewards on rough ground (version 5) | 150 of 175 | 4.9 / 7.4 / 13.9 / -3.3 |
| Method 2, straight walk (version 6) | 152 of 175 | 4.5 / 7.7 / 13.1 / -5.3 |
| **Method 2, more human-like (version 7)** | 155 of 175 | 3.7 / 6.5 / 12.5 / -3.7 |

The two best humanoid policies side by side:

| | Method 1 | Method 2 |
|---|---:|---:|
| 11 uneven grounds, 40 s each, runs without a fall | 23 of 55 | 22 of 55 |
| Cobblestones 4 / 7 / 10 mm, runs without a fall out of 5 | 5 / 4 / 2 | 5 / 4 / 3 |
| Rough ground 10 mm, out of 5 | **2** | 0 |
| Platform 10 mm, out of 5 (12 s) | **5** | 0 |
| Busiest servo, standing | 0.76 x rated | **0.56 x rated** |
| Hip roll servo, walking 8 cm/s | 1.12 x rated | **0.67 x rated** |
| Body leans while walking 8 cm/s | **2.2 degrees** | 6.5 degrees |

Differences of a few runs are within chance.

### Version 6, checked every 3 million steps

Started from the copied walk (version 3). Flat ground at 8 cm/s, load as a multiple of the rated torque. Uneven: 12 grounds (the 11 above and the 10 mm platform), 5 runs of 40 s each.

| Million steps | Side roll | Load standing | Hip roll load | Uneven, of 60 |
|---:|---:|---:|---:|---:|
| 0 | 2.5° | 0.77 | 1.08 | 19 |
| 3 | 2.9° | 0.98 | 1.26 | 21 |
| 6 | 3.0° | 1.35 | 1.00 | 23 |
| 9 | 3.7° | 0.52 | 0.91 | 16 |
| 12 | 3.6° | 0.67 | 0.95 | 16 |
| **14.9** | **3.1°** | **0.86** | **0.92** | 15 |
| Version 4 | 8.3° | 3.0 | 1.68 | **34** |
| Version 5 | 13.8° | 0.56 | 0.64 | 22 |

The hip roll load fell below its rating and the walk stayed straight, but uneven ground did not get better. Stopped at 14.9 of 30 million steps by a time limit of the computer. On the 10 mm platform all
5 runs are the same, so it counts as 0 or 5.

### Version 7, final comparison

90 new runs of 40 s each on 9 uneven grounds (rough 10 and 15 mm, small steps 10 and 15 mm, hills 20 and 40 mm, cobblestones 4, 7 and 10 mm), 10 runs per ground. None of these runs was used for a check during the training.

| Version | Without a fall, of 90 |
|---|---:|
| 6 | 27 |
| **7** | **47** |
| 7, the same training 4 million steps earlier / 6 million later | 45 / 40 |
| Second training with a stricter `upright` (4.0), three saves | 38, 39, 39 |
| 4 (rolls 8°, servos overloaded) | 63 |

Version 7 was chosen among six saves with these runs, so its own number is slightly too good. All six saves beat version 6.

`human_like`: $\exp\left(-\min_{\varphi}\overline{(q-q^{person}(\varphi))^2}/0.10^2\right)$ over the hip pitch, knee and ankle servos, at 6 to 14 cm/s. There is no clock: it compares with the most similar moment $\varphi$ of the person's walk.

## How the robot notices rough ground

Both policies walk **blind**. There is no camera, depth or height value in what they see.

1. The foot lands earlier or later than usual, so the servo angles differ from what was asked.
2. The body tips a little, and the IMU measures it within 20 ms.
3. The policy corrects with the knee, the ankle and the next step.

Method 1 compares with its clock ("the foot should be down now"). Method 2 sees the change in its last five moments.

This is enough for small stones. It is too late for an edge that is nearly as high as the foot lift: the toe hits it, or the foot lands half on it.

| Next steps | What the policy sees of the ground | For |
|---|---|---|
| 1. Blind, on the graphics card | nothing | rough ground, cobblestones, hills |
| 2. Height map | about 100 ground heights around the feet, read from the simulation | platforms, bumps, stairs |
| 3. Depth camera | the same map, built from camera pictures with noise, gaps and delay | the real robot |

## Train it yourself

```bash
cd learning
python train.py --name hum_rough --robot humanoid --stage rough --resume-pretrained       # method 1 on rough ground, CPU
python evaluate.py --stage rough --uneven                                                 # 11 tests with the supplied result
python play.py --stage rough --ground cobbles --height 10 --speed 8                       # watch it on cobblestones

cd learning_v2
python pretrain_cpu.py --robot humanoid --uneven --minutes 30 --teacher rough             # method 2, CPU
python stage2_uneven.py --robot humanoid --pretrained --wandb                             # method 2, graphics card
```

Everything about the graphics card: [learning_v2](learning_v2/README.md).
