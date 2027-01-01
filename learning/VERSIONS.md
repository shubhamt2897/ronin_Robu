# Every version in pictures

Each version walks on flat ground at 8 cm/s in simulation. **Red** = needs work.

![All versions](images/versions/versions_family.png)

**How to read the pictures below**

| Picture | Shows |
|---|---|
| Rolls side to side | both extremes on top of each other |
| Lifts the foot | red line = gap under the foot |
| Servo load | pale = little, orange = at its rating (1.0×), dark red = far too much |

## What the code does, 50 times a second

![One moment](images/versions/one_moment.png)

Between versions, mostly the **green part** changes: what earns points.

---

## 1  Planned walk

![Version 1](images/versions/version_1_plan.png)

A walk calculated from geometry. Nothing is learned.

| File | Does |
|---|---|
| `make_reference.py` | calculates the walk |
| `gait.py` | plays it, step by step |

```bash
python play.py --method planned
```

---

## 2  Plan and corrections ("v1")

![Version 2](images/versions/version_2_corrections.png)

A small network corrects the plan 50 times a second.

**Why it stays upright:** rolling is expensive.

```python
# config.py
upright=2.0            # and very strict: at 7 degrees almost nothing is left
natural_joints=2.0     # stay close to the plan
```

**Still open:** hip roll servo at 1.1×.

```bash
python play.py --stage rough
```

---

## 3  Copied walk

![Version 3](images/versions/version_3_copy.png)

A new, bigger network watches version 2 and learns the same walk, **without the plan**.

| File | Does |
|---|---|
| `learning_v2/teach.py` | version 2 shows, the new network copies |

```bash
python play.py --method rewards --run 3_copied
```

---

## 4  Learned from rewards

![Version 4](images/versions/version_4_rewards.png)

No teacher any more. Only points.

| Better | Worse |
|---|---|
| quick steps (1.9 per second, before 1.1) | rolls 8° |
| best on uneven ground: 34 of 60 runs without a fall (version 2: 24) | stands with 3× servo load |

```python
# learning_v2/ronin_task.py
upright=1.0            # and not strict: rolling costs almost nothing
heat=-0.05             # servo load costs points
```

**Why the load stayed:** a servo at its limit gives the same torque, however much more is asked. So the cost didn't change, and the network got no hint.

```bash
python play.py --method rewards --run 4_rewards
```

---

## 5  Standing fixed

![Version 5](images/versions/version_5_standing.png)

```python
# learning_v2/ronin_task.py
strain=-0.20           # new: asking for more torque than the servo has
# learning_v2/trainer.py
STD = 0.05             # was 0.10: smaller random tries
STD_HIP_ROLL = 0.02    # was 0.10: this servo is very stiff
```

| Better | Worse |
|---|---|
| standing: 3.0× → 0.6× | rolls 13° |
| walking: all servos below 1.0× | 22 of 60 on uneven ground |

It rolls because tipping the whole body saves hip torque, and that now earns points.

```bash
python play.py --method rewards --run 5_standing
```

---

## 6  Straight and standing easy

![Version 6](images/versions/version_6_straight.png)

Film from the front, versions 3, 5 and 6: [version_6_front.mp4](images/versions/version_6_front.mp4)

| Taken from | What |
|---|---|
| version 3 | starting network, straight walk |
| version 2 | strict `upright` |
| version 5 | `strain`, small tries |

```python
# learning_v2/ronin_task.py
upright=2.5            # was 1.0, and as strict as in version 2
one_foot               # full points after 0.25 s on one foot, was 0.4 s
```

| Better | Worse |
|---|---|
| rolls 3° (version 5: 14°) | uneven ground: 15 of 60 runs without a fall (version 4: 34) |
| every servo below 1.0× at 8 cm/s, standing and walking | slow steps again (1.1 per second) |

**Why not from version 4:** it had already learned to roll. After 8 million steps with the strict `upright` it still rolled 7°.

```bash
python play.py --method rewards --run 6_straight
```

---

## 7  More human-like legs, better on uneven ground

![Version 7](images/versions/version_7_human.png)

Film, the person's walk, versions 6 and 7: [version_7_walk.mp4](images/versions/version_7_walk.mp4)

![A person's walk on Ronin](images/versions/person_to_ronin.gif)

Above: a recorded person and the same walk fitted to Ronin's legs, at half speed. Positions only.

| Step | What |
|---|---|
| 1. Fit the walk | to Ronin's size: `tools/fit_human_walk.py` |
| 2. Slow it down | and balance it. Stays up at 8 and 12 cm/s without a policy: `tools/slow_human_walk.py` |
| 3. Copy | version 6 plus a 30 % pull towards the person's most similar pose. The network copies the sum in 6 minutes: `learning_v2/copy_pull.py` |
| 4. Learn from rewards | 22.5 million steps on uneven ground, to win back the balance |

```python
# settings of step 4, different from the files in learning_v2
human_like=2.0         # ronin_task.py: points for the person's leg movement, from human_like.py
STD = 0.10             # trainer.py: larger random tries, was 0.05
num_steps_per_env=96   # trainer.py: 4 times as much experience per learning step, was 24
```

| Better than version 6 | Worse |
|---|---|
| uneven ground: 47 of 90 runs without a fall (version 6: 27) | rolls 4.2° (version 6: 3.1°) |
| legs more like the person: 0.65 of 1 (version 6: 0.53) | slower than asked: 6.7 instead of 8 cm/s |
| every servo below 1.0× from 4 to 16 cm/s | version 4 is still better on uneven ground (63 of 90), but overloads its servos |

**What did not work:** points for the person's movement alone. After 9 million steps nothing had changed. With only 512 robots each learning step was mostly chance.

```bash
python play.py --method rewards --run 7_human
```

Recordings: [motions](motions/README.md)

---

## Getting up from the floor

A separate skill with its own networks. **Not solved yet.** Everything about it: [getup](getup/README.md)

| Date | Way | Result |
|---|---|---|
| 30 December 2026 | [Like a person](getup/imitation/README.md), learned from recordings | gets up from hands and feet |
| 31 December 2026 | [From hands and feet](getup/discover/README.md), faster | 92 % of the tries, about 2 s. A planner does the first part |
| 1 January 2027 | [From any lying pose](getup/from_drop/README.md), one network, no planner | with a pull of 70 % of the weight 233 of 256, without help 0 of 256 |
