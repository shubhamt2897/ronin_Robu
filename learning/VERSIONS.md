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

---|---|
| version 4 | starting network, quick steps |
| version 2 | strict `upright` |
| version 5 | `strain`, small tries |

```python
# learning_v2/ronin_task.py
upright=2.5            # was 1.0, and as strict as in version 2
one_foot               # full points after 0.25 s on one foot, was 0.4 s
```

---

## 7  A person's walk as an example (planned)

![A person's walk on Ronin](images/versions/person_to_ronin.gif)

Left: a recorded person. Right: the same walk fitted to Ronin's legs, shown at half speed. This picture shows positions only, before the balance was corrected.

| Step | |
|---|---|
| 1. Fit the walk to Ronin's size | first try done |
| 2. Slow it down and balance it | works in simulation at 8 and 12 cm/s without a policy, falls at 16. Needs 60 % of the calculated side shift and a fifth of the heel lift: `tools/slow_human_walk.py` |
| 3. Give points for looking like it | reward drafted, not trained yet: `learning_v2/human_like.py` |

Recordings: [motions](motions/README.md)
