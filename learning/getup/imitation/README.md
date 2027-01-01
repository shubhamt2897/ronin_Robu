# Getting up like a person

![film](getup_trained_hand.mp4)

In simulation only. A network learns to get up from the floor by imitating people. Film: the trained network with the real servo torque, from one hand on the floor to standing.

## The movement (`safe8.npz`, 24 s)
Lying on the back, onto the forearms, both hands and feet, right hand, crouch, right foot beside the left, standing.
The first 6 seconds of the earlier example (`safe6.npz`) had parts below the floor. `repair.py` and `repair2.py` rebuilt them (`safe8.npz`, 24 s). From 4.8 s on, with the right forearm on the floor, nothing is below the floor, every pose is in balance and needs at most 0.34 of the servos' torque. Lying to forearm (0 to 4.8 s) is not solved yet.

A penalty for more than 15 N on one gripper is part of the training. Without a palm the grippers still carry a good part of the weight while both hands are down. A pad beside each gripper is planned.

Until the first part is learned, a planner (`hub5.py`, `hub6.py`) brings the robot from lying to its hands and feet.

It is based on recordings of people, but had to be changed: Ronin's thigh is short (11.6 cm) for its shin (18.4 cm), its hip bends 100 degrees and its body has no waist. A direct copy puts the weight beside the feet, and the robot falls with twice the torque as well.

## How it learns
| Part | |
|---|---|
| Points | for being like the example at every moment: joints, lean, height, hands and feet |
| Start | at a random moment, mostly where it sometimes works and sometimes not. So it learns backwards, from standing to lying |
| Torque | every robot its own value, half of them exactly the real one |
| Help | a light pull upward for some robots, less and less. Never in the tests |
| Test | `check.py`: no random tries, no help, real torque |

| File | What it does |
|---|---|
| `scan.py`, `fit_up.py` | find recordings and fit them to Ronin |
| `bridge3.py` | searches poses with one hand on the floor and the weight well inside the feet |
| `lefthand.py`, `low5.py`, `high2.py`, `join7.py`, `retime7.py` | build the movement around such a pose |
| `training/task.py`, `imitate.py`, `check.py` | the training and the test |
| `hub5.py`, `hub6.py`, `chain.py` | planner from any lying position to hands and feet, then the trained network |
| `force.py` | how much weight each part of the body carries |
| `film1.py` | the films |

The scripts still hold the folder paths of the cloud machine. The movement files (`.npz`) are not in git, because they come from recordings of people.

**Source:** Carnegie Mellon University Graphics Lab Motion Capture Database, mocap.cs.cmu.edu, created with funding from NSF EIA-0196217. BVH conversion by Bruce Hahne, copy from [una-dinosauria/cmu-mocap](https://github.com/una-dinosauria/cmu-mocap) (data/114, 139, 140).
