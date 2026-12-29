"""DRAFT for step 2, not used in any training yet: points for moving the legs like the person in human_walk.npz.

There is no clock. At every moment the reward looks up the most similar moment of the person's walk and measures how far away
it is. So the policy may choose its own timing, and only the shape of the leg and foot movement counts.
Compared: hip pitch, knee and both ankle servos of both legs. Left out: hip roll and yaw, so balance stays free, and the hip tilt.

To use it: in ronin_task.py  `from human_like import human_like`  and  human_like=1.0  in REWARDS. In CpuEnv the function
is looked up in ronin_task, so the import is enough.

    python human_like.py --robot humanoid      # check: the walk itself gives 1, standing gives little
"""
import numpy as np
import torch

import config as C

WIDTH = 0.10                       # rad. Average error at which the points have dropped to 37 %
JOINTS = [2, 3, 4, 5, 8, 9, 10, 11]
_walk = {}


def _load(device):
    if device not in _walk:
        z = np.load(C.HERE / "human_walk.npz")
        _walk[device] = (torch.tensor(z["speeds"], dtype=torch.float32, device=device),
                         torch.tensor(z["act"][:, :, JOINTS], dtype=torch.float32, device=device))       # speed, moment, joint
    return _walk[device]


def likeness(angle, v):
    """angle: 12 servo angles per robot. v: requested forward speed, m/s."""
    speeds, act = _load(str(angle.device))
    v = v.clamp(speeds[0], speeds[-1])
    i = (torch.searchsorted(speeds, v.contiguous(), right=True) - 1).clamp(0, len(speeds) - 2)
    f = ((v - speeds[i]) / (speeds[i + 1] - speeds[i]))[:, None, None]
    want = act[i] * (1 - f) + act[i + 1] * f
    miss = ((angle[:, None, JOINTS] - want) ** 2).mean(-1).amin(1)          # the most similar moment
    return torch.exp(-miss / WIDTH ** 2)


def human_like(env):
    """0 to 1. Only when asked to walk forward at 6 cm/s or more: there is no recording for the rest."""
    t = env.action_manager.get_term("legs")
    return likeness(t.angle - t.zero, t.cmd[:, 0]) * (t.cmd[:, 0] >= 0.06)


if __name__ == "__main__":
    z = np.load(C.HERE / "human_walk.npz")
    stand = torch.tensor(np.load(C.STAND)["stand"], dtype=torch.float32)[None]
    for v, a in zip(z["speeds"], z["act"]):
        a = torch.tensor(a, dtype=torch.float32)
        own = likeness(a, torch.full((len(a),), float(v))).mean()
        print(f"{v*100:.0f} cm/s: the walk itself {own:.2f}, standing still {likeness(stand, torch.tensor([float(v)])).item():.2f}, "
              f"5 degrees off everywhere {likeness(a + 0.087, torch.full((len(a),), float(v))).mean():.2f}")
