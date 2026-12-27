"""What goes into the policy and what comes out. Used in training (ronin_task.py), for watching (watch.py) and later on the robot."""
import numpy as np

import config as C

HISTORY = 5              # moments the policy sees, 20 ms apart
FRAME = 3 + 3 + 3 + 12 + 12 + 12
ACTION_SCALE = 0.25      # rad per 1.0 of policy output
SMOOTH = 0.5             # share of a new output that is applied each step. Protects the servo gears
MAX_LAG_STEPS = 5        # longest delay that can be simulated: 100 ms

_i, _s = C.MIRROR_ACT
_IDX = list(range(9)) + [9 + 12 * b + int(i) for b in range(3) for i in _i]
_SGN = [-1, 1, -1, 1, -1, 1, 1, -1, -1] + [float(s) for s in _s] * 3


def mirror_obs(o, torch):
    return o[:, _IDX] * torch.tensor(_SGN, dtype=o.dtype, device=o.device)


def stand_pose():
    """Standing pose from the design: whole body, and the 12 servo targets."""
    r = np.load(C.STAND)
    return r["stand_qpos"], r["stand"]


def frame(gyro, gravity, cmd, angle, speed, last, stand):
    return np.concatenate([gyro * 0.3, gravity, cmd * [8.0, 15.0, 3.0], (angle - stand) * 2.0, speed * 0.15, last * 0.5])


class Policy:
    """Runs policy.npz with numpy only."""
    def __init__(self, path):
        z = np.load(path)
        self.W = [z[f"w{i}"] for i in range(int(z["layers"]))]
        self.b = [z[f"b{i}"] for i in range(int(z["layers"]))]
        self.mean, self.std, self.iterations = z["mean"], z["std"], int(z["iterations"])

    def __call__(self, x):
        x = (np.asarray(x, np.float64) - self.mean) / (self.std + 1e-2)
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            x = W @ x + b
            if i < len(self.W) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return np.clip(x, -2 * C.ACTION_CLIP, 2 * C.ACTION_CLIP)
