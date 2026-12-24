"""Shared by training, testing and the live window: gait clock, reference gait and observations.

Everything works on arrays with one row per robot, so the same code runs 256 robots or one.
Robot frame: x forward, y to the robot's left, z up. In the robot file forward is -y and left is +x.
(The robot file's "right_" parts are on the right when you look at the robot's face, so they are on the
robot's own left side.)
"""
import numpy as np

import config as C


def to_robot(v):
    """World-style axes of the robot file -> forward, left, up."""
    return np.stack([-v[..., 1], v[..., 0], v[..., 2]], -1)


def rotate_inv(q, v):
    """Rotate v from world into the body with quaternion q (w, x, y, z)."""
    w, u = q[..., :1], -q[..., 1:]
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def heading(q):
    """Direction the robot faces (rad), 0 at the start pose."""
    w, x, y, z = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Reference:
    def __init__(self, path=C.REFERENCE):
        r = np.load(path)
        self.speeds, self.act, self.arm, self.Ts = r["speeds"], r["act"], r["arm"], r["step_time"]
        self.z = r["qpos"][:, :, 2]
        self.qpos, self.stand, self.stand_qpos = r["qpos"], r["stand"], r["stand_qpos"]
        self.tilt = r["tilt"]
        self.side, self.turn = r["side"], r["turn"]
        self.n = self.act.shape[1]

    def __call__(self, cmd, phase, g):
        """Joint targets, arm swing, body height and sideways lean for the command (forward, left, turn) and the clock phase.
        g = 0 stand, 1 walk."""
        v = cmd[:, 0]
        s = np.clip((v - self.speeds[0]) / (self.speeds[1] - self.speeds[0]), 0, len(self.speeds) - 1.001)
        i, p = s.astype(int), (phase % 1) * self.n
        j = p.astype(int) % self.n
        a, b, k = s - i, p - np.floor(p), (j + 1) % self.n

        def mix(T):
            e = (Ellipsis,) + (None,) * (T.ndim - 2)
            A, B = a[e], b[e]
            return (1 - A) * ((1 - B) * T[i, j] + B * T[i, k]) + A * ((1 - B) * T[i + 1, j] + B * T[i + 1, k])
        G, B = g[:, None], b[:, None]
        extra = sum(cmd[:, c, None] * ((1 - B) * T[j] + B * T[k]) for c, T in ((1, self.side), (2, self.turn)))
        return ((mix(self.act) + extra) * G + self.stand * (1 - G), mix(self.arm) * g,
                mix(self.z) * g + self.stand_qpos[2] * (1 - g), mix(self.tilt) * g)

    def step_time(self, v):
        return np.interp(v, self.speeds, self.Ts)


class Clock:
    """Turns the requested speed into a smooth command, a step clock and a walk/stand switch."""
    def __init__(self, n, ref):
        self.ref = ref
        self.want, self.cmd = np.zeros((n, 3)), np.zeros((n, 3))
        self.phase, self.g = np.zeros(n), np.zeros(n)

    def advance(self):
        lim = np.array(C.CMD_SLEW) * C.CONTROL_DT
        self.cmd += np.clip(self.want - self.cmd, -lim, lim)
        # stepping ends only once the body has slowed down
        moving = (np.maximum(np.abs(self.want), np.abs(self.cmd)) / [0.01, 0.01, 0.04]).max(1) >= 1
        self.g = np.clip(self.g + np.where(moving, 1, -1) * C.CONTROL_DT / 0.6, 0, 1)
        self.phase = (self.phase + C.CONTROL_DT / (2 * self.ref.step_time(self.cmd[:, 0])) * (self.g > 0)) % 1
        self.phase[self.g <= 0] = 0.0

    def swing(self, lead=0.0):
        """How far each foot is through its swing: (robot file right, left), 0 to 1, or -1 when it should stand."""
        out = np.full((len(self.phase), 2), -1.0)
        for f, start in ((1, 0.0), (0, 0.5)):      # the first half of the clock swings the "left_" leg
            u = ((self.phase - start) % 1) * 2
            w = (u - 0.20) / 0.77
            on = (u < 1) & (w > 0) & (w < 1) & (self.g > 0.99)
            out[on, f] = w[on]
        return out


N_LEG = 12
ACTOR_OBS = 3 + 3 + 3 + 3 + 12 + 12 + 12 + 12
CRITIC_EXTRA = 3 + 2 + 2 + 1 + 1 + 1 + 1


def actor_obs(gyro, grav, clock, pos, vel, a1, fix, stand):
    """Only things the real robot can measure: IMU, servo angles and speeds, its own last outputs."""
    ang = 2 * np.pi * clock.phase
    g = clock.g
    return np.concatenate([
        gyro * 0.3, grav * [2, 2, 1], clock.cmd * [8, 15, 3],
        np.stack([np.sin(ang) * g, np.cos(ang) * g, g], 1),
        (pos - stand) * 2.0, vel * 0.15, a1 * 0.5, fix * 0.5], 1).astype(np.float32)


# ---------------------------------------------------------------- left-right mirror image
# Half of the robots in training see and act as their own mirror image, so the policy learns both sides equally.
_LEG = [6, 7, 8, 9, 11, 10, 0, 1, 2, 3, 5, 4]        # other leg, and the two ankle pushrods change places
_SGN = [-1, -1, -1, -1, 1, 1] * 2                     # the left leg's joints count the other way
MIRROR_ACT = np.array(_LEG), np.array(_SGN, float)
MIRROR_OBS = (np.array(list(range(12)) + [12 + 12 * b + i for b in range(4) for i in _LEG]),
              np.array([-1, 1, -1, 1, -1, 1, 1, -1, -1, -1, -1, 1] + _SGN * 4, float))
