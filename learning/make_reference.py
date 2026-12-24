"""Plans the reference gait: one full walking cycle for each speed, saved to reference_gait.npz.

The body path comes from the standard pendulum walking model, and the joints from inverse kinematics.
The policy starts from this gait and learns corrections to it, so it walks upright with a natural leg and
arm motion from the first minute of training instead of discovering a crouched shuffle.

    python make_reference.py                  # rebuild (about one minute)
    python make_reference.py --robot biped    # the same for legs without upper body
"""
import mujoco
import numpy as np
from scipy.optimize import least_squares

import config as C
from model import ARM_ACT, ARM_POSE, LEG_ACT, LEG_JOINTS, start_pose, training_model

SPEEDS = np.round(np.arange(-0.06, 0.2401, 0.03), 3)
N = 60               # samples per cycle
STYLE = dict(
    straight_knee=10.0,  # degrees, how straight the straightest leg gets. The body rides as high as this allows
    hip_tilt=0.04,       # rad, the hip drops a little on the side of the swinging leg, as in human walking
    heel_off=0.03,       # rad, the heel of the rear foot lifts before the foot leaves the ground
    narrow=0.003,        # m, each foot is placed this much closer to the middle
    double_support=0.20, # share of each step with both feet down
    lift=C.FOOT_LIFT,    # m, foot clearance
    toe_up=0.07,         # rad, toes lift a little while the foot swings
    sway=0.60,           # how far the weight moves over the standing foot (1 = all the way)
    lean=C.LEAN,          # rad, upper body leans forward a little. Takes load off the hip servos
    arm_swing=0.16,      # rad when stepping in place
    arm_swing_speed=1.6, # rad more per m/s
)


def step_time(v):
    """Slow walking uses slow steps, faster walking uses quicker and longer steps (s per step)."""
    return np.interp(abs(v), [0, 0.06, 0.12, 0.24], [0.80, 0.90, 0.86, 0.66])


HALF_SOLE = 0.075    # m, half the length of the sole


def smooth(u):
    u = np.clip(u, 0, 1)
    return u ** 3 * (10 - 15 * u + 6 * u * u)


def foot_path(L, swings_first):
    """Travel of one foot over the cycle in one direction, for L per step. The body moves L per step too."""
    ds, out = STYLE["double_support"], np.zeros(N)
    for i in range(N):
        u = 2 * i / N - (0 if swings_first else 1)
        w = np.clip((u - ds) / (1 - ds - 0.03), 0, 1)
        out[i] = (-L / 2 if swings_first else L / 2) + 2 * L * smooth(w)
    return out


def plan(v, zc, half, side=0.0, turn=0.0):
    """Foot, body and arm paths over one cycle. First half: left foot swings, second half: right foot.
    v, side: m/s forward and to the robot's left. turn: rad/s to the left."""
    st = STYLE
    Ts = step_time(v)
    ph = np.arange(N) / N
    t = ph * 2 * Ts
    ds = st["double_support"]
    feet = []
    for first in (True, False):
        u = ph * 2 - (0 if first else 1)
        w = np.clip((u - ds) / (1 - ds - 0.03), 0, 1)
        bump = np.sin(np.pi * w ** 0.9) ** 2          # lifts quickly, comes down gently
        # forward, up, toe up, sideways, yaw seen from the turning body
        # heel lift: grows during double support, before the foot takes off, and fades early in the swing
        e = ph * 2 - (0 if first else 1)
        heel = np.where((e >= 0) & (e < ds), smooth(e / ds), 0) + np.where((e >= ds) & (e < ds + 0.35), 1 - smooth((e - ds) / 0.35), 0)
        heel = heel * st["heel_off"] * min(1.0, abs(v) / 0.06) * (v > 0)
        pitch = st["toe_up"] * bump * np.clip((w - 0.4) / 0.3, 0, 1) - heel
        up = st["lift"] * bump + HALF_SOLE * np.sin(heel)            # turns about the toe edge, so the middle rises
        ahead = HALF_SOLE * (1 - np.cos(heel))
        inward = st["narrow"] * (1 if first else -1)
        feet.append(np.stack([foot_path(v * Ts, first) + ahead, up, pitch,
                              foot_path(side * Ts, first) + inward, foot_path(turn * Ts, first) - turn * t], 1))
    left, right = feet
    # pressure point: moves to the new standing foot during double support, then stays there
    L, B = v * Ts, side * Ts
    p = np.zeros((N, 2))             # forward, lateral (+ = side of the "right_" foot = robot's left)
    for i, q in enumerate(ph):
        k, u = int(q * 2), (q * 2) % 1
        s0 = 1 if k == 0 else -1
        now = np.array([L / 2 + k * L, s0 * (half - st["narrow"]) * st["sway"] + B / 2 + k * B])
        before = np.array([-L / 2 + k * L, -s0 * (half - st["narrow"]) * st["sway"] - B / 2 + k * B])
        p[i] = before + (now - before) * min(1, u / ds)
    # body path: x - zc/g x'' = p, solved as a repeating motion on top of steady travel
    a = zc / 9.81 / (t[1] - t[0]) ** 2
    A = np.eye(N) * (1 + 2 * a) - a * (np.roll(np.eye(N), 1, 0) + np.roll(np.eye(N), -1, 0))
    drift = np.stack([v * t, side * t], 1)
    com = drift + np.linalg.solve(A, p - drift)
    tilt = -st["hip_tilt"] * np.sin(2 * np.pi * (ph - ds / 4))     # drops the "left_" hip first, that leg swings first
    swing = -(st["arm_swing"] + st["arm_swing_speed"] * abs(v)) * np.cos(2 * np.pi * (ph - ds / 4))
    return Ts, com, tilt, left, right, swing


class IK:
    def __init__(self, m):
        self.m, self.d = m, mujoco.MjData(m)
        self.q0 = start_pose(m)
        self.d.qpos[:] = self.q0
        mujoco.mj_forward(m, self.d)
        self.adr = np.array([m.joint(j).qposadr[0] for j in LEG_JOINTS])
        lo, hi = (np.array([m.joint(j).range[i] for j in LEG_JOINTS]) for i in (0, 1))
        k = [i for i, j in enumerate(LEG_JOINTS) if j.endswith("knee")]
        self.k = k
        lo[k[0]], hi[k[1]] = np.radians(3), -np.radians(3)      # never fully straight
        self.lo, self.hi = lo + 1e-4, hi - 1e-4
        self.sole = {s: self.d.geom("sole_" + s).xpos.copy() for s in "RL"}
        self.R0 = {s: self.d.geom("sole_" + s).xmat.reshape(3, 3).copy() for s in "RL"}
        self.arm = np.array([m.joint(a).qposadr[0] for a in ARM_ACT], int)
        self.v = np.r_[self.q0[:3], np.clip(self.q0[self.adr], self.lo, self.hi)]

    def solve(self, com, dz, left, right, swing=0.0, tilt=0.0, reach=None):
        """dz: body height. With reach = "R" or "L" the height is found instead, so that this leg is at its straightest."""
        m, d = self.m, self.d
        want = np.radians(STYLE["straight_knee"])
        cy = self.sole["R"][1]

        def f(v):
            d.qpos[:] = self.q0
            cl, sl, ct, si = (f(x / 2) for x in (STYLE["lean"], tilt) for f in (np.cos, np.sin))
            d.qpos[3:7] = [cl * ct, sl * ct, cl * si, -sl * si]      # lean forward, then tilt sideways
            d.qpos[self.arm] = [ARM_POSE["shoulder_lift"] + swing, -ARM_POSE["shoulder_lift"] + swing][:len(self.arm)]
            d.qpos[:3], d.qpos[self.adr] = v[:3], v[3:]
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            e = []
            for s, foot in (("R", right), ("L", left)):
                target = self.sole[s] + [foot[3], -foot[0], foot[1]]
                e += list((d.geom("sole_" + s).xpos - target) * 100)
                cz, sz = np.cos(foot[4]), np.sin(foot[4])
                Q = np.array([[cz, sz, 0], [-sz, cz, 0], [0, 0, 1]]) @ d.geom("sole_" + s).xmat.reshape(3, 3) @ self.R0[s].T
                e += [Q[2, 0] * 30, (Q[2, 1] + foot[2]) * 30, Q[1, 0] * 30]
            c = d.subtree_com[1]
            e += [(c[0] - com[1]) * 100, (c[1] - (cy - com[0])) * 100,
                  (v[2] - self.q0[2] - dz) * 100 if reach is None else
                  ((v[3 + self.k[0]] if reach == "R" else -v[3 + self.k[1]]) - want) * 20]
            return np.array(e + list((v[3:] - self.q0[self.adr]) * 1e-3))
        b = (np.r_[-9, -9, -9, self.lo], np.r_[9, 9, 9, self.hi])
        r = least_squares(f, np.clip(self.v, b[0] + 1e-6, b[1] - 1e-6), bounds=b)
        self.v = r.x
        f(r.x)
        mujoco.mj_forward(m, d)
        act = np.array([d.actuator_length[m.actuator(a).id] for a in LEG_ACT])
        return act, d.qpos.copy(), abs(r.fun[:15]).max() / 100


def main():
    m = training_model()
    ik = IK(m)
    half, zc = abs(ik.sole["R"][0]), ik.d.subtree_com[1][2]
    ik.solve((0, 0), 0, np.zeros(5), np.zeros(5), reach="R")
    stand, qstand, err = ik.solve((0, 0), ik.v[2] - ik.q0[2], np.zeros(5), np.zeros(5))
    def cycle(v, side=0.0, turn=0.0):
        Ts, com, tilt, left, right, swing = plan(v, zc, half, side, turn)
        # highest body path that both legs can reach: for the swinging foot as if it were on the ground
        top = []
        for leg in "RL":
            f = {"R": right.copy(), "L": left.copy()}
            # once the rear foot lifts it no longer holds the body down, but before landing the leg must reach the ground
            half_way = (np.arange(N) * 2 / N - (0 if leg == "L" else 1)) > 0.55
            f[leg][half_way, 1] = 0
            for i in range(N):
                ik.solve(com[i], 0, f["L"][i], f["R"][i], swing[i], tilt[i], reach=leg)
                top.append(ik.v[2] - ik.q0[2])
            ik.v[1] += 2 * v * Ts
            ik.v[0] -= 2 * side * Ts
        z = np.minimum(top[:N], top[N:])
        kern = np.exp(-0.5 * (np.arange(-12, 13) / 4.0) ** 2)
        soft = np.convolve(np.r_[z[-12:], z, z[:12]], kern / kern.sum(), "valid")
        height = soft - max(0.0, (soft - z).max())
        for warm in range(2):       # second pass starts from the end of the cycle, so it closes smoothly
            if warm:
                ik.v[1] += 2 * v * Ts
                ik.v[0] -= 2 * side * Ts
            out = [ik.solve(com[i], height[i], left[i], right[i], swing[i], tilt[i]) for i in range(N)]
        a, q, e = (np.array(x) for x in zip(*out))
        knee = np.degrees(np.abs(q[:, m.joint("right_knee").qposadr[0]]))
        z = q[:, 2] * 1000
        print(f"{v*100:5.0f} cm/s, side {side*100:3.0f} cm/s, turn {np.degrees(turn):3.0f} deg/s  step {Ts:.2f} s  "
              f"knee {knee.min():.0f} to {knee.max():.0f} deg, body moves {np.ptp(z):.0f} mm up and down  largest foot error {e.max()*1000:.1f} mm")
        return a, q, swing, Ts

    acts, qs, arms, times = zip(*[cycle(v) for v in SPEEDS])
    # sideways and turning are small, so they are added on top: change of each joint per m/s and per rad/s
    v0, ds, dw = 0.06, 0.04, 0.15
    side = (cycle(v0, side=ds)[0] - cycle(v0, side=-ds)[0]) / (2 * ds)
    turn = (cycle(v0, turn=dw)[0] - cycle(v0, turn=-dw)[0]) / (2 * dw)
    # sideways lean of the planned body, as the IMU sees it
    w, x, y, z = np.moveaxis(np.array(qs)[:, :, 3:7], -1, 0)
    tilt = -2 * (x * z - w * y)
    np.savez_compressed(C.REFERENCE, tilt=tilt, speeds=SPEEDS, act=np.array(acts), qpos=np.array(qs), arm=np.array(arms),
                        step_time=np.array(times), stand=stand, stand_qpos=qstand, side=side, turn=turn,
                        names=np.array(LEG_ACT))
    print("saved", C.REFERENCE)


if __name__ == "__main__":
    main()
