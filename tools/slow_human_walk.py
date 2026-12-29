"""Slows a fitted human walk down to 8, 12 and 16 cm/s and tests whether Ronin can balance in it.

    python tools/slow_human_walk.py fitted/07_04.npz           # from tools/fit_human_walk.py

From the person: how the foot travels, lifts and tips, and how long it stands. Not taken: the hip tilt.
From Ronin: where the weight has to be. The side shift is calculated with the pendulum model of make_reference.py.

Four walks are compared, each played in simulation for 20 s without a policy:
    slowed       same step length as the person, only slower
    short        Ronin's own step times, steps shortened to match the speed, the person's side shift
    short+shift  the same with the calculated side shift
    fitted       as short+shift, but 60 % of the side shift (like the planned walk) and a fifth of the heel lift
Writes learning/learning_v2/human_walk.npz (fitted): servo angles over one walking cycle, for the reward in human_like.py.
"""
import os
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
if len(sys.argv) < 2:
    raise SystemExit(__doc__)
clip = str(pathlib.Path(sys.argv[1]).resolve())
sys.argv = ["x", "--robot", "humanoid"]
sys.path.insert(0, str(ROOT / "learning"))
os.chdir(ROOT / "learning")
import mujoco
import numpy as np

import config as C
import make_reference as M
from gait import Reference
from model import LEG_ACT, training_model
from policy import NoPolicy
from sim import Walker, full_model

N, HALF = M.N, M.HALF_SOLE
SPEEDS = (0.08, 0.12, 0.16)


def person():
    """One average walking cycle of the recording, right foot first: travel (0 to 1), clearance, tip, side shift of the body."""
    f = np.load(clip)
    Q, dt = f["Q"], float(f["dt"])
    m = full_model()
    d = mujoco.MjData(m)
    P, com = [], []
    for q in Q:
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        row = []
        for s in "LR":
            k = m.geom("sole_" + s).id
            x, R = d.geom_xpos[k], d.geom_xmat[k].reshape(3, 3)
            low = min((x + R @ np.array([a * .038, b * .075, -.0025]))[2] for a in (1, -1) for b in (1, -1))
            row.append([-x[1], low, np.arcsin(np.clip(-R[2, 1], -1, 1)), x[0]])
        P.append(row)
        com.append([-d.subtree_com[1][1], d.subtree_com[1][0]])
    P, com = np.array(P), np.array(com)
    d_ = P[:, 0, 0] - P[:, 1, 0]                                     # left foot ahead of right
    lags = np.arange(int(0.8 / dt), int(1.8 / dt))
    fit = [np.corrcoef(d_[:-k], d_[k:])[0, 1] for k in lags]
    T = lags[int(np.argmax(fit))]
    print(f"walking cycle of the person {T*dt:.2f} s, repeats itself with a correlation of {max(fit):.3f}")
    # start of a cycle: the right foot is furthest behind the left
    start = int(np.argmax(d_[:T]))
    ph = np.arange(N) / N
    def cyc(x, foot_shift):
        out, k = [], 0
        while start + (k + 1 + foot_shift) * T < len(x) - 1:
            out.append(np.interp(start + (k + foot_shift + ph) * T, np.arange(len(x)), x))
            k += 1
        return out
    travel, clear, tip = [], [], []
    for side, shift in ((1, 0.0), (0, 0.5)):                          # both feet, half a cycle apart: symmetric
        for x in cyc(P[:, side, 0], shift):
            travel.append((x - x[0]) / (np.interp(1, [0, 1], [0, 1]) * (com[-1, 0] - com[0, 0]) / (len(com) - 1) * T))
        clear += cyc(P[:, side, 1], shift)
        tip += cyc(P[:, side, 2], shift)
    travel, clear, tip = (np.mean(x, 0) for x in (travel, clear, tip))
    clear = clear - np.percentile(clear, 20)
    step = (com[-1, 0] - com[0, 0]) / (len(com) - 1) * T / 2
    sway = np.ptp(com[:, 1] - np.polyval(np.polyfit(np.arange(len(com)), com[:, 1], 1), np.arange(len(com)))) / 2
    speed = np.gradient(travel, ph)
    air = speed > 0.35                                               # travelling: faster than a third of the body
    i = np.flatnonzero(air)
    print(f"step {step*1000:.0f} mm, foot in the air {air.mean()*100:.0f} % of the cycle, lift {clear.max()*1000:.0f} mm, "
          f"tips {np.degrees(tip.min()):.0f} to {np.degrees(tip.max()):.0f} deg, body sways {sway*1000:.0f} mm to each side")
    return dict(travel=travel, clear=clear, tip=tip - np.median(tip[~air]), step=step, sway=sway, air=(i[0] / N, i[-1] / N), T=T * dt)


def foot(p, L, swing_share, first, narrow, tips=1.0):
    """Path of one foot for steps of length L. The person's curves, stretched to the share of time Ronin has for a swing."""
    k = min(1.0, L / p["step"])                                       # shorter steps: the foot also tips less
    a, b = p["air"]
    e = (np.arange(N) / N - (0 if first else .5)) % 1
    lo, hi = 0.5 - swing_share, 0.5 - 0.015                           # when Ronin's foot is in the air: end of the first half
    src = np.where(e < lo, e / lo * a, np.where(e < hi, a + (e - lo) / (hi - lo) * (b - a), b + (e - hi) / (1 - hi) * (1 - b)))
    g = lambda y: np.interp(src, np.r_[np.arange(N) / N, 1], np.r_[y, y[0]])
    t = np.interp(src, np.arange(N) / N, p["travel"])
    ta, tb = np.interp((a, b), np.arange(N) / N, p["travel"])
    go = np.clip((t - ta) / (tb - ta), 0, 1) * (e >= lo)
    go = np.where(e >= hi, 1, go)
    air = (e >= lo) & (e < hi)
    u = np.clip((e - lo) / (hi - lo), 0, 1)
    up = np.maximum(np.maximum(g(p["clear"]), 0) * air, 0.022 * np.sin(np.pi * u) ** 2 * air)      # never lower than 22 mm, for the ground
    tip = np.clip(g(p["tip"]) * k * tips, -0.35, 0.25)
    tip = np.where(e >= hi, tip * np.clip(1 - (e - hi) / 0.10, 0, 1), tip)                          # flat soon after landing
    tip = np.where((e > 0.62), 0, tip)
    ker = np.exp(-0.5 * (np.arange(-6, 7) / 1.6) ** 2)
    soft = lambda x: np.convolve(np.r_[x[-6:], x, x[:6]], ker / ker.sum(), "valid")
    tip, up = soft(tip), np.maximum(soft(up), 0)
    cyc = (np.arange(N) / N * 2 - (0 if first else 1))
    travel = (-L / 2 if first else L / 2) + 2 * L * (go if first else np.where(cyc >= 0, go, 0))
    lean = np.sign(-tip) * HALF * (1 - np.cos(tip))                   # tips about its toe or its heel
    return np.stack([travel + lean, up + HALF * np.abs(np.sin(tip)), tip, np.full(N, narrow * (1 if first else -1)), np.zeros(N)], 1)


def body(v, Ts, zc, half, ds, sway, shift=1.0):
    """Path of the weight: x - z/g x'' = pressure point, repeated. sway None: calculated. A number: the person's side shift in m."""
    t, L, p = np.arange(N) / N * 2 * Ts, v * Ts, np.zeros((N, 2))
    for i in range(N):
        k, u = int(2 * i / N), (2 * i / N) % 1
        s = 1 if k == 0 else -1
        now, before = np.array([L / 2 + k * L, s * half * shift]), np.array([-L / 2 + k * L, -s * half * shift])
        p[i] = before + (now - before) * min(1, u / ds)
    a = zc / 9.81 / (t[1] - t[0]) ** 2
    A = np.eye(N) * (1 + 2 * a) - a * (np.roll(np.eye(N), 1, 0) + np.roll(np.eye(N), -1, 0))
    drift = np.stack([v * t, 0 * t], 1)
    com = drift + np.linalg.solve(A, p - drift)
    if sway is not None:
        com[:, 1] *= sway / np.abs(com[:, 1]).max()
    acc = (np.roll(com - drift, -1, 0) + np.roll(com - drift, 1, 0) - 2 * (com - drift)) / (t[1] - t[0]) ** 2
    zmp = com - zc / 9.81 * acc
    one = np.array([(2 * i / N) % 1 > ds for i in range(N)])
    stand = np.array([1 if i < N / 2 else -1 for i in range(N)]) * half
    miss = np.abs(zmp[one, 1] - stand[one]).max()                     # side distance of the pressure point from the foot's middle
    return com, miss


def main():
    p = person()
    m = training_model()
    ik = M.IK(m)
    M.STYLE["straight_knee"] = 10.0
    half, zc = abs(ik.sole["L"][0]), ik.d.subtree_com[1][2]
    ref = np.load(C.REFERENCE)
    w = Walker(NoPolicy(), False, C.HANDS, C.SHORT_ARMS)
    w.method, w.delay = "planned", .01 / C.SIM_DT
    share = p["air"][1] - p["air"][0]
    kept = {}
    for name in ("slowed", "short", "short+shift", "fitted"):
        tips, shift = (0.2, 0.6) if name == "fitted" else (1.0, 1.0)
        acts, qs, arms, Tss = [], [], [], []
        print(f"\n{name}")
        for v in SPEEDS:
            Ts = p["step"] / v if name == "slowed" else M.step_time(v)
            L, ds = v * Ts, 1 - 2 * share
            com, miss = body(v, Ts, zc, half - .003, ds, None if name in ("short+shift", "fitted") else p["sway"], shift)
            right, left = foot(p, L, share, True, .003, tips), foot(p, L, share, False, .003, tips)
            top = []
            for leg in "RL":
                f = {"L": left.copy(), "R": right.copy()}
                late = ((np.arange(N) * 2 / N - (0 if leg == "R" else 1)) > 0.55)
                f[leg][late, 1] = 0
                for i in range(N):
                    ik.solve(com[i], 0, f["R"][i], f["L"][i], 0, 0, reach=leg)
                    top.append(ik.v[2] - ik.q0[2])
                ik.v[1] += 2 * L
            z = np.minimum(top[:N], top[N:])
            ker = np.exp(-0.5 * (np.arange(-12, 13) / 4.0) ** 2)
            soft = np.convolve(np.r_[z[-12:], z, z[:12]], ker / ker.sum(), "valid")
            hgt = soft - max(0.0, (soft - z).max())
            for warm in range(2):
                if warm:
                    ik.v[1] += 2 * L
                out = [ik.solve(com[i], hgt[i], right[i], left[i], 0, 0) for i in range(N)]
            ik.v[1] += 2 * L
            a, q, e = (np.array(x) for x in zip(*out))
            acts.append(a), qs.append(q), arms.append(np.interp(np.arange(N), np.arange(ref["arm"].shape[1]), ref["arm"][4])), Tss.append(Ts)
            kn = np.degrees(np.abs(q[:, m.joint("left_knee").qposadr[0]]))
            print(f"  {v*100:.0f} cm/s: steps {L*1000:.0f} mm in {Ts:.2f} s, knee {kn.min():.0f} to {kn.max():.0f} deg, foot error {e.max()*1000:.1f} mm, "
                  f"pressure point up to {miss*1000:.0f} mm beside the foot's middle (edge at 38)")
        # as a walk for the simulation
        r = Reference()
        old = Reference()
        i0 = int(np.argmin(np.abs(old.speeds)))                       # it starts by stepping in place, like the planned walk
        r.speeds = np.r_[0.0, SPEEDS]
        r.act = np.array([old.act[i0]] + acts)
        r.arm = np.array([old.arm[i0]] + arms)
        r.Ts = np.r_[old.Ts[i0], Tss]
        r.qpos = np.array([old.qpos[i0]] + qs)
        r.z, r.tilt, r.n = r.qpos[:, :, 2], np.zeros((4, N)), N
        r.side, r.turn = old.side * 0, old.turn * 0
        w.ref = r
        for v in SPEEDS:
            up, T, got, load, roll = 0, [], [], [], []
            for seed in range(3):
                w.setup(seed=seed)
                w.reset()
                w.d.qvel[0] += 0.01 * (seed - 1)
                G = []
                while w.time < 20 and not w.fallen:
                    w.command(v, 0, 0)
                    w.step()
                    a_, x_, y_, z_ = w.d.qpos[3:7]
                    G.append(2 * (x_ * z_ - a_ * y_))
                up += not w.fallen
                T.append(w.time)
                x = np.array(w.log)
                got.append(x[-200:, 0].mean() * 100)
                load.append(np.sqrt(x[len(x) // 4:, 6:18].mean(0)).reshape(2, 6).max(0))
                roll.append(np.degrees(np.std(G[50:] or [0])) * 2.83)
            l = np.mean(load, 0)
            print(f"  played at {v*100:.0f} cm/s: {up} of 3 stay up, {np.mean(T):.0f} s, got {np.mean(got):.1f} cm/s, roll {np.mean(roll):.1f} deg, "
                  f"load hip roll {l[1]:.2f}, hip pitch {l[2]:.2f}, knee {l[3]:.2f}, ankle {max(l[4:]):.2f}", flush=True)
        kept[name] = (r.act[1:], r.qpos[1:], np.array(Tss))
    a, q, Ts = kept["fitted"]
    np.savez_compressed(C.HERE / "learning_v2" / "human_walk.npz", speeds=np.array(SPEEDS), act=a, qpos=q, step_time=Ts, names=np.array(LEG_ACT),
                        source=pathlib.Path(clip).stem)
    np.savez_compressed(pathlib.Path(clip).with_name("three_walks.npz"), **{f"{k}_{n}".replace("+", "_"): x for k, t in kept.items() for n, x in zip(("act", "qpos", "Ts"), t)})
    print("\nsaved learning/learning_v2/human_walk.npz")


if __name__ == "__main__":
    main()
