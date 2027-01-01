"""Searches for a movement that gets Ronin up from the floor. Many tries, keep the best, try around them (cross-entropy method).

    python search.py front --minutes 20 --procs 2        # lying on its front. Or: back

A movement is a row of poses for 10 joints per side (left and right the same) and the time between them. The last pose is always standing.
"""
import argparse
import multiprocessing as mp
import time

import mujoco
import numpy as np

import env as G

K, NJ, T = 8, 10, 9.0             # poses before standing, joints per side, seconds in all
KR, TR = 4, 4.0                   # rolling over: poses and seconds
C = G.C
SIGN, SWAP = np.array([-1, -1, -1, -1, 1, 1, -1, -1, -1, -1.0]), [0, 1, 2, 3, 5, 4, 6, 7, 8, 9]          # left side -> right side
_R = {}


def robot(how, torque):
    if (how, torque) not in _R:
        r = G.Robot(torque)
        q, v = r.drop(how)
        lo, hi = np.zeros(NJ), np.zeros(NJ)
        for i, a in enumerate(r.ids[:NJ]):
            if r.m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT:
                lo[i], hi[i] = r.m.jnt_range[r.m.actuator_trnid[a, 0]]
            else:
                lo[i], hi[i] = -0.9, 0.9                       # ankle servos
        r.lo, r.hi, r.start = lo, hi, (q, v)
        r.rated = np.array([C.SERVOS.get(n.split("_", 1)[1], C.SERVOS["hip_pitch"])["rated"] * C.SERVOS.get(n.split("_", 1)[1], C.SERVOS["hip_pitch"])["gear"] for n in G.ACT])
        _R[how, torque] = r
    return _R[how, torque]


def poses(r, x):
    """Parameters -> times and servo targets."""
    P = np.clip(x[:K * NJ].reshape(K, NJ), r.lo, r.hi)
    dt = np.clip(np.exp(x[K * NJ:]) * 0.6, 0.15, 1.5)           # K + 1 durations
    t = np.r_[0, np.cumsum(dt)]
    t = t * min(1.0, (T - 1.5) / t[-1])                         # the last 1.5 s are for standing still
    first, last = r.stand[r.ids[:NJ]], r.stand[r.ids[:NJ]]
    return t, np.vstack([first, P, last])


def play(r, x, keep=False, noise=0.0, seed=0):
    m, d = r.m, r.d
    rng = np.random.default_rng(seed)
    t, P = poses(r, x)
    mujoco.mj_resetData(m, d)
    d.qpos[:], d.qvel[:] = r.start
    if noise:
        d.qpos[7:] += rng.normal(0, noise, m.nq - 7)
    d.ctrl[:] = r.stand
    n = int(T / m.opt.timestep)
    h, up, frames, load, base, late = [], [], [], [], [], []
    soles = [m.geom(g).id for g in ("sole_L", "sole_R")]
    for k in range(n):
        if k % 5 == 0:
            now = k * m.opt.timestep
            p = np.array([np.interp(now, t, P[:, j]) for j in range(NJ)])
            d.ctrl[r.ids[:NJ]], d.ctrl[r.ids[NJ:]] = p, p[SWAP] * SIGN
        mujoco.mj_step(m, d)
        if k % 25 == 0:
            z, u = d.xipos[r.pelvis][2], d.xmat[r.pelvis][8]
            if not np.isfinite(z) or abs(d.qvel).max() > 60:
                return (-1.0, None) if keep else -1.0
            h.append(z)
            up.append(u)
            flat = np.mean([max(0.0, d.geom_xmat[g][8]) * np.exp(-max(0.0, d.geom_xpos[g][2] - 0.01) / 0.05) for g in soles])
            fx = np.mean([d.geom_xpos[g][:2] for g in soles], 0)
            base.append(flat ** 2 * np.exp(-np.linalg.norm(d.subtree_com[1][:2] - fx) / 0.12))
            load.append(np.abs(d.actuator_force[r.ids]))
            if now > T - 1.2:
                late.append(np.abs(d.qvel[:6]).sum())
        if keep and k % 10 == 0:
            frames.append(d.qpos.copy())
    h, up = np.clip(np.array(h) / 0.43, 0, 1.05), np.array(up)
    e = int(1.2 / (25 * m.opt.timestep))
    base = np.array(base)                                          # 1: both feet flat on the floor and the weight above them
    good = base * (0.25 + 0.75 * h * up.clip(0, 1))
    score = 4 * good[-e:].mean() + 1.0 * good.mean() + 0.5 * good.max() + 0.25 * h.max() - 0.01 * min(np.mean(late), 20) - 0.03 * np.mean(np.concatenate(load))
    ok = h[-e:].min() > 0.9 and up[-e:].min() > 0.95
    if keep:
        return score, dict(ok=ok, base=base, end=(d.qpos.copy(), d.qvel.copy()), frames=np.array(frames), h=h, up=up, load=np.array(load))
    return score


def work(a):
    how, torque, xs = a
    r = robot(how, torque)
    return [play(r, x) for x in xs]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("how", choices=("front", "back"))
    p.add_argument("--minutes", type=float, default=20)
    p.add_argument("--procs", type=int, default=2)
    p.add_argument("--pop", type=int, default=160)
    p.add_argument("--torque", type=float, default=1.0, help="1: the servos' full torque. 2: twice as much, to see if more would help")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--start", help="npz of an earlier search to go on from")
    p.add_argument("--out")
    a = p.parse_args()
    rng, r = np.random.default_rng(a.seed), robot(a.how, a.torque)
    stand = r.stand[r.ids[:NJ]]
    n = K * NJ + K + 1
    wide = np.r_[np.tile(np.minimum((r.hi - r.lo) / 3.0, [.15, .15, .8, .8, .5, .5, .8, .9, .8, .5]), K), np.full(K + 1, 0.4)]
    pool, t0, best, runs = mp.Pool(a.procs), time.time(), (-9, None), 0
    out = a.out or f"found_{a.how}_{a.torque:g}_{a.seed}.npz"
    mean = std = None
    while time.time() - t0 < a.minutes * 60:
        if mean is None or stale > 25:                            # a fresh try somewhere else
            runs += 1
            mean = np.load(a.start)["x"] if a.start and runs == 1 else np.r_[np.tile(stand, K), np.zeros(K + 1)] + wide * rng.normal(size=n) * 0.7
            std, top, stale, it = wide * (0.25 if a.start and runs == 1 else 1.0), -9, 0, 0
        X = mean + std * rng.normal(size=(a.pop, n))
        X[0] = mean
        s = np.concatenate(pool.map(work, [(a.how, a.torque, c) for c in np.array_split(X, a.procs * 4)]))
        o = np.argsort(-s)[:a.pop // 8]
        mean, std = 0.3 * mean + 0.7 * X[o].mean(0), 0.3 * std + 0.7 * X[o].std(0) + 0.015 * wide
        stale = 0 if s.max() > top + 0.01 else stale + 1
        top, it = max(top, s.max()), it + 1
        if s.max() > best[0]:
            best = (s.max(), X[s.argmax()].copy())
            np.savez(out, x=best[1], score=best[0], how=a.how, torque=a.torque)
        if it % 10 == 1:
            _, inf = play(r, best[1], True)
            print(f"{(time.time()-t0)/60:.1f} min, try {runs}, round {it}: now {s.max():.2f}, best {best[0]:.2f}, end height {inf['h'][-1]*100:.0f} %, upright {inf['up'][-1]:.2f}{'  STANDS' if inf['ok'] else ''}", flush=True)


if __name__ == "__main__":
    main()
