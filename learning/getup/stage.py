"""Finds getting up in stages. Every stage starts where the one before ended.

    python stage.py kneel --minutes 10                 # from lying on the front to kneeling upright. Both sides the same
    python stage.py half --minutes 15 --procs 2        # one foot flat on the floor in front, still upright. Sides move differently
    python stage.py stand --minutes 30 --procs 2       # up from there
"""
import argparse, multiprocessing as mp, os, time
import mujoco, numpy as np
import env as G, search as S

HERE, STAND = G.HERE, 0.554                                         # height of the torso over the sole when standing, m
PLAN = dict(kneel=dict(start=None, same=True, K=5, T=6.0), half=dict(start="kneel", same=False, K=5, T=5.5), stand=dict(start="halfkneel", same=False, K=5, T=6.5))
_r = {}


def robot(stage, torque=1.0):
    if stage not in _r:
        r = S.robot("front", torque)
        r.soles = [r.m.geom(g).id for g in ("sole_L", "sole_R")]
        r.L, r.H = np.r_[r.lo, np.minimum(r.lo[S.SWAP] * S.SIGN, r.hi[S.SWAP] * S.SIGN)], np.r_[r.hi, np.maximum(r.lo[S.SWAP] * S.SIGN, r.hi[S.SWAP] * S.SIGN)]
        p = PLAN[stage]["start"]
        if p:
            z = np.load(HERE / f"{p}.npz")
            r.begin, r.pose0 = (z["qpos"], z["qvel"]), z["ctrl"]
        else:
            r.begin, r.pose0 = r.start, r.stand[r.ids].copy()
        _r[stage] = r
    return _r[stage]


def play(stage, x, keep=False, shake=None):
    r, p = robot(stage), PLAN[stage]
    m, d, K, T = r.m, r.d, p["K"], p["T"]
    n = 10 if p["same"] else 20
    P = x[:K * n].reshape(K, n)
    if p["same"]:
        P = np.hstack([P, P[:, S.SWAP] * S.SIGN])
    P = np.vstack([r.pose0, np.clip(P, r.L, r.H)])
    dt = np.clip(np.exp(x[K * n:]) * 0.6, 0.12, 1.5)
    t = np.r_[0, np.cumsum(dt)]
    if stage == "stand":                                           # the last pose is standing
        P, t = np.vstack([P, r.stand[r.ids]]), np.r_[t, t[-1] + 0.6]
    t = t * min(1, (T - 1.2) / t[-1])
    mujoco.mj_resetData(m, d)
    d.qpos[:], d.qvel[:] = r.begin
    if shake is not None:
        d.qpos[7:] += shake
    d.ctrl[:] = r.stand
    h, up, good, late, F, load, dt_ = [], [], [], [], [], [], m.opt.timestep
    for k in range(int(T / dt_)):
        if k % 5 == 0:
            d.ctrl[r.ids] = [np.interp(k * dt_, t, P[:, j]) for j in range(20)]
        mujoco.mj_step(m, d)
        if k % 25 == 0:
            z, u = d.xipos[r.pelvis][2], d.xmat[r.pelvis][8]
            if not np.isfinite(z) or abs(d.qvel).max() > 60:
                return (-2.0, None) if keep else -2.0
            h.append(z), up.append(u), late.append(np.abs(d.qvel[:6]).sum()), load.append(np.abs(d.actuator_force[r.ids]))
            good.append([max(0, d.geom_xmat[g][8]) ** 4 * np.exp(-max(0, d.geom_xpos[g][2] - .006) / .04) for g in r.soles])
        if keep and k % 10 == 0:
            F.append(d.qpos.copy())
    h, up, good, late = map(np.array, (h, up, good, late))
    e = 10
    if stage == "kneel":
        s = 3 * up[-e:].clip(-1, 1).mean() + 2 * np.minimum(h[-e:], .37).mean() / .37 + up.max() - .06 * late[-e:].mean()
        ok = up[-e:].min() > .95 and h[-e:].min() > .30
    elif stage == "half":                                          # left foot flat, ahead of the body, right knee still down
        f, c = -d.geom_xpos[r.soles[0]][1], -d.subtree_com[1][1]
        ahead = np.exp(-(max(0, .02 - (f - c)) + max(0, f - c - .10)) / .05)
        s = 2 * up[-e:].clip(0, 1).mean() + 1.0 * up.min() + 3 * (good[-e:, 0] * up[-e:].clip(0, 1)).mean() * (.3 + .7 * ahead) + .5 * good[:, 0].max() + 2.0 * ((h[-e:] - .30) / .18).clip(-1, 1).mean() - .06 * min(late[-e:].mean(), 20)
        ok = up[-e:].min() > .9 and good[-e:, 0].min() > .8 and h[-e:].min() > .44 and late[-e:].mean() < 1
    else:
        rise = ((h - .45) / (STAND - .45)).clip(-.5, 1.03) * up.clip(0, 1) ** 2
        s = 4 * rise[-e:].mean() + 1.0 * rise.max() + .8 * rise.mean() + .8 * (good.max(1) * up.clip(0, 1)).mean() + .8 * good[-e:].min(1).mean() + 1.0 * up[-e:].mean() - .05 * min(late[-e:].mean(), 20)
        ok = h[-e:].min() > .93 * STAND and up[-e:].min() > .96 and good[-e:].min() > .8
    s -= .02 * np.mean(load)
    if keep:
        return s, dict(ok=ok, frames=np.array(F), h=h, up=up, good=good, load=np.array(load), qpos=d.qpos.copy(), qvel=d.qvel.copy(), ctrl=d.ctrl[r.ids].copy())
    return s


def work(a):
    stage, X = a
    return [play(stage, x) for x in X]


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("stage", choices=PLAN), p.add_argument("--minutes", type=float, default=15), p.add_argument("--procs", type=int, default=1)
    p.add_argument("--pop", type=int, default=128), p.add_argument("--seed", type=int, default=0), p.add_argument("--stale", type=int, default=20), p.add_argument("--width", type=float, default=.4)
    a = p.parse_args()
    q, r, rng, t0 = PLAN[a.stage], robot(a.stage), np.random.default_rng(a.seed), time.time()
    n, K = 10 if q["same"] else 20, q["K"]
    one = np.minimum((r.hi - r.lo) / 3, [.15, .25, .8, .8, .4, .4, .9, .9, .7, .5])
    wide = np.r_[np.tile(one if q["same"] else np.r_[one, one], K), np.full(K + 1 if a.stage == "kneel" else K, .4)][: K * n + K]
    base = np.r_[np.tile(r.pose0[:n], K), np.zeros(K)]
    if a.stage == "half":                                          # a half kneel that fits Ronin's joints, found by geometry
        base = np.r_[np.load(HERE / "path_half.npy").ravel(), np.zeros(K)]              # calculated, see path_half.py
    if a.stage == "stand":                                         # calculated poses with the weight over the front foot, see path.py
        base = np.r_[np.load(HERE / "path_stand.npy").ravel(), np.zeros(K)]
    best, mean, tries = -9, None, 0
    pool = mp.Pool(a.procs)
    while time.time() - t0 < a.minutes * 60:
        if mean is None or stale > a.stale:
            soft = 1.0 if a.stage == "kneel" else a.width                 # from an upright pose: start with small movements, or it falls at once
            mean, std, top, stale, tries, it = base + .6 * soft * wide * rng.normal(size=len(wide)) * (tries > 0), wide * soft, -9, 0, tries + 1, 0
        X = mean + std * rng.normal(size=(a.pop, len(wide)))
        X[0] = mean
        s = np.concatenate(pool.map(work, [(a.stage, c) for c in np.array_split(X, a.procs * 4)]))
        o = np.argsort(-s)[:a.pop // 8]
        mean, std, it = .25 * mean + .75 * X[o].mean(0), .25 * std + .75 * X[o].std(0) + .012 * wide, it + 1
        stale, top = (0, s.max()) if s.max() > top + .01 else (stale + 1, top)
        if s.max() > best:
            best, b = s.max(), X[s.argmax()].copy()
            _, i = play(a.stage, b, True)
            np.savez(HERE / f"{a.stage}{'' if a.seed == 0 else a.seed}.npz", x=b, score=best, ok=i["ok"], qpos=i["qpos"], qvel=i["qvel"], ctrl=i["ctrl"])
        if it % 10 == 0:
            print(f"{(time.time()-t0)/60:.1f} min, try {tries}, round {it}: now {s.max():.2f}, best {best:.2f}, torso {i['h'][-1]*100:.0f} cm, upright {i['up'][-1]:.2f}{'  WORKS' if i['ok'] else ''}", flush=True)
