"""Searches for a movement that rolls Ronin from its back onto its front. Left and right side move differently.

    python roll.py --minutes 15
"""
import argparse, multiprocessing as mp, time
import mujoco, numpy as np
import env as G, search as S

K, NJ, T = 4, 20, 4.5


def play(r, x, keep=False):
    m, d = r.m, r.d
    lo, hi = np.r_[r.lo, np.minimum(r.lo[S.SWAP] * S.SIGN, r.hi[S.SWAP] * S.SIGN)], np.r_[r.hi, np.maximum(r.lo[S.SWAP] * S.SIGN, r.hi[S.SWAP] * S.SIGN)]
    stand = r.stand[r.ids]
    P = np.vstack([stand, np.clip(x[:K * NJ].reshape(K, NJ), lo, hi), stand])
    dt = np.clip(np.exp(x[K * NJ:]) * 0.5, 0.15, 1.2)
    t = np.r_[0, np.cumsum(dt)]
    t = t * min(1, (T - 1.0) / t[-1])
    mujoco.mj_resetData(m, d)
    d.qpos[:], d.qvel[:] = r.start
    d.ctrl[:] = r.stand
    F, face, late = [], [], []
    for k in range(int(T / m.opt.timestep)):
        if k % 5 == 0:
            d.ctrl[r.ids] = [np.interp(k * m.opt.timestep, t, P[:, j]) for j in range(NJ)]
        mujoco.mj_step(m, d)
        if k % 25 == 0:
            if not np.isfinite(d.qpos[0]) or abs(d.qvel).max() > 60:
                return (-2.0, None) if keep else -2.0
            face.append(d.xmat[r.pelvis][7])                       # -1: the back (+y) points down, 1: it points up, so face down
            late.append(np.abs(d.qvel[:6]).sum())
        if keep and k % 10 == 0:
            F.append(d.qpos.copy())
    face = np.array(face)
    s = 2 * face[-10:].mean() + face.max() + 0.5 * face.mean() - 0.05 * np.mean(late[-10:])
    return (s, dict(ok=face[-10:].min() > 0.9, frames=np.array(F), face=face, end=(d.qpos.copy(), d.qvel.copy()))) if keep else s


def work(xs):
    return [play(S.robot("back", 1.0), x) for x in xs]


if __name__ == "__main__":
    p = argparse.ArgumentParser(); p.add_argument("--minutes", type=float, default=15); p.add_argument("--procs", type=int, default=1); p.add_argument("--seed", type=int, default=0); a = p.parse_args()
    rng, r, pool, t0, best = np.random.default_rng(a.seed), S.robot("back", 1.0), mp.Pool(a.procs), time.time(), -9
    one = np.minimum((r.hi - r.lo) / 3, [.2, .2, .8, .8, .4, .4, 1.0, 1.0, .8, .4]); wide = np.r_[np.tile(np.r_[one, one], K), np.full(K + 1, .4)]
    mean = None; tries = 0
    while time.time() - t0 < a.minutes * 60:
        if mean is None or stale > 15:
            mean, std, top, stale, tries = np.r_[np.tile(r.stand[r.ids], K), np.zeros(K + 1)] + 0.7 * wide * rng.normal(size=len(wide)), wide.copy(), -9, 0, tries + 1
        X = mean + std * rng.normal(size=(128, len(wide))); s = np.concatenate(pool.map(work, np.array_split(X, a.procs * 4))); o = np.argsort(-s)[:16]
        mean, std = .3 * mean + .7 * X[o].mean(0), .3 * std + .7 * X[o].std(0) + .02 * wide
        stale, top = (0, s.max()) if s.max() > top + .01 else (stale + 1, top)
        if s.max() > best:
            best = s.max(); q, i = play(r, X[s.argmax()], True); np.savez(f"roll_{a.seed}.npz", x=X[s.argmax()], score=best, ok=i["ok"])
            print(f"{(time.time()-t0)/60:.1f} min, try {tries}: {best:.2f}, faces down {i['face'][-1]:.2f}{'  ROLLED OVER' if i['ok'] else ''}", flush=True)
            if best > 3.2: break
