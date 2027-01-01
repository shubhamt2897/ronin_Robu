"""python lower.py [MINUTES]     From standing the robot lowers itself slowly towards the resting poses of rests.py; the calm moments on the way are kept. Writes steps.npz = resting poses + these."""
import sys, time, numpy as np, mujoco, world as W
M = 60 * float(sys.argv[1]) if len(sys.argv) > 1 else 300; e = W.World(64, 2, 32, both=False, test=True, pool=40); m, r = e.m, e.rng; n = 256; z = np.load(W.HERE / "rests.npz"); K = {k: [] for k in "qvah"}; t0, tried = time.time(), 0; dt = m.opt.timestep; S = int(4.0 / dt)
while time.time() - t0 < M:
    j = r.integers(len(z["h"]), size=n); goal = z["a"][j]; T = r.uniform(1.2, 3.8, n); x = np.zeros((n, e.ns)); x[:, 1:1 + e.nq] = e.q_stand; f = np.clip(np.arange(S)[None] * dt / T[:, None], 0, 1); lag = r.uniform(.5, 2, (n, 20)); tried += n
    A = e.st + (goal - e.st)[:, None] * f[..., None] ** lag[:, None]; c = np.repeat(np.repeat(e.stand[None, None], n, 0), S, 1); c[:, :, e.ids] = A
    st, se = e.roll.rollout([m] * n, e.datas, x, c); st, se = np.nan_to_num(st), np.nan_to_num(se)
    for i in range(n):
        h = se[i, :, e.i_h]; down = np.gradient(h, dt); k = np.nonzero((h > .30) & (h < .53) & (np.abs(down) < .18) & (np.abs(st[i, :, 1 + e.nq:1 + e.nq + 6]).max(1) < .9))[0]
        for b in np.unique((h[k] / .02).astype(int)):
            u = r.choice(k[(h[k] / .02).astype(int) == b]); K["q"].append(st[i, u, 1:1 + e.nq].copy()); K["v"].append(st[i, u, 1 + e.nq:1 + e.nq + e.nv].copy()); K["a"].append(A[i, u].copy()); K["h"].append(h[u])
K = {k: np.concatenate([np.array(v), z[k]]) for k, v in K.items()}; np.savez_compressed(W.HERE / "steps.npz", **K); H = np.arange(.20, .54, .04); g = W.grav(K["q"])[:, 2]
print(f"{tried} times lowered"); print(" ".join(f"{100*a:.0f}-{100*b:.0f} cm: {((K['h']>=a)&(K['h']<b)).sum()} |" for a, b in zip(H[:-1], H[1:])), "upright, median", np.round([np.median(g[(K['h'] >= a) & (K['h'] < b)]) for a, b in zip(H[:-1], H[1:])], 2))
