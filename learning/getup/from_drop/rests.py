"""python rests.py [MINUTES]     Half-high poses in which the robot rests by itself (crouching, kneeling, on its hands ...): random poses let go just above the floor, servos hold, 1.6 s of physics. Kept if at rest with the torso 20 to 52 cm high. No planner, no recording."""
import sys, time, numpy as np, mujoco, world as W
M = 60 * float(sys.argv[1]) if len(sys.argv) > 1 else 900; e = W.World(64, 2, 31, both=False, test=True, pool=40); m, d, r = e.m, e.datas[0], e.rng; n = 256; models = [m] * n; K = {k: [] for k in "qvah"}; tried, t0 = 0, time.time()
while time.time() - t0 < M:
    x, c, A = np.zeros((n, e.ns)), np.repeat(e.stand[None], n, 0), []
    for i in range(n):
        q, v, a = e.let_go()
        if r.random() < .6:                                                                 # both sides alike, sometimes with a small difference: rests more often
            L = a[:10].copy(); a = np.concatenate([L, (L * W.SIGN)[W.SWAP]]) + r.random() * .3 * r.normal(size=20); a = np.clip(a, e.lo, e.hi)
            for j, k in enumerate(e.ids):
                if m.actuator_trntype[k] == mujoco.mjtTrn.mjTRN_JOINT: q[m.jnt_qposadr[m.actuator_trnid[k, 0]]] = a[j]
            lean = r.uniform(-.5, 1.6); q[3:7] = [np.cos(lean / 2), np.sin(lean / 2), 0, 0]
            d.qpos[:], d.qvel[:] = q, 0; mujoco.mj_forward(m, d); q[2] -= e.lowest(d) - .005
        x[i, 1:1 + e.nq] = q; c[i, e.ids] = a; A.append(a)
    st, se = e.roll.rollout(models, e.datas, x, np.repeat(c[:, None], int(1.6 / m.opt.timestep), 1)); tried += n; z, s = np.nan_to_num(st[:, -1]), np.nan_to_num(se[:, -1]); q, v, h = z[:, 1:1 + e.nq], z[:, 1 + e.nq:1 + e.nq + e.nv], s[:, e.i_h]
    ok = (h > .20) & (h < .52) & (np.abs(v).max(1) < .6) & (np.abs(se[:, -150:, e.i_h] - h[:, None]).max(1) < .01)
    for i in np.nonzero(ok)[0]: K["q"].append(q[i].copy()); K["v"].append(v[i].copy()); K["a"].append(A[i]); K["h"].append(h[i])
K = {k: np.array(v) for k, v in K.items()}; g = W.grav(K["q"])[:, 2]; np.savez_compressed(W.HERE / "rests.npz", **K)
print(f"{len(K['h'])} of {tried} random poses come to rest half-high"); H = np.arange(.20, .54, .04)
for a, b in zip(H[:-1], H[1:]): u = (K["h"] >= a) & (K["h"] < b); print(f"{100*a:.0f}-{100*b:.0f} cm: {u.sum():5d}   upright, median {np.median(g[u]) if u.any() else np.nan:.2f}   joint difference {K['q'][u][:, 7:].std(0).mean() if u.any() else 0:.2f} rad")
