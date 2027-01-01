"""Takes a movement that needs strong servos and looks for the same with weaker ones, step by step. lower.py SOLUTION.npz SEED TORQUES..."""
import sys, numpy as np, mpc, env as G
f, seed = sys.argv[1], int(sys.argv[2]); cur = np.load(f); base = None
for tq in map(float, sys.argv[3:]):
    for t in range(6):
        pl = mpc.Planner(threads=1, samples=120, horizon=1.0, seed=seed * 100 + t).prepare(); pl.m.actuator_forcerange[:] *= tq
        guide = np.array(cur["plan"]); Q = np.array(cur["qpos"]); w = np.r_[np.ones(4) * 3, np.ones(Q.shape[1] - 7)]
        def library(q, pl=pl, guide=guide, Q=Q, w=w):                       # what the stronger robot did in the most similar poses, and a little later
            k = (((Q[:, 3:] - q[3:]) * w) ** 2).sum(1) + 40 * (Q[:, 2] - q[2]) ** 2
            o = np.argsort(k)[:6]; return guide[np.r_[o, np.minimum(o + 1, len(Q) - 1), np.minimum(o + 2, len(Q) - 1)]]
        pl.library = library
        ok, T, F, A = pl.run(*mpc.start(pl, "kneel"), seconds=8)
        print(f"torque x{tq:g}, try {t+1}: {'STANDS after %.1f s' % T if ok else 'no'}", flush=True)
        if ok:
            cur = dict(plan=[a[2] for a in A], qpos=[a[0] for a in A], qvel=[a[1] for a in A]); np.savez(f"/tmp/low_{tq:g}_{seed}.npz", frames=F, **cur); break
    else:
        break
