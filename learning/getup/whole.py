"""Whole movement with the planner. whole.py START TORQUE SEED OUT.npz"""
import sys, numpy as np, mpc
how, tq, seed, out = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
pl = mpc.Planner(threads=1, samples=110, horizon=1.0, seed=seed).prepare(); s = mpc.start(pl, how, seed); pl.m.actuator_forcerange[:] *= tq
ok, T, F, A = pl.run(*s, seconds=12); print(f"{how} torque x{tq:g} seed {seed}: {'STANDS after %.1f s' % T if ok else 'does not stand'}, highest torso {max(f[2] for f in F):.2f}", flush=True)
np.savez(out, frames=F, ok=ok, qpos=np.array([a[0] for a in A]), qvel=np.array([a[1] for a in A]), plan=np.array([a[2] for a in A]))
