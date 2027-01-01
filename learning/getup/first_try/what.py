"""What is missing between kneeling and standing? what.py NAME TORQUE HIP ANKLE SEED (degrees)"""
import sys, numpy as np, mujoco, mpc, env as G
name, tq, hip, ank, seed = sys.argv[1], *map(float, sys.argv[2:6])
pl = mpc.Planner(threads=1, samples=110, horizon=1.0, seed=int(seed)).prepare(); m = pl.m
m.actuator_forcerange[:] *= tq
for s, sg in (("left", 1), ("right", -1)):
    j = m.joint(s + "_hip_pitch").id; m.jnt_range[j] = np.sort(np.radians([-hip, 30]) * sg)
    j = m.joint(s + "_ankle_pitch").id; m.jnt_range[j] = np.sort(np.radians([-ank, 25]) * sg)
pl.lo[2], pl.hi[12] = -np.radians(hip), np.radians(hip); pl.lo[[4, 5, 14, 15]], pl.hi[[4, 5, 14, 15]] = -1.3, 1.3
ok, T, F, A = pl.run(*mpc.start(pl, "kneel"), seconds=8)
h = np.array([f[2] for f in F]); print(f"{name:28s} seed {int(seed)}: {'STANDS after %.1f s' % T if ok else 'does not stand'}", flush=True)
if ok: np.savez(f"/tmp/what_{name.replace(' ','_')}_{int(seed)}.npz", frames=F, qpos=[a[0] for a in A], qvel=[a[1] for a in A], plan=[a[2] for a in A])
