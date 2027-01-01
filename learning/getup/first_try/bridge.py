"""From which resting poses between the floor and the half kneel can the planner stand up? Usage: bridge.py SEED MINUTES"""
import sys, time, pickle
import mujoco, numpy as np
import env as G, search as S, mpc
seed, minutes = int(sys.argv[1]), float(sys.argv[2])
pl = mpc.Planner(threads=1, samples=80, horizon=1.0, seed=seed).prepare(); m, d, g = pl.m, pl.d, np.random.default_rng(seed + 100)
hk, kn = np.load(G.HERE / "halfkneel.npz"), np.load(G.HERE / "kneel.npz"); t0, out = time.time(), []
while time.time() - t0 < minutes * 60:
    mujoco.mj_resetData(m, d); d.qpos[:], d.qvel[:] = hk["qpos"], 0; d.ctrl[:] = pl.stand; a = hk["ctrl"]
    goal = a + g.uniform(0, 1) * (kn["ctrl"] - a) * (g.random(20) < .7) + g.normal(size=20) * pl.sig * g.uniform(.1, 1.0); goal = goal.clip(pl.lo, pl.hi); T = g.uniform(.4, 1.5)
    for k in range(int((T + 1.3) / m.opt.timestep)):
        d.ctrl[pl.ids] = a + (goal - a) * min(1, k * m.opt.timestep / T); mujoco.mj_step(m, d)
    h, u = d.sensordata[pl.a["torso"]][2], d.sensordata[pl.a["up"]][2]
    if abs(d.qvel).max() > .5 or not .15 < h < .5: continue
    q, v = d.qpos.copy(), d.qvel.copy(); con = sorted({m.geom(max(c.geom1, c.geom2)).name for c in d.contact[:d.ncon] if min(c.geom1, c.geom2) <= 1})
    pl.plan = np.repeat(goal[None], pl.K, 0); ok, T_, F, A = pl.run(q, v, seconds=6)
    out.append(dict(q=q, v=v, h=h, u=u, ok=ok, T=T_, con=con, ctrl=goal, F=F if ok else None, A=A if ok else None)); print(f"torso {h*100:.0f} cm upright {u:.2f} {'STANDS %.1f s' % T_ if ok else 'no'} | on the floor: {', '.join(con)}", flush=True)
    pickle.dump(out, open(f"/tmp/bridge{seed}.pkl", "wb"))
