"""python points.py FILM.npz     What do lying, sitting, crouching and standing earn? (no pull, servos hold the pose for 0.2 s)"""
import sys, importlib.util, numpy as np, mujoco, world as W
sp = importlib.util.spec_from_file_location("old", "runs/old_code/world_D10.py"); O = importlib.util.module_from_spec(sp); O.__file__ = W.__file__; sp.loader.exec_module(O)
z = np.load(sys.argv[1]); F5, w5, F7, w7 = z["f5"], z["w5"], z["f7"], z["w7"]
for name, X in (("before", O), ("now", W)):
    e = X.World(64, 2, 1, both=False, test=True, pool=100); d = e.datas[0]; ht = lambda q: np.array([e.height(x) for x in q])
    fail = F5[~w5][:, -1]; h, u = ht(fail), W.grav(fail)[:, 2]; S = {"lying": F5[:64, 0], "sitting": fail[(h > .18) & (h < .25) & (u > .9)][:64]}; C = []
    for f in F7[w7]:
        k = ht(f); g = np.nonzero((k > .33) & (k < .43))[0]
        if len(g): C.append(f[g[0]])
    S["on the way, 33-43 cm"] = np.array(C)[:64]; S["standing"] = np.repeat(e.q_stand[None], 64, 0)
    for n, q in S.items():
        k = len(q)
        for i in range(64): d.qpos[:], d.qvel[:], d.ctrl[:] = q[i % k], 0, e.stand; mujoco.mj_forward(e.m, d); a = d.sensordata[e.i_a].copy(); d.ctrl[e.ids] = a; mujoco.mj_forward(e.m, d); e.qpos[i], e.qvel[i], e.tgt[i], e.sens[i], e.last[i], e.pull[i] = q[i % k], 0, a, d.sensordata, 0, 0
        for _ in range(3): a = e.tgt.copy(); t = (a - e.st) / X.REACH; L_, R_ = t[:, :10], (t[:, 10:] * X.SIGN)[:, X.SWAP]; r, i = e.step(np.c_[(L_ + R_) / 2, (L_ - R_) / 2])
        T = {k: round(float(np.median(v)), 2) for k, v in i["terms"].items() if k in ("upright", "high", "feet", "pose", "stand")}
        print(f"{name:7s}{n:22s} {len(q):3d} poses | points {np.median(r):.2f} |", T, "| share of the weight on the feet" + (f" {np.median(e.on):.2f}" if hasattr(e, "on") else " -"), flush=True)
