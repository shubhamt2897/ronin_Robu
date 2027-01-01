"""python ladder3.py RUN.npz ...     Adds places to start from on the way from lying to hands and feet (planner runs, odd drops only) below those in ladder.npz."""
import re, sys, numpy as np, world as W
z = np.load(W.HERE / "ladder.npz"); D = {k: [z[k]] for k in z.files}; e = W.World(4, 1, 0, pool=16); d = e.datas[0]; n = 0
for f in sys.argv[1:]:
    if int(re.findall(r"_(\d+)\.npz", f)[0]) % 2 == 0: continue
    r = np.load(f)
    if not r["ok"]: continue
    T = len(r["qpos"]); h = []
    for q in r["qpos"]: d.qpos[:] = q; W.mujoco.mj_forward(e.m, d); h.append(d.sensordata[e.i_h])
    q = r["qpos"].copy(); q[:, :2] = 0; D["q"].append(q); D["v"].append(r["qvel"]); D["a"].append(r["plan"][:, 0]); D["before"].append(11. + (T - np.arange(T)) * .05); D["h"].append(np.array(h)); n += 1
D = {k: np.concatenate(v) for k, v in D.items()}; np.savez(W.HERE / "ladder.npz", **D); b = D["before"].astype(int); print(n, "runs added;", {x: (round(float(np.median(D["h"][b == x])), 2), int((b == x).sum())) for x in range(0, b.max() + 1, 2)})
