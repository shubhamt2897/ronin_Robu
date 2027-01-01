"""python steps.py MODEL.pt ...     From how far before standing does it get up? No random tries, no pull, real torque."""
import sys, numpy as np, torch, mujoco, world as W, learn as T
torch.set_num_threads(1); z = np.load(W.HERE / "ladder.npz"); b = z["before"].astype(int); B = [x for x in range(16) if (b == x).sum() >= 20]; n = 32
r = np.random.default_rng(1); K = np.concatenate([r.choice(np.nonzero(b == x)[0], n) for x in B]); N = len(K)
for f in sys.argv[1:]:
    s = torch.load(f, weights_only=False); W.use(s); e = W.World(N, 2, 9, test=True, pool=16); pi = T.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"]); e.both = s["both"]; d = e.datas[0]
    for i, k in enumerate(K):
        v = z["v"][k] if "v" in z.files else 0; e.qpos[i], e.qvel[i], e.tgt[i] = z["q"][k], v, z["a"][k]; d.qpos[:], d.qvel[:], d.ctrl[:] = z["q"][k], v, e.stand; d.ctrl[e.ids] = z["a"][k]; mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    e.t[:], e.upfor[:], e.last[:], e.warm[:] = 0, 0, 0, 0; H, S = [], []
    for t in range(int(W.SECONDS / W.DT)):
        with torch.no_grad(): a = pi(torch.from_numpy(e.obs()[0])).numpy()
        _, i = e.step(a.astype(float)); H.append(i["hit"]); S.append(i["fast"])
    w = i["won"].reshape(len(B), n).mean(1); print(f.split("/")[-2] + "/" + f.split("/")[-1], f"{s['total']/1e6:.1f} M | stands up, by seconds before standing:", " ".join(f"{x}s:{100*y:.0f}%" for x, y in zip(B, w)), "| sum %.2f" % w.sum(), "| successful tries, median of the highest: gripper %.0f N, servo speed %.1f rad/s" % ((np.median(np.array(H).max(0)[i["won"]]), np.median(np.array(S).max(0)[i["won"]])) if i["won"].any() else (0, 0)), flush=True)
