"""python ladder4.py OLD.pt RUN.npz ...     Adds states in which the old model really is after a planner run (odd drops only), also those from which it would fall later -> ladder.npz"""
import re, sys, importlib.util, numpy as np, torch, world as W, task
torch.set_num_threads(1); so = torch.load(sys.argv[1], weights_only=False); N = 48; e = task.GetUp(N, 2, 1.0, 5)
sp = importlib.util.spec_from_file_location("imitate_old", W.HERE.parent / "imitation" / "training" / "imitate.py"); M = importlib.util.module_from_spec(sp); sp.loader.exec_module(M); po = M.Net(e.obs()[0].shape[1], 20); po.load_state_dict(so["pi"])
z0 = np.load(W.HERE / "ladder.npz"); D = {k: [z0[k]] for k in z0.files}; c = 0
for f in sys.argv[2:]:
    z = np.load(f)
    if not z["ok"] or int(re.findall(r"_(\d+)\.npz", f)[0]) % 2 == 0: continue
    r = np.random.default_rng(c); e.eval_start = e.T_ARR; e.reset(np.arange(N)); q = np.repeat(z["frames"][-1][None], N, 0); q[1:, 7:] += r.normal(0, .02, q[1:, 7:].shape); d = e.datas[0]
    for i in range(N): e.qpos[i], e.qvel[i] = q[i], z["qvel"][-1]; d.qpos[:], d.qvel[:], d.ctrl[:] = q[i], z["qvel"][-1], e.stand; W.mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    e.age[:] = -1.; al = np.ones(N, bool); nz = r.choice([0, .05, .1], size=(N, 1)); t = 0
    while e.ph.max() < 16:
        with torch.no_grad(): a = po(torch.from_numpy(e.obs()[0])).numpy()
        _, i = e.step((a + nz * r.normal(size=a.shape)).astype(float)); al &= ~i["done"]; t += 1; ph = e.ph.max()
        if t % 8 == 0 and ph > 8.2:
            tg = e.rC[e.k()] + task.SCALE * e.low
            for k in np.nonzero(al)[0]:
                x = e.qpos[k].copy(); x[:2] = 0; D["q"].append(x[None]); D["v"].append(e.qvel[k][None].copy()); D["a"].append(tg[k][None]); D["before"].append(np.array([21.3 - ph])); D["h"].append(np.array([e.sens[k, e.i_h]])); c += 1
D = {k: np.concatenate(v) for k, v in D.items()}; np.savez(W.HERE / "ladder.npz", **D); b = (D["before"] / W.STEP).astype(int); print(c, "states added;", {x * W.STEP: (round(float(np.median(D["h"][b == x])), 2), int((b == x).sum())) for x in range(0, 30, 2)})
