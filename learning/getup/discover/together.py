"""python together.py OLD.pt NEW.pt PREFIX SWITCH RUN.npz ...     Lying to standing: planner to hands and feet, old model for the foot step until its clock shows SWITCH, then the new network. 32 tries each, real torque."""
import re, sys, importlib.util, numpy as np, torch, world as W, learn as T, task
torch.set_num_threads(1); so, sn = (torch.load(f, weights_only=False) for f in sys.argv[1:3]); W.use(sn); SW = float(sys.argv[4]); N = 32
sp = importlib.util.spec_from_file_location("imitate_old", W.HERE.parent / "imitation" / "training" / "imitate.py"); M = importlib.util.module_from_spec(sp); sp.loader.exec_module(M); R = []
e = task.GetUp(N, 2, 1.0, 3); po = M.Net(e.obs()[0].shape[1], 20); po.load_state_dict(so["pi"]); w = W.World(N, 2, 3, test=True, pool=16); w.both = False; pn = T.Net(w.obs()[0].shape[1], 20); pn.load_state_dict(sn["pi"])
for f in sys.argv[5:]:
    z = np.load(f); n = f.split("/")[-1][:-4]
    if not z["ok"]: continue
    r = np.random.default_rng(1); e.eval_start = e.T_ARR; e.reset(np.arange(N)); q = np.repeat(z["frames"][-1][None], N, 0); q[1:, 7:] += r.normal(0, .01, q[1:, 7:].shape); d = e.datas[0]
    for i in range(N): e.qpos[i], e.qvel[i] = q[i], z["qvel"][-1]; d.qpos[:], d.qvel[:], d.ctrl[:] = q[i], z["qvel"][-1], e.stand; W.mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    put_back, e.reset = e.reset, lambda ids: None                         # nobody is put back when he leaves the example
    e.age[:] = -1.; al = np.ones(N, bool); F, tg, hit, fast = [], None, [], []
    while e.ph.max() < SW:
        F.append(e.qpos.copy())
        with torch.no_grad(): a = po(torch.from_numpy(e.obs()[0])).numpy()
        keep = e.qpos.copy(); _, i = e.step(a.astype(float)); al &= ~i["done"]; tg = e.rC[e.k()] + task.SCALE * e.low; hit.append(i["hit"])
    e.reset = put_back; na = len(F); s0 = e.sens[:, [0]]; d = w.datas[0]
    for i in range(N): w.qpos[i], w.qvel[i], w.tgt[i] = e.qpos[i], e.qvel[i], tg[i]; d.qpos[:], d.qvel[:], d.ctrl[:] = e.qpos[i], e.qvel[i], w.stand; d.ctrl[w.ids] = tg[i]; W.mujoco.mj_forward(w.m, d); w.sens[i] = d.sensordata
    w.t[:], w.upfor[:], w.last[:], w.warm[:] = 0, 0, 0, 0; first = np.full(N, np.nan)
    for t in range(int(6 / W.DT)):
        F += [w.qpos.copy()] * 1
        with torch.no_grad(): x = pn(torch.from_numpy(w.obs()[0])).numpy()
        _, i = w.step(x.astype(float)); hit.append(i["hit"]); first = np.where(np.isnan(first) & w.up, (t + 1) * W.DT, first)
    ok = w.upfor > 1; R.append((n, ok.sum(), al.sum(), np.nanmedian(first[ok]) if ok.any() else np.nan, np.median(np.array(hit).max(0)[ok]) if ok.any() else np.nan))
    if sys.argv[3] != "-":
        k = int(np.nonzero(ok)[0][0]) if ok.any() else 0; A = z["frames"]; tp = (np.arange(len(z["qpos"]))[:, None] * .05 + np.array([0, .02, .04])).ravel()[:len(A)]; B = np.array([x[k] for x in F[:na]]); C = np.array([x[k] for x in F[na:]])
        def sm(X, t0):
            X = X.copy(); t1 = np.arange(0, t0[-1], .02)
            for j in range(1, len(X)):
                if X[j, 3:7] @ X[j - 1, 3:7] < 0: X[j, 3:7] *= -1
            return np.stack([np.interp(t1, t0, X[:, j]) for j in range(X.shape[1])], 1)
        P, C = sm(A, tp), sm(C, np.arange(len(C)) * W.DT)[:int(50 * ((first[k] if ok.any() else 3) + 2))]; np.savez(sys.argv[3] + n + ".npz", frames=np.vstack([P, B, C]), change=len(P), change2=len(P) + len(B), share=ok.mean(), won=ok.any())
W_ = np.array([x[1] for x in R]); ev = np.array([int(re.findall(r"_(\d+)$", x[0])[0]) % 2 == 0 for x in R])
print(f"switch at {SW}: {len(R)} positions, at least 30 of 32: {(W_ >= 30).sum()}, never: {(W_ == 0).sum()}, average {100*W_.mean()/N:.0f} % (never trained on: {100*W_[ev].mean()/N:.0f} % of {ev.sum()}) | left the example with the old model {100*(1-np.mean([x[2] for x in R])/N):.0f} % | new network stands after {np.nanmedian([x[3] for x in R]):.1f} s, highest gripper load {np.nanmedian([x[4] for x in R]):.0f} N")
print("   " + ", ".join(f"{x[0][3:]}:{x[1]}" for x in R), flush=True)
