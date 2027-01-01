"""python after_planner.py MODEL.pt PREFIX RUN.npz ...     Planner from lying to hands and feet, then this network alone. 32 tries each with small differences, real torque, 12 s."""
import re, sys, numpy as np, torch, world as W, learn as T
torch.set_num_threads(1); s = torch.load(sys.argv[1], weights_only=False); W.use(s); N = 32; R = []
for f in sys.argv[3:]:
    z = np.load(f); n = f.split("/")[-1][:-4]
    if not z["ok"]: print(n, "did not reach hands and feet"); continue
    e = W.World(N, 2, 3, test=True, pool=16); pi = T.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"]); e.both = False; d = e.datas[0]; r = np.random.default_rng(1)
    q = np.repeat(z["frames"][-1][None], N, 0); q[1:, 7:] += r.normal(0, .01, q[1:, 7:].shape); v, a = z["qvel"][-1], z["plan"][-1][0]
    for i in range(N): e.qpos[i], e.qvel[i], e.tgt[i] = q[i], v, a; d.qpos[:], d.qvel[:], d.ctrl[:] = q[i], v, e.stand; d.ctrl[e.ids] = a; W.mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    e.t[:], e.upfor[:], e.last[:], e.warm[:] = 0, 0, 0, 0; F, hit, first = [], [], np.full(N, np.nan)
    for t in range(int(12 / W.DT)):
        F.append(e.qpos.copy())
        with torch.no_grad(): x = pi(torch.from_numpy(e.obs()[0])).numpy()
        _, i = e.step(x.astype(float)); hit.append(i["hit"]); first = np.where(np.isnan(first) & e.up, (t + 1) * W.DT, first)
    w = e.upfor > 1; R.append((n, w.sum(), np.nanmedian(first[w]) if w.any() else np.nan, np.median(np.array(hit).max(0)[w]) if w.any() else np.nan)); print(n, f"stands {w.sum()} of {N}", f"| standing after {R[-1][2]:.1f} s, highest load on one gripper {R[-1][3]:.0f} N" if w.any() else "", flush=True)
    k = int(np.nonzero(w)[0][0]) if w.any() else 0; A = z["frames"]; tp = (np.arange(len(z["qpos"]))[:, None] * .05 + np.array([0, .02, .04])).ravel()[:len(A)]; tn = np.arange(0, tp[-1], .02); B = np.array(F)[:, k]; tb = np.arange(len(B)) * W.DT
    def smooth(X, t0, t1):
        X = X.copy()
        for j in range(1, len(X)):
            if X[j, 3:7] @ X[j - 1, 3:7] < 0: X[j, 3:7] *= -1
        return np.stack([np.interp(t1, t0, X[:, j]) for j in range(X.shape[1])], 1)
    np.savez(sys.argv[2] + n + ".npz", frames=np.vstack([smooth(A, tp, tn), smooth(B, tb, np.arange(0, tb[-1], .02))]), change=len(tn), share=w.mean(), won=w.any())
W_ = np.array([x[1] for x in R]); ev = np.array([int(re.findall(r"_(\d+)$", x[0])[0]) % 2 == 0 for x in R]); print(f"ALL: {len(R)} positions, at least 30 of 32: {(W_ >= 30).sum()}, never: {(W_ == 0).sum()}, average {100*W_.mean()/N:.0f} % | drops never used in training ({ev.sum()}): average {100*W_[ev].mean()/N:.0f} %")
