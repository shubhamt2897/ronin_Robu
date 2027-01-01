"""python replay.py MODEL.pt ...  Starts at the first moment of recorded tries: (a) recorded outputs played back, (b) the network itself. Does the translation work, and where does the network drift off?"""
import sys, numpy as np, torch, world as W, learn as T
torch.set_num_threads(2); z = np.load("whole.npz"); x, y, g = z["x"], z["y"], z["group"]; J = 104 + 90; n = len(x) // J; X, Y = x.reshape(n, J, -1), y.reshape(n, J, -1); G = g.reshape(n, J)[:, 0]
L = np.load("whole_ladder.npz"); r = np.random.default_rng(0); pick = r.choice(n, 128, replace=False)
# the start state is not in whole.npz as qpos: found again in the ladder by the joint angles
A = L["before"] > L["before"].max() - .01; q, v, a = L["q"][A], L["v"][A], L["a"][A]
w = W.World(128, 2, 3, test=True, pool=16); w.both = False; names = [w.m.actuator_trnid[k, 0] for k in w.ids]
adr = [w.m.jnt_qposadr[j] if w.m.actuator_trntype[k] == W.mujoco.mjtTrn.mjTRN_JOINT else -1 for k, j in zip(w.ids, names)]; use = [i for i, k in enumerate(adr) if k >= 0]
ja = X[pick, 0, 6:26] + w.st; D = ((q[None][:, :, [adr[i] for i in use]] - ja[:, None][:, :, use]) ** 2).sum(-1); k = D.argmin(1); good = D.min(1) < 1e-4; print("found again", good.sum())
def start():
    d = w.datas[0]
    for i in range(128): w.qpos[i], w.qvel[i], w.tgt[i] = q[k[i]], v[k[i]], a[k[i]]; d.qpos[:], d.qvel[:], d.ctrl[:] = q[k[i]], v[k[i]], w.stand; d.ctrl[w.ids] = a[k[i]]; W.mujoco.mj_forward(w.m, d); w.sens[i] = d.sensordata
    w.t[:], w.upfor[:], w.warm[:] = 0, 0, 0; w.last = Y[pick, 0].astype(float).copy()
for vm in (3.0, 4.5, 9.0):
    W.VMAX = vm; start(); E = []
    for t in range(J):
        o = w.obs()[0]; E.append(np.abs(o[good, 6:26] - X[pick, t, 6:26][good]).mean()); w.step(Y[pick, t].astype(float))
    print(f"played back, speed limit {vm}: {100*(w.upfor[good]>1).mean():.0f} % stand; joint drift after 1,2,3,4 s:", [round(float(E[i]), 3) for i in (25, 50, 75, 100)])
for f in sys.argv[1:]:
    s = torch.load(f, weights_only=False); p = T.Net(86, 20); p.load_state_dict(s["pi"])
    for vm in (3.0, 9.0):
        W.VMAX = vm; start(); E = []
        for t in range(J + 60):
            o = w.obs()[0]
            if t < J: E.append(np.abs(o[good, 6:26] - X[pick, t, 6:26][good]).mean())
            with torch.no_grad(): w.step(p(torch.from_numpy(o)).numpy().astype(float))
        print(f, f"limit {vm}: {100*(w.upfor[good]>1).mean():.0f} % stand; drift:", [round(float(E[i]), 3) for i in (12, 25, 50, 75, 100)])
