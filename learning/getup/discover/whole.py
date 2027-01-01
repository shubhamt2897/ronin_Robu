"""python whole.py OLD.pt NEW.pt SWITCH RUN.npz ...     Hands and feet -> standing from many drops: the old model makes the foot step, NEW stands up. Saves
   whole.npz         every moment of the tries that worked: what the new network would feel and which output leads there (teach.py, learn.py --hint)
   whole_ladder.npz  places to start from, also from tries that fell later"""
import sys, importlib.util, numpy as np, torch, world as W, learn as T, task
torch.set_num_threads(1); so, sn = (torch.load(f, weights_only=False) for f in sys.argv[1:3]); W.use(sn); SW = float(sys.argv[3]); N = 64
sp = importlib.util.spec_from_file_location("imitate_old", W.HERE.parent / "imitation" / "training" / "imitate.py"); M = importlib.util.module_from_spec(sp); sp.loader.exec_module(M)
e = task.GetUp(N, 2, 1.0, 3); po = M.Net(e.obs()[0].shape[1], 20); po.load_state_dict(so["pi"]); w = W.World(N, 2, 3, test=True, pool=16); w.both = False; pn = T.Net(w.obs()[0].shape[1], 20); pn.load_state_dict(sn["pi"])
def unsides(p): L, R = p[..., :10], p[..., 10:]; R = (R * W.SIGN)[..., W.SWAP]; return np.concatenate([(L + R) / 2, (L - R) / 2], -1)
def new(a): return unsides((np.clip(w.st + W.REACH * W.sides(a), w.lo, w.hi) - w.st) / W.REACH)          # NEW was trained with tighter limits: the same pose, written for the wider ones
def feel(q, v, s, tg, last): return np.hstack([W.grav(q), v[:, 3:6] * .3, s[:, w.i_a] - w.st, s[:, w.i_v] * .1, tg - s[:, w.i_a], last * .5])
wlo, whi = w.lo.copy(), w.hi.copy(); wlo[[4, 5, 14, 15]], whi[[4, 5, 14, 15]] = -1.4, 1.4
X, Y, G, L, tot = [], [], [], {k: [] for k in "qvah"} | {"before": []}, []
for g, f in enumerate(sys.argv[4:]):
    z = np.load(f); r = np.random.default_rng(g)
    if not z["ok"]: continue
    e.eval_start = e.T_ARR; e.reset(np.arange(N)); q = np.repeat(z["frames"][-1][None], N, 0); q[1:, 7:] += r.normal(0, .02, q[1:, 7:].shape); d = e.datas[0]
    for i in range(N): e.qpos[i], e.qvel[i] = q[i], z["qvel"][-1]; d.qpos[:], d.qvel[:], d.ctrl[:] = q[i], z["qvel"][-1], e.stand; W.mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    put_back, e.reset = e.reset, lambda ids: None
    e.age[:] = -1.; al = np.ones(N, bool); nz = r.choice([0, .05, .1], size=(N, 1)); tg = e.sens[:, e.i_a].copy(); O, t = [], 0
    while e.ph.max() < SW or t % 2:
        if t % 2 == 0: O.append((e.qpos.copy(), e.qvel.copy(), e.sens.copy(), tg.copy(), al.copy(), e.ph.max()))
        with torch.no_grad(): a = po(torch.from_numpy(e.obs()[0])).numpy()
        _, i = e.step((a + nz * r.normal(size=a.shape)).astype(float)); al &= ~i["done"]; tg = e.rC[e.k()] + task.SCALE * e.low; t += 1
    e.reset = put_back; na = len(O); C = [x[3] for x in O[1:]] + [tg.copy()]; x, last = [], np.zeros((N, 20))
    for j in range(na):                                                                     # the output that moves the servo targets to where the old model had them one decision later
        want = O[j][3] + (C[j] - O[j][3]) / W.SOFT; act = unsides((np.clip(want, wlo, whi) - w.st) / W.REACH).clip(-2.8, 2.8); last = act if j == 0 else last
        x.append((feel(*O[j][:4], last), act)); last = act
        if j % 4 == 0:
            for k in np.nonzero(O[j][4])[0][::2]: q0 = O[j][0][k].copy(); q0[:2] = 0; L["q"].append(q0); L["v"].append(O[j][1][k].copy()); L["a"].append(O[j][3][k].copy()); L["h"].append(O[j][2][k, e.i_h]); L["before"].append(21.3 - O[j][5])
    d = w.datas[0]
    for i in range(N): w.qpos[i], w.qvel[i], w.tgt[i] = e.qpos[i], e.qvel[i], tg[i]; d.qpos[:], d.qvel[:], d.ctrl[:] = e.qpos[i], e.qvel[i], w.stand; d.ctrl[w.ids] = tg[i]; W.mujoco.mj_forward(w.m, d); w.sens[i] = d.sensordata
    w.t[:], w.upfor[:], w.warm[:] = 0, 0, 0; w.last = last.clip(-1.5, 1.5)
    for j in range(int(3.6 / W.DT)):
        ob = w.obs()[0]
        with torch.no_grad(): a = pn(torch.from_numpy(ob)).numpy().clip(-1.5, 1.5)
        ob = ob.copy(); ob[:, -20:] = last * .5; last = new(a); x.append((ob, last)); w.step(a.astype(float))
    ok = w.upfor > 1; tot.append(ok.mean()); print(f.split("h6_")[-1][:-4], f"{100*ok.mean():.0f} %", end="  ", flush=True)
    for k in np.nonzero(ok)[0][:40]: X.append(np.array([y[0][k] for y in x])); Y.append(np.array([y[1][k] for y in x])); G += [g] * len(x)
print(f"\nfrom {len(tot)} drops {100*np.mean(tot):.0f} % stand up; {len(G)} moments, {len(L['q'])} places to start from; {na} decisions of the foot step")
np.savez(W.HERE / "whole.npz", x=np.concatenate(X).astype(np.float32), y=np.concatenate(Y).astype(np.float32), group=np.array(G)); np.savez(W.HERE / "whole_ladder.npz", **{k: np.array(v) for k, v in L.items()})
