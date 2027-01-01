"""python hint.py TEACHER.pt [from] [to]     Moments from successful stand-ups of the old model, only from..to seconds before standing: what the robot feels and which pose the old model wants 0.4 s later -> hint.npz. learn.py --hint"""
import sys, importlib.util, numpy as np, torch, world as W, task
A, B = float(sys.argv[2]) if len(sys.argv) > 2 else 9.3, float(sys.argv[3]) if len(sys.argv) > 3 else 17.; AHEAD = 20
s = torch.load(sys.argv[1], weights_only=False); torch.set_num_threads(1); w = W.World(4, 1, 0, pool=16)
sp = importlib.util.spec_from_file_location("imitate_old", W.HERE.parent / "imitation" / "training" / "imitate.py"); M = importlib.util.module_from_spec(sp); sp.loader.exec_module(M); X, Y, H = [], [], []
def unsides(p): L, R = p[..., :10], p[..., 10:]; R = (R * W.SIGN)[..., W.SWAP]; return np.concatenate([(L + R) / 2, (L - R) / 2], -1)
for rnd in range(6):
    n = 256; e = task.GetUp(n, 2, 1.0, 900 + rnd); pi = M.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"]); r = np.random.default_rng(rnd); start = [6.8, 7.3][rnd % 2]; e.eval_start = start; e.reset(np.arange(n))
    if rnd % 3:
        L = [x for x in e.arrive] + [x for x in e.own if x[2] < 9]
        for i in range(n):
            q, v, ph = L[r.integers(len(L))]; e.qpos[i], e.qvel[i], e.ph[i], e.first[i], e.age[i] = q, v, ph, ph, -1.; d = e.datas[0]; d.qpos[:], d.qvel[:], d.ctrl[:] = q, v, e.stand; W.mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    al = np.ones(n, bool); won = ~al; O, G = [], []; tg = e.sens[:, e.i_a].copy(); ns = r.choice([0, .05, .12, .2], size=(n, 1))
    for t in range(int((e.T - 6.8 + task.HOLD) / task.DT) + 60):
        O.append((e.qpos.copy(), e.qvel.copy(), e.sens.copy(), tg.copy(), e.sens[:, e.i_h].copy(), W.grav(e.qpos)[:, 2].copy()))
        with torch.no_grad(): a = pi(torch.from_numpy(e.obs()[0])).numpy()
        _, i = e.step((a + ns * r.normal(size=a.shape)).astype(float)); tg = e.rC[e.k()] + task.SCALE * e.low; G.append(tg.copy()); won |= al & i["won"]; al &= ~i["done"]
        if not al.any(): break
    h, gz, G = np.array([x[4] for x in O]), np.array([x[5] for x in O]), np.array(G); T_ = len(G)
    for k in np.nonzero(won)[0]:
        up = np.nonzero((h[:, k] > .93 * W.STAND) & (gz[:, k] > .96))[0]
        if not len(up): continue
        prev = None
        for t in range(0, up[0], 2):
            act = unsides((np.clip(G[min(t + AHEAD, T_ - 1), k], w.lo, w.hi) - w.st) / W.REACH).clip(-1.5, 1.5); last = act if prev is None else prev; prev = act; b = (up[0] - t) * task.DT
            if not A <= b <= B: continue
            q, v, se, g_ = (x[k] for x in O[t][:4]); X.append(np.r_[W.grav(q[None])[0], v[3:6] * .3, se[e.i_a] - w.st, se[e.i_v] * .1, g_ - se[e.i_a], last * .5]); Y.append(act); H.append(b)
    print(rnd, f"{won.mean()*100:.0f} % stand up,", len(X), "moments", flush=True)
np.savez(W.HERE / "hint.npz", x=np.array(X, np.float32), y=np.array(Y, np.float32), before=np.array(H))
