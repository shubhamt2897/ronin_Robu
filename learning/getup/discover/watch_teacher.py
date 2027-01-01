"""python watch_teacher.py TEACHER.pt OUT.pt [steps ahead]     The new network watches the old one (run S, needs a clock and an example movement) and learns the same poses from what it feels alone.
After that learn.py --load OUT.pt goes on with points for the goal only."""
import sys, importlib.util, numpy as np, torch, world as W, learn as T, task
AHEAD = int(sys.argv[3]) if len(sys.argv) > 3 else 20            # 1/50 s: the pose the teacher wants a little later, so that waiting is not learned
s = torch.load(sys.argv[1], weights_only=False); w = World = W.World(4, 1, 0, pool=16)
sp = importlib.util.spec_from_file_location("imitate_old", W.HERE.parent / "imitation" / "training" / "imitate.py"); M = importlib.util.module_from_spec(sp); sp.loader.exec_module(M)
X, Y, C = [], [], []; rng = np.random.default_rng(0); torch.manual_seed(0)
def unsides(p): L, R = p[..., :10], p[..., 10:]; R = (R * W.SIGN)[..., W.SWAP]; return np.concatenate([(L + R) / 2, (L - R) / 2], -1)
q0 = rng.normal(size=(3, 20)); assert np.allclose(unsides(W.sides(q0)), q0)
for rnd in range(5):
    n = 256; e = task.GetUp(n, 2, 1.0, 100 + rnd); pi = M.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"]); start = [6.8, 7.3, 7.9, 9.0, 13.0][rnd]; e.eval_start = start; e.reset(np.arange(n))
    if rnd in (1, 2, 3):                                          # half of them from states after real arrivals and from the network's own states
        L = [x for x in e.arrive] + [x for x in e.own if x[2] < 11]
        for i in range(n):
            q, v, ph = L[rng.integers(len(L))]; e.qpos[i], e.qvel[i], e.ph[i], e.first[i], e.age[i] = q, v, ph, ph, -1.
            d = e.datas[0]; d.qpos[:], d.qvel[:], d.ctrl[:] = q, v, e.stand; W.mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    al = np.ones(n, bool); won = ~al; O, G = [], []; tg = e.sens[:, e.i_a].copy()
    for t in range(int((e.T - min(start, 7.0) + task.HOLD) / task.DT) + 60):
        O.append((e.qpos.copy(), e.qvel.copy(), e.sens.copy(), tg.copy(), al.copy()))
        with torch.no_grad(): a = pi(torch.from_numpy(e.obs()[0])).numpy()
        a = a + rng.choice([0, .05, .15], size=(n, 1)) * rng.normal(size=a.shape); _, i = e.step(a.astype(float)); k = e.k(); tg = e.rC[k] + task.SCALE * e.low; G.append(tg.copy()); won |= al & i["won"]; al &= ~i["done"]
        if not al.any(): break
    print(f"start {start}: {won.mean()*100:.0f} % of the tries stand up", flush=True)
    G = np.array(G); m = e.m; ia, iv = e.i_a, e.i_v; prev = None
    for t in range(0, len(G) - 1, 2):
        q, v, se, g_, live = O[t]; ok = won & live & O[min(t + AHEAD, len(O) - 1)][4]
        if not ok.any(): continue
        want = G[min(t + AHEAD, len(G) - 1)]; act = unsides((np.clip(want, w.lo, w.hi) - w.st) / W.REACH).clip(-1.5, 1.5); last = act if prev is None else prev; prev = act
        g = W.grav(q); x = np.hstack([g, v[:, 3:6] * .3, se[:, ia] - w.st, se[:, iv] * .1, g_ - se[:, ia], last * .5]); X.append(x[ok]); Y.append(act[ok])
stand = W.World(256, 2, 1, pool=16); X, Y = np.concatenate(X).astype(np.float32), np.concatenate(Y).astype(np.float32); print(len(X), "moments"); X, Y = torch.from_numpy(X), torch.from_numpy(Y)
pi = T.Net(X.shape[1], 20); pi.seen(X); opt = torch.optim.Adam(pi.parameters(), 1e-3); torch.set_num_threads(2); wd = torch.tensor([.03] * 3 + [.03] * 3 + [.02] * 20 + [.03] * 20 + [.02] * 20 + [.15] * 20)
for ep in range(24):
    for g_ in opt.param_groups: g_["lr"] = 1e-3 * (1 - ep / 24) + 3e-5
    tot = 0
    for i in torch.randperm(len(X)).split(2048): L = ((pi(X[i] + wd * torch.randn_like(X[i])) - Y[i]) ** 2).mean(); opt.zero_grad(); L.backward(); opt.step(); tot += L.item() * len(i)
    if ep % 6 == 5: print(f"round {ep+1}: error {np.degrees(W.REACH*np.sqrt(tot/len(X))):.1f} degrees", flush=True)
c = W.World(4, 1, 0, pool=16).obs()[1].shape[1]; torch.save(dict(pi=pi.state_dict(), vf=T.Net(c, 1).state_dict(), ls=torch.full((20,), float(np.log(.08))), total=0, help=0., both=False, fail=None, own=[]), sys.argv[2])
