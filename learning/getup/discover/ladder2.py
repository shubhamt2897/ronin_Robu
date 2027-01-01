"""python ladder2.py TEACHER.pt     Places to start from, taken out of stand-ups of the old model in physics: with the real servo targets and speeds -> ladder.npz. No points for being like them."""
import sys, importlib.util, numpy as np, torch, world as W, task
s = torch.load(sys.argv[1], weights_only=False); torch.set_num_threads(1)
sp = importlib.util.spec_from_file_location("imitate_old", W.HERE.parent / "imitation" / "training" / "imitate.py"); M = importlib.util.module_from_spec(sp); sp.loader.exec_module(M)
Q, V, A, P, H = [], [], [], [], []
for rnd, (start, n) in enumerate(((6.8, 128), (7.3, 192), (7.9, 192))):
    e = task.GetUp(n, 2, 1.0, 500 + rnd); pi = M.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"]); e.eval_start = start; e.reset(np.arange(n)); r = np.random.default_rng(rnd)
    if rnd:
        L = [x for x in e.arrive] + [x for x in e.own if x[2] < 9]
        for i in range(n):
            q, v, ph = L[r.integers(len(L))]; e.qpos[i], e.qvel[i], e.ph[i], e.first[i], e.age[i] = q, v, ph, ph, -1.; d = e.datas[0]; d.qpos[:], d.qvel[:], d.ctrl[:] = q, v, e.stand; W.mujoco.mj_forward(e.m, d); e.sens[i] = d.sensordata
    al = np.ones(n, bool); won = ~al; R = []; tg = e.sens[:, e.i_a].copy()
    for t in range(int((e.T - 6.8 + task.HOLD) / task.DT) + 60):
        if t % 5 == 0: R.append((e.qpos.copy(), e.qvel.copy(), tg.copy(), e.sens[:, e.i_h].copy(), W.grav(e.qpos)[:, 2].copy()))
        with torch.no_grad(): a = pi(torch.from_numpy(e.obs()[0])).numpy()
        _, i = e.step(a.astype(float)); tg = e.rC[e.k()] + task.SCALE * e.low; won |= al & i["won"]; al &= ~i["done"]
        if not al.any(): break
    h, gz = np.array([x[3] for x in R]), np.array([x[4] for x in R]); print(f"start {start}: {won.sum()} of {n} stand up")
    for k in np.nonzero(won)[0]:
        up = np.nonzero((h[:, k] > .93 * W.STAND) & (gz[:, k] > .96))[0]
        if not len(up): continue
        for j in range(3, up[0] + 1):
            q = R[j][0][k].copy(); q[:2] = 0; Q.append(q); V.append(R[j][1][k]); A.append(R[j][2][k]); P.append((up[0] - j) * .1); H.append(h[j, k])
P, H = np.array(P), np.array(H); keep = np.random.default_rng(0).permutation(len(P))[:20000]
np.savez(W.HERE / "ladder.npz", q=np.array(Q)[keep], v=np.array(V)[keep], a=np.array(A)[keep], before=P[keep], h=H[keep]); print(len(keep), "states", {b: (round(float(np.median(H[P.astype(int) == b])), 2), int((P.astype(int) == b).sum())) for b in range(0, int(P.max()) + 1, 2)})
