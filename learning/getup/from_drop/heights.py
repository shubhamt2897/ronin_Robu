"""python heights.py MODEL.pt ...     Starts at all heights (let go in the air, and states a network got itself into), no pull: who stands after 9 s? With and without random tries of the size used in training."""
import sys, numpy as np, torch, mujoco, world as W, learn as T
torch.set_num_threads(2); N = 512; own = torch.load(sys.argv[1], weights_only=False)["own"]; B = [(.18, .25), (.25, .32), (.32, .40), (.40, .48), (.48, .60)]
for f in sys.argv[1:]:
    s = torch.load(f, weights_only=False); W.use(s); p = T.Net(s["pi"]["mu"].shape[0], 20); p.load_state_dict(s["pi"]); sd = s["ls"].exp().numpy()
    for src in ("let go", "own"):
        for noise in (0, 1) if f == sys.argv[1] else (0,):
            e = W.World(N, 2, 77, both=False, test=True, pool=60); d = e.datas[0]; r = np.random.default_rng(5); e.rng = np.random.default_rng(6)
            for i in range(N):
                q, v, a = e.let_go() if src == "let go" else own[r.integers(len(own))]; d.qpos[:], d.qvel[:], d.ctrl[:] = q, v, e.stand; d.ctrl[e.ids] = a; mujoco.mj_forward(e.m, d)
                e.qpos[i], e.qvel[i], e.tgt[i], e.sens[i], e.last[i], e.pull[i] = q, v, a, d.sensordata, 0, 0
            h = e.sens[:, e.i_h].copy(); low = h.copy()
            for _ in range(int(round(W.SECONDS / W.DT))):
                with torch.no_grad(): a = p(torch.from_numpy(e.obs()[0])).numpy()
                _, i = e.step((a + noise * sd * e.bold() * e.rng.normal(size=a.shape)).astype(float)); low = np.minimum(low, i["h"])
            print(f"{f.split('/')[-1]:14s} {src:7s} random tries {'yes' if noise else 'no '} |", " ".join(f"{100*a:.0f}-{100*b:.0f} cm: {100*i['won'][(h>=a)&(h<b)].mean():3.0f} % of {((h>=a)&(h<b)).sum():3d} |" for a, b in B if ((h >= a) & (h < b)).sum() > 8), flush=True)
