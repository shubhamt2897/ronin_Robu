"""python pulls.py MODEL.pt [OUT.npz] [SEED]     New random drops, no random tries, real torque: who stands up, with and without the helping pull?"""
import sys, numpy as np, torch, world as W, learn as T
torch.set_num_threads(2); s = torch.load(sys.argv[1], weights_only=False); W.use(s); seed = int(sys.argv[3]) if len(sys.argv) > 3 else 9001; N = 256; O = {}
for pu in (0., .4, .5, .6, .7):
    e = W.World(N, 2, seed, both=False, test=True, pool=300); e.pull[:] = pu; p = T.Net(e.obs()[0].shape[1], 20); p.load_state_dict(s["pi"]); g0 = W.grav(e.qpos); F, up, first = [], np.zeros(N), np.full(N, np.nan)
    for t in range(int(round(W.SECONDS / W.DT))):
        F.append(e.qpos.copy())
        with torch.no_grad(): _, i = e.step(p(torch.from_numpy(e.obs()[0])).numpy().astype(float))
        up = np.maximum(up, i["h"]); first = np.where(np.isnan(first) & (e.upfor > 1), (t + 1) * W.DT - 1, first)
    w = i["won"]; k = np.where(g0[:, 1] > .7, "back", np.where(g0[:, 1] < -.7, "front", "side/other"))
    print(f"pull {pu:.1f} of the weight: {w.sum()} of {N} stand at the end |", ", ".join(f"{x} {w[k == x].sum()}/{(k == x).sum()}" for x in ("back", "front", "side/other")), f"| highest point, median {100*np.median(up):.0f} cm | up after {np.nanmedian(first) if np.isfinite(first).any() else np.nan:.1f} s", flush=True); O[f"f{int(10*pu)}"], O[f"w{int(10*pu)}"] = np.array(F).transpose(1, 0, 2).astype(np.float32), w
if len(sys.argv) > 2 and sys.argv[2] != "-": np.savez_compressed(sys.argv[2], kind=k, **O)
