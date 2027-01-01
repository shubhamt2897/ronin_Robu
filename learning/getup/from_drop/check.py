"""python check.py MODEL.pt|policy.npz [--n 256] [--save out.npz]     Real test: no random tries, no pull, real torque, drops never used in training."""
import argparse
import numpy as np, torch, world as W, learn as T
p = argparse.ArgumentParser(); p.add_argument("model"); p.add_argument("--n", type=int, default=256); p.add_argument("--torque", type=float, default=1.0); p.add_argument("--save"); p.add_argument("--seed", type=int, default=777); a = p.parse_args(); torch.set_num_threads(1)
W.use(torch.load(a.model, weights_only=False) if a.model.endswith('.pt') else {k: float(v) for k, v in np.load(a.model).items() if k in ('vmax', 'lim', 'ankle')})
e = W.World(a.n, 2, a.seed, test=True, torque=a.torque, pool=int(a.n * 1.1) + 8)
if a.model.endswith(".npz"):
    z = np.load(a.model); L = int(z["layers"]); both = bool(z["both"]) if "both" in z.files else False
    def act(o):
        x = (o - z["mean"]) / (z["std"] + 1e-2)
        for i in range(L):
            x = x @ z[f"w{i}"].T + z[f"b{i}"]
            if i < L - 1: x = np.where(x > 0, x, np.exp(np.minimum(x, 0)) - 1)
        return x
else:
    s = torch.load(a.model, weights_only=False); W.use(s); pi = T.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"]); both = s["both"]
    def act(o):
        with torch.no_grad(): return pi(torch.from_numpy(o)).numpy()
e.both = both; g0 = W.grav(e.qpos); F, H, hits, load, first = [], [], [], [], np.full(a.n, np.nan)
for t in range(int(round(W.SECONDS / W.DT))):
    F.append(e.qpos.copy()); r, i = e.step(act(e.obs()[0]).astype(float)); H.append(i["h"]); hits.append(i["hit"]); load.append(i["load"]); first = np.where(np.isnan(first) & (e.upfor > 1), t * W.DT - 1, first)
won = i["won"]; H, hits = np.array(H), np.array(hits)
kind = np.where(g0[:, 1] > .7, "back", np.where(g0[:, 1] < -.7, "front", "side/other"))
print(f"torque x{a.torque:g}: stands at the end {won.sum()} of {a.n} ({100*won.mean():.0f} %)", "|", ", ".join(f"{k} {won[kind == k].sum()} of {(kind == k).sum()}" for k in ("back", "front", "side/other")))
print(f"stood at some time {np.isfinite(first).sum()}, after {np.nanmedian(first) if np.isfinite(first).any() else np.nan:.1f} s (median) | highest pelvis, median {np.median(H.max(0))*100:.0f} cm | one gripper: 95 % of the time below {np.percentile(hits, 95):.0f} N, median of the highest hit {np.median(hits.max(0)):.0f} N | average load {np.mean(load):.2f}")
if a.save: np.savez(a.save, frames=np.array(F).transpose(1, 0, 2), won=won, kind=kind, h=H.T, fps=1 / W.DT)
