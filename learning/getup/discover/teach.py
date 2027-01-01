"""python teach.py START.pt OUT.pt [rounds]     The network first learns to repeat whole.npz (every 8th drop only for checking), then learn.py goes on from there with points only."""
import sys, numpy as np, torch, torch.nn as nn, world as W, learn as T
torch.set_num_threads(2); torch.manual_seed(0); s = torch.load(sys.argv[1], weights_only=False); z = np.load(W.HERE / "whole.npz"); x, y = torch.from_numpy(z["x"]), torch.from_numpy(z["y"]); te = torch.from_numpy(z["group"] % 8 == 7)
pi = T.Net(x.shape[1], 20); pi.load_state_dict(s["pi"]); pi.mu, pi.var = x.mean(0) * .5 + pi.mu * .5, torch.maximum(x.var(0), pi.var); pi.cnt = torch.tensor(5e6); n = int(sys.argv[3]) if len(sys.argv) > 3 else 12000
o = torch.optim.Adam(pi.parameters(), 1e-3); sch = torch.optim.lr_scheduler.CosineAnnealingLR(o, n, 2e-5); w = torch.tensor([.03] * 3 + [.03] * 3 + [.02] * 20 + [.04] * 20 + [.03] * 20 + [.1] * 20); tr = torch.nonzero(~te)[:, 0]; xt, yt = x[te][::7], y[te][::7]
for i in range(n + 1):
    if i % 2000 == 0:
        with torch.no_grad(): print(i, f"error on drops it has not seen {float((pi(xt) - yt).abs().mean()) * W.REACH:.3f} rad", flush=True)
    j = tr[torch.randint(len(tr), (2048,))]; L = nn.functional.smooth_l1_loss(pi(x[j] + w * torch.randn(2048, x.shape[1])), y[j], beta=.1); o.zero_grad(); L.backward(); nn.utils.clip_grad_norm_(pi.parameters(), 1.); o.step(); sch.step()
s["pi"] = pi.state_dict(); s["lim"], s["ankle"], s["both"] = W.LIM, W.ANKLE, False; torch.save(s, sys.argv[2])
