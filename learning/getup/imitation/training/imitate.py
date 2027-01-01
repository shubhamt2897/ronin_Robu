"""python imitate.py RUN --minutes 60     PPO (try small changes, keep what earned more points). Carries on if the run exists."""
import argparse, csv, json, pathlib, time
import numpy as np, torch, torch.nn as nn
import task  # noqa
p = argparse.ArgumentParser(); p.add_argument("run"); p.add_argument("--minutes", type=float, default=60); p.add_argument("--torque", type=float, default=None); p.add_argument("--envs", type=int, default=512)
p.add_argument("--steps", type=int, default=32); p.add_argument("--std", type=float, default=.15); p.add_argument("--save", type=float, default=2.0); p.add_argument("--seed", type=int, default=0); p.add_argument("--load"); p.add_argument("--calm", type=float, default=6.0, help="million steps until the random tries are small"); p.add_argument("--std_end", type=float, default=.05)
HID = (256, 256, 128)


class Net(nn.Module):
    def __init__(self, i, o):
        super().__init__(); L, d = [], i
        for h in HID:
            L += [nn.Linear(d, h), nn.ELU()]; d = h
        self.f = nn.Sequential(*L, nn.Linear(d, o)); self.register_buffer("mu", torch.zeros(i)); self.register_buffer("var", torch.ones(i)); self.register_buffer("cnt", torch.tensor(1e-4))

    def seen(self, x):
        n, m, v = len(x), x.mean(0), x.var(0); t = self.cnt + n; d = m - self.mu
        self.var = (self.var * self.cnt + v * n + d ** 2 * self.cnt * n / t) / t; self.mu = self.mu + d * n / t; self.cnt = t.clamp(max=5e6)

    def forward(self, x):
        return self.f(((x - self.mu) / (self.var.sqrt() + .01)).clamp(-8, 8))


def main():
    a = p.parse_args(); torch.manual_seed(a.seed); torch.set_num_threads(2); D = task.HERE / "runs" / a.run; D.mkdir(parents=True, exist_ok=True)
    e = task.GetUp(a.envs, 2, a.torque, a.seed); o, c = map(torch.from_numpy, e.obs()); N, H = a.envs, a.steps
    pi, vf, ls = Net(o.shape[1], 20), Net(c.shape[1], 1), nn.Parameter(torch.full((20,), float(np.log(a.std))))
    with torch.no_grad():
        pi.f[-1].weight *= .01; pi.f[-1].bias *= 0
    ga, gc = torch.optim.Adam([*pi.parameters(), ls], 3e-4), torch.optim.Adam(vf.parameters(), 1e-3); lr, total, mins = 3e-4, 0, 0.
    pi.seen(o), vf.seen(c)
    src = D / "model.pt" if (D / "model.pt").exists() else a.load
    if src:
        s = torch.load(src, weights_only=False); pi.load_state_dict(s["pi"]); vf.load_state_dict(s["vf"]); ls.data[:] = s["ls"]; e.fail[:] = s["fail"] if len(s["fail"]) == len(e.fail) else .5
        if not a.load or src != a.load:
            total, mins, lr = s["total"], s["mins"], s["lr"]; ga.load_state_dict(s["ga"]); gc.load_state_dict(s["gc"])
        e.reset(np.arange(N)); o, c = map(torch.from_numpy, e.obs())
    t0 = time.time(); nxt = (total // (a.save * 1e6) + 1) * a.save * 1e6; stat, it, tw = {}, 0, time.time(); ended = []; tot0 = total
    def save(f):
        torch.save(dict(pi=pi.state_dict(), vf=vf.state_dict(), ls=ls.data, ga=ga.state_dict(), gc=gc.state_dict(), total=total, mins=mins + (time.time() - t0) / 60, torque=e.torque, lr=lr, fail=e.fail), f)
    while time.time() - t0 < a.minutes * 60:
        B = {k: [] for k in "o c a l r v d m".split()}
        with torch.no_grad():
            std = ls.exp()
            for _ in range(H):
                m = pi(o); act = m + std * torch.randn_like(m); v = vf(c)[:, 0]
                r, info = e.step(act.numpy().astype(float)); r = torch.from_numpy(r); late = torch.from_numpy(info["late"]); r = r + .99 * v * late
                for k, x in zip("o c a l r v d m".split(), (o, c, act, (-.5 * ((act - m) / std) ** 2 - ls).sum(1), r, v, torch.from_numpy(info["done"]).float(), m)): B[k].append(x)
                o, c = map(torch.from_numpy, e.obs())
                for k, x in info["terms"].items(): stat[k] = stat.get(k, 0) + x.mean() / H
                stat["load"] = stat.get("load", 0) + info["load"].mean() / H; n = info["done"].sum()
                if n: ended.append((n, info["won"].sum(), info["where"], info["easy"], info["won_"]))
            v, adv, A = vf(c)[:, 0], 0, []
            for t in reversed(range(H)):
                live = 1 - B["d"][t]; dl = B["r"][t] + .99 * v * live - B["v"][t]; adv = dl + .99 * .95 * live * adv; A.append(adv); v = B["v"][t]
        A = torch.stack(A[::-1]).flatten(); X = {k: torch.cat(x) for k, x in B.items()}; ret = A + X["v"]; A = (A - A.mean()) / (A.std() + 1e-6); total += N * H; s0 = std.clone()
        for _ in range(5):
            for i in torch.randperm(N * H).chunk(4):
                m = pi(X["o"][i]); sd = ls.exp(); l = (-.5 * ((X["a"][i] - m) / sd) ** 2 - ls).sum(1); q = (l - X["l"][i]).exp(); ad = A[i]
                L = -torch.min(q * ad, q.clamp(.8, 1.2) * ad).mean() ; ga.zero_grad(); L.backward(); nn.utils.clip_grad_norm_([*pi.parameters(), ls], 1.)
                with torch.no_grad():
                    kl = (torch.log(sd / s0) + (s0 ** 2 + (X["m"][i] - m) ** 2) / (2 * sd ** 2) - .5).sum(1).mean().item()
                lr = max(2e-5, lr / 1.25) if kl > .03 else min(1e-3, lr * 1.25) if kl < .0075 else lr
                ga.param_groups[0]["lr"] = lr; ga.step(); ls.data.clamp_(np.log(.04), np.log(a.std + (a.std_end - a.std) * min(1, (total - tot0) / 1e6 / a.calm)))
                V = ((vf(X["c"][i])[:, 0] - ret[i]) ** 2).mean(); gc.zero_grad(); V.backward(); nn.utils.clip_grad_norm_(vf.parameters(), 1.); gc.step()
        pi.seen(X["o"]), vf.seen(X["c"])                                    # only between rounds, or the policy changes while it is judged
        it += 1
        if it % 10 == 0:
            n = max(1, sum(x[0] for x in ended)); w = np.concatenate([x[2] for x in ended]) if ended else np.zeros(0)
            E_, W_ = (np.concatenate([x[j] for x in ended]) if ended else np.zeros(1) for j in (3, 4))
            row = dict(M=round(total / 1e6, 2), min=round(mins + (time.time() - t0) / 60, 1), per_s=round(10 * N * H / (time.time() - tw)), torque=e.torque or 0, points=round(float(X["r"].mean()), 3), stands=round(sum(x[1] for x in ended) / n, 3), real=round(float(np.mean(W_[E_ < .15])) if (E_ < .15).any() else 0, 3), lost_at=round(float(np.median(w)) if len(w) else 0, 1), **{k: round(float(x) / 10, 3) for k, x in stat.items()}, std=round(float(ls.detach().exp().mean()), 3), lr=f"{lr:.0e}")
            new = not (D / "progress.csv").exists()
            with open(D / "progress.csv", "a", newline="") as f:
                W = csv.DictWriter(f, row.keys()); new and W.writeheader(); W.writerow(row)
            if it % 40 == 0: print(" ".join(f"{k}:{x}" for k, x in row.items()), "| lost, by start:", " ".join(f"{x*100:.0f}" for x in e.fail[::3]), flush=True)
            stat, ended, tw = {}, [], time.time(); save(D / "model.pt")
            if total >= nxt: save(D / f"{total/1e6:.1f}M.pt"); nxt += a.save * 1e6
    save(D / "model.pt")


if __name__ == "__main__":
    main()
