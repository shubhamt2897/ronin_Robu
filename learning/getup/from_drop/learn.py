"""python learn.py RUN --minutes 60 [--free] [--load X.pt] [--vary 1]     PPO: try variations, keep what earned more points.
Without --free both sides move together (10 outputs). With --free all 20 servos move on their own."""
import argparse, csv, time
import numpy as np, torch, torch.nn as nn
import world as W
HID = (256, 256, 128)


class Net(nn.Module):
    def __init__(self, i, o):
        super().__init__(); L, d = [], i
        for h in HID: L += [nn.Linear(d, h), nn.ELU()]; d = h
        self.f = nn.Sequential(*L, nn.Linear(d, o)); self.register_buffer("mu", torch.zeros(i)); self.register_buffer("var", torch.ones(i)); self.register_buffer("cnt", torch.tensor(1e-4))

    def seen(self, x):
        n, m, v = len(x), x.mean(0), x.var(0); t = self.cnt + n; d = m - self.mu
        self.var = (self.var * self.cnt + v * n + d ** 2 * self.cnt * n / t) / t; self.mu = self.mu + d * n / t; self.cnt = t.clamp(max=5e6)

    def forward(self, x): return self.f(((x - self.mu) / (self.var.sqrt() + .01)).clamp(-8, 8))


def main():
    p = argparse.ArgumentParser(); p.add_argument("run"); p.add_argument("--minutes", type=float, default=60); p.add_argument("--free", action="store_true"); p.add_argument("--load"); p.add_argument("--vary", type=float, default=0.)
    p.add_argument("--envs", type=int, default=512); p.add_argument("--steps", type=int, default=24); p.add_argument("--std", type=float, default=.35); p.add_argument("--std_min", type=float, default=.08); p.add_argument("--std_max", type=float, default=.35); p.add_argument("--entropy", type=float, default=.004)
    p.add_argument("--drops", type=float, default=.15, help="share of tries from random drops"); p.add_argument("--vmax", type=float, default=4.5, help="rad/s, limit for the servo targets at the end"); p.add_argument("--vmax_over", type=float, default=4., help="million steps until then"); p.add_argument("--hint", type=float, default=0., help="strength of the extra signal from hint.npz"); p.add_argument("--softer", type=float, default=1.); p.add_argument("--lr", type=float, default=1e-3); p.add_argument("--kl", type=float, default=.015); p.add_argument("--gamma", type=float, default=.985); p.add_argument("--help_", type=float, default=.8); p.add_argument("--seed", type=int, default=0); p.add_argument("--warm", type=int, default=0, help="rounds in which only the judge learns"); p.add_argument("--calm", type=float, default=.985, help="how slowly the averaged network avg.pt follows"); p.add_argument("--epochs", type=int, default=5)
    a = p.parse_args(); torch.manual_seed(a.seed); torch.set_num_threads(2); D = W.HERE / "runs" / a.run; D.mkdir(parents=True, exist_ok=True)
    e = W.World(a.envs, 2, a.seed, not a.free, a.help_, vary=a.vary, pool=4000); e.p_drop = a.drops; o, c = map(torch.from_numpy, e.obs()); N, H = a.envs, a.steps; use = slice(0, 20 if a.free else 10); exam = W.World(192, 2, 5000 + a.seed, not a.free, test=True, pool=230)
    pi, vf, ls = Net(o.shape[1], 20), Net(c.shape[1], 1), nn.Parameter(torch.full((20,), float(np.log(a.std))))
    with torch.no_grad(): pi.f[-1].weight *= .01; pi.f[-1].bias *= 0
    pi.seen(o), vf.seen(c); total = 0
    if a.load:
        s = torch.load(a.load, weights_only=False); pi.load_state_dict(s["pi"]); vf.load_state_dict(s["vf"]); total = s["total"]; W.VMAX_NOW = s.get("vmax", 4.5)
        e.own = list(s['own']); e.helps = list(s.get('helps', e.helps)); e.reset(np.arange(N)); o, c = map(torch.from_numpy, e.obs())
        ls.data[:10] = s["ls"][:10].clamp(max=float(np.log(a.std))); ls.data[10:] = float(np.log(a.std)) if s["both"] else s["ls"][10:]
        if s["both"] and a.free:
            with torch.no_grad(): pi.f[-1].weight[10:] *= 0; pi.f[-1].bias[10:] *= 0
    ga, gc = torch.optim.Adam([*pi.parameters(), ls], a.lr), torch.optim.Adam(vf.parameters(), 1e-3); lr = a.lr; t0 = time.time(); it = 0; stat = {}; E = []; tw = time.time(); nxt = total + 1e6
    def save(f, use=None): torch.save(dict(pi=use or pi.state_dict(), vf=vf.state_dict(), ls=ls.data, total=total, help=e.help, helps=e.helps, both=not a.free, vmax=W.VMAX, lim=W.LIM, ankle=W.ANKLE, fail=None, own=e.own[-1500:]), f)
    hintloss = 0.
    avg = {k: v.clone() for k, v in pi.state_dict().items()}
    v0, m0 = getattr(W, 'VMAX_NOW', W.VMAX), total; W.SOFTER = a.softer; KL = 0.; H3 = [[], [], []]; done3 = [0., 0., 0.]
    while time.time() - t0 < a.minutes * 60:
        W.VMAX = v0 + (a.vmax - v0) * min(1., (total - m0) / 1e6 / max(a.vmax_over, 1e-6))
        B = {k: [] for k in "ocalrvdmk"}
        with torch.no_grad():
            sd = ls.exp()
            for _ in range(H):
                m = pi(o); k_ = torch.from_numpy(e.bold()); act = m + sd * k_ * torch.randn_like(m); v = vf(c)[:, 0]; r, i = e.step(act.numpy().astype(float)); r = torch.from_numpy(r)
                if i["late"].any(): r = r + a.gamma * vf(torch.from_numpy(LAST(e, i, c)))[:, 0] * torch.from_numpy(i["late"])
                for k, x in zip("ocalrvdmk", (o, c, act, (-.5 * ((act - m) / (sd * k_)) ** 2 - ls)[:, use].sum(1), r, v, torch.from_numpy(i["done"]).float(), m, k_)): B[k].append(x)
                o, c = map(torch.from_numpy, e.obs())
                for k, x in i["terms"].items(): stat[k] = stat.get(k, 0) + x.mean() / H
                n = i["done"]
                if n.any(): E.append(np.c_[i["kind"][n], i["pull"][n], i["won"][n], i["h"][n], i["cls"][n]])
            v, adv, A = vf(c)[:, 0], 0, []
            for t in reversed(range(H)): live = 1 - B["d"][t]; dl = B["r"][t] + a.gamma * v * live - B["v"][t]; adv = dl + a.gamma * .95 * live * adv; A.append(adv); v = B["v"][t]
        A = torch.stack(A[::-1]).flatten(); X = {k: torch.cat(x) for k, x in B.items()}; ret = A + X["v"]; hi = X['k'][:, 0] < .7 * X['k'].max(); A = sum(g * (A - A[g].mean()) / (A[g].std() + 1e-3) for g in (hi, ~hi) if g.sum() > 50);          # lying and upright count alike, or falls from standing drown out every small step made on the ground
        total += N * H; s0 = sd.clone()
        for _ in range(a.epochs):
            for i in torch.randperm(N * H).chunk(4):
                m = pi(X["o"][i]); sd = ls.exp(); l = (-.5 * ((X["a"][i] - m) / (sd * X["k"][i])) ** 2 - ls)[:, use].sum(1); q = (l - X["l"][i]).exp(); ad = A[i]
                L = -torch.min(q * ad, q.clamp(.8, 1.2) * ad).mean() - a.entropy * ls[use].sum() + .002 * (m[:, use].abs() - W.LIM).clamp(min=0).pow(2).mean(); 
                L = L if it >= a.warm else 0 * L; ga.zero_grad(); L.backward(); nn.utils.clip_grad_norm_([*pi.parameters(), ls], 1.)
                with torch.no_grad(): kl = (torch.log(sd / s0) + (s0 ** 2 + ((X["m"][i] - m) / X["k"][i]) ** 2) / (2 * sd ** 2) - .5)[:, use].sum(1).mean().item()
                ga.param_groups[0]["lr"] = lr
                if it >= a.warm and kl < 4 * a.kl: ga.step()                                            # brake: no further step in this round once the network has changed too much
                ls.data.clamp_(np.log(a.std_min), np.log(a.std_max)); V = ((vf(X["c"][i])[:, 0] - ret[i]) ** 2).mean(); gc.zero_grad(); V.backward(); nn.utils.clip_grad_norm_(vf.parameters(), 1.); gc.step()
        with torch.no_grad(): sd = ls.exp(); kl = (torch.log(sd / s0) + (s0 ** 2 + ((X['m'] - pi(X['o'])) / X['k']) ** 2) / (2 * sd ** 2) - .5)[:, use].sum(1).mean().item()
        if it >= a.warm: lr = float(np.clip(lr / 1.3 if kl > 1.4 * a.kl else lr * 1.2 if kl < a.kl / 1.4 else lr, 2e-5, 1e-3))
        KL = .9 * KL + .1 * kl if it else kl      # one learning rate per round: changing it within a round left most steps without effect
        pi.seen(X["o"]), vf.seen(X["c"]); it += 1; d_ = min(a.calm, it / (it + 5)); avg = {k: d_ * avg[k] + (1 - d_) * v for k, v in pi.state_dict().items()}                      # single states swing from good to bad, their average does not
        if it % 20 == 0:
            Z = np.concatenate(E) if E else np.zeros((1, 5)); F = Z[Z[:, 0] == 0]; hp, no = F[F[:, 1] > 0], F[F[:, 1] == 0]; w = lambda x, j: float(x[:, j].mean()) if len(x) else 0.
            row = dict(M=round(total / 1e6, 2), min=round((time.time() - t0) / 60, 1), per_s=round(20 * N * H / (time.time() - tw)), points=round(float(X["r"].mean()), 3), helped=round(w(hp, 2), 3), alone=round(w(no, 2), 3), h_helped=round(w(hp, 3), 3), h_alone=round(w(no, 3), 3), steps='/'.join(f'{100*p:.0f}' for p in getattr(e, 'sp', [])), pull='/'.join(f'{x:.2f}' for x in e.helps), works='/'.join(f'{x:.2f}' for x in done3), vmax=round(W.VMAX, 2), stand2=round(w(Z[Z[:, 0] == 2], 2), 2), half=round(w(Z[Z[:, 0] == 1], 2), 2), air=round(w(Z[Z[:, 0] == 4], 2), 2), falls=round(float((X['d'].reshape(H, N)[:, int(.30 * N):int(.75 * N)]).sum() / (H * W.DT * .45 * N)), 2), **{k: round(float(x) / 20, 3) for k, x in stat.items()}, hint=round(hintloss, 3), std=round(float(ls[use].exp().mean()), 3), kl=round(KL, 3), lr=f"{lr:.0e}")
            if it % 40 == 0:                                                                             # a real test decides about the pull: other drops, the averaged network, no random tries
                net = Net(o.shape[1], 20); net.load_state_dict(avg); exam.reset(np.arange(exam.n)); exam.helps = list(e.helps); exam.pull[:] = np.array(e.helps)[exam.cls]; roll = exam.cls.copy()
                with torch.no_grad():
                    for _ in range(int(round(W.SECONDS / W.DT))): _, z_ = exam.step(net(torch.from_numpy(exam.obs()[0])).numpy().astype(float))
                for c_ in range(3):
                    q3 = float(z_["won"][roll == c_].mean()); done3[c_] = q3; e.helps[c_] = max(0., e.helps[c_] - .03) if q3 > .8 else max(0., e.helps[c_] - .015) if q3 > .6 else min(.85, e.helps[c_] + .01) if q3 < .15 else e.helps[c_]
            new = not (D / "progress.csv").exists()
            with open(D / "progress.csv", "a", newline="") as f: q = csv.DictWriter(f, row.keys()); new and q.writeheader(); q.writerow(row)
            print(" ".join(f"{k}:{x}" for k, x in row.items()), "| fails, by half seconds before standing:" + " ".join(f"{100*x:.0f}" for x in e.fail) if e.lad is not None else "", flush=True); stat, E, tw = {}, [], time.time(); save(D / "model.pt"); save(D / "avg.pt", avg)
            if total >= nxt: save(D / f"{total/1e6:.0f}M.pt"); nxt += 1e6
    save(D / "model.pt")


def LAST(e, i, c):
    """The state in which the time ran out (the robot has been put back already)."""
    return e.boot if e.boot is not None else c.numpy()


if __name__ == "__main__": main()
