"""python check.py MODEL.pt [--film out.mp4]   Real test without random tries: does it get up, from lying on, at which torque?"""
import argparse, sys
import numpy as np, torch, task, imitate as train
p = argparse.ArgumentParser(); p.add_argument("model"); p.add_argument("--film"); p.add_argument("--torque", type=float, nargs="*", default=[1.5, 1.25, 1.0]); p.add_argument("--n", type=int, default=64); p.add_argument("--starts", type=float, nargs="*", default=[0.]); p.add_argument("--save"); p.add_argument("--tries", type=float, default=0., help="random tries as in training, 1 = the same size")
a = p.parse_args(); s = torch.load(a.model, weights_only=False); torch.set_num_threads(1)
for tq in a.torque:
    for st in a.starts:
        e = task.GetUp(a.n, 2, tq, 123); e.eval_start = st; e.reset(np.arange(a.n)); pi = train.Net(e.obs()[0].shape[1], 20); pi.load_state_dict(s["pi"])
        alive, won, H, L, end = np.ones(a.n, bool), np.zeros(a.n, bool), [], [], np.full(a.n, np.nan); F = []
        for t in range(int((e.T - st + task.HOLD) / task.DT) + 2):
            with torch.no_grad(): act = pi(torch.from_numpy(e.obs()[0])).numpy(); act = act + a.tries * np.exp(s['ls'].numpy()) * e.rng.normal(size=act.shape)
            F.append(e.qpos.copy()); H.append(np.where(alive, e.sens[:, e.i_h], np.nan)); ph = e.ph.copy()
            r, i = e.step(act.astype(float)); L.append(np.where(alive[:, None], i["load"], np.nan)); won |= alive & i["won"]; end = np.where(alive & i["done"], ph, end); alive &= ~i["done"]
            if not alive.any(): break
        lost = end[~won]; hi = np.nanmax(np.array(H), 0)
        print(f"torque x{tq:g}, start at {st:.1f} of {e.T:.1f} s: stands {won.sum()} of {a.n}" + (f" | the others lose the movement at {np.median(lost):.1f} s, highest torso {np.median(hi[~won])*100:.0f} cm" if len(lost) else "") + f" | average load {np.nanmean(np.array(L)):.2f} of the servo torque", flush=True)
        if a.save and st == a.starts[0]:
            k = int(np.nonzero(won)[0][0]) if won.any() else int(np.nanargmax(end)); n = int(end[k] / task.DT) if np.isfinite(end[k]) else len(F); np.savez(f"{a.save}_x{tq:g}.npz", frames=np.array(F)[:n, k], won=bool(won[k]), torque=tq, share=won.mean())
