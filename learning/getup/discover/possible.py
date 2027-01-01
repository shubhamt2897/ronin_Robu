"""python possible.py both|free [torque] [rounds]     Is there any movement that stands Ronin up? Whole movements are tried and the best ones mixed (cross-entropy method). No network, no example."""
import sys, time, numpy as np, mujoco, world as W
mode, tq, rounds = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 1., int(sys.argv[3]) if len(sys.argv) > 3 else 40
N, K, T = 512, 10, 5.0; D = 10 if mode == "both" else 20; e = W.World(N, 2, 3, both=mode == "both", test=True, torque=tq, pool=300); r = np.random.default_rng(0); g = W.grav(e.drops[0]); STARTS = [("back", int(np.argmax(g[:, 1]))), ("front", int(np.argmin(g[:, 1])))]; H = N // 2
mu, sd = np.zeros((2, K, D)), np.full((2, K, D), .6); best = [(-9, None, None)] * 2; tk = np.linspace(0, T, K); steps = int(T / W.DT); I = np.array([np.interp(np.arange(steps) * W.DT, tk, x) for x in np.eye(K)]).T; t0 = time.time()
def put():
    for s, (_, k) in enumerate(STARTS):
        a = slice(s * H, (s + 1) * H); e.qpos[a], e.qvel[a], e.tgt[a] = e.drops[0][k], 0, e.drops[2][k]; d = e.datas[0]; d.qpos[:], d.qvel[:], d.ctrl[:] = e.drops[0][k], 0, e.stand; d.ctrl[e.ids] = e.drops[2][k]; mujoco.mj_forward(e.m, d); e.sens[a] = d.sensordata
    e.warm[:], e.last[:], e.t[:], e.upfor[:], e.pull[:] = 0, 0, 0, 0, 0
for it in range(rounds):
    P = np.concatenate([mu[s] + sd[s] * r.normal(size=(H, K, D)) * r.choice([.3, 1.], size=(H, 1, 1)) for s in (0, 1)]).clip(-1.5, 1.5)
    for s in (0, 1): P[s * H] = mu[s]; P[s * H + 1] = best[s][1] if best[s][1] is not None else mu[s]
    put(); A = np.einsum("tk,nkd->tnd", I, P); S = np.zeros(N); h = np.zeros((steps, N)); F = []
    for t in range(steps):
        a = np.zeros((N, 20)); a[:, :D] = A[t]; x, i = e.step(a); h[t] = i["h"]; S += x * (1 + 4 * (t > steps * .7)); F.append(e.qpos.copy())
    S /= steps
    for s in (0, 1):
        a = slice(s * H, (s + 1) * H); o = np.argsort(-S[a])[:24]; p = P[a][o]; mu[s], sd[s] = .7 * p.mean(0) + .3 * mu[s], np.maximum(.8 * p.std(0) + .2 * sd[s], .08 if it < rounds * .7 else .03); k = s * H + o[0]
        if S[k] > best[s][0]: best[s] = (S[k], P[k].copy(), np.array([f[k] for f in F]), h[:, k], bool(e.up[k]))
    if it % 5 == 4 or it == rounds - 1: print(f"round {it+1}, {(time.time()-t0)/60:.1f} min |", " | ".join(f"{STARTS[s][0]}: points {best[s][0]:.2f}, highest {best[s][3].max()*100:.0f} cm, at the end {best[s][3][-1]*100:.0f} cm{', STANDS' if best[s][4] else ''}" for s in (0, 1)), flush=True)
for s in (0, 1): np.savez(W.HERE / "runs" / f"possible_{mode}_{tq:g}_{STARTS[s][0]}.npz", frames=best[s][2], fps=1 / W.DT, stands=best[s][4], P=best[s][1])
