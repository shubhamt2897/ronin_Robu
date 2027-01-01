"""python ladder.py RUN.npz ...     Takes states out of successful stand-ups, from standing down to lying -> ladder.npz. Only used as places to START from. There are no points for being like them."""
import sys, numpy as np, mujoco, world as W
e = W.World(4, 1, 0, pool=16); d, m = e.datas[0], e.m; Q, A, P, H = [], [], [], []
for f in sys.argv[1:]:
    z = np.load(f)
    if "share" in z.files and z["share"] < .3: continue
    F = z["frames"]; hs = []
    for q in F[::5]:
        d.qpos[:] = q; d.qvel[:] = 0; d.ctrl[:] = e.stand; mujoco.mj_forward(m, d); hs.append((d.sensordata[e.i_h], d.sensordata[e.i_a].copy(), min(c.dist for c in d.contact) if d.ncon else 0))
    h = np.array([x[0] for x in hs]); up = np.nonzero(h > .93 * W.STAND)[0]
    if not len(up): continue
    n = up[0]                                             # first moment of standing
    for k in range(0, n + 1):
        if hs[k][2] > -.01: q = F[k * 5].copy(); q[:2] = 0; Q.append(q); A.append(hs[k][1]); P.append((n - k) * .1); H.append(h[k])
np.savez(W.HERE / "ladder.npz", q=np.array(Q), a=np.array(A), before=np.array(P), h=np.array(H)); print(len(Q), "states from", len(sys.argv) - 1, "runs; seconds before standing up to %.0f" % max(P), "| height by seconds before:", {b: round(float(np.median(np.array(H)[(np.array(P) >= b) & (np.array(P) < b + 1)])), 2) for b in range(0, int(max(P)), 2)})
