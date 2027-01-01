"""python trace.py MODEL.pt [ROUNDS]     The network's own ways up, with the helping pull: every moment of each successful try, sorted by how long before standing it was. Writes steps.npz. From there learn.py practises WITHOUT pull, backwards from standing."""
import sys, numpy as np, torch, world as W, learn as T
torch.set_num_threads(2); s = torch.load(sys.argv[1], weights_only=False); W.use(s); p = T.Net(s["pi"]["mu"].shape[0], 20); p.load_state_dict(s["pi"]); K = {k: [] for k in ("q", "v", "a", "h", "before", "way")}; way = 0
for r in range(int(sys.argv[2]) if len(sys.argv) > 2 else 4):
    e = W.World(512, 2, 7000 + 2 * r + 1, both=False, test=True, pool=560); e.pull[:] = np.array(s["helps"])[2] + e.rng.uniform(-.03, .08, 512); F, U = [], []
    for t in range(int(round(W.SECONDS / W.DT))):
        F.append((e.qpos.copy(), e.qvel.copy(), e.tgt.copy(), e.sens[:, e.i_h].copy()))
        with torch.no_grad(): _, i = e.step(p(torch.from_numpy(e.obs()[0])).numpy().astype(float))
        U.append(e.up.copy())
    U = np.array(U)
    for j in np.nonzero(i["won"])[0]:
        t1 = len(U) - np.argmax(~U[::-1, j]) if (~U[:, j]).any() else 0                            # since then standing without a break
        for t in range(max(0, t1 - 75), t1): q, v, a, h = (x[j] for x in F[t]); K["q"].append(q); K["v"].append(v); K["a"].append(a); K["h"].append(h); K["before"].append((t1 - t) * W.DT); K["way"].append(way)
        way += 1
K = {k: np.array(v) for k, v in K.items()}; np.savez_compressed(W.HERE / "steps.npz", **K); print(way, "own ways up,", len(K["h"]), "moments; torso height cm, median, by seconds before standing:", {round(x, 1): int(100 * np.median(K["h"][np.abs(K["before"] - x) < .03])) for x in np.arange(.2, 3, .4) if (np.abs(K["before"] - x) < .03).any()})
