"""python to_npz.py model.pt policy.npz     Network of learn.py -> the file format of gpu.py"""
import sys, numpy as np, torch
s = torch.load(sys.argv[1], weights_only=False); p = s["pi"]; k = [x for x in p if x.endswith(".weight")]
np.savez(sys.argv[2], layers=len(k), both=s["both"], vmax=s.get("vmax", 4.5), lim=s.get("lim", 1.5), ankle=s.get("ankle", .9), mean=p["mu"].numpy(), std=p["var"].sqrt().numpy(), **{f"w{i}": p[x].numpy() for i, x in enumerate(k)}, **{f"b{i}": p[x.replace("weight", "bias")].numpy() for i, x in enumerate(k)})
