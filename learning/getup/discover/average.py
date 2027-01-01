"""python average.py OUT.pt A.pt B.pt ...     The average of several states of one network."""
import sys, torch
S = [torch.load(f, weights_only=False) for f in sys.argv[2:]]; o = S[-1]
for k in ("pi", "vf"): o[k] = {n: sum(s[k][n].double() for s in S).div(len(S)).to(v.dtype) for n, v in o[k].items()}
torch.save(o, sys.argv[1])
