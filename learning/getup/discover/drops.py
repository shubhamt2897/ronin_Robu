"""python drops.py [number]     Resting positions after random drops, the standing pose and the servo limits, for gpu.py -> drops.npz"""
import sys, numpy as np, world as W
if __name__ == "__main__":
    e = W.World(8, 2, 5, pool=int(sys.argv[1]) if len(sys.argv) > 1 else 4096); q, v, a = e.drops
    np.savez(W.HERE / "drops.npz", q=q, v=v, a=a, stand=e.q_stand, st=e.st, lo=e.lo, hi=e.hi, ctrl=e.stand, names=[e.m.actuator(i).name for i in range(e.m.nu)]); print(len(q), "resting positions")
