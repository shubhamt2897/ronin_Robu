"""Last states of the planner runs that reached the start pose -> arrivals/. Runs with an even seed are kept for the test only."""
import glob, numpy as np, re, pathlib
n = 0
for f in glob.glob("/home/claude/imit/run/h5_*.npz"):
    z = np.load(f); s = int(re.findall(r"_(\d+)\.npz", f)[0])
    if z["ok"] and (s % 2 == 1): np.savez(pathlib.Path(__file__).parent / "arrivals" / pathlib.Path(f).name, q=z["frames"][-1], v=z["qvel"][-1]); n += 1
print(n, "arrivals for training")
