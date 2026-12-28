"""Draws learning/images/training_rough.png from the tables in learning/images/training/."""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

IMG = Path(__file__).resolve().parents[1] / "learning" / "images"
INK, GREY, ORANGE, BLUE = "#1d2733", "#6b6b6b", "#d9620f", "#2563c9"
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 11, "axes.titlelocation": "left",
                     "axes.edgecolor": GREY, "text.color": INK, "axes.labelcolor": INK})


def read(name):
    rows = list(csv.DictReader(open(IMG / "training" / name, newline="")))
    return rows, {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != "test"}


fig = plt.figure(figsize=(12.5, 7.4), layout="constrained")
g = fig.add_gridspec(2, 2, width_ratios=(1.25, 1))
_, d = read("standing_load.csv")
a = fig.add_subplot(g[0, 0])
a.plot(d["steps_M"], d["busiest_servo"], color=ORANGE, lw=2.2, marker="o", ms=4)
a.axhline(1, color=GREY, lw=1.2, ls="--")
a.text(23, 1.08, "rated torque", fontsize=9, color=GREY)
a.axvline(42.9, color=GREY, lw=1)
a.text(42.4, 0.25, "cost for asking too much,\nsmaller random tries", fontsize=9, ha="right")
a.set(title="Method 2, standing still: load of the busiest servo", ylabel="torque / rated torque", xlabel="million training steps", ylim=(0, 3.4))
rows = list(csv.DictReader(open(IMG / "training" / "walking_load.csv", newline="")))
b = fig.add_subplot(g[1, 0])
x = np.arange(len(rows))
b.bar(x - 0.2, [float(r["method 1"]) for r in rows], 0.38, color=BLUE, label="Method 1")
b.bar(x + 0.2, [float(r["method 2"]) for r in rows], 0.38, color=ORANGE, hatch="//", edgecolor="white", label="Method 2")
b.axhline(1, color=GREY, lw=1.2, ls="--")
b.set_xticks(x, [r["servo"] for r in rows])
b.set(title="Walking at 8 cm/s on flat ground: load of every servo", ylabel="torque / rated torque", ylim=(0, 1.45))
b.legend(frameon=False, loc="upper right", ncols=2)
for q in (a, b):
    q.grid(axis="y", color="#e6e9ee", lw=0.8)
    q.set_axisbelow(True)
rows, d = read("uneven_tests.csv")
c = fig.add_subplot(g[:, 1])
z = np.array(list(d.values())).T
c.imshow(z, cmap=LinearSegmentedColormap.from_list("w", ["#f4f6f9", "#2563c9"]), vmin=0, vmax=5, aspect="auto")
for i in range(z.shape[0]):
    for j in range(z.shape[1]):
        c.text(j, i, f"{z[i, j]:.0f}", ha="center", va="center", color="white" if z[i, j] >= 3 else INK, fontsize=11)
c.set_xticks(range(2), ["Method 1", "Method 2"])
c.set_yticks(range(len(rows)), [r["test"] for r in rows])
c.xaxis.tick_top()
c.tick_params(length=0)
for s in c.spines.values():
    s.set_visible(False)
c.set_title("Runs of 40 s without a fall, out of 5, at 8 cm/s", pad=12)
fig.savefig(IMG / "training_rough.png", dpi=130)
