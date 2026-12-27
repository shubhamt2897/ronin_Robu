"""Draws learning/images/training_rough.png from the histories in learning/images/training/."""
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


def smooth(y, n=5):
    return np.convolve(np.pad(y, (n // 2, n // 2), mode="edge"), np.ones(n) / n, "valid")


fig = plt.figure(figsize=(12.5, 7.4), layout="constrained")
g = fig.add_gridspec(2, 2, width_ratios=(1, 1.25))
_, d = read("method1_rough.csv")
m = d["minutes"] > 0.1
a = fig.add_subplot(g[0, 0])
a.plot(d["minutes"][m], smooth(d["falls_percent"][m]), color=BLUE, lw=2.2)
a.axvspan(0, 18, color="#eef1f5", zorder=0)
a.text(0.6, 92, "ground gets rougher", fontsize=9, color=INK)
a.set(title="Method 1, PPO: episodes that end in a fall", ylabel="%", xlabel="minutes", ylim=(0, 100), xlim=(0, None))
_, d = read("method2_rough.csv")
b = fig.add_subplot(g[1, 0])
b.plot(d["minutes"], smooth(d["lift_mm"], 3), color=ORANGE, lw=2.2)
b.set(title="Method 2, PPO after copying: foot lift gets lower", ylabel="mm, median step", xlabel="minutes on rewards alone", ylim=(0, 26), xlim=(0, None))
for x in (a, b):
    x.grid(axis="y", color="#e6e9ee", lw=0.8)
    x.set_axisbelow(True)
rows, d = read("uneven_tests.csv")
c = fig.add_subplot(g[:, 1])
z = np.array(list(d.values())).T
c.imshow(z, cmap=LinearSegmentedColormap.from_list("w", ["#f4f6f9", "#2563c9"]), vmin=0, vmax=5, aspect="auto")
for i in range(z.shape[0]):
    for j in range(z.shape[1]):
        c.text(j, i, f"{z[i, j]:.0f}", ha="center", va="center", color="white" if z[i, j] >= 3 else INK, fontsize=11)
c.set_xticks(range(4), ["Method 1\nbefore", "Method 1\nafter", "Method 2\ncopied", "Method 2\nafter rewards"])
c.set_yticks(range(len(rows)), [r["test"] for r in rows])
c.xaxis.tick_top()
c.tick_params(length=0)
for s in c.spines.values():
    s.set_visible(False)
c.set_title("Runs without a fall, out of 5, at 8 cm/s", pad=12)
fig.savefig(IMG / "training_rough.png", dpi=130)
