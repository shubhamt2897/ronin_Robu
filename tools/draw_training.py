"""Draws learning/images/training_two_methods.png: what goes into each policy, its network, and what comes out."""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch

INK, GREY, ORANGE, BLUE, PALE = "#1d2733", "#6b6b6b", "#d9620f", "#2563c9", "#eef1f5"
plt.rcParams.update({"font.size": 11, "text.color": INK})
fig, axes = plt.subplots(2, 1, figsize=(13, 9.6), layout="constrained")


def box(ax, x, y, w, h, text, col=PALE, edge=GREY, **k):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08", fc=col, ec=edge, lw=1.3))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", **k)


def arrow(ax, a, b, col=INK):
    ax.annotate("", b, a, arrowprops=dict(arrowstyle="-|>", color=col, lw=1.8, shrinkA=0, shrinkB=0))


def net(ax, x0, x1, y, sizes, col, half=1.55):
    """The network as a network. Only some neurons of each layer are drawn."""
    xs = np.linspace(x0, x1, len(sizes))
    most = max(sizes)
    P = []
    for x, s in zip(xs, sizes):
        k = int(np.clip(round(12 * (s / most) ** 0.45), 4, 12))
        P.append([(x, y + v) for v in np.linspace(-1, 1, k) * half * k / 12])
    for A, B in zip(P, P[1:]):
        for a in A:
            for b in B:
                ax.plot(*zip(a, b), color=col, lw=0.35, alpha=0.35, zorder=1)
    for p, s in zip(P, sizes):
        ax.scatter(*zip(*p), s=52, color="white", edgecolor=col, lw=1.6, zorder=2)
        ax.text(p[0][0], y - half - 0.32, str(s), ha="center", fontsize=10, color=INK)


for ax in axes:
    ax.set(xlim=(0, 16.2), ylim=(-0.75, 4.6), aspect="equal")
    ax.axis("off")

a, b = axes
a.set_title("1. Plan and corrections", loc="left", fontsize=15, fontweight="bold")
box(a, 0.1, 2.75, 3.3, 1.2, "This moment\nIMU, servo angles and speeds,\nspeed asked for, last outputs", fontsize=10)
box(a, 0.1, 0.55, 3.3, 1.2, "Step clock\nwhere in the step am I?", "#fdeee3", ORANGE, fontsize=10)
net(a, 5.0, 8.6, 2.25, (60, 256, 128, 12), BLUE)
arrow(a, (3.5, 3.3), (4.7, 2.6)), arrow(a, (3.5, 1.2), (4.7, 1.9))
x = np.linspace(0, 1, 100)
box(a, 9.7, -0.35, 2.5, 1.35, "")
a.plot(9.85 + 2.2 * x, 0.42 + 0.27 * np.sin(2 * np.pi * x), color=ORANGE, lw=2)
a.plot(9.85 + 2.2 * x, 0.42 + 0.27 * np.sin(2 * np.pi * x + np.pi), color=ORANGE, lw=2, ls=":")
a.text(10.95, 0.83, "planned walk", ha="center", va="center", fontsize=10)
a.plot([1.75, 1.75], [0.5, 0.05], color=ORANGE, lw=1.8)
arrow(a, (1.75, 0.05), (9.6, 0.05), ORANGE)
box(a, 9.7, 1.75, 2.5, 1.0, "small corrections\nup to 0.5 rad", fontsize=10)
arrow(a, (8.8, 2.25), (9.6, 2.25))
a.scatter([13.1], [2.25], s=620, color="white", edgecolor=INK, lw=1.6, zorder=3)
a.text(13.1, 2.23, "+", ha="center", va="center", fontsize=18, zorder=4)
arrow(a, (12.3, 2.25), (12.75, 2.25)), a.plot([12.3, 13.1], [0.3, 0.3], color=ORANGE, lw=1.8), arrow(a, (13.1, 0.3), (13.1, 1.9), ORANGE)
box(a, 14.0, 1.7, 2.0, 1.1, "12 leg servos\n50 times a second", fontsize=10), arrow(a, (13.45, 2.25), (13.9, 2.25))

b.set_title("2. From rewards", loc="left", fontsize=15, fontweight="bold")
for i in range(5)[::-1]:
    box(b, 0.1 + 0.2 * i, 1.2 + 0.32 * i, 2.7, 1.2, "" if i else "Last 5 moments (0.1 s)\nIMU, servo angles and\nspeeds, speed asked for,\nlast output", fontsize=9.5)
net(b, 5.0, 9.4, 2.25, (225, 512, 256, 128, 12), BLUE)
arrow(b, (3.8, 2.25), (4.7, 2.25))
box(b, 10.4, 1.75, 2.5, 1.0, "standing pose +\noutput of the network", fontsize=10)
arrow(b, (9.65, 2.25), (10.3, 2.25)), arrow(b, (13.0, 2.25), (13.9, 2.25))
box(b, 14.0, 1.7, 2.0, 1.1, "12 leg servos\n50 times a second", fontsize=10)
b.text(5.0, 4.25, "no plan, no clock: when to step, how long and how high is all in the network", fontsize=10.5, color=INK)
fig.savefig(Path(__file__).resolve().parents[1] / "learning" / "images" / "training_two_methods.png", dpi=120)
