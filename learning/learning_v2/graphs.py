"""Graphs of a training: does it stay up, does it go as fast as asked, how high does it lift its feet, what earns and costs reward.

    python graphs.py                                   # the CPU pretraining that comes with the repo: pretrained/pretraining.png
    python graphs.py --run biped_2_uneven              # a GPU stage, from its TensorBoard files
    python graphs.py --file runs/biped_1_flat_cpu/progress.csv
"""
import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ORANGE, INK, GREY, BLUE = "#d9620f", "#1d2733", "#6b6b6b", "#2563c9"
GAIN = ("follow_speed", "follow_turn", "upright", "posture", "one_foot")
COST = ("heat", "strain", "foot_slip", "foot_drag", "bounce", "fall")


def from_csv(file):
    rows = list(csv.DictReader(open(file, newline="")))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def from_tensorboard(folder):
    """The same names as in progress.csv, from the files that mjlab and rsl_rl write."""
    from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
    e = EventAccumulator(str(folder), size_guidance={"scalars": 0})
    e.Reload()
    tags, out = e.Tags()["scalars"], {}
    find = lambda end: next((t for t in tags if t.endswith(end)), None)
    get = lambda t: (np.array([x.step for x in e.Scalars(t)], float), np.array([x.value for x in e.Scalars(t)]))
    length = find("mean_episode_length")
    if length is None:
        raise SystemExit(f"No finished episodes in {folder} yet")
    out["round"], y = get(length)
    out["seconds_upright"] = y * 0.02
    for k in GAIN + COST:
        t = find("Episode_Reward/" + k)
        if t:
            x, y = get(t)
            out[k] = np.interp(out["round"], x, y)
    for t in tags:
        if "Curriculum/terrain/" in t:
            x, y = get(t)
            out["level " + t.rsplit("/", 1)[1]] = np.interp(out["round"], x, y)
    return out


def smooth(y, n=5):
    n = min(n, len(y))
    return np.convolve(np.pad(y, (n // 2, n - 1 - n // 2), mode="edge"), np.ones(n) / n, "valid")


def names(ax, x, series, gap):
    """Writes each name at the end of its line, without overlaps."""
    order = sorted(series, key=lambda s: s[1][-1])
    y = [s[1][-1] for s in order]
    for i in range(1, len(y)):
        y[i] = max(y[i], y[i - 1] + gap)
    for (n, _, c), yy in zip(order, y):
        ax.text(x[-1] + 0.015 * (x[-1] - x[0]), yy, n, color=c, va="center", fontsize=9)


def draw(d, title, path):
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 11,
                         "axes.titlelocation": "left", "axes.edgecolor": GREY, "text.color": INK, "axes.labelcolor": INK})
    x = d["steps_M"] if "steps_M" in d else d["round"]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    (a, b), (c, e) = axes
    a.plot(x, smooth(d["seconds_upright"]), color=INK, lw=2)
    a.axhline(16, color=GREY, lw=1, ls="--")
    a.text(x[0], 16.2, "whole episode", color=GREY, fontsize=9, va="bottom")
    a.set(title="Time without a fall", ylabel="seconds", ylim=(0, 18))
    if "speed_cm_s" in d:
        b.plot(x, smooth(d["asked_cm_s"]), color=GREY, lw=1.5, ls="--")
        b.plot(x, smooth(d["speed_cm_s"]), color=ORANGE, lw=2)
        names(b, x, [("asked", smooth(d["asked_cm_s"]), GREY), ("actual", smooth(d["speed_cm_s"]), ORANGE)], 0.8)
        b.set(title="Forward speed", ylabel="cm/s", ylim=(min(0, d["speed_cm_s"].min()), None))
        c.plot(x, smooth(d["lift_mm"]), color=BLUE, lw=2)
        c.set(title="Foot lift, chosen by the policy", ylabel="mm, median step", ylim=(0, None))
    else:
        level = [k for k in d if k.startswith("level ") and k != "level mean"]
        shades = plt.cm.viridis(np.linspace(0, 0.8, max(len(level), 1)))
        s = [(k[6:], smooth(d[k]), col) for k, col in zip(level, shades)]
        for n, y, col in s:
            b.plot(x, y, color=col, lw=2)
        if s:
            names(b, x, s, 0.35)
        b.set(title="Ground level reached (0 easiest, 7 hardest)", ylabel="level", ylim=(0, 7.5))
        y = smooth(d["one_foot"])
        c.plot(x, y, color=BLUE, lw=2)
        c.set(title="Reward for balancing on one foot: does it step?", ylabel="reward per second", ylim=(0, None))
    s = [(k.replace("_", " "), smooth(d[k]), col) for k, col in
         zip([k for k in GAIN + COST if k in d], ["#0b5d3b", "#1f8a5b", "#3f7f6b", "#5c6f66", "#0a7a8a", "#a11d1d", "#b8480f", "#8a5a00", "#7d4a6b", "#5a1a4a"])]
    for i, (n, y, col) in enumerate(s):
        e.plot(x, y, color=col, lw=1.7, ls="-" if n.replace(" ", "_") in GAIN else "--")
    e.axhline(0, color=GREY, lw=0.8)
    span = max(y.max() for _, y, _ in s) - min(y.min() for _, y, _ in s)
    names(e, x, s, 0.062 * span)
    e.set(title="What earns (solid) and costs (dashed) reward", ylabel="per second")
    for ax in axes.flat:
        ax.set_xlabel("million training steps" if "steps_M" in d else "training round")
        ax.margins(x=0.01)
        ax.grid(axis="y", color="#e6e9ee", lw=0.8)
        ax.set_axisbelow(True)
    fig.suptitle(title, x=0.01, ha="left", fontsize=13, fontweight="bold")
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print("Saved", path)


def pretraining(folder, path):
    """The histories in pretrained/: copying the older walk, then rewards alone compared with starting from nothing, and the test."""
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 11,
                         "axes.titlelocation": "left", "axes.edgecolor": GREY, "text.color": INK, "axes.labelcolor": INK})
    runs = [("from nothing", from_csv(folder / "from_zero.csv"), GREY, "--"), ("copied walk first", from_csv(folder / "rewards_alone.csv"), ORANGE, "-")]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.4), layout="constrained")
    ax = axes[0, 0]
    for name, col, m in (("biped", ORANGE, "o"), ("humanoid", BLUE, "s")):
        t = from_csv(folder / f"{name}_copying.csv")
        ax.plot(t["minutes"], t["alone_cm_s"], m + "-", color=col, lw=2.2)
        ax.text(t["minutes"][-1] + 0.15, t["alone_cm_s"][-1], name, color=INK, va="center", fontsize=9)
    ax.set(title="1. Copying: speed without the teacher's help", ylabel="cm/s", xlabel="minutes of copying", ylim=(0, 13), xlim=(0, 8.3))
    panels = [("speed_cm_s", "2. Rewards alone: forward speed, biped", "cm/s", 13), ("lift_mm", "2. Rewards alone: foot lift, biped", "mm, median step", 32)]
    for ax, (key, title, unit, top) in zip(axes.flat[1:], panels):
        for name, d, col, ls in runs:
            y = smooth(d[key])
            ax.plot(d["minutes"], y, color=col, ls=ls, lw=2.2)
            ax.text(d["minutes"][-1] + 0.3, y[-1], name, color=INK, va="center", fontsize=9)
        ax.set(title=title, ylabel=unit, xlabel="minutes on rewards alone", ylim=(0, top), xlim=(0, 24))
    asked = float(np.mean([d["asked_cm_s"].mean() for _, d, _, _ in runs]))
    axes[0, 1].axhline(asked, color=INK, lw=1, ls=":")
    axes[0, 1].text(23.8, asked + 0.25, "asked, on average", fontsize=9, va="bottom", ha="right")
    ax, t = axes[1, 1], from_csv(folder / "test_speed.csv")
    ax.plot([-6, 18], [-6, 18], color=INK, lw=1, ls=":")
    for (name, y), col, m, dx in zip([(k, v) for k, v in t.items() if k != "asked"], (BLUE, ORANGE, "#a11d1d"), "osX", (-0.25, 0.25, 0)):
        ax.plot(t["asked"] + dx, y, m, color=col, ms=7, label=name)
    ax.annotate("stands still when asked\nto go slowly or backwards", (4.2, -0.1), (6.5, -4.6), fontsize=9, arrowprops=dict(arrowstyle="-", color=GREY))
    ax.set(title="3. Test: does it go as fast as asked? Biped", xlabel="asked, cm/s", ylabel="walked, cm/s", xlim=(-6, 18), ylim=(-6.5, 20), xticks=range(-4, 17, 4), yticks=range(-4, 21, 4))
    ax.legend(frameon=False, fontsize=9, loc="upper left")
    for ax in axes.flat:
        ax.grid(axis="y", color="#e6e9ee", lw=0.8)
        ax.set_axisbelow(True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print("Saved", path)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", help="a GPU run in learning_v2/runs")
    p.add_argument("--file", type=Path, help="history of one CPU pretraining")
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    if a.run:
        draw(from_tensorboard(HERE / "runs" / a.run), a.run, a.out or HERE / "runs" / a.run / "graphs.png")
    elif not a.file:
        pretraining(HERE / "pretrained", a.out or HERE / "pretrained" / "pretraining.png")
    else:
        draw(from_csv(a.file), f"CPU pretraining: {a.file.stem}", a.out or a.file.with_suffix(".png"))
