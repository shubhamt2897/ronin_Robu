"""Automatic walking tests. Prints a table and saves a report, including whether one knee servo is enough.

    python evaluate.py                          # the policy that comes with the repo
    python evaluate.py --run walk1              # your own run
    python evaluate.py --run walk1 --two-knee   # same policy, two servos on each knee
    python evaluate.py --method planned         # the planned gait without RL, for comparison
    python evaluate.py --method rewards --robot biped     # the policy of learning_v2
    python evaluate.py --delay 40               # commands reach the servos 40 ms late
    python evaluate.py --only slope             # only tests with "slope" in the name
    python evaluate.py --video                  # also save a GIF of each test

Load is the average servo torque compared with the servo's rating. Above 1.0 the servo overheats in the long run.
"""
import argparse
import os
import time

import numpy as np

import config as C
import methods

S, S_UNEVEN = 12.0, 40.0   # seconds per test. Longer on uneven ground, because many falls come late
# name, commands [(time, forward cm/s, left cm/s, turn left deg/s)], conditions
PUSH = 5 if C.BIPED else 10       # N for 0.1 s. The biped weighs less than half
TESTS = [
    ("stand still",             [(0, 0, 0, 0)], {}),
    ("slow walk 4 cm/s",        [(0, 4, 0, 0)], {}),
    ("walk 8 cm/s",             [(0, 8, 0, 0)], {}),
    ("walk 12 cm/s",            [(0, 12, 0, 0)], {}),
    ("fast walk 16 cm/s",       [(0, 16, 0, 0)], {}),
    ("backwards 4 cm/s",        [(0, -4, 0, 0)], {}),
    ("sideways left 3 cm/s",    [(0, 0, 3, 0)], {}),
    ("sideways right 3 cm/s",   [(0, 0, -3, 0)], {}),
    ("curve left 12 deg/s",     [(0, 8, 0, 12)], {}),
    ("curve right 12 deg/s",    [(0, 8, 0, -12)], {}),
    ("stop and go",             [(0, 10, 0, 0), (4, 0, 0, 0), (7, 10, 0, 0)], {}),
    ("speed changes",           [(0, 4, 0, 0), (3, 14, 0, 0), (6, 6, 0, 0), (9, 12, 0, 0)], {}),
    ("slope up 2 deg",          [(0, 8, 0, 0)], dict(slope=(2, 0))),
    ("slope down 2 deg",        [(0, 8, 0, 0)], dict(slope=(-2, 0))),
    ("slope sideways 2 deg",    [(0, 8, 0, 0)], dict(slope=(0, 2))),
    ("slope up 4 deg",          [(0, 8, 0, 0)], dict(slope=(4, 0))),
    ("slope down 4 deg",        [(0, 8, 0, 0)], dict(slope=(-4, 0))),
    ("rough ground 5 mm",       [(0, 8, 0, 0)], dict(ground="bumps", height=5)),
    ("rough ground 10 mm",      [(0, 8, 0, 0)], dict(ground="bumps", height=10)),
    ("small steps 5 mm",        [(0, 8, 0, 0)], dict(ground="steps", height=5)),
    ("small steps 10 mm",       [(0, 8, 0, 0)], dict(ground="steps", height=10)),
    ("hills 20 mm",             [(0, 8, 0, 0)], dict(ground="hills", height=20)),
    ("hills 40 mm",             [(0, 8, 0, 0)], dict(ground="hills", height=40)),
    ("road bump 20 mm",         [(0, 8, 0, 0)], dict(ground="road_bump", height=20)),
    ("road bump 30 mm",         [(0, 8, 0, 0)], dict(ground="road_bump", height=30)),
    ("platform 10 mm",          [(0, 8, 0, 0)], dict(ground="platform", height=10)),
    ("platform 20 mm",          [(0, 8, 0, 0)], dict(ground="platform", height=20)),
    ("slippery floor",          [(0, 8, 0, 0)], dict(friction=0.45)),
    (f"push from behind {PUSH} N",   [(0, 8, 0, 0)], dict(push=(PUSH, 0))),
    (f"push from the front {PUSH} N", [(0, 8, 0, 0)], dict(push=(PUSH, 180))),
    (f"push from the side {PUSH} N", [(0, 8, 0, 0)], dict(push=(PUSH, 90))),
    ("weak battery, 80 % torque", [(0, 8, 0, 0)], dict(strength=0.8)),
    ("300 g extra weight",      [(0, 8, 0, 0)], dict(payload=0.3)),
    ("joint errors 1 deg",      [(0, 8, 0, 0)], dict(joint_error=1.0)),
    ("joint errors 2 deg",      [(0, 8, 0, 0)], dict(joint_error=2.0)),
]
# --uneven: harder ground, each at 8 cm/s
UNEVEN = [(f"{n} {h} mm", [(0, 8, 0, 0)], dict(ground=g, height=h)) for n, g, hs in (
    ("rough ground", "bumps", (10, 15, 20)), ("small steps", "steps", (10, 15, 20)), ("hills", "hills", (20, 40)), ("cobblestones", "cobbles", (4, 7, 10)))
    for h in hs]
SERVO = ("hip yaw", "hip roll", "hip pitch", "knee", "ankle A", "ankle B")


def start_test(w, cond, two_knee, seed):
    """Sets up one test. Also used by the buttons in play.py."""
    cond = dict(cond)
    push, err = cond.pop("push", None), cond.pop("joint_error", 0.0)
    w.setup(two_knee=two_knee, seed=seed, **cond)
    rng = np.random.default_rng(seed)
    w.zero = np.radians(err) * rng.choice([-1, 1], (1, 12))
    w.reset()
    return push


def command_at(cmds, t):
    c = [c for c in cmds if c[0] <= t][-1]
    return c[1] / 100, c[2] / 100, np.radians(c[3])


def run_test(w, cmds, cond, two_knee, seed, frame=None):
    push = start_test(w, cond, two_knee, seed)
    asked = []
    while w.time < S and not w.fallen:
        w.command(*command_at(cmds, w.time))
        if push and any(abs(w.time - t) < 1e-6 for t in (4.0 + 0.16 * seed, 8.0 + 0.16 * seed)):
            w.push(*push)
        w.step()
        asked.append(w.clock.cmd[0].copy())
        if frame:
            frame()
    x, asked = np.array(w.log), np.array(asked)
    n = len(x)
    late = x[min(n - 1, 100):]                   # skip the first 2 s
    cyc = min(n, 200)
    unit = np.array([100, 100, np.degrees(1)])
    ask, got = asked[-cyc:].mean(0) * unit, x[-cyc:, :3].mean(0) * unit
    load = np.sqrt(late[:, 6:18].mean(0)).reshape(2, 6).max(0)
    return dict(ok=not w.fallen, time=w.time, ask=ask, got=got, tilt=np.percentile(late[:, 3], 95),
                timing=late[:, 5].mean() * 100, knee=late[:, 4].mean(), load=load)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--stage", choices=("walk", "rough", "obstacles"), default="walk", help="rough: the policy trained on rougher ground. obstacles: feet lifted higher, road bumps and platforms")
    p.add_argument("--robot", choices=("humanoid", "biped"), default="humanoid", help="biped: legs and pelvis only")
    p.add_argument("--version", choices=("v0.12.3", "v0.12.2", "v0.12.1", "v0.12", "v0.11"), default="v0.12.3", help="robot version")
    p.add_argument("--run", help="name in runs/. Without it, the policy that comes with the repo is used")
    p.add_argument("--two-knee", action="store_true")
    p.add_argument("--hands", choices=("jaw", "three_finger"), default=C.HANDS)
    p.add_argument("--short-arms", action="store_true", default=C.SHORT_ARMS)
    p.add_argument("--plan-only", action="store_true", help="the same as --method planned")
    methods.arguments(p)
    p.add_argument("--uneven", action="store_true", help="only uneven ground, up to 20 mm, with cobblestones, 40 s each")
    p.add_argument("--only", default="")
    p.add_argument("--repeats", type=int, default=5)
    p.add_argument("--video", action="store_true")
    a = p.parse_args()
    if a.uneven:
        global S
        S = S_UNEVEN
    from sim import Walker
    if a.plan_only:
        a.method = "planned"
    policy, new, _ = methods.load(a.method, a.run)
    two = a.two_knee or policy.two_knee
    label = {"planned": "planned gait only", "rewards": "from rewards, " + (a.run or "pretrained")}.get(a.method, a.run or "pretrained") + (", two knee servos" if two else ", one knee servo")
    if C.BIPED:
        label += ", biped"
    label += "" if C.V11 else ", " + C.VERSION
    if a.hands != C.HANDS:
        label += ", " + a.hands.replace("_", " ") + " hands"
    if a.short_arms:
        label += ", short arms"
    if a.delay != 10:
        label += f", {a.delay:.0f} ms late"
    w = Walker(policy, two, a.hands, a.short_arms)
    w.new_policy, w.method, w.delay = new, a.method, a.delay / 1000 / C.SIM_DT
    if a.uneven:
        label += ", uneven ground"
    out = C.HERE / "results" / label.replace(", ", "_").replace(" ", "_")
    out.mkdir(parents=True, exist_ok=True)
    head = f"{'test':27s} {'stayed up':>9s} {'asked for / got':>22s} {'lean':>5s} {'step':>5s} | load: " + " ".join(f"{s:>9s}" for s in SERVO)
    print(f"Testing: {label}\n{head}\n{'':27s} {'':>9s} {'cm/s, turns in deg/s':>22s} {'deg':>5s} {'%':>5s}")
    rows, t0 = [], time.time()
    for name, cmds, cond in UNEVEN if a.uneven else TESTS:
        if a.only and a.only not in name:
            continue
        reps = [run_test(w, cmds, cond, two, k) for k in range(a.repeats)]
        up = sum(r["ok"] for r in reps)
        mean = {k: np.nanmean([r[k] for r in reps], 0) for k in reps[0]}
        rows.append((name, up, len(reps), mean))
        print(f"{name:27s} {up:>5d}/{len(reps):<3d} {speeds(mean):>22s} {mean['tilt']:5.1f} {mean['timing']:5.0f} |       "
              + " ".join(f"{v:9.2f}{'*' if v > C.LOAD_LIMIT else ' '}"[:10].rjust(9) for v in mean["load"]), flush=True)
        if a.video:
            film(w, cmds, cond, two, out / (name.replace(" ", "_").replace("/", "p").replace("%", "pct").replace(",", "") + ".gif"))
    verdict = judge(rows, two)
    print("\n" + verdict + f"\n({time.time()-t0:.0f} s, saved in {out})")
    with open(out / "report.md", "w", encoding="utf-8") as f:
        f.write(f"# Walking tests: {label}\n\n{f'Rounds of training: {new.rounds}' if a.method == 'rewards' else f'Trained steps: {policy.steps/1e6:.1f} million'}. Load above 1.0 means the servo "
                f"overheats in the long run.\n\n| Test | Stayed up | Asked for / got (cm/s, turns in deg/s) | Lean deg | Steps in time % | "
                + " | ".join(SERVO) + " |\n|---|---|---|---:|---:|" + "---:|" * 6 + "\n")
        for n, up, k, r in rows:
            f.write(f"| {n} | {up}/{k} | {speeds(r)} | {r['tilt']:.1f} | {r['timing']:.0f} | "
                    + " | ".join(f"{v:.2f}" for v in r["load"]) + " |\n")
        f.write("\n" + verdict.replace("\n", "\n\n") + "\n")


def speeds(r):
    """Forward speed, plus sideways and turning where they were asked for."""
    out = f"{r['ask'][0]:.0f} / {r['got'][0]:.1f}"
    for i, n in ((1, "side"), (2, "turn")):
        if abs(r["ask"][i]) > 0.5:
            out += f", {n} {r['ask'][i]:.0f} / {r['got'][i]:.1f}"
    return out


def judge(rows, two):
    up, n = sum(r[1] for r in rows), sum(r[2] for r in rows)
    text = [f"Stayed up in {up} of {n} runs."]
    walk = [r for r in rows if "walk" in r[0]]
    if walk:
        for i, s in enumerate(SERVO):
            worst = max(r[3]["load"][i] for r in walk)
            if worst > C.LOAD_LIMIT:
                fine = [r[0] for r in walk if r[3]["load"][i] <= C.LOAD_LIMIT]
                text.append(f"{s}: too much load for long walks (up to {worst:.2f} x rated)"
                            + (f", fine in: {', '.join(fine)}." if fine else " at every walking speed."))
        knee = [r[3]["load"][3] for r in walk]
        if two:
            text.append(f"Two knee servos: highest knee load {max(knee):.2f} x rated.")
        elif max(knee) <= C.LOAD_LIMIT:
            text.append("One knee servo is enough for these walking speeds.")
        else:
            text.append("One knee servo is above its rating. Compare with --two-knee.")
    return "\n".join(text)


def film(w, cmds, cond, two, path, seconds=6, size=(360, 480)):
    import mujoco
    from PIL import Image
    r = mujoco.Renderer(w.m, *size)
    opt, cam, frames, n = mujoco.MjvOption(), mujoco.MjvCamera(), [], [0]
    opt.geomgroup[3] = opt.sitegroup[5] = 0
    cam.distance, cam.azimuth, cam.elevation = 1.35, 130, -12

    def frame():
        n[0] += 1
        if n[0] % 3 == 0 and w.time < seconds:
            cam.lookat[:] = [w.d.qpos[0], w.d.qpos[1], 0.36]
            r.update_scene(w.d, cam, opt)
            frames.append(Image.fromarray(r.render()).quantize(96))
    run_test(w, cmds, cond, two, 0, frame)
    r.close()
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=60, loop=0)


if __name__ == "__main__":
    main()
