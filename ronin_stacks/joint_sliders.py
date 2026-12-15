"""Move every joint of any Ronin stack by hand: one slider per joint, next to the 3D viewer.

    python joint_sliders.py                       # humanoid, pelvis pinned in the air
    python joint_sliders.py --stack biped
    python joint_sliders.py --stack desk_bimanual
    python joint_sliders.py --stack desk_companion
    python joint_sliders.py --stack humanoid --free   # standing on the floor with gravity
    python joint_sliders.py --raw                 # original model (soles-only collision)

The slider sets the servo target (degrees). The number on the right is the measured joint angle;
if it lags the target, something is in the way (a collision, a joint limit or gravity).
Buttons: load any keyframe, zero all joints, mirror the right limbs onto the left, pin or free the
base, show or hide collision geoms and contact points.
"""

import argparse
import math
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import mujoco
import mujoco.viewer
import numpy as np

HERE = Path(__file__).resolve().parent
STACKS = ["humanoid", "biped", "desk_bimanual", "desk_companion"]


def model_path(stack, raw):
    scene = HERE / f"ronin_{stack}_scene.xml"
    return HERE / f"ronin_{stack}.xml" if raw or not scene.exists() else scene


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stack", default="humanoid", choices=STACKS)
    ap.add_argument("--free", action="store_true", help="do not pin the floating base")
    ap.add_argument("--raw", action="store_true", help="use the original XML, not the collision scene")
    args = ap.parse_args()

    path = model_path(args.stack, args.raw)
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    floating = m.njnt > 0 and m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
    print(f"model: {path.name}  ({m.nu} actuated joints, floating base: {floating})")

    acts = []  # (actuator id, joint name, qpos adr, lo, hi)
    for a in range(m.nu):
        j = m.actuator_trnid[a, 0]
        lo, hi = m.jnt_range[j] if m.jnt_limited[j] else (-math.pi, math.pi)
        acts.append((a, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j), m.jnt_qposadr[j], lo, hi))

    state = {"pin": floating and not args.free, "root": None}

    def load_key(k):
        mujoco.mj_resetDataKeyframe(m, d, k) if m.nkey else mujoco.mj_resetData(m, d)
        if state["pin"]:
            d.qpos[2] += 0.25
        mujoco.mj_forward(m, d)
        state["root"] = d.qpos[:7].copy() if floating else None
        for (a, *_), var in zip(acts, vars_):
            var.set(round(math.degrees(d.ctrl[a]), 1))

    # ---------------------------------------------------------------- Tk panel
    root = tk.Tk()
    root.title(f"Ronin joints - {args.stack}")
    top = ttk.Frame(root, padding=6); top.pack(fill="x")
    keys = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_KEY, k) for k in range(m.nkey)] or ["(none)"]
    key_var = tk.StringVar(value=keys[0])
    ttk.Label(top, text="Keyframe").pack(side="left")
    ttk.Combobox(top, textvariable=key_var, values=keys, width=20, state="readonly").pack(side="left", padx=4)
    ttk.Button(top, text="Load", command=lambda: load_key(max(keys.index(key_var.get()), 0))).pack(side="left")
    ttk.Button(top, text="Zero all", command=lambda: [v.set(0.0) for v in vars_]).pack(side="left", padx=4)

    def mirror_right_to_left():
        names = {n: i for i, (_, n, *_r) in enumerate(acts)}
        for i, (_, n, *_r) in enumerate(acts):
            for grp in ("arm", "leg"):
                if n.startswith(grp + "R_") and (grp + "L_" + n[4:]) in names:
                    vars_[names[grp + "L_" + n[4:]]].set(-vars_[i].get())  # left q mirrors right -q
    ttk.Button(top, text="Mirror R->L", command=mirror_right_to_left).pack(side="left")

    pin_var = tk.BooleanVar(value=state["pin"])
    col_var = tk.BooleanVar(value=True)
    con_var = tk.BooleanVar(value=True)
    if floating:
        def toggle_pin():
            state["pin"] = pin_var.get()
            state["root"] = d.qpos[:7].copy()
        ttk.Checkbutton(top, text="Pin base", variable=pin_var, command=toggle_pin).pack(side="left", padx=6)
    ttk.Checkbutton(top, text="Collision geoms", variable=col_var).pack(side="left")
    ttk.Checkbutton(top, text="Contacts", variable=con_var).pack(side="left", padx=4)

    body = ttk.Frame(root, padding=6); body.pack(fill="both", expand=True)
    groups = {}
    for i, (_, n, *_r) in enumerate(acts):
        g = n.split("_")[0]
        groups.setdefault(g, []).append(i)
    vars_, readouts = [None] * len(acts), [None] * len(acts)
    for col, (g, idxs) in enumerate(groups.items()):
        frame = ttk.LabelFrame(body, text=g, padding=4)
        frame.grid(row=0, column=col, sticky="n", padx=3)
        for r, i in enumerate(idxs):
            a, n, adr, lo, hi = acts[i]
            short = n[len(g) + 1:] or n
            ttk.Label(frame, text=short, width=14).grid(row=2 * r, column=0, columnspan=2, sticky="w")
            v = tk.DoubleVar(value=0.0)
            tk.Scale(frame, variable=v, from_=math.degrees(lo), to=math.degrees(hi), resolution=0.5,
                     orient="horizontal", length=190, showvalue=True).grid(row=2 * r + 1, column=0)
            ro = ttk.Label(frame, text="", width=7)
            ro.grid(row=2 * r + 1, column=1)
            vars_[i], readouts[i] = v, ro
    status = ttk.Label(root, text="", padding=4); status.pack(fill="x")

    load_key(0)
    alive = {"tk": True}
    root.protocol("WM_DELETE_WINDOW", lambda: alive.update(tk=False))

    # ---------------------------------------------------------------- sim + viewer loop (main thread)
    with mujoco.viewer.launch_passive(m, d) as v:
        last_ui = 0.0
        while v.is_running() and alive["tk"]:
            t0 = time.time()
            for (a, *_), var in zip(acts, vars_):
                d.ctrl[a] = math.radians(var.get())
            with v.lock():
                mujoco.mj_step(m, d)
                if floating and state["pin"]:
                    d.qpos[:7] = state["root"]; d.qvel[:6] = 0
                v.opt.geomgroup[3] = col_var.get()
                v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = con_var.get()
                v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = con_var.get()
            v.sync()
            if t0 - last_ui > 1 / 30:
                last_ui = t0
                for i, (a, n, adr, lo, hi) in enumerate(acts):
                    q = math.degrees(d.qpos[adr])
                    lag = abs(q - vars_[i].get()) > 3
                    readouts[i].configure(text=f"{q:6.1f}", foreground="red" if lag else "black")
                self_c = sum(1 for c in d.contact[: d.ncon] if m.geom_bodyid[c.geom1] and m.geom_bodyid[c.geom2])
                status.configure(text=f"contacts: {d.ncon} (robot-robot: {self_c})   "
                                      f"red angle = joint not reaching its target")
                root.update()
            dt = m.opt.timestep - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
    try:
        root.destroy()
    except tk.TclError:
        pass


if __name__ == "__main__":
    main()
