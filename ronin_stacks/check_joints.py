"""Automatic joint sweep for any Ronin stack: every joint goes home -> max -> min -> home in turn.

    python check_joints.py                               # humanoid, pelvis pinned, all joints
    python check_joints.py --stack desk_bimanual
    python check_joints.py --joint legR_elbow_flex       # one joint only
    python check_joints.py --free                        # floating stacks: stand on the floor
    python check_joints.py --raw                         # original XML (soles-only collision)
    python check_joints.py --list                        # print joints and limits, then exit

The terminal prints the joint being swept and warns when it fails to reach its target
(blocked by a collision, too weak against gravity, etc.). For hand control use joint_sliders.py.
"""

import argparse
import math
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

HERE = Path(__file__).resolve().parent
STACKS = ["humanoid", "biped", "desk_bimanual", "desk_companion"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stack", default="humanoid", choices=STACKS)
    ap.add_argument("--joint")
    ap.add_argument("--free", action="store_true")
    ap.add_argument("--raw", action="store_true")
    ap.add_argument("--key", help="start keyframe name (default: the first one)")
    ap.add_argument("--period", type=float, default=4.0, help="seconds per joint")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    scene = HERE / f"ronin_{args.stack}_scene.xml"
    path = HERE / f"ronin_{args.stack}.xml" if args.raw or not scene.exists() else scene
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)

    joints = []
    for a in range(m.nu):
        j = m.actuator_trnid[a, 0]
        lo, hi = m.jnt_range[j] if m.jnt_limited[j] else (-math.pi, math.pi)
        joints.append((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j), m.jnt_qposadr[j], a, lo, hi))

    if args.list:
        print(f"{path.name}\n{'#':>2}  {'joint':26s} {'min deg':>8} {'max deg':>8}")
        for i, (n, _, _, lo, hi) in enumerate(joints):
            print(f"{i:2d}  {n:26s} {math.degrees(lo):8.1f} {math.degrees(hi):8.1f}")
        return

    k = 0
    if args.key:
        k = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, args.key)
        if k < 0:
            raise SystemExit(f"no keyframe {args.key!r}")
    if m.nkey:
        mujoco.mj_resetDataKeyframe(m, d, k)
    home = d.ctrl.copy()
    floating = m.njnt > 0 and m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
    pin = floating and not args.free
    if pin:
        d.qpos[2] += 0.25
    mujoco.mj_forward(m, d)
    root_q = d.qpos[:7].copy()

    sweep = [j for j in joints if not args.joint or j[0] == args.joint]
    if not sweep:
        raise SystemExit(f"unknown joint {args.joint!r}; see --list")
    print(f"model {path.name}  pinned={pin}")

    with mujoco.viewer.launch_passive(m, d) as v:
        v.opt.geomgroup[3] = 1
        v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
        t0, cur, worst = time.time(), -1, 0.0
        while v.is_running():
            ts = time.time()
            t = ts - t0
            idx = int(t // args.period) % len(sweep)
            name, adr, a, lo, hi = sweep[idx]
            if idx != cur:
                if cur >= 0 and worst > math.radians(5):
                    print(f"      ! {sweep[cur][0]} lagged its target by up to {math.degrees(worst):.0f} deg")
                cur, worst = idx, 0.0
                d.ctrl[:] = home
                print(f"[{idx + 1}/{len(sweep)}] {name:26s} {math.degrees(lo):7.1f} .. {math.degrees(hi):7.1f} deg")
            s = math.sin(2 * math.pi * (t % args.period) / args.period)
            h0 = float(np.clip(home[a], lo, hi))
            d.ctrl[a] = h0 + s * ((hi - h0) if s > 0 else (h0 - lo))
            with v.lock():
                mujoco.mj_step(m, d)
                if pin:
                    d.qpos[:7] = root_q; d.qvel[:6] = 0
            v.sync()
            if (t % args.period) > 0.3:  # ignore the first moments after switching joints
                worst = max(worst, abs(d.qpos[adr] - d.ctrl[a]) - 0.0)
            dt = m.opt.timestep - (time.time() - ts)
            if dt > 0:
                time.sleep(dt)


if __name__ == "__main__":
    main()
