"""Joint checker for the Ronin MJCF models.

Usage (from the ronin_stacks folder, in an env with mujoco, e.g. humanoid_locomotion):

    python check_joints.py                      # pinned in the air, sweeps every joint one by one
    python check_joints.py --joint legR_elbow_flex   # sweep only this joint
    python check_joints.py --manual             # no sweeping: drag the sliders in the viewer's
                                                #   right-hand "Control" panel yourself
    python check_joints.py --free               # not pinned: stands on the floor (gravity on)
    python check_joints.py --model ronin_biped.xml

Options:
    --free       let the robot stand/fall instead of pinning the pelvis in the air
    --collide    also make every mesh collide with the floor (not just the soles);
                 robot-vs-robot self-collision stays off
    --key NAME   start keyframe (default: first keyframe in the file)
    --period S   seconds per joint sweep (default 4)
    --list       just print all joints with ranges and exit
"""

import argparse
import math
import time

import mujoco
import mujoco.viewer
import numpy as np


def enable_floor_collision(m):
    """Let every robot geom collide with the floor, without enabling self-collision.

    Floor has contype=1, conaffinity=1. Robot geoms get contype=2, conaffinity=1:
      robot-floor : floor.contype(1) & robot.conaffinity(1) -> collide
      robot-robot : 2 & 1 = 0 both ways                    -> no contact
    """
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    for g in range(m.ngeom):
        if g == floor or m.geom_bodyid[g] == 0:
            continue
        m.geom_contype[g] = 2
        m.geom_conaffinity[g] = 1


def joint_table(m):
    """Hinge/slide joints that have a position actuator: (name, joint id, actuator id, lo, hi)."""
    rows = []
    for a in range(m.nu):
        if m.actuator_trntype[a] != mujoco.mjtTrn.mjTRN_JOINT:
            continue
        j = m.actuator_trnid[a, 0]
        lo, hi = m.jnt_range[j] if m.jnt_limited[j] else (-math.pi, math.pi)
        rows.append((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j), j, a, lo, hi))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="ronin_humanoid.xml")
    ap.add_argument("--joint", help="sweep only this joint")
    ap.add_argument("--manual", action="store_true")
    ap.add_argument("--free", action="store_true")
    ap.add_argument("--collide", action="store_true")
    ap.add_argument("--key")
    ap.add_argument("--period", type=float, default=4.0)
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(args.model)
    d = mujoco.MjData(m)
    joints = joint_table(m)

    if args.list:
        print(f"{'#':>2}  {'joint':28s} {'min(rad)':>9} {'max(rad)':>9} {'min(deg)':>9} {'max(deg)':>9}")
        for i, (n, _, _, lo, hi) in enumerate(joints):
            print(f"{i:2d}  {n:28s} {lo:9.3f} {hi:9.3f} {math.degrees(lo):9.1f} {math.degrees(hi):9.1f}")
        return

    if args.collide:
        enable_floor_collision(m)

    # Start from a keyframe (the viewer's default qpos0 collapses the robot).
    if m.nkey:
        k = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, args.key) if args.key else 0
        if k < 0:
            raise SystemExit(f"no keyframe named {args.key!r}")
        mujoco.mj_resetDataKeyframe(m, d, k)
        print(f"start pose: keyframe '{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_KEY, k)}'")
    home_ctrl = d.ctrl.copy()

    has_free = m.njnt > 0 and m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
    pin = has_free and not args.free
    if pin:
        d.qpos[2] += 0.3  # lift so the legs can swing freely
    mujoco.mj_forward(m, d)
    root_qpos = d.qpos[:7].copy()

    if args.joint:
        sweep = [r for r in joints if r[0] == args.joint]
        if not sweep:
            raise SystemExit(f"unknown joint {args.joint!r}; run with --list")
    else:
        sweep = joints

    print(f"pinned={pin}  collide_all_meshes={args.collide}  manual={args.manual}")
    if args.manual:
        print("Open the right panel -> 'Control' and drag the sliders.")

    with mujoco.viewer.launch_passive(m, d) as v:
        v.opt.geomgroup[3] = 1  # show the red sole collision boxes
        v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
        v.opt.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = True

        t0 = time.time()
        current = -1
        while v.is_running():
            step_start = time.time()
            if not args.manual:
                t = time.time() - t0
                idx = int(t // args.period) % len(sweep)
                name, j, a, lo, hi = sweep[idx]
                if idx != current:
                    current = idx
                    d.ctrl[:] = home_ctrl
                    print(f"[{idx + 1}/{len(sweep)}] {name:28s} range {math.degrees(lo):7.1f} .. {math.degrees(hi):7.1f} deg")
                # home -> max -> min -> home over one period
                phase = (t % args.period) / args.period
                s = math.sin(2 * math.pi * phase)
                home = float(np.clip(home_ctrl[a], lo, hi))
                d.ctrl[a] = home + s * ((hi - home) if s > 0 else (home - lo))

            with v.lock():
                mujoco.mj_step(m, d)
                if pin:
                    d.qpos[:7] = root_qpos
                    d.qvel[:6] = 0
            v.sync()

            dt = m.opt.timestep - (time.time() - step_start)
            if dt > 0:
                time.sleep(dt)


if __name__ == "__main__":
    main()
