"""Jog the joints of any Ronin version with MuJoCo's built-in Control sliders (right-hand panel).

    python jog.py                             # humanoid, newest version
    python jog.py biped                       # humanoid | biped | desk_bimanual | desk_companion
    python jog.py humanoid --version v0.8     # an older version
    python jog.py humanoid --hands three_finger
    python jog.py humanoid --free             # don't pin the pelvis (it stands on the floor)
"""

import argparse
import time
from pathlib import Path

import mujoco

HERE = Path(__file__).resolve().parent
NEWEST = "v0.12.3"


def scene(stack, version=NEWEST, hands="jaw"):
    """Robot file of a stack: the one with the same hand on both arms where there is one."""
    d = HERE / version
    names = [f"ronin_{stack}_{version}_{hands}_scene.xml", f"ronin_{stack}_{version}_scene.xml", f"ronin_{stack}_scene.xml"]
    for n in names:
        if (d / n).exists():
            return d / n
    raise SystemExit(f"{version} has no {stack}. It has: " + ", ".join(sorted(p.name for p in d.glob("*_scene.xml"))))


def main():
    versions = sorted(p.name for p in HERE.glob("v*") if p.is_dir())
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stack", nargs="?", default="humanoid", choices=["humanoid", "biped", "desk_bimanual", "desk_companion"])
    ap.add_argument("--version", default=NEWEST, choices=versions)
    ap.add_argument("--hands", default="jaw", choices=["jaw", "three_finger"])
    ap.add_argument("--free", action="store_true")
    args = ap.parse_args()

    import mujoco.viewer
    path = scene(args.stack, args.version, args.hands)
    print(path.name)
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)  # start in the standing pose, not the all-zero pose

    pin = m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE and not args.free
    if pin:
        d.qpos[2] += 0.25  # lift the pelvis so the legs can swing freely
    root = d.qpos[:7].copy()

    with mujoco.viewer.launch_passive(m, d) as v:
        while v.is_running():
            t = time.time()
            with v.lock():
                mujoco.mj_step(m, d)
                if pin:
                    d.qpos[:7], d.qvel[:6] = root, 0
            v.sync()
            time.sleep(max(0, m.opt.timestep - (time.time() - t)))


if __name__ == "__main__":
    main()
