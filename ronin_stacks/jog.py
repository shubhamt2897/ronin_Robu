"""Jog the joints of a Ronin stack with MuJoCo's built-in Control sliders (right-hand panel).

    python jog.py                  # humanoid
    python jog.py biped            # humanoid | biped | desk_bimanual | desk_companion
    python jog.py humanoid --free  # don't pin the pelvis (it stands on the floor)
"""

import argparse
import time

import mujoco
import mujoco.viewer

ap = argparse.ArgumentParser()
ap.add_argument("stack", nargs="?", default="humanoid",
                choices=["humanoid", "biped", "desk_bimanual", "desk_companion"])
ap.add_argument("--free", action="store_true")
args = ap.parse_args()

m = mujoco.MjModel.from_xml_path(f"ronin_{args.stack}_scene.xml")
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
