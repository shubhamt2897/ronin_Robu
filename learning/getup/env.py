"""Ronin on the floor: model, start positions and the score for getting up. All joints work together, arms included.

Lenient for now: every servo may use its full torque. The continuous rating is only reported, not enforced.
"""
import os
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
_argv, sys.argv = sys.argv, ["x", "--robot", "humanoid"]
_cwd = os.getcwd()
os.chdir(HERE.parent)
import mujoco
import numpy as np

import config as C
import model as M
import side_names
sys.argv = _argv
os.chdir(_cwd)

LEG = ["hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_A", "ankle_B"]
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"]
ACT = [f"{s}_{j}" for s in ("left", "right") for j in LEG + ARM]          # 20 servos
FIXED = {"wrist_roll": M.ARM_POSE["wrist_roll"], "grip": 0.0}


def hip_test(m):
    """Only a test, not the real robot: RONIN_HIP=125 lets the hips bend 125 degrees forward instead of 100."""
    h = np.radians(float(os.environ.get("RONIN_HIP", 0)))
    if h:
        m.jnt_range[m.joint("left_hip_pitch").id, 0], m.jnt_range[m.joint("right_hip_pitch").id, 1] = -h, h
        for s, k in (("left", 0), ("right", 1)):
            m.actuator_ctrlrange[m.actuator(s + "_hip_pitch").id, k] = (-h, h)[k]
    return m


def build(torque=1.0):
    s = side_names.load(C.robot_file(None), C.VERSION)
    for k in list(s.keys):
        s.delete(k)
    for g in list(s.geoms):
        if g.type == mujoco.mjtGeom.mjGEOM_MESH:
            s.delete(g)
    for x in list(s.meshes):
        s.delete(x)
    s.option.timestep, s.option.integrator, s.option.iterations = 0.004, mujoco.mjtIntegrator.mjINT_IMPLICITFAST, 10
    m = s.compile()
    for i in range(m.nu):
        n = m.actuator(i).name
        if m.actuator_gainprm[i, 0] > 200:
            soft = 0.25 if m.actuator_gainprm[i, 0] > 900 and "hip_roll" not in n else 1.0
            m.actuator_gainprm[i, 0] *= soft
            m.actuator_biasprm[i, 1] *= soft
        m.actuator_forcerange[i] *= torque
    return hip_test(m)


class Robot:
    def __init__(self, torque=1.0):
        self.m = m = build(torque)
        self.d = mujoco.MjData(m)
        self.ids = np.array([m.actuator(a).id for a in ACT])
        r = np.load(C.HERE / "learning_v2" / "stand_humanoid.npz")
        full, act = M.full_model() if hasattr(M, "full_model") else None, r["stand"]
        q = m.qpos0.copy()
        for j in range(m.njnt):                                    # the standing pose, by joint name
            pass
        self.stand = np.zeros(m.nu)
        self.stand[self.ids[[0, 1, 2, 3, 4, 5, 10, 11, 12, 13, 14, 15]]] = act
        for n, v in {**M.ARM_POSE}.items():
            self.stand[m.actuator("left_" + n).id], self.stand[m.actuator("right_" + n).id] = v, -v
        self.pelvis, self.head = m.body("pelvis").id, m.body("head").id
        self.hold = [i for i in range(m.nu) if i not in self.ids]
        self.tilt = 0.0

    def drop(self, how, seed=0):
        """Lies down: 'front' or 'back'. Falls the last centimetres and comes to rest with limp-ish joints in the hanging pose."""
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        for i in range(m.nu):
            if m.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT:
                d.qpos[m.jnt_qposadr[m.actuator_trnid[i, 0]]] = self.stand[i]
        a = np.pi / 2 * (1 if how == "front" else -1)             # forward is -y, so about x
        d.qpos[3:7] = [np.cos(a / 2), np.sin(a / 2), 0, 0]
        d.qpos[:3] = 0
        mujoco.mj_forward(m, d)
        low = min(d.geom_xpos[g][2] - m.geom_rbound[g] for g in range(m.ngeom) if m.geom_contype[g] and m.geom_bodyid[g])
        d.qpos[2] -= low - 0.005
        d.ctrl[:] = self.stand
        for _ in range(int(1.5 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        return d.qpos.copy(), d.qvel.copy()


if __name__ == "__main__":
    import time
    r = Robot()
    m, d = r.m, r.d
    for how in ("front", "back"):
        q, v = r.drop(how)
        up = d.xmat[r.pelvis].reshape(3, 3)
        print(how, "pelvis z axis", up[:, 2].round(2), "forward (-y)", (-up[:, 1]).round(2), "head height %.2f, pelvis com %.2f" % (d.xpos[r.head][2], d.xipos[r.pelvis][2]), "still:", abs(v).max().round(2))
    t = time.time()
    for _ in range(1000):
        mujoco.mj_step(m, d)
    print("%.0f steps a second on one core" % (1000 / (time.time() - t)))
