"""Poses from the half kneel up to standing, calculated so that the weight is always over the left foot. Start for the search in stage.py."""
import mujoco, numpy as np
from scipy.optimize import least_squares
import env as G, stage as S

def make():
    r = S.robot("half"); m, d = r.m, r.d; adr = lambda n: m.jnt_qposadr[m.joint(n).id]; ra = np.radians
    z = np.load(G.HERE / "halfkneel.npz"); base = z["qpos"].copy(); arms = {n: base[adr(n)] for s in ("left", "right") for n in [f"{s}_{a}" for a in G.ARM]}
    names = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle_pitch", "left_ankle_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle_pitch", "right_ankle_roll"]
    I = [adr(n) for n in names]; lo, hi = m.jnt_range[[m.joint(n).id for n in names]].T
    sL, sR = r.soles
    def put(x):
        q = base.copy(); q[:3] = 0; q[3:7] = [np.cos(x[0] / 2) * np.cos(x[1] / 2), np.sin(x[0] / 2) * np.cos(x[1] / 2), np.cos(x[0] / 2) * np.sin(x[1] / 2), 0]
        q[I] = x[2:]; d.qpos[:] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d); mujoco.mj_transmission(m, d)
    out = []; x = np.r_[0.15, 0, np.clip(base[I], lo + .01, hi - .01)]
    # knee of the front leg, where the right foot is behind the left (m), how high it is (m), share of the weight already over the front foot
    for knee, back, up, share in ((55, .16, .03, .55), (48, .15, .02, 1.0), (40, .08, .035, 1.0), (28, .0, .025, 1.0), (15, .0, .002, .5)):
        def miss(x):
            put(x); f, g, c = d.geom_xpos[sL], d.geom_xpos[sR], d.subtree_com[1]; A, B = d.geom_xmat[sL], d.geom_xmat[sR]
            return np.r_[(c[0] - (f[0] * share + g[0] * (1 - share))) * 40, (-(c[1] - f[1]) + (1 - share) * .06) * 40, A[6] * 10, A[7] * 10, A[3] * 5, (x[5] - ra(knee)) * 3, (-(g[1] - f[1]) + back) * 20, (g[2] - f[2] - up) * 20,
                         (abs(g[0] - f[0]) - .098) * 12, B[6] * 1.5, (B[7] * 1.5 if back < .1 else 0), x[1] * 1.5, (x[0] - .12) * .6, x[2] * .5, x[8] * .5]
        s = least_squares(miss, x, bounds=(np.r_[-.4, -.4, lo], np.r_[.9, .4, hi])); x = np.clip(s.x, np.r_[-.39, -.39, lo + 1e-3], np.r_[.89, .39, hi - 1e-3]); put(x)
        c = r.pose0.copy(); c[:] = z["ctrl"]; L = d.actuator_length[r.ids]; c[:6], c[10:16] = L[:6], L[10:16]; out.append(c)
        print("knee %d: left over %.1f mm" % (knee, 1000 * np.abs(miss(x)[:2]).max() / 40), "lean %.0f deg, roll %.0f" % (np.degrees(x[0]), np.degrees(x[1])), np.degrees(x[2:]).round().astype(int))
    return np.array(out)

if __name__ == "__main__":
    P = make(); np.save(G.HERE / "path_stand.npy", P)
