"""Poses from kneeling on both knees to the half kneel: weight onto the right knee, left leg up and forward, foot down."""
import mujoco, numpy as np
from scipy.optimize import least_squares
import env as G, stage as S
r = S.robot("half"); m, d = r.m, r.d; adr = lambda n: m.jnt_qposadr[m.joint(n).id]; ra = np.radians
z = np.load(G.HERE / "halfkneel.npz"); base = z["qpos"].copy()
names = [f"{s}_{j}" for s in ("left", "right") for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
I = [adr(n) for n in names]; lo, hi = m.jnt_range[[m.joint(n).id for n in names]].T
sL, sR = r.soles; shR, shL = m.geom("shin_r_col").id, m.geom("shin_l_col").id
def put(x):
    q = base.copy(); q[:3] = 0; a, b = x[0] / 2, x[1] / 2
    q[3:7] = [np.cos(a) * np.cos(b), np.sin(a) * np.cos(b), np.cos(a) * np.sin(b), 0]; q[I] = x[2:]
    d.qpos[:] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d); mujoco.mj_transmission(m, d)
def ends(g):
    R, x, s = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], m.geom_size[g]; a, b = x + R[:, 2] * s[1], x - R[:, 2] * s[1]; return a, b, s[0]
def knee(side):
    j = m.body("shin_" + side).id; return d.xpos[j].copy(), d.xanchor[m.joint(("left" if side == "l" else "right") + "_knee").id].copy()
mujoco.mj_resetData(m, d); d.qpos[:] = r.begin[0]; mujoco.mj_forward(m, d)
print("kneeling: contacts", sorted({(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in d.contact[:d.ncon]}))
kR = knee("r")[1]; print("knee height %.3f, weight %.3f behind the knees, sole height %.3f" % (kR[2], -kR[1] + d.subtree_com[1][1], d.geom_xpos[sR][2]))
KH = kR[2]
out, x = [], np.r_[0, 0, np.clip(r.begin[0][I], lo + .01, hi - .01)]
#  share: weight over the right knee (1) or between the knees (.5). foot: left foot ahead of the right knee, height of its sole
for name, share, behind, foot, up, kn in (("shift", 1.0, .03, None, None, 80), ("lift", 1.0, .03, .06, .035, 80), ("forward", .9, .02, .11, .012, 75), ("down", .5, -.04, .11, .0, 70)):
    if name == "lift":
        x[4], x[5], x[6] = -1.5, 1.6, 0.0                          # start with the thigh in front, or it finds a pose with the leg behind
    def miss(x):
        put(x); k, l, c = knee("r")[1], knee("l")[1], d.subtree_com[1]; A = d.geom_xmat[sL]; f = d.geom_xpos[sL]
        side = l[0] if foot is None else f[0]
        e = [(c[0] - (k[0] * share + side * (1 - share))) * 40, (-(c[1] - k[1]) + behind) * 25, (x[11] + ra(kn)) * 2, (x[0] - .08) * 1.0, x[1] * 1.0, x[2] * .5, x[8] * .5, (d.geom_xpos[sR][2] - k[2] + KH - .035) * 10]
        e += [(l[2] - k[2]) * 20, (l[1] - k[1]) * 10, x[6], x[7], 0, 0] if foot is None else [(-(f[1] - k[1]) - foot) * 20, (f[2] - .002 - (k[2] - KH) - up) * 25, A[6] * 6, A[7] * 6, (abs(f[0] - k[0]) - .11) * 10, 0]
        return np.array(e)
    s = least_squares(miss, x, bounds=(np.r_[-.4, -.4, lo], np.r_[.6, .4, hi])); x = np.clip(s.x, np.r_[-.39, -.39, lo + 1e-3], np.r_[.59, .39, hi - 1e-3]); e = miss(x)
    c = z["ctrl"].copy(); L = d.actuator_length[r.ids]; c[:6], c[10:16] = L[:6], L[10:16]; out.append(c)
    print(name, "rest %.2f" % np.abs(e).max(), "weight to the side %.0f mm" % (e[0] * 25), "lean %.0f roll %.0f" % tuple(np.degrees(x[:2])), np.degrees(x[2:]).round().astype(int))
np.save(G.HERE / "path_half.npy", np.vstack([out, z["ctrl"]]))
