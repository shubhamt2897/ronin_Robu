"""Builds the training model from the robot file.

Same masses, joints, servo limits, feet and springs. Only the pictures (meshes) are removed and the
joints that do not matter for walking (elbows, wrists, hands, neck) are held still, so it runs fast.
"""
import mujoco
import numpy as np

import config as C
import side_names

SIDES = ("left", "right")          # the robot's own sides, in the order of the robot file
LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_A", "ankle_B")
LEG_ACT = [f"{s}_{j}" for s in SIDES for j in LEG]                 # what the policy moves
ARM_ACT = [] if C.BIPED else ["left_shoulder_lift", "right_shoulder_lift"]            # swing with the steps
LEG_JOINTS = [f"{s}_{j}" for s in SIDES for j in
              ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
# arms hanging down with slightly bent elbows (left arm, the right one is mirrored)
ARM_POSE = dict(shoulder_pan=-1.549852, shoulder_lift=-0.15, elbow_flex=-0.75, wrist_flex=-0.13, wrist_roll=-1.541649)


def arm_targets():
    out = {}
    if C.BIPED:
        return out
    for j, q in ARM_POSE.items():
        out["left_" + j], out["right_" + j] = q, -q
    return out


def sensors(s):
    """Sensors read by the training environment and by the test tools."""
    T, O = mujoco.mjtSensor, mujoco.mjtObj
    for side, foot in (("L", "foot_l"), ("R", "foot_r")):
        g = s.geom("sole_" + side)
        site = s.body(foot).add_site()
        site.name, site.pos = "sole_site_" + side, g.pos
        site.type, site.size, site.group = mujoco.mjtGeom.mjGEOM_BOX, g.size + np.array([.006, .006, .010]), 5
        for name, typ in (("pos", T.mjSENS_FRAMEPOS), ("vel", T.mjSENS_FRAMELINVEL),
                          ("up", T.mjSENS_FRAMEZAXIS), ("fwd", T.mjSENS_FRAMEYAXIS), ("load", T.mjSENS_TOUCH)):
            x = s.add_sensor()
            x.name, x.type, x.objtype, x.objname = f"{name}_{side}", typ, O.mjOBJ_SITE, site.name
    imu = s.body("pelvis").add_site()
    imu.name, imu.pos, imu.group = "imu", [0, -0.005, 0.45], 5
    x = s.add_sensor()
    x.name, x.type, x.objtype, x.objname = "body_vel", T.mjSENS_FRAMELINVEL, O.mjOBJ_SITE, "imu"
    for a in LEG_ACT + ARM_ACT:
        for name, typ in (("angle", T.mjSENS_ACTUATORPOS), ("force", T.mjSENS_ACTUATORFRC), ("speed", T.mjSENS_ACTUATORVEL)):
            x = s.add_sensor()
            x.name, x.type, x.objtype, x.objname = f"{name}_{a}", typ, O.mjOBJ_ACTUATOR, a


def training_spec(two_knee=False, hands=None, floor=True):
    """The training robot as an editable MuJoCo spec. floor=False leaves out the floor and light (mjlab adds its own)."""
    s = side_names.load(C.robot_file(hands), C.VERSION)
    full = s.compile()
    d = mujoco.MjData(full)
    mujoco.mj_resetDataKeyframe(full, d, 0)
    for n, q in arm_targets().items():
        d.qpos[full.joint(n).qposadr[0]] = q
    mujoco.mj_forward(full, d)
    keep = set(LEG_JOINTS + ARM_ACT)
    for k in list(s.keys):
        s.delete(k)
    for e in list(s.equalities):
        s.delete(e)
    for a in list(s.actuators):
        if a.name not in LEG_ACT + ARM_ACT:
            s.delete(a)
    # hold the other joints: freeze each of these bodies at its pose
    for j in list(s.joints):
        if j.name in keep or j.type == mujoco.mjtJoint.mjJNT_FREE:
            continue
        b = full.joint(j.name).bodyid[0]
        p = full.body_parentid[b]
        inv, rel, pos = np.zeros(4), np.zeros(4), np.zeros(3)
        mujoco.mju_negQuat(inv, d.xquat[p])
        mujoco.mju_mulQuat(rel, inv, d.xquat[b])
        mujoco.mju_rotVecQuat(pos, d.xpos[b] - d.xpos[p], inv)
        body = s.body(full.body(b).name)
        body.pos, body.quat = pos, rel
        s.delete(j)
    for g in list(s.geoms):
        if g.type == mujoco.mjtGeom.mjGEOM_MESH:
            s.delete(g)
    for me in list(s.meshes):
        s.delete(me)
    sensors(s)
    s.option.timestep = C.SIM_DT
    if not floor:
        s.delete(s.geom("floor"))
        for x in list(s.lights):
            s.delete(x)
    for n in LEG_ACT + ARM_ACT:                       # softer position gain, see config.SERVO_STIFFNESS
        a = s.actuator(n)
        a.gainprm[0] *= C.SERVO_STIFFNESS
        a.biasprm[1] *= C.SERVO_STIFFNESS
    if two_knee:
        k = C.TWO_KNEE_SERVOS
        for side, leg in zip(SIDES, "lr"):
            a, j, b = s.actuator(side + "_knee"), s.joint(side + "_knee"), s.body("thigh_" + leg)
            a.forcerange = a.forcerange * k["torque"]
            j.damping, j.armature = j.damping * k["torque"], j.armature * 2
            b.mass += k["thigh_mass"]
    return s


def training_model(two_knee=False, hands=None):
    return training_spec(two_knee, hands).compile()




def soften(m):
    """Lower position gain on the leg and arm-swing servos (config.SERVO_STIFFNESS)."""
    for n in LEG_ACT + ARM_ACT:
        a = m.actuator(n).id
        m.actuator_gainprm[a, 0] *= C.SERVO_STIFFNESS
        m.actuator_biasprm[a, 1] *= C.SERVO_STIFFNESS


def apply_two_knee(m):
    """The planned stronger version, two servos on each knee, on a model that is already built."""
    k = C.TWO_KNEE_SERVOS["torque"]
    for s in SIDES:
        a, dof = m.actuator(s + "_knee").id, m.joint(s + "_knee").dofadr[0]
        m.actuator_forcerange[a] *= k
        m.dof_damping[dof] *= k
        m.dof_armature[dof] *= 2
        b = m.joint(s + "_knee").bodyid[0]
        m.body_mass[m.body_parentid[b]] += C.TWO_KNEE_SERVOS["thigh_mass"]


def servo_table(m, names, two_knee=False):
    """Rated torque, stall torque and motor drag for each driven joint, at the joint."""
    rated, stall, drag = [], [], []
    for n in names:
        sv = C.SERVOS[n.split("_", 1)[1]]
        k = C.TWO_KNEE_SERVOS["torque"] if two_knee and n.endswith("knee") else 1.0
        rated.append(sv["rated"] * sv["gear"] * k)
        stall.append(sv["stall"] * sv["gear"] * k)
        a = m.actuator(n)
        # Joint damping stands for the motor's loss of torque at speed. It is not load on the servo.
        if m.actuator_trntype[a.id] == mujoco.mjtTrn.mjTRN_JOINT:
            drag.append(0.95 * m.dof_damping[m.jnt_dofadr[m.actuator_trnid[a.id, 0]]])
        else:
            drag.append(0.60)
    return np.array(rated), np.array(stall), np.array(drag)


def start_pose(m):
    """Free base at the design height, legs in the stance pose, arms down."""
    q = m.qpos0.copy()
    q[2] = C.START_Z
    for n, v in zip(ARM_ACT, (ARM_POSE["shoulder_lift"], -ARM_POSE["shoulder_lift"])):
        q[m.joint(n).qposadr[0]] = v
    return q


class Slices:
    """Where each sensor sits in the sensor vector."""
    def __init__(self, m):
        self.i = {m.sensor(k).name: slice(m.sensor_adr[k], m.sensor_adr[k] + m.sensor_dim[k]) for k in range(m.nsensor)}

    def __getitem__(self, n):
        return self.i[n]

    def many(self, names):
        return np.array([self.i[n].start for n in names])
