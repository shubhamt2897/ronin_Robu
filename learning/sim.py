"""One complete Ronin (all joints, all pictures) driven by a trained policy. Used by play.py and evaluate.py."""
import mujoco
import numpy as np

import config as C
import side_names
import terrain
from gait import Clock, Reference, actor_obs, heading, rotate_inv, to_robot
from model import (ARM_ACT, ARM_POSE, LEG_ACT, LEG_JOINTS, Slices, apply_two_knee, arm_targets, sensors, servo_table,
                   soften, training_model)



def full_model(hands=None, short_arms=None):
    """The complete robot, plus a patch of uneven ground that can be switched on."""
    s = side_names.load(C.robot_file(hands, short_arms), C.VERSION)
    terrain.add_to(s, "grid")
    # endless floor and light that follows the camera, so the robot can walk far
    s.geom("floor").size = [0, 0, 0.05]
    grid = s.material("grid")
    grid.texuniform, grid.texrepeat = True, [2, 2]
    s.visual.headlight.ambient, s.visual.headlight.diffuse = [.45, .45, .45], [.55, .55, .55]
    s.visual.quality.shadowsize = 2048
    if not any(t.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX for t in s.textures):
        sky = s.add_texture()
        sky.name, sky.type, sky.builtin = "sky", mujoco.mjtTexture.mjTEXTURE_SKYBOX, mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
        sky.rgb1, sky.rgb2, sky.width, sky.height = [.80, .86, .93], [.42, .52, .66], 256, 1536
    sensors(s)
    s.option.timestep = C.SIM_DT
    m = s.compile()
    soften(m)
    return m


class Walker:
    def __init__(self, policy, two_knee=False, hands=None, short_arms=None):
        self.m, self.ref = full_model(hands, short_arms), Reference()
        m = self.m
        self.floor = next(i for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE)
        self.bumps = m.geom("ground").id
        self.kept = {k: getattr(m, k).copy() for k in
                     ("actuator_forcerange", "actuator_gainprm", "actuator_biasprm", "dof_damping", "dof_armature", "dof_frictionloss",
                      "body_mass", "body_ipos", "geom_friction")}
        self.d = mujoco.MjData(m)
        self.leg = np.array([m.actuator(a).id for a in LEG_ACT])
        self.arm = np.array([m.actuator(a).id for a in ARM_ACT], int)
        self.s = Slices(m)
        self.sole = [m.geom("sole_L").id, m.geom("sole_R").id]
        self.pelvis = m.body("pelvis").id
        self.policy, self.use_policy = policy, True
        self.new_policy, self.method = None, "corrected"       # see methods.py
        self.nsub = round(C.CONTROL_DT / C.SIM_DT)
        self.zero, self.delay = np.zeros((1, 12)), 5
        self.setup(two_knee=two_knee)
        self.reset()

    # ------------------------------------------------------------ test conditions
    def setup(self, two_knee=False, strength=1.0, friction=0.9, payload=0.0, slope=(0.0, 0.0), ground=None, height=0.0, seed=0,
              stiffness=1.0):
        """strength: share of full torque. payload: kg on the chest. slope: uphill, uphill to the left (degrees).
        ground: bumps, steps, hills or course (all in one walk), with height in mm."""
        m = self.m
        for k, v in self.kept.items():
            getattr(m, k)[:] = v
        self.two_knee = two_knee
        if two_knee:
            apply_two_knee(m)
        self.rated, self.stall, self.drag = servo_table(m, LEG_ACT, two_knee)
        m.actuator_forcerange[:] *= strength
        m.actuator_gainprm[self.leg, 0] *= stiffness
        m.actuator_biasprm[self.leg, 1] *= stiffness
        M = m.body_mass[self.pelvis]
        m.body_ipos[self.pelvis] = (m.body_ipos[self.pelvis] * M + (np.array([0, -0.011, 0.48]) if C.BIPED else np.array([0, -0.06, 0.56])) * payload) / (M + payload)
        m.body_mass[self.pelvis] += payload
        a, b = np.radians(slope[0]), np.radians(slope[1])
        # ground stays level in the picture, gravity is tilted instead: the physics is the same
        self.grav = np.array([[-np.sin(b), np.sin(a), -np.sqrt(max(0, 1 - np.sin(a) ** 2 - np.sin(b) ** 2))]])
        m.opt.gravity[:] = 9.81 * self.grav[0]
        m.geom_friction[self.sole, 0] = friction
        m.geom_friction[self.floor, 0] = m.geom_friction[self.bumps, 0] = min(friction, 0.9)
        self.set_ground(ground, height, seed)

    def set_ground(self, kind, mm, seed=0):
        m = self.m
        on = bool(kind) and mm > 0
        z = terrain.make(kind if on else None, mm, np.random.default_rng(seed))
        self.map = z[None]
        m.hfield_data[:] = (z / terrain.TOP).ravel()
        if on:
            t = m.texture("ground").id
            a = m.tex_adr[t]
            m.tex_data[a:a + terrain.TEX ** 2 * 3] = terrain.picture(z, kind == "cobbles").ravel()
        m.geom_contype[self.bumps], m.geom_conaffinity[self.bumps] = (1, 1) if on else (0, 0)
        m.geom_rgba[self.bumps, 3] = float(on)
        m.geom_pos[self.bumps, 2] = 0.0 if on else -1.0
        m.geom_contype[self.floor], m.geom_conaffinity[self.floor] = (0, 0) if on else (1, 1)
        m.geom_rgba[self.floor, 3] = 0.0 if on else 1.0
        self.bumps_changed = True

    # ------------------------------------------------------------ running
    def reset(self):
        m, d = self.m, self.d
        mujoco.mj_resetDataKeyframe(m, d, 0)
        for n, q in arm_targets().items():
            d.qpos[m.joint(n).qposadr[0]] = q
        st = self.ref.stand_qpos
        d.qpos[:7] = st[:7]
        for j, a in zip(LEG_JOINTS, self._train_adr()):
            d.qpos[m.joint(j).qposadr[0]] = st[a]
        d.qpos[2] += 0.001
        mujoco.mj_forward(m, d)
        d.ctrl[:] = d.actuator_length
        self.clock = Clock(1, self.ref)
        self.a1, self.fix = np.zeros((1, 12)), np.zeros((1, 12))
        self.sent = np.repeat(self.ref.stand[None] + self.zero, 9, 0)      # the last targets, newest first
        self.last, self.smooth, self.history = np.zeros(12), np.zeros(12), None
        self.time, self.fallen = 0.0, False
        self.vel_avg, self.heat = np.zeros(3), np.full(12, 0.4)
        self.push_left, self.push_force = 0, np.zeros(3)
        self.log = []

    _adr = None

    def _train_adr(self):
        if Walker._adr is None:
            t = training_model()
            Walker._adr = [t.joint(j).qposadr[0] for j in LEG_JOINTS]
        return Walker._adr

    def command(self, vx=0.0, vy=0.0, yaw=0.0):
        """Forward and left in m/s, turning left in rad/s."""
        self.clock.want[0] = [vx, vy, yaw]

    def push(self, newton, direction, seconds=0.1):
        """direction in degrees: 0 from behind (pushes forward), 90 pushes to the robot's left."""
        a = np.radians(direction)
        h = heading(self.d.qpos[None, 3:7])[0]
        f, l = np.array([np.sin(h), -np.cos(h)]), np.array([np.cos(h), np.sin(h)])
        self.push_force = np.r_[newton * (np.cos(a) * f + np.sin(a) * l), 0]
        self.push_left = int(seconds / C.CONTROL_DT)

    def from_rewards(self, quat, cmd, angle, speed):
        """Servo targets from a policy of learning_v2: standing pose + output, no plan and no step clock."""
        io = self.new_policy.io
        f = io.frame(to_robot(self.d.qvel[None, 3:6])[0], to_robot(rotate_inv(quat, self.grav))[0], cmd, angle, speed, self.last, self.ref.stand)
        self.history = np.tile(f, (io.HISTORY, 1)) if self.history is None else np.vstack([f, self.history[:-1]])
        self.last = self.new_policy.net(self.history.ravel()) if self.use_policy else np.zeros(12)
        self.smooth = self.smooth + io.SMOOTH * (self.last - self.smooth)
        return (self.ref.stand + io.ACTION_SCALE * self.smooth)[None] + self.zero

    def step(self):
        """One control step (20 ms)."""
        m, d, s, c = self.m, self.d, self.s, self.clock
        x = d.sensordata
        ang = np.array([x[s[f"angle_{a}"]][0] for a in LEG_ACT])[None]
        vel = np.array([x[s[f"speed_{a}"]][0] for a in LEG_ACT])[None]
        quat = d.qpos[None, 3:7]
        obs = actor_obs(to_robot(d.qvel[None, 3:6]), to_robot(rotate_inv(quat, self.grav)), c, ang - self.zero, vel,
                        self.a1, self.fix, self.ref.stand)
        rewards = self.method == "rewards" and self.new_policy
        a = self.policy(obs) if self.use_policy and not rewards else np.zeros((1, 12))
        c.advance()
        ref, swing, _, _ = self.ref(c.cmd, c.phase, c.g)
        self.fix = self.fix + C.ACTION_SMOOTH * (a - self.fix)
        self.a1 = a
        new = ref + C.ACTION_SCALE * self.fix + self.zero
        if rewards:
            new = self.from_rewards(quat, c.cmd[0], (ang - self.zero)[0], vel[0])
            swing = np.zeros_like(swing)
        self.sent = np.concatenate([new, self.sent[:-1]])
        lift = ARM_POSE["shoulder_lift"]
        d.ctrl[self.arm] = [lift + swing[0], -lift + swing[0]][:len(self.arm)]
        d.xfrc_applied[self.pelvis, :3] = self.push_force if self.push_left > 0 else 0
        if self.push_left > 0:
            # acts on the chest, 0.55 m up
            r = d.body("pelvis").xmat.reshape(3, 3) @ (np.array([0, -0.005, 0.45 if C.BIPED else 0.55]) - m.body_ipos[self.pelvis])
            d.xfrc_applied[self.pelvis, 3:] = np.cross(r, self.push_force)
            self.push_left -= 1
        else:
            d.xfrc_applied[self.pelvis] = 0
        sq = np.zeros(12)
        for k in range(1, self.nsub + 1):
            back = 1 - (k - self.delay) / self.nsub        # a straight line from target to target, late by the delay
            i = int(np.clip(back, 0, 7))
            f = np.clip(back - i, 0, 1)
            d.ctrl[self.leg] = self.sent[i] * (1 - f) + self.sent[i + 1] * f
            mujoco.mj_step(m, d)
            sq += ((d.actuator_force[self.leg] - self.drag * d.actuator_velocity[self.leg]) / self.rated) ** 2
        if m.geom_contype[self.bumps] and np.abs(d.qpos[:2]).max() > terrain.HALF - 0.6:
            d.qpos[:2] = 0               # end of the uneven patch: carry on from its middle
        self.time += C.CONTROL_DT
        sq /= self.nsub
        self.heat += (sq - self.heat) * C.CONTROL_DT / 2.0
        # what happened
        h = heading(d.qpos[None, 3:7])[0]
        v = x[s["body_vel"]]
        now = np.array([np.sin(h) * v[0] - np.cos(h) * v[1], np.cos(h) * v[0] + np.sin(h) * v[1], d.qvel[5]])
        self.vel_avg += (now - self.vel_avg) * C.CONTROL_DT / 0.8
        g = to_robot(rotate_inv(d.qpos[None, 3:7], self.grav))[0]
        self.tilt = np.degrees(np.arccos(np.clip(-g[2], -1, 1)))
        self.fallen |= bool(self.tilt > np.degrees(C.MAX_TILT))
        load = np.r_[x[s["load_L"]], x[s["load_R"]]]
        sw = c.swing()[0]
        edge = np.minimum(abs(sw), abs(1 - sw)) < 0.06
        knee = np.degrees(abs(d.qpos[m.joint("right_knee").qposadr[0]]))
        self.log.append(np.r_[now, self.tilt, knee, (((load > 2) != (sw >= 0)) | ((sw >= 0) & edge)).mean(), sq,
                              x[s["pos_L"]][2], x[s["pos_R"]][2]])
        return not self.fallen

    @property
    def load(self):
        """Each leg servo's average load over the last 2 s, compared with its rating."""
        return np.sqrt(self.heat)
