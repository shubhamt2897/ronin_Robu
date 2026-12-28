"""Ronin learns to walk from rewards alone. Shared by the four stage scripts, on mjlab (thousands of robots on a GPU).

What is learned:   all leg movement. When to step, how long, how high, how to balance, how to live with late commands.
What is given:     the robot, a standing pose, a speed to follow, and the rewards below. No planned gait, no step clock.

The delay is a property of the simulated servos, like friction. Each robot gets its own random delay in every episode and
is not told which. The policy sees the last HISTORY moments, so it can notice how late its commands arrive and adapt.
"""
import math
from dataclasses import dataclass, field

import numpy as np
import torch

import config as C
from model import ARM_ACT, ARM_POSE, LEG_ACT, servo_table, training_spec

from mjlab.entity import EntityCfg
from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs.mdp import dr, time_out
from mjlab.managers.action_manager import ActionTerm, ActionTermCfg
from mjlab.managers.curriculum_manager import CurriculumTermCfg
from mjlab.managers.event_manager import EventTermCfg, requires_model_fields
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.scene import SceneCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.terrains import TerrainEntityCfg, TerrainGeneratorCfg

from robot_io import ACTION_SCALE, FRAME, HISTORY, MAX_LAG_STEPS, SMOOTH, mirror_obs, stand_pose

# ---------------------------------------------------------------- the rewards: the only description of "good walking"
# Positive terms are 0 to 1. Costs start at 0. The number is the weight per second.
REWARDS = dict(
    # the task
    follow_speed=4.0,      # walk at the requested speed, forward and sideways
    follow_turn=1.0,       # turn at the requested rate
    # stay a robot that stands
    upright=2.5,           # body straight up. Rolling from side to side must cost more than it saves in hip torque
    posture=0.6,           # joints near the standing pose. Tight when standing, loose when walking
    # stepping
    one_foot=2.0,          # one foot in the air for a moment, while the other one carries. This makes it step, not slide
    stuck=-3.0,            # asked to walk but stands still. Otherwise standing would save the costs of slow steps
    foot_drag=-3.0,        # a foot travels without being clear of the ground. No height is given: the policy finds it
    foot_slip=-1.0,        # foot on the ground is sliding
    hard_landing=-0.3,
    feet_close=-1.0,       # feet about to touch each other
    # be kind to the servos
    heat=-0.05,            # torque squared: what makes a servo warm. Also when it only holds still in a tense pose
    strain=-0.20,          # a servo is asked for more torque than it has. It can't give more, so heat doesn't notice. This does
    relax=-3.0,            # asked to stand: servo targets away from the standing pose. A servo at its limit gives the same torque whatever
                           # is asked of it, so heat alone can't teach it to let go
    jerky=-0.05,           # sudden changes of the output
    bounce=-0.2,           # body moving up and down or rocking
    fall=-20.0,            # once, at a fall
)

CLEAR = 0.010              # m, a travelling foot nearer to the ground than this may scrape: gear play and printed parts bend


@dataclass
class Stage:
    """Everything a stage script can change."""
    name: str
    terrain: dict = field(default_factory=dict)      # empty: flat floor
    start_from: str | None = None                    # run whose policy it continues
    iterations: int = 3000
    delay_ms: tuple = (0, 20)                        # each robot gets one value from this range per episode
    jitter_ms: float = 4.0                           # and every command varies by this much around it
    speed_forward: tuple = (-0.05, 0.15)             # m/s
    speed_side: tuple = (-0.04, 0.04)
    turn: tuple = (-0.3, 0.3)                        # rad/s
    push: float = 0.0                                # m/s, sudden push every 3 to 7 s
    friction: tuple = (0.6, 1.0)
    strength: tuple = (0.9, 1.0)                     # servo torque, for example with a weaker supply
    stiffness: tuple = (0.85, 1.15)
    extra_mass: tuple = (0.0, 0.0)                   # kg on the pelvis
    joint_zero: float = 0.0                          # rad, wrong zero position of a servo
    noise: float = 1.0                               # sensor noise, 1 = as in config.py
    rewards: dict = field(default_factory=dict)      # changed weights


def forward_left_up(v):
    """Axes of the robot file -> forward, left, up."""
    return torch.stack([-v[..., 1], v[..., 0], v[..., 2]], -1)


def rotate_inv(q, v):
    w, u = q[..., :1], -q[..., 1:]
    t = 2 * torch.linalg.cross(u, v)
    return v + w * t + torch.linalg.cross(u, t)


# ---------------------------------------------------------------- servos, late commands and everything that is measured
@dataclass(kw_only=True)
class LegsCfg(ActionTermCfg):
    stage: Stage

    def build(self, env):
        return Legs(self, env)


class Legs(ActionTerm):
    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        n, dev, m, self.s = self.num_envs, self.device, env.sim.mj_model, cfg.stage
        T = lambda a: torch.tensor(np.asarray(a), dtype=torch.float32, device=dev)
        I = lambda a: torch.tensor(np.asarray(a), dtype=torch.long, device=dev)
        name = lambda s: "robot/" + s
        self.leg, self.arm = (I([m.actuator(name(a)).id for a in A]) for A in (LEG_ACT, ARM_ACT))

        class Named:
            actuator_trntype, actuator_trnid = m.actuator_trntype, m.actuator_trnid
            dof_damping, jnt_dofadr = m.dof_damping, m.jnt_dofadr
            actuator = staticmethod(lambda a: m.actuator(name(a)))
        rated, _, drag = servo_table(Named, LEG_ACT)
        self.rated, self.drag = T(rated), T(drag)
        ids = self.leg.tolist()
        self.stiff, self.limit = T(m.actuator_gainprm[ids, 0]), T(m.actuator_forcerange[ids, 1])      # Nm/rad and Nm
        adr = {m.sensor(i).name.split("/")[-1]: m.sensor_adr[i] for i in range(m.nsensor)}
        three = lambda s: I([adr[s] + k for k in range(3)])
        self.i_angle, self.i_speed, self.i_force = (I([adr[f"{k}_{a}"] for a in LEG_ACT]) for k in ("angle", "speed", "force"))
        self.i_load = I([adr["load_L"], adr["load_R"]])
        self.i_foot, self.i_footv = (torch.stack([three(k + "_L"), three(k + "_R")]) for k in ("pos", "vel"))
        self.weight = float(m.body_mass[1:].sum() * 9.81)
        q, act = stand_pose()
        self.q0, self.stand = T(q), T(act)
        z = lambda *s: torch.zeros((n,) + s, device=dev)
        self._raw, self.a1, self.smooth = z(12), z(12), z(12)
        self.sent = z(MAX_LAG_STEPS + 2, 12)                          # the last targets, newest first
        self.delay, self.late, self.zero = z(), z(), z(12)
        self.strength = torch.ones(n, device=dev)
        self.want, self.cmd, self.next_cmd, self.t = z(3), z(3), z(), z()
        self.vel_long, self.cmd_long = z(3), z(3)                     # averaged over about one walking cycle
        self.vel = z(3)                                               # smoothed: a walking body always sways a little
        self.history = z(HISTORY, FRAME)
        self.heat, self.peak = z(12), z(2)                            # (torque / rated) squared, average over the step
        self.strain = z(12)                                           # asked torque above the limit, in limits
        self.touch, self.lift_z, self.air, self.high = torch.ones((n, 2), dtype=torch.bool, device=dev), z(2), z(2), z(2)
        self.ground = z(2)                                            # time on the ground
        self.landed = torch.zeros((n, 2), dtype=torch.bool, device=dev)
        self.fell = torch.zeros(n, dtype=torch.bool, device=dev)
        self.asked, self.done = z(), z()                              # distance, for the terrain level
        self.nsub, self.k = round(C.CONTROL_DT / C.SIM_DT), 0
        # half of the robots practise as their own mirror image, so left and right are learned equally
        self.flip = (torch.arange(n, device=dev) % 2 == 1)[:, None]
        self.m_i, self.m_s = I(C.MIRROR_ACT[0]), T(C.MIRROR_ACT[1])

    action_dim = property(lambda self: 12)
    raw_action = property(lambda self: self._raw)

    def new_command(self, ids):
        if not len(ids):
            return
        s, u = self.s, torch.rand((len(ids), 5), device=self.device)
        lo, hi = (torch.tensor([r[i] for r in (s.speed_forward, s.speed_side, s.turn)], device=self.device) for i in (0, 1))
        w = lo + (hi - lo) * u[:, :3]
        w[u[:, 3] < 0.4, 1:] = 0                                      # 40 % straight ahead
        w[u[:, 3] > 0.88] = 0                                         # 12 % stand still
        self.want[ids] = w
        self.next_cmd[ids] = self.t[ids] + 4 + 4 * u[:, 4]

    def begin(self, ids):
        """New episode: standing, facing any direction, with a new random delay."""
        s, n, d, dev = self.s, len(ids), self._env.sim.data, self.device
        r = lambda *k: torch.rand((n,) + k, device=dev)
        q = self.q0.repeat(n, 1)
        q[:, 7:] += 0.04 * (2 * r(q.shape[1] - 7) - 1)
        yaw = 2 * math.pi * r()
        q[:, 3], q[:, 6] = torch.cos(yaw / 2), torch.sin(yaw / 2)
        q[:, 4:6] = 0
        q[:, :3] += self._env.scene.env_origins[ids]
        q[:, 2] += 0.004
        v = torch.zeros((n, d.qvel.shape[1]), device=dev)
        v[:, :2] = 0.05 * (2 * r(2) - 1)
        d.qpos[ids], d.qvel[ids] = q, v
        self.delay[ids] = s.delay_ms[0] + (s.delay_ms[1] - s.delay_ms[0]) * r()
        self.zero[ids] = s.joint_zero * (2 * r(12) - 1)
        for x in (self._raw, self.a1, self.smooth, self.cmd, self.vel, self.vel_long, self.cmd_long, self.t, self.history, self.lift_z, self.air,
                  self.high, self.ground, self.asked, self.done):
            x[ids] = 0
        self.touch[ids], self.landed[ids], self.fell[ids] = True, False, False
        self.sent[ids] = (self.stand + self.zero[ids])[:, None]
        self.new_command(ids)

    def process_actions(self, actions):
        """The policy output becomes servo targets: standing pose + output. This is the only link between them."""
        a = actions.clamp(-C.ACTION_CLIP * 2, C.ACTION_CLIP * 2)
        a = torch.where(self.flip, a[:, self.m_i] * self.m_s, a)
        self.a1, self._raw = self._raw, a.clone()
        self.smooth = self.smooth + SMOOTH * (a - self.smooth)
        self.sent = torch.cat([(self.stand + ACTION_SCALE * self.smooth + self.zero)[:, None], self.sent[:, :-1]], 1)
        self.late = (self.delay + self.s.jitter_ms * (2 * torch.rand_like(self.delay) - 1)).clamp(min=0)
        self.t += C.CONTROL_DT
        self.new_command((self.t >= self.next_cmd).nonzero().flatten())
        lim = torch.tensor(C.CMD_SLEW, device=self.device) * C.CONTROL_DT
        self.cmd = self.cmd + torch.maximum(torch.minimum(self.want - self.cmd, lim), -lim)
        self.k = 0
        self.heat.zero_(), self.peak.zero_()

    def targets(self, k):
        """Servo targets in physics step k (0 to 9): a straight line from target to target, late by the delay. Jumps would overload the servos."""
        back = 1 - (k + 1) / self.nsub + self.late / (C.CONTROL_DT * 1000)       # how many targets ago, 0 is the newest
        i = back.long().clamp(0, MAX_LAG_STEPS)
        f = (back - i).clamp(0, 1)[:, None]
        e = torch.arange(self.num_envs, device=self.device)
        return self.sent[e, i] * (1 - f) + self.sent[e, i + 1] * f

    def apply_actions(self):
        if self.k:
            self.measure()
        ctrl = self._env.sim.data.ctrl
        ctrl[:, self.leg] = self.targets(self.k)
        if len(self.arm):                                            # arms hang still for now
            lift = ARM_POSE["shoulder_lift"]
            ctrl[:, self.arm] = torch.tensor([lift, -lift], device=self.device)
        self.k += 1

    def measure(self):
        x = self._env.sim.data.sensordata[:]
        effort = (x[:, self.i_force] - self.drag * x[:, self.i_speed]) / self.rated
        self.heat += effort ** 2 / self.nsub
        self.peak = torch.maximum(self.peak, x[:, self.i_load])

    def sense(self):
        """The IMU and the servos."""
        d = self._env.sim.data
        x, q, qd = d.sensordata[:], d.qpos[:], d.qvel[:]
        down = torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(self.num_envs, 3)
        self.gravity = forward_left_up(rotate_inv(q[:, 3:7], down))
        self.gyro = forward_left_up(qd[:, 3:6])
        self.angle, self.speed = x[:, self.i_angle], x[:, self.i_speed]
        return x, q, qd

    def update(self):
        """Once per control step, after the physics: speeds, feet, falls. Called by the first termination."""
        self.measure()
        x, q, qd = self.sense()
        asked = self.stiff * (self.targets(self.nsub - 1) - self.angle)
        self.strain = (asked.abs() / self.limit - 1).clamp(0, 10)
        yaw = 2 * torch.atan2(q[:, 6], q[:, 3])
        c, s = torch.cos(yaw), torch.sin(yaw)
        self.now = torch.stack([s * qd[:, 0] - c * qd[:, 1], c * qd[:, 0] + s * qd[:, 1], self.gyro[:, 2]], 1)
        self.rise = qd[:, 2]
        self.vel = self.vel + (self.now - self.vel) * (C.CONTROL_DT / 0.5)
        self.vel_long = self.vel_long + (self.now - self.vel_long) * (C.CONTROL_DT / 1.0)
        self.cmd_long = self.cmd_long + (self.cmd - self.cmd_long) * (C.CONTROL_DT / 1.0)
        P, V, touch = x[:, self.i_foot], x[:, self.i_footv], x[:, self.i_load] > 2.0
        self.slide = V[..., :2].norm(dim=-1)
        self.landed = touch & ~self.touch
        self.lift_z = torch.where(touch, P[..., 2], self.lift_z)      # height of the ground where it last stood
        height = self.height = P[..., 2] - self.lift_z
        self.lifts = self.high[self.landed]                          # only to report how high it lifts
        self.high = torch.where(touch, torch.zeros_like(height), torch.maximum(self.high, height))
        self.air = torch.where(touch, torch.zeros_like(self.air), self.air + C.CONTROL_DT)
        self.ground = torch.where(touch, self.ground + C.CONTROL_DT, torch.zeros_like(self.ground))
        self.touch = touch
        self.gap = (c * (P[:, 0, 0] - P[:, 1, 0]) + s * (P[:, 0, 1] - P[:, 1, 1])).abs()
        self.walking = (self.cmd.abs() / torch.tensor([0.02, 0.015, 0.06], device=self.device)).amax(1) > 1
        low = q[:, 2] - P[..., 2].amin(1) < self.q0[2] - 0.11          # sunk down, measured from the lower foot
        self.fell = (self.gravity[:, 2] > -math.cos(C.MAX_TILT)) | low | ~torch.isfinite(q).all(1)
        ask = self.cmd[:, :2].norm(dim=1)
        self.asked += ask * C.CONTROL_DT
        self.done += (self.vel[:, :2] * self.cmd[:, :2]).sum(1) / ask.clamp(min=0.01) * C.CONTROL_DT * (ask > 0.01)
        return self.fell


def legs(env) -> Legs:
    return env.action_manager.get_term("legs")


# ---------------------------------------------------------------- what the policy sees: only what the real robot can measure
def actor_obs(env):
    """IMU (turn rate, direction of gravity), requested speed, 12 servo angles and speeds, last output. Last 5 moments."""
    t, k = legs(env), C.RANDOM["noise"]
    if not hasattr(t, "now"):
        t.update()                                 # only at the very start
    t.sense()                                      # again, because some robots have just been put back
    nz = lambda a, w: a + t.s.noise * w * (2 * torch.rand_like(a) - 1)
    o = torch.cat([nz(t.gyro, k["gyro"]) * 0.3, nz(t.gravity, k["gravity"]), t.cmd * torch.tensor([8.0, 15.0, 3.0], device=env.device),
                   (nz(t.angle - t.zero, k["joint_pos"]) - t.stand) * 2.0, nz(t.speed, k["joint_vel"]) * 0.15, t._raw * 0.5], 1)
    o = torch.where(t.flip, mirror_obs(o, torch), o)
    fresh = (t.t == 0)[:, None, None]
    shifted = torch.cat([o[:, None], t.history[:, :-1]], 1)
    t.history = torch.where(fresh, o[:, None].expand(-1, HISTORY, -1), shifted)
    return t.history.flatten(1).clone()            # a copy: a reset clears the history, but not what was already seen


def critic_obs(env):
    """The critic (the coach, used only in training) also sees the truth: real speed, delay, strength, foot loads."""
    t = legs(env)
    x = torch.cat([t.now * torch.tensor([5.0, 5.0, 1.0], device=env.device), t.vel * 5, t.delay[:, None] / 50, t.strength[:, None],
                   env.sim.data.sensordata[:, t.i_load] / t.weight, t.high * 20, t.air, t.gap[:, None] * 10], 1)
    sign = torch.tensor([1, -1, -1, 1, -1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1.0], device=env.device)
    swap = [0, 1, 2, 3, 4, 5, 6, 7, 9, 8, 11, 10, 13, 12, 14]
    return torch.cat([t.history[:, 0], torch.where(t.flip, x[:, swap] * sign, x)], 1)


# ---------------------------------------------------------------- the rewards, one short function each
def follow_speed(env):
    """1 at the requested velocity, 0 for standing still, below 0 for the wrong way. When asked to stand: 1 for no movement.
    Averaged over about one walking cycle, because the sway of a walking body is not a speed error."""
    t = legs(env)
    miss, asked = (t.vel_long - t.cmd_long)[:, :2].norm(dim=1), t.cmd_long[:, :2].norm(dim=1)
    return (1 - miss / asked.clamp(min=0.03)).clamp(min=-1)


def stuck(env):
    """Asked to walk, but both feet have been on the ground for more than 0.5 s."""
    t = legs(env)
    return (t.walking & (t.ground.amin(1) > 0.5)).float()


def follow_turn(env):
    t = legs(env)
    return torch.exp(-((t.vel[:, 2] - t.cmd[:, 2]) / 0.2) ** 2)


def upright(env):
    return torch.exp(-(legs(env).gravity[:, :2] ** 2).sum(1) / 0.08 ** 2)


def posture(env):
    """Allowed distance from the standing pose, per joint: hip yaw, hip roll, hip pitch, knee, two ankle servos."""
    t = legs(env)
    walk = torch.tensor([0.15, 0.15, 0.40, 0.50, 0.35, 0.35] * 2, device=env.device)
    std = torch.where(t.walking[:, None], walk, torch.full_like(walk, 0.08))
    return torch.exp(-(((t.angle - t.zero - t.stand) / std) ** 2).mean(1))


def one_foot(env):
    """Time balanced on one foot, up to 0.25 s. More is not paid extra, because long steps make the body sway. When asked to stand: both feet down."""
    t = legs(env)
    single = t.touch.sum(1) == 1
    held = torch.where(t.touch, t.ground, t.air).amin(1).clamp(max=0.25) / 0.25
    too_long = t.air.amax(1) > 0.8
    return torch.where(t.walking, single * held * ~too_long, t.touch.all(1).float())


def foot_drag(env):
    """A foot that travels while it is less than CLEAR above the ground. How high it lifts is up to the policy:
    high enough for the ground it walks on, and no higher than the servos like."""
    t = legs(env)
    near = (1 - t.height / CLEAR).clamp(0, 1)
    return (~t.touch * near * (t.slide / 0.10).clamp(max=2)).sum(1)


def foot_slip(env):
    t = legs(env)
    return (t.touch * (t.slide / 0.05).clamp(max=2)).sum(1)


def hard_landing(env):
    t = legs(env)
    return (t.peak / t.weight - 1.5).clamp(0, 5).sum(1)


def feet_close(env):
    return ((0.086 - legs(env).gap) / 0.01).clamp(0, 2)


def heat(env):
    return legs(env).heat.sum(1)


def strain(env):
    """The hip roll servo gives its full torque at an error of 0.3 degrees. Beyond that only the asked torque still grows."""
    return legs(env).strain.sum(1)


def relax(env):
    t = legs(env)
    return (t.smooth ** 2).sum(1) * ~t.walking


def jerky(env):
    t = legs(env)
    return ((t._raw - t.a1) ** 2).sum(1)


def bounce(env):
    t = legs(env)
    return (t.rise / 0.12) ** 2 + (t.gyro[:, :2] ** 2).sum(1)


def fall(env):
    return legs(env).fell.float() / C.CONTROL_DT


# ---------------------------------------------------------------- harder ground only after success
def terrain_level(env, env_ids):
    """Walked at least 60 % of the requested way without falling: one level up. Fell early: one level down."""
    t, ground = legs(env), env.scene.terrain
    if env.common_step_counter == 0:
        return torch.zeros(())
    far = t.asked[env_ids] > 0.4
    up = far & ~t.fell[env_ids] & (t.done[env_ids] > 0.6 * t.asked[env_ids])
    down = t.fell[env_ids] & (t.t[env_ids] < 0.6 * env.max_episode_length_s)
    ground.update_env_origins(env_ids, up, down)
    level = ground.terrain_levels.float()
    out = {"mean": level.mean()}
    for i, n in enumerate(ground.cfg.terrain_generator.sub_terrains):
        of = ground.terrain_types == i
        if of.any():
            out[n] = level[of].mean()
    return out


@requires_model_fields("actuator_gainprm", "actuator_biasprm", "actuator_forcerange")
def new_episode(env, env_ids):
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None else env_ids.long()
    t, m, n = legs(env), env.sim.model, len(ids)
    if not n:
        return
    f = {k: env.sim.get_default_field(k) for k in ("actuator_gainprm", "actuator_biasprm", "actuator_forcerange")}
    u, (a, b), (lo, hi) = torch.rand((2, n, 1), device=env.device), t.s.stiffness, t.s.strength
    kp, st = a + (b - a) * u[0], lo + (hi - lo) * u[1]
    m.actuator_gainprm[ids, :, 0] = f["actuator_gainprm"][:, 0] * kp
    m.actuator_biasprm[ids, :, 1] = f["actuator_biasprm"][:, 1] * kp
    m.actuator_forcerange[ids] = f["actuator_forcerange"] * st[..., None]     # the hard torque gate
    t.strength[ids] = st[:, 0]
    t.begin(ids)


def push(env, env_ids):
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None else env_ids.long()
    a, p = (torch.rand(len(ids), device=env.device) for _ in range(2))
    p = p * legs(env).s.push
    env.sim.data.qvel[ids, 0] += p * torch.cos(2 * math.pi * a)
    env.sim.data.qvel[ids, 1] += p * torch.sin(2 * math.pi * a)


def make_env_cfg(stage: Stage, envs: int) -> ManagerBasedRlEnvCfg:
    if stage.terrain:
        ground = TerrainEntityCfg(terrain_type="generator", max_init_terrain_level=1, terrain_generator=TerrainGeneratorCfg(
            size=(5.0, 5.0), border_width=3.0, num_rows=8, curriculum=True, add_lights=True, sub_terrains=stage.terrain))
    else:
        ground = TerrainEntityCfg(terrain_type="plane")
    robot = EntityCfg(spec_fn=lambda: training_spec(floor=False),
                      init_state=EntityCfg.InitialStateCfg(pos=(0, 0, 0), joint_pos={".*": 0.0}))
    weights = {**REWARDS, **stage.rewards}
    here, body = globals(), SceneEntityCfg("robot", body_names=("pelvis",))
    events = {
        "friction": EventTermCfg(mode="startup", func=dr.geom_friction, params=dict(
            asset_cfg=SceneEntityCfg("robot", geom_names=("sole_.*",)), operation="abs", ranges=stage.friction, shared_random=True)),
        "centre": EventTermCfg(mode="startup", func=dr.body_com_offset, params=dict(
            asset_cfg=body, operation="add", ranges=(-C.RANDOM["body_shift"], C.RANDOM["body_shift"]))),
        "start": EventTermCfg(mode="reset", func=new_episode)}
    if stage.extra_mass != (0.0, 0.0):
        events["mass"] = EventTermCfg(mode="startup", func=dr.body_mass, params=dict(asset_cfg=body, operation="add", ranges=stage.extra_mass))
    if stage.push:
        events["push"] = EventTermCfg(mode="interval", func=push, interval_range_s=(3.0, 7.0))
    return ManagerBasedRlEnvCfg(
        decimation=round(C.CONTROL_DT / C.SIM_DT), episode_length_s=16.0,
        scene=SceneCfg(num_envs=envs, env_spacing=1.5, terrain=ground, entities={"robot": robot}),
        sim=SimulationCfg(nconmax=80 if stage.terrain else 40, njmax=300 if stage.terrain else 120, mujoco=MujocoCfg(
            timestep=C.SIM_DT, integrator="implicitfast", cone="elliptic", iterations=20, ls_iterations=20)),
        actions={"legs": LegsCfg(entity_name="robot", stage=stage)},
        observations={"actor": ObservationGroupCfg(terms={"robot": ObservationTermCfg(func=actor_obs)}),
                      "critic": ObservationGroupCfg(terms={"truth": ObservationTermCfg(func=critic_obs)})},
        rewards={k: RewardTermCfg(func=here[k], weight=w) for k, w in weights.items()},
        terminations={"fell": TerminationTermCfg(func=lambda env: legs(env).update()),
                      "time_out": TerminationTermCfg(func=time_out, time_out=True)},
        events=events,
        curriculum={"terrain": CurriculumTermCfg(func=terrain_level)} if stage.terrain else {})
