"""The same walking task on an NVIDIA GPU, with mjlab (https://github.com/mujocolab/mjlab).

Same robot, servo limits, planned gait, observations and rewards as train.py, with thousands of robots at once.
The result is a normal policy.npz, so play.py and evaluate.py open it on any PC, without a graphics card.

    pip install -r requirements-mjlab.txt            # Linux with an NVIDIA GPU, CUDA 12.4 or newer
    python mjlab_train.py --name uni1                # 4096 robots, 3000 rounds
    python mjlab_train.py --name uni1 --pretrained   # start from the policy that comes with the repo
    python mjlab_train.py --name uni2 --resume uni1  # continue an earlier run
    python mjlab_train.py --name uni3 --rough 4      # ground with bumps up to 4 mm
    python mjlab_train.py --name uni4 --two-knee     # two servos on each knee

Afterwards copy runs/<name>/policy.npz to your PC and run:  python play.py --run <name>

Not included here, but in train.py: slopes.
"""
import argparse
import math
import os
from dataclasses import asdict, dataclass

import numpy as np
import torch

from mjlab.entity import EntityCfg
from mjlab.envs import ManagerBasedRlEnv, ManagerBasedRlEnvCfg
from mjlab.envs.mdp import dr, time_out
from mjlab.managers.action_manager import ActionTerm, ActionTermCfg
from mjlab.managers.event_manager import EventTermCfg, requires_model_fields
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.rl import (MjlabOnPolicyRunner, RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg,
                      RslRlVecEnvWrapper)
from mjlab.scene import SceneCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.terrains import TerrainEntityCfg
from mjlab.utils.torch import configure_torch_backends

import config as C
from gait import ACTOR_OBS, MIRROR_ACT, MIRROR_OBS
from model import ARM_ACT, ARM_POSE, LEG_ACT, servo_table, training_spec


# ---------------------------------------------------------------- small maths, one row per robot
def to_robot(v):
    """Axes of the robot file -> forward, left, up."""
    return torch.stack([-v[..., 1], v[..., 0], v[..., 2]], -1)


def rotate_inv(q, v):
    w, u = q[..., :1], -q[..., 1:]
    t = 2 * torch.linalg.cross(u, v)
    return v + w * t + torch.linalg.cross(u, t)


def heading(q):
    w, x, y, z = q.unbind(-1)
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# ---------------------------------------------------------------- the gait: clock, command, planned motion, servos
@dataclass(kw_only=True)
class GaitCfg(ActionTermCfg):
    two_knee: bool = False

    def build(self, env):
        return Gait(self, env)


class Gait(ActionTerm):
    """Turns policy outputs into servo targets, and keeps everything the rewards need."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        n, dev, m = self.num_envs, self.device, env.sim.mj_model
        T = lambda a: torch.tensor(np.asarray(a), dtype=torch.float32, device=dev)
        I = lambda a: torch.tensor(np.asarray(a), dtype=torch.long, device=dev)
        r = np.load(C.REFERENCE)
        for k in ("speeds", "act", "arm", "step_time", "side", "turn", "stand", "stand_qpos", "qpos", "tilt"):
            setattr(self, "r_" + k, T(r[k]))
        self.N = r["act"].shape[1]
        name = lambda s: "robot/" + s
        self.leg = I([m.actuator(name(a)).id for a in LEG_ACT])
        self.arm = I([m.actuator(name(a)).id for a in ARM_ACT])

        class Named:                      # servo_table() uses the names without the robot/ prefix
            actuator_trntype, actuator_trnid = m.actuator_trntype, m.actuator_trnid
            dof_damping, jnt_dofadr = m.dof_damping, m.jnt_dofadr
            actuator = staticmethod(lambda a: m.actuator(name(a)))
        rated, stall, drag = servo_table(Named, LEG_ACT, cfg.two_knee)
        self.rated, self.stall, self.drag = T(rated), T(stall), T(drag)
        adr = {m.sensor(i).name.split("/")[-1]: m.sensor_adr[i] for i in range(m.nsensor)}
        three = lambda s: I([adr[s], adr[s] + 1, adr[s] + 2])
        self.i_f, self.i_v = (I([adr[f"{k}_{a}"] for a in LEG_ACT]) for k in ("force", "speed"))
        self.i_ang = I([adr[f"angle_{a}"] for a in LEG_ACT])
        self.i_load, self.i_vel = I([adr["load_L"], adr["load_R"]]), three("body_vel")
        self.i_pos, self.i_fv, self.i_up, self.i_toe = (
            torch.stack([three(k + "_L"), three(k + "_R")]) for k in ("pos", "vel", "up", "fwd"))
        self.weight = float(m.body_mass[1:].sum() * 9.81)
        self.nsub = round(C.CONTROL_DT / C.SIM_DT)
        z = lambda *s: torch.zeros((n,) + s, device=dev)
        self._raw, self.a1, self.a2, self.fix = z(12), z(12), z(12), z(12)
        self.now, self.old, self.new, self.ref, self.zref, self.arm_t = z(12), z(12), z(12), z(12), z(), z(2)
        self.want, self.cmd, self.phase, self.g = z(3), z(3), z(), z()
        self.t, self.next_cmd = z(), z()
        self.sent = z(8, 12)                      # the last targets, newest first. Enough for a delay of 120 ms
        self.zero, self.delay, self.strength = z(12), z(), torch.ones(n, device=dev)
        self.vel_avg = z(3)
        self.sq, self.over, self.sat, self.peak, self.k = z(12), z(12), z(12), z(2), 0
        self.fell = torch.zeros(n, dtype=torch.bool, device=dev)
        self.log = {}
        # half of the robots practise as their own mirror image
        self.flip = (torch.arange(n, device=dev) % 2 == 1)[:, None]
        self.m_act, self.m_obs = (I(MIRROR_ACT[0]), T(MIRROR_ACT[1])), (I(MIRROR_OBS[0]), T(MIRROR_OBS[1]))

    action_dim = property(lambda self: 12)
    raw_action = property(lambda self: self._raw)

    # ------------------------------------------------------------ planned gait
    def step_time(self, v):
        s = ((v - self.r_speeds[0]) / (self.r_speeds[1] - self.r_speeds[0])).clamp(0, len(self.r_speeds) - 1.001)
        i = s.long()
        return self.r_step_time[i] + (s - i) * (self.r_step_time[i + 1] - self.r_step_time[i])

    def reference(self):
        v, g = self.cmd[:, 0], self.g
        s = ((v - self.r_speeds[0]) / (self.r_speeds[1] - self.r_speeds[0])).clamp(0, len(self.r_speeds) - 1.001)
        i, p = s.long(), (self.phase % 1) * self.N
        j = p.long() % self.N
        a, b, k = s - i, p - p.floor(), (j + 1) % self.N

        def mix(X):
            A, B = (a[:, None], b[:, None]) if X.dim() == 3 else (a, b)
            return (1 - A) * ((1 - B) * X[i, j] + B * X[i, k]) + A * ((1 - B) * X[i + 1, j] + B * X[i + 1, k])
        B, G = b[:, None], g[:, None]
        extra = sum(self.cmd[:, c, None] * ((1 - B) * X[j] + B * X[k]) for c, X in ((1, self.r_side), (2, self.r_turn)))
        return ((mix(self.r_act) + extra) * G + self.r_stand * (1 - G), mix(self.r_arm) * g,
                mix(self.r_qpos[..., 2]) * g + self.r_stand_qpos[2] * (1 - g), mix(self.r_tilt) * g)

    def swing(self):
        """Progress of each foot through its swing (0 to 1), -1 while it should stand."""
        out = []
        for start in (0.5, 0.0):
            u = ((self.phase - start) % 1) * 2
            w = (u - 0.20) / 0.77
            out.append(torch.where((u < 1) & (w > 0) & (w < 1) & (self.g > 0.99), w, torch.full_like(w, -1.0)))
        return torch.stack(out, 1)

    def new_command(self, ids):
        """A random velocity of the whole robot to follow: forward, sideways, turning."""
        if not len(ids):
            return
        u = torch.rand((len(ids), 5), device=self.device)
        lo, hi = (torch.tensor([r[i] for r in (C.VX, C.VY, C.YAW)], device=self.device) for i in (0, 1))
        w, kind = lo + (hi - lo) * u[:, :3], u[:, 3]
        w[kind < 0.45, 1:] = 0                          # mostly straight ahead
        w[(kind > 0.45) & (kind < 0.60), 1] = 0         # curves
        back = torch.rand(len(ids), device=self.device) < C.BACK_SHARE
        w[back, 0] = C.VX[0] + (0.02 - C.VX[0]) * torch.rand(int(back.sum()), device=self.device)
        w[kind > 1 - C.STAND_SHARE] = 0                 # stand still
        self.want[ids] = w
        self.next_cmd[ids] = self.t[ids] + 4 + 4 * u[:, 4]

    # ------------------------------------------------------------ start of an episode
    def begin(self, ids):
        d, dev, n = self._env.sim.data, self.device, len(ids)
        self.t[ids] = 0
        self.new_command(ids)
        w = self.want[ids] * (torch.rand((n, 1), device=dev) >= C.START_STANDING)    # some begin standing and set off
        self.cmd[ids] = w
        walk = w.abs().amax(1) > 0
        i = (self.r_speeds[None] - w[:, :1]).abs().argmin(1)
        j = torch.where(walk, torch.randint(0, self.N, (n,), device=dev), 0)
        self.g[ids], self.phase[ids] = walk.float(), j / self.N
        q = torch.where(walk[:, None], self.r_qpos[i, j], self.r_stand_qpos[None])
        j0 = j.clamp(max=self.N - 2)
        dt = (2 * self.r_step_time[i] / self.N)[:, None]
        rate = (self.r_qpos[i, j0 + 1] - self.r_qpos[i, j0]) / dt * walk[:, None]
        qd = torch.cat([rate[:, :3], 2 * rate[:, 4:7], rate[:, 7:]], 1)     # small body rotations
        q = q.clone()
        q[:, :2] = self._env.scene.env_origins[ids, :2]
        q[:, 2] += self._env.scene.env_origins[ids, 2] + 0.002
        q[:, 7:] += 0.02 * torch.randn_like(q[:, 7:])
        qd[:, :6] += 0.05 * torch.randn((n, 6), device=dev)
        d.qpos[ids], d.qvel[ids] = q, qd
        k = C.RANDOM
        self.zero[ids] = (2 * torch.rand((n, 12), device=dev) - 1) * k["joint_zero"]
        self.delay[ids] = torch.randint(k["delay"][0], k["delay"][1] + 1, (n,), device=dev).float()
        for x in (self._raw, self.a1, self.a2, self.fix):
            x[ids] = 0
        self.vel_avg[ids] = w
        ref, _, z, _ = self.reference()
        self.now[ids] = self.old[ids] = self.new[ids] = ref[ids] + self.zero[ids]
        self.sent[ids] = self.new[ids][:, None]
        self.zref[ids] = z[ids]

    # ------------------------------------------------------------ one control step (20 ms)
    def process_actions(self, actions):
        a = actions.clamp(-C.ACTION_CLIP, C.ACTION_CLIP)
        a = torch.where(self.flip, a[:, self.m_act[0]] * self.m_act[1], a)
        self.a2, self.a1, self._raw = self.a1, self._raw, a.clone()
        self.t += C.CONTROL_DT
        self.new_command((self.t >= self.next_cmd).nonzero().flatten())
        lim = torch.tensor(C.CMD_SLEW, device=self.device) * C.CONTROL_DT
        self.cmd += torch.maximum(torch.minimum(self.want - self.cmd, lim), -lim)
        moving = (torch.maximum(self.want.abs(), self.cmd.abs()) / torch.tensor([0.01, 0.01, 0.04], device=self.device)).amax(1) >= 1
        self.g = (self.g + torch.where(moving, 1.0, -1.0) * C.CONTROL_DT / 0.6).clamp(0, 1)
        self.phase = (self.phase + C.CONTROL_DT / (2 * self.step_time(self.cmd[:, 0])) * (self.g > 0)) % 1
        self.phase = torch.where(self.g <= 0, torch.zeros_like(self.phase), self.phase)
        self.ref, swing, self.zref, self.tilt = self.reference()
        lift = ARM_POSE["shoulder_lift"]
        self.arm_t = torch.stack([lift + swing, -lift + swing], 1)
        self.fix = self.fix + C.ACTION_SMOOTH * (a - self.fix)
        self.old, self.now = self.now, self.new
        self.new = self.ref + C.ACTION_SCALE * self.fix + self.zero
        self.sent = torch.cat([self.new[:, None], self.sent[:, :-1]], 1)
        self.k = 0
        for x in (self.sq, self.over, self.sat, self.peak):
            x.zero_()

    def measure(self):
        x = self._env.sim.data.sensordata[:]
        force = x[:, self.i_f]
        q = (force - self.drag * x[:, self.i_v]).abs() / self.rated
        self.sq += q ** 2 / self.nsub
        self.over += (q - 1).clamp(min=0) / self.nsub
        self.sat += (force.abs() > 0.97 * self.stall * self.strength[:, None]).float() / self.nsub
        self.peak = torch.maximum(self.peak, x[:, self.i_load])

    def apply_actions(self):
        """Before every physics step: a straight ramp to the new target that arrives late by the signal delay."""
        if self.k:
            self.measure()
        self.k += 1
        back = 1 - (self.k - self.delay) / self.nsub                   # how many targets ago, 0 is the newest
        i = back.long().clamp(0, self.sent.shape[1] - 2)
        f = (back - i).clamp(0, 1)[:, None]
        e = torch.arange(self.num_envs, device=self.device)
        target = self.sent[e, i] * (1 - f) + self.sent[e, i + 1] * f
        ctrl = self._env.sim.data.ctrl
        ctrl[:, self.leg], ctrl[:, self.arm] = target, self.arm_t[:, :self.arm.numel()]

    # ------------------------------------------------------------ rewards, the same as in ronin_env.py
    def reward(self):
        self.measure()
        W, d = C.REWARD, self._env.sim.data
        x, q, qd = d.sensordata[:], d.qpos[:], d.qvel[:]
        quat = q[:, 3:7]
        gyro = to_robot(qd[:, 3:6])
        down = torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(len(q), 3)
        grav = to_robot(rotate_inv(quat, down))
        yaw = heading(quat)
        c, s = torch.cos(yaw), torch.sin(yaw)
        vb = x[:, self.i_vel]
        fwd, left = s * vb[:, 0] - c * vb[:, 1], c * vb[:, 0] + s * vb[:, 1]
        self.vel_avg += (torch.stack([fwd, left, gyro[:, 2]], 1) - self.vel_avg) * (C.CONTROL_DT / 0.8)
        err = self.vel_avg - self.cmd
        pos, vel = x[:, self.i_ang], x[:, self.i_v]
        touch, sw = x[:, self.i_load] > 2.0, self.swing()
        fly = sw >= 0
        P, V, up, toe = (x[:, i] for i in (self.i_pos, self.i_fv, self.i_up, self.i_toe))
        base = self._env.scene.env_origins[:, 2]
        goal = C.FOOT_LIFT * torch.sin(math.pi * sw.clamp(0, 1)) ** 2
        clear = torch.where(goal > 0.006, ((P[..., 2] - base[:, None] - 0.0025) / goal.clamp(min=1e-6)).clamp(0, 1), 1.0).mean(1)
        fy = torch.atan2(-toe[..., 0], toe[..., 1]) - yaw[:, None]
        fy = (fy + math.pi) % (2 * math.pi) - math.pi
        gap = (c * (P[:, 0, 0] - P[:, 1, 0]) + s * (P[:, 0, 1] - P[:, 1, 1])).abs()
        edge = torch.minimum(sw.abs(), (1 - sw).abs()) < 0.06
        ok = (touch != fly) | (fly & edge)
        a, E = self._raw, lambda e2: torch.exp(-e2)
        height = q[:, 2] - base - self.zref
        r = dict(
            upright=E(((grav[:, 0] - math.sin(C.LEAN)) ** 2 + (grav[:, 1] - self.tilt) ** 2) / 0.08 ** 2),
            steady_body=E((vb[:, 2] / 0.12) ** 2 + (gyro[:, :2] ** 2).sum(1)),
            natural_joints=E(((pos - self.ref) ** 2).mean(1) / 0.09 ** 2),
            step_timing=ok.float().mean(1),
            foot_clearance=clear,
            feet_flat=E(((up[..., :2] ** 2).sum(-1) + 0.5 * fy ** 2).sum(1) / 0.15 ** 2),
            height=E((height / 0.015) ** 2),
            speed=E((err[:, 0] / 0.025) ** 2 + (err[:, 1] / 0.025) ** 2),
            turning=E((err[:, 2] / 0.12) ** 2),
            alive=torch.ones(len(q), device=self.device),
            overload=self.over.sum(1) / 4,
            heat=self.sq.sum(1) / 4,
            near_stall=self.sat.sum(1),
            jerky=((a - self.a1) ** 2).sum(1) + 0.5 * ((a - 2 * self.a1 + self.a2) ** 2).sum(1),
            correction=(a ** 2).sum(1),
            joint_shake=(vel ** 2).sum(1),
            foot_slip=(touch * (V[..., :2].norm(dim=-1) / 0.05).clamp(max=2)).sum(1),
            hard_landing=(self.peak / self.weight - 1.5).clamp(min=0).sum(1),
            feet_close=((0.086 - gap) / 0.01).clamp(0, 2),
        )
        total = sum(W[k] * v for k, v in r.items()).clamp(min=0) + W["fall"] * self.fell
        load = self.sq.reshape(-1, 2, 6).mean((0, 1)).sqrt()
        self.log = {"style/" + k: v.mean() for k, v in r.items()}
        self.log.update({"walk/speed_error_cm_s": err[:, 0].abs().mean() * 100, "walk/hip_pitch_load": load[2],
                         "walk/knee_load": load[3], "walk/ankle_load": load[4:].mean()})
        self._env.extras["log"].update(self.log)
        return torch.nan_to_num(total) * C.REWARD_SCALE

    def fallen(self):
        d = self._env.sim.data
        down = torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(self.num_envs, 3)
        q = d.qpos[:]
        height = q[:, 2] - self._env.scene.env_origins[:, 2] - self.zref
        self.fell = ((rotate_inv(q[:, 3:7], down)[:, 2] > -math.cos(C.MAX_TILT)) | (height.abs() > 0.12)
                     | ~torch.isfinite(q).all(1))
        return self.fell


# ---------------------------------------------------------------- functions mjlab calls
def gait(env) -> Gait:
    return env.action_manager.get_term("gait")


def actor_obs(env):
    """Only things the real robot can measure. Must stay the same as actor_obs() in gait.py."""
    t, d, k = gait(env), env.sim.data, C.RANDOM["noise"]
    q, qd, x = d.qpos[:], d.qvel[:], d.sensordata[:]
    nz = lambda a, w: a + w * (2 * torch.rand_like(a) - 1)
    down = torch.tensor([0.0, 0.0, -1.0], device=env.device).expand(env.num_envs, 3)
    ang = 2 * math.pi * t.phase
    o = torch.cat([
        nz(to_robot(qd[:, 3:6]), k["gyro"]) * 0.3,
        nz(to_robot(rotate_inv(q[:, 3:7], down)), k["gravity"]) * torch.tensor([2.0, 2.0, 1.0], device=env.device),
        t.cmd * torch.tensor([8.0, 15.0, 3.0], device=env.device),
        torch.stack([torch.sin(ang) * t.g, torch.cos(ang) * t.g, t.g], 1),
        (nz(x[:, t.i_ang] - t.zero, k["joint_pos"]) - t.r_stand) * 2.0,
        nz(x[:, t.i_v], k["joint_vel"]) * 0.15, t._raw * 0.5, t.fix * 0.5], 1)
    return torch.where(t.flip, o[:, t.m_obs[0]] * t.m_obs[1], o)


def critic_extra(env):
    t, d = gait(env), env.sim.data
    v = t.vel_avg - t.cmd
    x = torch.cat([to_robot(rotate_inv(d.qpos[:, 3:7], d.qvel[:, :3])) * 3, d.sensordata[:, t.i_load] / t.weight,
                      v[:, :1] * 15, v[:, 2:] * 3, t.strength[:, None] * 3 - 2.5], 1)
    sign = torch.tensor([1.0, -1, 1, 1, 1, 1, -1, 1], device=env.device)
    return torch.where(t.flip, x[:, [0, 1, 2, 4, 3, 5, 6, 7]] * sign, x)


@requires_model_fields("actuator_gainprm", "actuator_biasprm", "actuator_forcerange")
def new_episode(env, env_ids):
    """Random servo strength and stiffness, then a start somewhere inside the planned gait."""
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None else env_ids.long()
    t, m, n = gait(env), env.sim.model, len(ids)
    if not n:
        return
    f = {k: env.sim.get_default_field(k) for k in ("actuator_gainprm", "actuator_biasprm", "actuator_forcerange")}
    u = torch.rand((2, n, 1), device=env.device)
    (a, b), (lo, hi) = C.RANDOM["stiffness"], C.RANDOM["strength"]
    kp, st = a + (b - a) * u[0], lo + (hi - lo) * u[1]
    m.actuator_gainprm[ids, :, 0] = f["actuator_gainprm"][:, 0] * kp
    m.actuator_biasprm[ids, :, 1] = f["actuator_biasprm"][:, 1] * kp
    m.actuator_forcerange[ids] = f["actuator_forcerange"] * st[..., None]
    t.strength[ids] = st[:, 0]
    t.begin(ids)


def push(env, env_ids):
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None else env_ids.long()
    a = 2 * math.pi * torch.rand(len(ids), device=env.device)
    p = C.RANDOM["push"] * torch.rand(len(ids), device=env.device)
    env.sim.data.qvel[ids, 0] += p * torch.cos(a)
    env.sim.data.qvel[ids, 1] += p * torch.sin(a)


def make_env_cfg(envs, two_knee=False, hands=None, rough_mm=0.0):
    k, body = C.RANDOM, SceneEntityCfg("robot", body_names=("pelvis",))
    if rough_mm > 0:
        from mjlab.terrains import TerrainGeneratorCfg
        from mjlab.terrains.heightfield_terrains import HfRandomUniformTerrainCfg
        ground = TerrainEntityCfg(terrain_type="generator", terrain_generator=TerrainGeneratorCfg(
            size=(8.0, 8.0), border_width=2.0, num_rows=5, num_cols=5, add_lights=True, sub_terrains={
                "bumps": HfRandomUniformTerrainCfg(proportion=1.0, noise_range=(0.0, rough_mm / 1000), noise_step=0.0005,
                                                   vertical_scale=0.0005, horizontal_scale=0.05, border_width=0.25)}))
    else:
        ground = TerrainEntityCfg(terrain_type="plane")
    robot = EntityCfg(spec_fn=lambda: training_spec(two_knee, hands, floor=False),
                      init_state=EntityCfg.InitialStateCfg(pos=(0, 0, 0), joint_pos={".*": 0.0}))
    return ManagerBasedRlEnvCfg(
        decimation=round(C.CONTROL_DT / C.SIM_DT), episode_length_s=C.EPISODE_S, scale_rewards_by_dt=False,
        scene=SceneCfg(num_envs=envs, env_spacing=1.5, terrain=ground, entities={"robot": robot}),
        sim=SimulationCfg(nconmax=40, njmax=120, mujoco=MujocoCfg(
            timestep=C.SIM_DT, integrator="implicitfast", cone="elliptic", iterations=20, ls_iterations=20)),
        actions={"gait": GaitCfg(entity_name="robot", two_knee=two_knee)},
        observations={
            "actor": ObservationGroupCfg(terms={"robot": ObservationTermCfg(func=actor_obs)}),
            "critic": ObservationGroupCfg(terms={"robot": ObservationTermCfg(func=actor_obs),
                                                 "extra": ObservationTermCfg(func=critic_extra)})},
        rewards={"walking": RewardTermCfg(func=lambda env: gait(env).reward(), weight=1.0)},
        terminations={"time_out": TerminationTermCfg(func=time_out, time_out=True),
                      "fell": TerminationTermCfg(func=lambda env: gait(env).fallen())},
        events={
            "friction": EventTermCfg(mode="startup", func=dr.geom_friction, params=dict(
                asset_cfg=SceneEntityCfg("robot", geom_names=("sole_.*",)), operation="abs", ranges=k["friction"],
                shared_random=True)),
            "mass": EventTermCfg(mode="startup", func=dr.body_mass, params=dict(asset_cfg=body, operation="add", ranges=k["body_mass"])),
            "centre": EventTermCfg(mode="startup", func=dr.body_com_offset, params=dict(
                asset_cfg=body, operation="add", ranges=(-k["body_shift"], k["body_shift"]))),
            "start": EventTermCfg(mode="reset", func=new_episode),
            "push": EventTermCfg(mode="interval", func=push, interval_range_s=k["push_every"])})


def make_rl_cfg(name, iterations):
    std = {"class_name": "GaussianDistribution", "init_std": math.exp(C.LOG_STD), "std_type": "log"}
    return RslRlOnPolicyRunnerCfg(
        actor=RslRlModelCfg(hidden_dims=tuple(C.NET["pi"]), activation="elu", obs_normalization=False, distribution_cfg=std),
        critic=RslRlModelCfg(hidden_dims=tuple(C.NET["vf"]), activation="elu", obs_normalization=True),
        algorithm=RslRlPpoAlgorithmCfg(
            value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2, entropy_coef=C.PPO["ent_coef"],
            num_learning_epochs=5, num_mini_batches=4, learning_rate=5e-4, schedule="adaptive", gamma=C.PPO["gamma"],
            lam=0.95, desired_kl=0.01, max_grad_norm=1.0),
        experiment_name="ronin", run_name=name, logger="tensorboard", upload_model=False, save_interval=50,
        num_steps_per_env=24, max_iterations=iterations)


class Runner(MjlabOnPolicyRunner):
    """Also writes policy.npz at every save, the format play.py and evaluate.py read."""
    folder, two_knee = None, False

    def layers(self):
        return [x for x in self.alg.get_policy().modules() if isinstance(x, torch.nn.Linear)]

    def save(self, path, infos=None):
        super().save(path, infos)
        out = dict(layers=0, two_knee=self.two_knee,
                   steps=(self.current_learning_iteration + 1) * self.cfg["num_steps_per_env"] * self.env.num_envs)
        for i, x in enumerate(self.layers()):
            out[f"w{i}"], out[f"b{i}"] = x.weight.detach().cpu().numpy(), x.bias.detach().cpu().numpy()
            out["layers"] = i + 1
        assert out["w0"].shape[1] == ACTOR_OBS
        np.savez(os.path.join(self.folder, "policy.npz"), **out)

    def learn(self, *a, **k):
        for n, x in self.alg.get_policy().named_parameters():
            if "std" in n:
                x.requires_grad_(False).fill_(C.LOG_STD)      # constant exploration, see config.LOG_STD
        super().learn(*a, **k)

    def start_from(self, path):
        z = np.load(path)
        with torch.no_grad():
            for i, x in enumerate(self.layers()):
                x.weight.copy_(torch.as_tensor(z[f"w{i}"])), x.bias.copy_(torch.as_tensor(z[f"b{i}"]))
        print("Starting from", path)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--name", required=True)
    p.add_argument("--robot", choices=("humanoid", "biped"), default="humanoid", help="biped: legs and pelvis only")
    p.add_argument("--version", choices=("v0.12.3", "v0.12.2", "v0.12.1", "v0.12", "v0.11"), default="v0.12.3", help="robot version")
    p.add_argument("--envs", type=int, default=4096, help="robots at once. Fewer if the GPU runs out of memory")
    p.add_argument("--iterations", type=int, default=3000)
    p.add_argument("--rough", type=float, default=0.0, metavar="MM", help="height of the bumps in mm")
    p.add_argument("--hands", choices=("jaw", "three_finger"), default=C.HANDS)
    p.add_argument("--two-knee", action="store_true")
    p.add_argument("--pretrained", action="store_true")
    p.add_argument("--resume", help="name of an earlier mjlab run")
    p.add_argument("--device", default="cuda:0" if torch.cuda.is_available() else "cpu")
    p.add_argument("--seed", type=int, default=0)
    a = p.parse_args()
    if a.device == "cpu":
        print("No NVIDIA GPU found. This works on the CPU only as a very slow check. Use train.py instead.")
    configure_torch_backends()
    folder = C.HERE / "runs" / a.name
    folder.mkdir(parents=True, exist_ok=True)
    cfg = make_env_cfg(a.envs, a.two_knee, a.hands, a.rough)
    cfg.seed = a.seed
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=a.device))
    rl = make_rl_cfg(a.name, a.iterations)
    rl.seed = a.seed
    Runner.folder, Runner.two_knee = str(folder), a.two_knee
    runner = Runner(env, asdict(rl), str(folder), a.device)
    if a.resume:
        old = sorted((C.HERE / "runs" / a.resume).glob("model_*.pt"), key=lambda f: int(f.stem.split("_")[1]))
        runner.load(str(old[-1]))
        print("Continuing from", old[-1])
    elif a.pretrained:
        runner.start_from(C.PRETRAINED)
    runner.learn(num_learning_iterations=a.iterations, init_at_random_ep_len=True)
    env.close()
    print(f"Saved in {folder}\nNext, on any PC:  python play.py --run {a.name}     python evaluate.py --run {a.name}")


if __name__ == "__main__":
    main()
