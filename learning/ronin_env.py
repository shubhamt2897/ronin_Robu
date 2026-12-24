"""Many Ronins walking at once, as a Stable-Baselines3 VecEnv. MuJoCo runs them on all CPU cores."""
import copy
import os

import mujoco
import numpy as np
from gymnasium import spaces
from mujoco import rollout
from stable_baselines3.common.vec_env import VecEnv

import config as C
import terrain
from gait import (ACTOR_OBS, CRITIC_EXTRA, MIRROR_ACT, MIRROR_OBS, Clock, Reference, actor_obs, heading,
                  rotate_inv, to_robot)
from model import ARM_ACT, ARM_POSE, LEG_ACT, Slices, servo_table, training_spec

FULL = mujoco.mjtState.mjSTATE_FULLPHYSICS


class RoninVecEnv(VecEnv):
    def __init__(self, n=256, threads=None, two_knee=False, seed=0, randomize=True):
        self.rng = np.random.default_rng(seed)
        self.two_knee, self.randomize = two_knee, randomize
        spec = training_spec(two_knee)
        terrain.add_to(spec)
        self.base = m = spec.compile()
        self.floor, self.ground = m.geom("floor").id, m.geom("ground").id
        self.maps = np.zeros((n, terrain.SIZE, terrain.SIZE), np.float32)
        self.level = 1.0                 # share of the greatest terrain height and slope, raised during training
        self.models = [copy.copy(m) for _ in range(n)]
        for e in [] if C.BIPED else np.nonzero((np.arange(n) // 2 * C.SHORT_ARMS_SHARE) % 1 < C.SHORT_ARMS_SHARE - 1e-9)[0]:
            self._short_arms(self.models[e])         # in pairs: one normal and one mirrored robot (see flip)
        threads = threads or os.cpu_count()
        self.pool = rollout.Rollout(nthread=threads)
        self.datas = [mujoco.MjData(m) for _ in range(threads)]
        self.ref, self.s = Reference(), Slices(m)
        self.nsub = round(C.CONTROL_DT / C.SIM_DT)
        self.nq, self.nv, self.nstate = m.nq, m.nv, mujoco.mj_stateSize(m, FULL)
        self.leg = np.array([m.actuator(a).id for a in LEG_ACT])
        self.arm = np.array([m.actuator(a).id for a in ARM_ACT], int)
        self.rated, self.stall, self.drag = servo_table(m, LEG_ACT, two_knee)
        s = self.s
        self.i_ang, self.i_f, self.i_v = (s.many([f"{k}_{a}" for a in LEG_ACT]) for k in ("angle", "force", "speed"))
        self.weight = m.body_mass.sum() * 9.81
        k = C.RANDOM
        self.gear_kp = m.actuator_gainprm[:, 0].copy(), m.actuator_biasprm.copy(), m.actuator_forcerange.copy()
        self.sole = [m.geom("sole_R").id, m.geom("sole_L").id]
        self.pelvis = m.body("pelvis").id
        self.state = np.zeros((n, self.nstate))
        self.clock = Clock(n, self.ref)
        z = lambda *a: np.zeros((n,) + a)
        self.a1, self.a2, self.target, self.target_old, self.arm_t = z(12), z(12), z(12), z(12), z(2)
        self.fix = z(12)                 # smoothed correction to the planned gait
        self.vel_avg, self.heat = z(3), z(12)
        self.t, self.next_cmd, self.next_push = np.zeros(n, int), np.zeros(n, int), np.zeros(n, int)
        self.zero, self.delay, self.grav = z(12), np.zeros(n, int), np.tile([0, 0, -1.0], (n, 1))
        self.friction, self.strength = np.ones(n), np.ones(n)
        self.ep_terms, self.stats = {}, {}
        # half of the robots practise as their own mirror image
        self.flip = np.arange(n) % 2 == 1 if randomize else np.zeros(n, bool)
        idx, sign = ACTOR_OBS + np.array([0, 1, 2, 4, 3, 5, 6, 7, 8, 9, 10]), [1, -1, 1, 1, 1, 1, -1, 1, 1, 1, -1]
        self.m_obs = np.r_[MIRROR_OBS[0], idx], np.r_[MIRROR_OBS[1], sign].astype(np.float32)
        self.ep_ret, self.ep_len = np.zeros(n), np.zeros(n, int)
        obs = spaces.Box(-np.inf, np.inf, (ACTOR_OBS + CRITIC_EXTRA,), np.float32)
        act = spaces.Box(-C.ACTION_CLIP, C.ACTION_CLIP, (12,), np.float32)
        super().__init__(n, obs, act)

    @staticmethod
    def _short_arms(m):
        """Same change as in ronin_stacks/v0.11/matching_hands.py: parts moved closer together, no shoulder spring."""
        k = dict(forearm=0.78, wrist=0.74, hand=0.90)
        for s in "rl":
            for part, f in k.items():
                m.body_pos[m.body(f"{part}_{s}").id] *= f
            m.body_ipos[m.body("upper_arm_" + s).id] *= k["forearm"]
            m.body_ipos[m.body("forearm_" + s).id] *= k["wrist"]
        for t in ("right_shoulder_spring", "left_shoulder_spring"):
            m.tendon_stiffness[m.tendon(t).id] = 0

    # ------------------------------------------------------------ start of an episode
    def _reset(self, ids):
        k, rng = C.RANDOM, self.rng
        for e in ids:
            m = self.models[e]
            if self.randomize:
                self.friction[e], self.strength[e] = rng.uniform(*k["friction"]), rng.uniform(*k["strength"])
                m.geom_friction[self.sole, 0] = self.friction[e]
                m.body_mass[self.pelvis] = self.base.body_mass[self.pelvis] + rng.uniform(*k["body_mass"])
                m.body_ipos[self.pelvis] = self.base.body_ipos[self.pelvis] + rng.uniform(-1, 1, 3) * k["body_shift"]
                kp = rng.uniform(*k["stiffness"])
                m.actuator_gainprm[:, 0] = self.gear_kp[0] * kp
                m.actuator_biasprm[:, 1] = self.gear_kp[1][:, 1] * kp
                m.actuator_forcerange[:] = self.gear_kp[2] * self.strength[e]
                self.zero[e] = rng.uniform(-1, 1, 12) * k["joint_zero"]
                self.delay[e] = rng.integers(k["delay"][0], k["delay"][1] + 1)
                self._new_ground(e)
                sl, d = rng.uniform(0, k["slope"]) * self.level, rng.uniform(0, 2 * np.pi)
                self.grav[e] = [np.sin(sl) * np.cos(d), np.sin(sl) * np.sin(d), -np.cos(sl)]
                m.opt.gravity[:] = 9.81 * self.grav[e]
        n = len(ids)
        self._new_command(ids)
        c = self.clock
        c.cmd[ids] = c.want[ids]
        c.cmd[ids[rng.uniform(size=n) < C.START_STANDING]] = 0      # these begin standing and have to set off
        walking = np.abs(c.cmd[ids]).max(1) > 0
        c.g[ids], c.phase[ids] = walking, rng.uniform(0, 1, n) * walking
        # begin somewhere inside the planned gait, with matching speeds
        v, dt = c.cmd[ids, 0], C.CONTROL_DT
        q, qd = np.zeros((n, self.nq)), np.zeros((n, self.nv))
        for r, e in enumerate(ids):
            if walking[r]:
                i = int(np.abs(self.ref.speeds - v[r]).argmin())
                j = int(c.phase[e] * self.ref.n)
                c.phase[e] = j / self.ref.n
                Q = self.ref.qpos[i]
                q[r] = Q[j]
                j0 = min(j, self.ref.n - 2)
                mujoco.mj_differentiatePos(self.base, qd[r], 2 * self.ref.Ts[i] / self.ref.n, Q[j0], Q[j0 + 1])
            else:
                q[r] = self.ref.stand_qpos
        q[:, :2] = 0
        q[:, 7:] += rng.normal(0, 0.02, (n, self.nq - 7))
        q[:, 2] += 0.002
        qd[:, :6] += rng.normal(0, 0.05, (n, 6))
        self.state[ids] = 0
        self.state[ids, 1:1 + self.nq] = q
        self.state[ids, 1 + self.nq:1 + self.nq + self.nv] = qd
        self.a1[ids] = self.a2[ids] = self.fix[ids] = 0
        self.vel_avg[ids], self.heat[ids] = c.cmd[ids], 0.5
        self.t[ids], self.ep_ret[ids], self.ep_len[ids] = 0, 0, 0
        self._schedule_push(ids)
        act = self.ref(c.cmd, c.phase, c.g)[0]
        self.target[ids] = self.target_old[ids] = act[ids] + self.zero[ids]

    def _new_ground(self, e):
        k, m, rng = C.RANDOM, self.models[e], self.rng
        kind = rng.choice(list(k["terrain"]), p=np.array(list(k["terrain"].values())) / sum(k["terrain"].values()))
        rough = kind != "flat"
        if rough:
            z = terrain.make(kind, rng.uniform(0.2, 1) * k["terrain_mm"][kind] * self.level, rng)
            self.maps[e], m.hfield_data[:] = z, (z / terrain.TOP).ravel()
        else:
            self.maps[e] = 0
        m.geom_contype[self.ground] = m.geom_conaffinity[self.ground] = rough
        m.geom_contype[self.floor] = m.geom_conaffinity[self.floor] = not rough

    def _new_command(self, ids):
        rng, n = self.rng, len(ids)
        w = np.stack([rng.uniform(*C.VX, n), rng.uniform(*C.VY, n), rng.uniform(*C.YAW, n)], 1)
        kind = rng.uniform(size=n)
        w[kind < 0.45, 1:] = 0                              # mostly straight ahead
        w[(kind > 0.45) & (kind < 0.60), 1] = 0             # curves
        back = rng.uniform(size=n) < C.BACK_SHARE
        w[back, 0] = rng.uniform(C.VX[0], max(0.02, C.VX[0]), back.sum())   # enough practice at walking backwards
        w[kind > 1 - C.STAND_SHARE] = 0                     # stand still
        self.clock.want[ids] = w
        self.next_cmd[ids] = self.t[ids] + rng.integers(200, 400, n)

    def _schedule_push(self, ids):
        a, b = C.RANDOM["push_every"]
        self.next_push[ids] = self.t[ids] + (self.rng.uniform(a, b, len(ids)) / C.CONTROL_DT).astype(int)

    def reset(self):
        ids = np.arange(self.num_envs)
        self._reset(ids)
        self.t[:] = self.rng.integers(0, int(C.EPISODE_S / C.CONTROL_DT / 2), self.num_envs)
        self.next_push += self.t
        self.next_cmd += self.t
        # one passive look at the sensors
        _, sens = self.pool.rollout(self.models, self.datas, self.state, self._controls(self.target)[:, :1])
        return self._observe(sens[:, -1])

    # ------------------------------------------------------------ one control step (20 ms)
    def _controls(self, new):
        """Servo targets for each physics step: a straight ramp from the old target to the new one (as the servo's
        own goal-time setting does), arriving late by the signal delay."""
        u = np.zeros((self.num_envs, self.nsub, self.base.nu))
        k = (np.arange(1, self.nsub + 1)[None, :] - self.delay[:, None])[..., None] / self.nsub
        now = self.target[:, None] + (new - self.target)[:, None] * k
        before = self.target_old[:, None] + (self.target - self.target_old)[:, None] * (k + 1)
        u[:, :, self.leg] = np.where(k > 0, now, before)
        u[:, :, self.arm] = self.arm_t[:, None, :len(self.arm)]
        return u

    def step_async(self, actions):
        self.action = np.clip(actions, -C.ACTION_CLIP, C.ACTION_CLIP).astype(float)
        self.action[self.flip] = self.action[self.flip][:, MIRROR_ACT[0]] * MIRROR_ACT[1]

    def step_wait(self):
        a, c = self.action, self.clock
        c.advance()
        ref, swing, zref, self.tilt = self.ref(c.cmd, c.phase, c.g)
        self.arm_t = np.stack([ARM_POSE["shoulder_lift"] + swing, -ARM_POSE["shoulder_lift"] + swing], 1)
        self.fix += C.ACTION_SMOOTH * (a - self.fix)
        new = ref + C.ACTION_SCALE * self.fix + self.zero
        if self.randomize:
            hit = np.nonzero(self.t >= self.next_push)[0]
            if len(hit):
                d = self.rng.uniform(0, 2 * np.pi, len(hit))
                p = self.rng.uniform(0, C.RANDOM["push"], len(hit))
                self.state[hit, 1 + self.nq] += p * np.cos(d)
                self.state[hit, 2 + self.nq] += p * np.sin(d)
                self._schedule_push(hit)
        st, sens = self.pool.rollout(self.models, self.datas, self.state, self._controls(new))
        self.state = st[:, -1].copy()
        self.target_old, self.target = self.target, new
        bad = ~np.isfinite(self.state).all(1)
        self.state[bad] = 0
        self.state[bad, 4] = 1
        sens = np.nan_to_num(sens)
        rew, fell = self._reward(sens, a, ref, zref)
        self.a2, self.a1 = self.a1, a.copy()
        self.t += 1
        self.ep_ret += rew
        self.ep_len += 1
        fell |= bad
        late = self.t >= int(C.EPISODE_S / C.CONTROL_DT)
        done = fell | late
        cmd = np.nonzero((self.t >= self.next_cmd) & ~done)[0]
        if len(cmd):
            self._new_command(cmd)
        obs = self._observe(sens[:, -1])
        infos = [{} for _ in range(self.num_envs)]
        ids = np.nonzero(done)[0]
        if len(ids):
            for e in ids:
                infos[e] = {"terminal_observation": obs[e].copy(), "TimeLimit.truncated": bool(late[e] and not fell[e]),
                            "episode": {"r": float(self.ep_ret[e]), "l": int(self.ep_len[e]), "t": 0.0}}
            self._reset(ids)
            obs[ids] = self._observe(sens[:, -1])[ids]
        return obs, rew.astype(np.float32), done, infos

    # ------------------------------------------------------------ observations
    def _body(self):
        q = self.state[:, 1:1 + self.nq]
        qd = self.state[:, 1 + self.nq:1 + self.nq + self.nv]
        quat = q[:, 3:7]
        gyro = to_robot(qd[:, 3:6])
        grav = to_robot(rotate_inv(quat, self.grav))
        return q, qd, quat, gyro, grav

    def _observe(self, x):
        q, qd, quat, gyro, grav = self._body()
        k, rng, s = C.RANDOM["noise"], self.rng, self.s
        # joint angles straight from the state, so they are right after a reset too
        pos, vel = self._servo_state(q, qd)
        on = float(self.randomize)
        nz = lambda a, w: a + on * w * rng.uniform(-1, 1, a.shape)
        o = actor_obs(nz(gyro, k["gyro"]), nz(grav, k["gravity"]), self.clock, nz(pos - self.zero, k["joint_pos"]),
                      nz(vel, k["joint_vel"]), self.a1, self.fix, self.ref.stand)
        load = np.concatenate([x[:, s["load_R"]], x[:, s["load_L"]]], 1) / self.weight
        v = self.vel_avg - self.clock.cmd
        slope = to_robot(self.grav)[:, :2]
        extra = np.concatenate([to_robot(rotate_inv(quat, qd[:, :3])) * 3, load, slope * 20, v[:, :1] * 15,
                                self.friction[:, None], self.strength[:, None] * 3 - 2.5, v[:, 2:] * 3], 1)
        o = np.concatenate([o, extra.astype(np.float32)], 1)
        o[self.flip] = o[self.flip][:, self.m_obs[0]] * self.m_obs[1]
        return o

    def _servo_state(self, q, qd):
        m = self.base
        if not hasattr(self, "_map"):
            # servo angle is a fixed mix of joint angles (the ankle pushrods), found once from the model
            M, off, d = np.zeros((12, self.nv)), np.zeros(12), mujoco.MjData(m)
            d.qpos[:] = self.ref.stand_qpos
            mujoco.mj_forward(m, d)
            for r, a in enumerate(self.leg):
                if m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT:
                    M[r, m.jnt_dofadr[m.actuator_trnid[a, 0]]] = 1
                else:
                    t = m.actuator_trnid[a, 0]
                    for w in range(m.tendon_adr[t], m.tendon_adr[t] + m.tendon_num[t]):
                        M[r, m.jnt_dofadr[m.wrap_objid[w]]] = m.wrap_prm[w]
            self._map = M[:, 6:]
        return q[:, 7:] @ self._map.T, qd[:, 6:] @ self._map.T

    # ------------------------------------------------------------ rewards
    def _reward(self, x, a, ref, zref):
        W, s, c = C.REWARD, self.s, self.clock
        q, qd, quat, gyro, grav = self._body()
        end = x[:, -1]
        torque = x[:, :, self.i_f] - self.drag * x[:, :, self.i_v]
        ratio = np.abs(torque) / self.rated
        yaw = heading(quat)
        vb = end[:, s["body_vel"]]
        fwd = -(-np.sin(yaw) * vb[:, 0] + np.cos(yaw) * vb[:, 1])
        left = np.cos(yaw) * vb[:, 0] + np.sin(yaw) * vb[:, 1]
        # speed is averaged over about one walking cycle, because the body sways with every step
        self.vel_avg += (np.stack([fwd, left, gyro[:, 2]], 1) - self.vel_avg) * (C.CONTROL_DT / 0.8)
        err = self.vel_avg - c.cmd
        pos, vel = self._servo_state(q, qd)
        load = np.concatenate([x[:, :, s["load_R"]], x[:, :, s["load_L"]]], 2)
        touch = load[:, -1] > 2.0
        sw = c.swing()
        should_fly = sw >= 0
        P = np.stack([end[:, s["pos_R"]], end[:, s["pos_L"]]], 1)
        V = np.stack([end[:, s["vel_R"]], end[:, s["vel_L"]]], 1)
        up = np.stack([end[:, s["up_R"]], end[:, s["up_L"]]], 1)
        toe = np.stack([end[:, s["fwd_R"]], end[:, s["fwd_L"]]], 1)
        under = terrain.height(self.maps, P[..., :2])             # ground height below each foot
        base = np.where(touch, under, 0).sum(1) / np.maximum(touch.sum(1), 1)
        base = np.where(touch.any(1), base, under.mean(1))
        goal_z = C.FOOT_LIFT * np.sin(np.pi * np.clip(sw, 0, 1)) ** 2
        clear = np.where(goal_z > 0.006, np.clip((P[..., 2] - under - 0.0025) / np.maximum(goal_z, 1e-6), 0, 1), 1).mean(1)
        foot_yaw = np.arctan2(-toe[..., 0], toe[..., 1]) - yaw[:, None]
        foot_yaw = (foot_yaw + np.pi) % (2 * np.pi) - np.pi
        gap = np.abs(np.cos(yaw) * (P[:, 0, 0] - P[:, 1, 0]) + np.sin(yaw) * (P[:, 0, 1] - P[:, 1, 1]))
        edge = np.minimum(np.abs(sw), np.abs(1 - sw)) < 0.06      # do not judge the exact moment of contact
        ok = (touch != should_fly) | (should_fly & edge)
        cost_slip = (touch * np.minimum(np.linalg.norm(V[..., :2], axis=-1) / 0.05, 2)).sum(1)
        E = lambda e2: np.exp(-e2)
        r = dict(
            upright=E(((grav[:, 0] - np.sin(C.LEAN)) ** 2 + (grav[:, 1] - self.tilt) ** 2) / 0.08 ** 2),
            steady_body=E((vb[:, 2] / 0.12) ** 2 + (gyro[:, :2] ** 2).sum(1) / 1.0 ** 2),
            natural_joints=E(((pos - ref) ** 2).mean(1) / 0.09 ** 2),
            step_timing=ok.mean(1),
            foot_clearance=clear,
            feet_flat=E(((up[..., :2] ** 2).sum(-1) + 0.5 * foot_yaw ** 2).sum(1) / 0.15 ** 2),
            height=E(((q[:, 2] - base - zref) / 0.020) ** 2),
            speed=E((err[:, 0] / 0.025) ** 2 + (err[:, 1] / 0.025) ** 2),
            turning=E((err[:, 2] / 0.12) ** 2),
            alive=np.ones(len(q)),
            overload=np.maximum(ratio - 1, 0).mean(1).sum(1) / 4,
            heat=(ratio ** 2).mean(1).sum(1) / 4,
            near_stall=(np.abs(x[:, :, self.i_f]) > 0.97 * self.stall * self.strength[:, None, None]).mean(1).sum(1),
            jerky=((a - self.a1) ** 2).sum(1) + 0.5 * ((a - 2 * self.a1 + self.a2) ** 2).sum(1),
            correction=(a ** 2).sum(1),
            joint_shake=(vel ** 2).sum(1),
            foot_slip=cost_slip,
            hard_landing=np.maximum(load.max(1) / self.weight - 1.5, 0).sum(1),
            feet_close=np.clip((0.086 - gap) / 0.01, 0, 2),
        )
        self.heat += (ratio.__pow__(2).mean(1) - self.heat) * C.CONTROL_DT / 2.0
        fell = (grav[:, 2] > -np.cos(C.MAX_TILT)) | (np.abs(q[:, 2] - base - zref) > 0.12)
        # never below zero while standing, so falling early can not pay off
        total = np.maximum(sum(W[k] * v for k, v in r.items()), 0.0) + W["fall"] * fell
        for k, v in r.items():
            self.ep_terms[k] = 0.99 * self.ep_terms.get(k, v.mean()) + 0.01 * v.mean()
        g = 0.01
        load_now = np.sqrt(self.heat).reshape(-1, 2, 6).mean((0, 1))
        self.stats = {"speed_error_cm_s": float(np.abs(err[:, 0]).mean() * 100), "knee_load": float(load_now[3]),
                      "hip_pitch_load": float(load_now[2]), "ankle_load": float(load_now[4:].mean())}
        return total * C.REWARD_SCALE, fell

    # ------------------------------------------------------------ things Stable-Baselines3 asks for
    def close(self):
        self.pool.close()

    def get_attr(self, name, indices=None):
        return [getattr(self, name, None)] * self.num_envs

    def set_attr(self, name, value, indices=None):
        setattr(self, name, value)

    def env_method(self, name, *a, indices=None, **k):
        return [getattr(self, name)(*a, **k)]

    def env_is_wrapped(self, w, indices=None):
        return [False] * self.num_envs

    def seed(self, seed=None):
        self.rng = np.random.default_rng(seed)
        return [seed] * self.num_envs
