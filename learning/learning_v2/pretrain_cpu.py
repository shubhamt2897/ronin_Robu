"""Pretrains stage 1 (flat floor) or stage 2 (uneven ground, cobblestones) without a graphics card, as a head start for the GPU.

    python pretrain_cpu.py --minutes 60                 # biped: copies the older walk for 8 minutes, then rewards alone
    python pretrain_cpu.py --minutes 60 --teach 0       # from nothing
    python pretrain_cpu.py --minutes 60 --resume        # carry on
    python pretrain_cpu.py --minutes 60 --robot humanoid
    python pretrain_cpu.py --minutes 30 --robot humanoid --uneven     # stage 2, continues from pretrained/<robot>_1_flat.pt

Same rewards, servos, delay, inputs and network as stage1_flat.py (they are imported from ronin_task.py), but the physics runs in
normal MuJoCo on the CPU cores. The result has the same format, so the GPU stages can continue from it:

    python stage1_flat.py --pretrained
"""
import argparse
import contextlib
import copy
import csv
import io
import os
import shutil
import time
import types
from dataclasses import asdict

import mujoco
import numpy as np
import torch
from mujoco import rollout
from tensordict import TensorDict

import config as C
import ronin_task as T
from teach import older_file
from model import training_spec
import stage1_flat
import stage2_uneven
from trainer import PRETRAINED, RUNS, Runner, ppo


terrain = older_file("terrain")
GROUND = (("flat", 0.2, 0), ("bumps", 0.3, 25), ("steps", 0.1, 20), ("cobbles", 0.25, 20), ("hills", 0.15, 50))     # share of robots, height in mm at the hardest level
LEVELS = 8


class Named:
    """The robot file without the robot/ prefix that mjlab puts in front of every name."""
    def __init__(self, m):
        self.m = m

    def __getattr__(self, k):
        return getattr(self.m, k)

    def actuator(self, n):
        return self.m.actuator(n.replace("robot/", ""))


class Scene:
    def __getitem__(self, k):
        return None


class CpuEnv:
    """What Legs and the reward functions of ronin_task.py need, on plain MuJoCo."""
    def __init__(self, stage, n, threads, seed=0):
        torch.manual_seed(seed)
        self.rng = np.random.default_rng(seed)
        self.stage, self.num_envs, self.device, self.threads = stage, n, "cpu", threads
        self.step_dt, self.nsub, self.common_step_counter = C.CONTROL_DT, round(C.CONTROL_DT / C.SIM_DT), 0
        self.max_episode_length_s, self.max_episode_length = 16.0, round(16.0 / C.CONTROL_DT)
        spec = training_spec()
        self.uneven = bool(stage.terrain)
        if self.uneven:
            terrain.add_to(spec)
        base = spec.compile()
        base.opt.timestep, base.opt.iterations, base.opt.integrator = C.SIM_DT, 20, mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        self.base, self.models = base, [copy.copy(base) for _ in range(n)]
        for m in self.models:
            m.geom("sole_L").friction[0] = m.geom("sole_R").friction[0] = self.rng.uniform(*stage.friction)
            m.geom("floor").friction[0] = 0.01                   # MuJoCo takes the higher value of the two
            if self.uneven:
                m.geom("ground").friction[0] = 0.01
            m.body("pelvis").ipos[:] += self.rng.uniform(-C.RANDOM["body_shift"], C.RANDOM["body_shift"], 3)
        self.datas = [mujoco.MjData(base) for _ in range(threads)]
        self.roll = rollout.Rollout(nthread=threads)
        self.ns, self.nq, self.nv = mujoco.mj_stateSize(base, mujoco.mjtState.mjSTATE_FULLPHYSICS), base.nq, base.nv
        z = lambda k: torch.zeros((n, k))
        self.sim = types.SimpleNamespace(mj_model=Named(base), data=types.SimpleNamespace(
            qpos=z(self.nq), qvel=z(self.nv), ctrl=z(base.nu), sensordata=z(base.nsensordata)))
        self.scene, self.total = Scene(), 0
        self.scene.env_origins = torch.zeros((n, 3))
        self.warm = np.zeros((n, self.nv))
        share = np.cumsum([g[1] for g in GROUND])
        self.kind = np.searchsorted(share, (np.arange(n) // 2 + 0.5) / ((n + 1) // 2) * share[-1])      # in pairs: one normal, one mirrored
        self.level, self.started = self.rng.integers(0, 3, n), False
        self.next_push = self.rng.uniform(3, 7, n)
        self.legs = T.Legs(T.LegsCfg(entity_name="robot", stage=stage), self)
        self.action_manager = types.SimpleNamespace(get_term=lambda _: self.legs)
        self.weights = {**T.REWARDS, **stage.rewards}
        self.num_actions, self.cfg, self.unwrapped = 12, {}, self
        self.episode_length_buf = torch.zeros(n, dtype=torch.long)
        self.clear()
        self.reset_ids(torch.arange(n))
        self.started = True
        self.sensors(range(n))
        self.obs = self.observe()

    def clear(self):
        self.lengths, self.sums, self.count, self.speed, self.lifts = [], {k: 0.0 for k in self.weights}, 0, [0.0, 0.0], []

    def reset_ids(self, ids):
        s = self.stage
        for i in ids.tolist():
            kp, st, m = self.rng.uniform(*s.stiffness), self.rng.uniform(*s.strength), self.models[i]
            m.actuator_gainprm[:, 0] = self.base.actuator_gainprm[:, 0] * kp
            m.actuator_biasprm[:, 1] = self.base.actuator_biasprm[:, 1] * kp
            m.actuator_forcerange[:] = self.base.actuator_forcerange * st        # the hard torque gate
            self.legs.strength[i] = st
            if self.uneven:
                self.new_ground(i)
            self.next_push[i] = self.rng.uniform(3, 7)
        self.legs.begin(ids)
        self.warm[ids.numpy()] = 0
        self.episode_length_buf[ids] = 0

    def new_ground(self, i):
        """Harder after walking 60 % of the asked way without a fall, easier after an early fall. The same rule as on the GPU."""
        t, m = self.legs, self.models[i]
        if self.started:
            up = t.asked[i] > 0.4 and not t.fell[i] and t.done[i] > 0.6 * t.asked[i]
            down = t.fell[i] and t.t[i] < 0.6 * self.max_episode_length_s
            self.level[i] = np.clip(self.level[i] + int(up) - int(down), 0, LEVELS - 1)
            if up and self.level[i] == LEVELS - 1:
                self.level[i] = self.rng.integers(0, LEVELS)             # finished: some easier ground again, so it is not forgotten
        kind, _, mm = GROUND[self.kind[i]]
        rough = kind != "flat"
        if rough:
            m.hfield_data[:] = (terrain.make(kind, mm * (self.level[i] + 1) / LEVELS, self.rng) / terrain.TOP).ravel()
        for g, on in (("ground", rough), ("floor", not rough)):
            m.geom(g).contype[0] = m.geom(g).conaffinity[0] = on

    def sensors(self, ids):
        d, one = self.sim.data, self.datas[0]
        for i in ids:
            one.qpos[:], one.qvel[:], one.ctrl[:] = d.qpos[i].numpy(), d.qvel[i].numpy(), 0
            mujoco.mj_forward(self.models[i], one)
            d.sensordata[i] = torch.from_numpy(one.sensordata.astype(np.float32))

    def observe(self):
        return TensorDict({"actor": T.actor_obs(self), "critic": T.critic_obs(self)}, batch_size=[self.num_envs])

    def get_observations(self):
        return self.obs

    def reset(self):
        return self.obs, {}

    def close(self):
        pass

    def step(self, actions):
        t, d, n = self.legs, self.sim.data, self.num_envs
        self.common_step_counter += 1
        self.total += 1
        t.process_actions(actions.detach())
        t.k = 0
        t.apply_actions()                                        # sets the arms
        ctrl = np.repeat(d.ctrl.numpy()[:, None].astype(float), self.nsub, 1)
        for k in range(self.nsub):
            ctrl[:, k, t.leg.numpy()] = t.targets(k).numpy()
        if self.stage.push:
            for i in np.nonzero(t.t.numpy() >= self.next_push)[0]:
                p, w = self.rng.uniform(0, self.stage.push), self.rng.uniform(0, 2 * np.pi)
                d.qvel[i, 0] += p * np.cos(w)
                d.qvel[i, 1] += p * np.sin(w)
                self.next_push[i] += self.rng.uniform(3, 7)
        x = np.zeros((n, self.ns))
        x[:, 1:1 + self.nq], x[:, 1 + self.nq:1 + self.nq + self.nv] = d.qpos.numpy(), d.qvel.numpy()
        state, sens = self.roll.rollout(self.models, self.datas, x, ctrl, initial_warmstart=self.warm)
        d.qpos[:] = torch.from_numpy(state[:, -1, 1:1 + self.nq].astype(np.float32))
        d.qvel[:] = torch.from_numpy(state[:, -1, 1 + self.nq:1 + self.nq + self.nv].astype(np.float32))
        for k in range(self.nsub):
            d.sensordata[:] = torch.from_numpy(sens[:, k].astype(np.float32))
            if k < self.nsub - 1:
                t.measure()
        fell = t.update().clone()
        d.qpos.nan_to_num_(), d.qvel.nan_to_num_()
        self.episode_length_buf += 1
        late = self.episode_length_buf >= self.max_episode_length
        reward = torch.zeros(n)
        for k, w in self.weights.items():
            v = torch.nan_to_num(getattr(T, k)(self)) * w
            reward += v * self.step_dt
            self.sums[k] += v.mean().item()
        self.lifts += t.lifts[t.lifts > 0.003].tolist()
        go = t.cmd[:, 0] > 0.06
        if go.any():
            self.speed[0] += t.vel[go, 0].mean().item()
            self.speed[1] += t.cmd[go, 0].mean().item()
        self.count += 1
        done = fell | late
        ids = done.nonzero().flatten()
        self.lengths += (self.episode_length_buf[ids] * self.step_dt).tolist()
        if len(ids):
            self.reset_ids(ids)
            self.sensors(ids.tolist())
        self.obs = self.observe()
        return self.obs, reward, done.long(), {"time_outs": late & ~fell}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot", choices=("biped", "humanoid"), default=C.ROBOT)
    p.add_argument("--minutes", type=float, default=60)
    p.add_argument("--envs", type=int, default=256)
    p.add_argument("--threads", type=int, default=os.cpu_count())
    p.add_argument("--resume", action="store_true", help="carry on from the last run here, or from pretrained/")
    p.add_argument("--uneven", action="store_true", help="stage 2: rough ground, steps, hills and cobblestones, later commands, pushes")
    p.add_argument("--teacher", metavar="RUN", help="who shows the walk: rough (the supplied policy for rough ground) or a run in learning/runs. Without it: the supplied walk")
    p.add_argument("--teach", type=float, default=8, metavar="MIN", help="first copy the older walk for so many minutes. 0: from nothing")
    p.add_argument("--seed", type=int, default=0)
    a = p.parse_args()
    torch.set_num_threads(a.threads)
    stage = stage2_uneven.STAGE if a.uneven else stage1_flat.STAGE
    name = f"{C.ROBOT}_{stage.name}"
    folder = RUNS / f"{name}_cpu"
    folder.mkdir(parents=True, exist_ok=True)
    env = CpuEnv(stage, a.envs, a.threads, a.seed)
    Runner.folder = folder
    with contextlib.redirect_stdout(io.StringIO()):
        r = Runner(env, asdict(ppo(name, 100000)), str(folder), "cpu")
    if a.resume:
        last_one = folder / "model.pt"
        r.load(str(last_one if last_one.exists() else PRETRAINED / f"{name}.pt"))
        r.alg.learning_rate = 1e-4
        print("Carrying on from round", r.current_learning_iteration)
    elif a.uneven:
        r.load(str(PRETRAINED / f"{C.ROBOT}_1_flat.pt"))                 # knows the flat floor already
        r.current_learning_iteration = 0
    t0, first, rows = time.time(), not a.resume, folder / "progress.csv"
    done = (0.0, 0.0)                                  # steps and minutes of the runs before
    if a.resume and rows.exists():
        last = list(csv.DictReader(open(rows, newline="")))[-1]
        done = float(last["steps_M"]), float(last["minutes"])
    actor = r.alg.actor
    if a.teach and not a.resume:
        from teach import teach
        history = [("minutes", "error", "alone_cm_s")]

        def report(m, e, v):
            history.append((round(m, 1), round(e, 4), round(v, 1)))
            print(f"copying the older walk, minute {m:.0f}: error {e:.3f}, alone it walks {v:.1f} cm/s", flush=True)
        teach(env, actor, a.teach, report, a.teacher)
        with open(folder / "copying.csv", "w", newline="") as f:
            csv.writer(f).writerows(history)
        first = False
        # the critic (the coach that rates situations) learns first, so that its early mistakes don't spoil the walk
        for x in actor.parameters():
            x.requires_grad_(False)
        with contextlib.redirect_stdout(io.StringIO()):
            r.learn(30)
        for x in actor.parameters():
            x.requires_grad_(True)
        r.alg.learning_rate = 1e-4
        r.save(str(folder / "copied_walk.pt"))
        PRETRAINED.mkdir(exist_ok=True)
        shutil.copy(folder / "copied_walk.pt", PRETRAINED / f"{name}.pt")
        shutil.copy(folder / "policy.npz", PRETRAINED / f"{name}.npz")
        shutil.copy(folder / "copying.csv", PRETRAINED / f"{C.ROBOT}{'_uneven' if a.uneven else ''}_copying.csv")
        print("The copied walk is in pretrained/. What follows is saved in", folder, flush=True)
    t0 = time.time()
    while time.time() - t0 < a.minutes * 60:
        env.clear()
        t1 = time.time()
        with contextlib.redirect_stdout(io.StringIO()):
            r.learn(20, init_at_random_ep_len=first)
        first = False
        it = r.current_learning_iteration
        row = dict(round=it, steps_M=round(done[0] + env.total * a.envs / 1e6, 2), minutes=round(done[1] + (time.time() - t0) / 60, 1),
                   steps_per_s=round(20 * 24 * a.envs / (time.time() - t1)), seconds_upright=round(float(np.mean(env.lengths or [16.0])), 1),
                   speed_cm_s=round(env.speed[0] / max(env.count, 1) * 100, 1), asked_cm_s=round(env.speed[1] / max(env.count, 1) * 100, 1),
                   lift_mm=round(float(np.median(env.lifts or [0])) * 1000, 1),
                   **({f"level_{g[0]}": round(float(env.level[env.kind == j].mean()), 2) for j, g in enumerate(GROUND) if j} if a.uneven else {}),
                   **{k: round(v / env.count, 2) for k, v in env.sums.items()})
        new = not rows.exists() or (not a.resume and it <= 21)
        with open(rows, "w" if new else "a", newline="") as f:
            w = csv.DictWriter(f, row.keys())
            if new:
                w.writeheader()
            w.writerow(row)
        print(" ".join(f"{k}:{v}" for k, v in row.items()), flush=True)
        r.save(str(folder / "model.pt"))


if __name__ == "__main__":
    main()
