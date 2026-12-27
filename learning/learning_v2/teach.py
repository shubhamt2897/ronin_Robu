"""The older walk as a teacher for the first minutes of the CPU pretraining. After that the policy learns from rewards alone.

Imitation learning (DAgger: the pupil moves the robot, the teacher says at every moment what it would have done).
The pupil gets no plan and no step clock. It has to recognise from the last five moments where in a step it is.
"""
import importlib.util
import sys

import numpy as np
import torch

import config as C
from robot_io import ACTION_SCALE, SMOOTH

OLD = C.HERE.parent


def older_file(name):
    """A file of learning/ that needs no settings."""
    spec = importlib.util.spec_from_file_location("older_" + name, OLD / f"{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _older(stage):
    """gait.py and policy.py of learning/, with their own config.py."""
    keep = {k: sys.modules.get(k) for k in ("config", "gait", "policy")}
    argv, sys.argv = sys.argv, [sys.argv[0], "--robot", C.ROBOT, "--stage", stage]
    out = []
    try:
        for name in ("config", "gait", "policy"):
            spec = importlib.util.spec_from_file_location(name, OLD / f"{name}.py")
            m = importlib.util.module_from_spec(spec)
            sys.modules[name] = m
            spec.loader.exec_module(m)
            out.append(m)
    finally:
        sys.argv = argv
        for k, m in keep.items():
            if m is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = m
    return out


class Teacher:
    """Works in the pupil's view, so robots that practise as their mirror image get mirrored advice."""
    def __init__(self, env, run=None):
        self.c, self.gait, policy = _older("rough" if run == "rough" else "walk")
        self.env, self.t, n = env, env.legs, env.num_envs
        self.ref = self.gait.Reference()
        self.clock = self.gait.Clock(n, self.ref)
        self.policy, _ = policy.find_policy(None if run == "rough" else run)
        self.a1, self.fix = np.zeros((n, 12)), np.zeros((n, 12))
        self.flip = self.t.flip.numpy()[:, 0]
        self.i, self.s = C.MIRROR_ACT

    def view(self, x):
        out = x.numpy().copy()
        out[self.flip] = out[self.flip][:, self.i] * self.s
        return out

    def advice(self):
        """The output that would bring the servo targets to where the teacher wants them."""
        t, o = self.t, self.t.history[:, 0].numpy()
        new = t.t.numpy() < 1e-6
        for x in (self.a1, self.fix, self.clock.phase, self.clock.g):
            x[new] = 0
        side = np.where(self.flip[:, None], [1, -1, -1], [1, 1, 1])
        self.clock.want, self.clock.cmd = t.want.numpy() * side, t.cmd.numpy() * side
        obs = self.gait.actor_obs(o[:, :3] / 0.3, o[:, 3:6], self.clock, o[:, 9:21] / 2, o[:, 21:33] / 0.15, self.a1, self.fix, 0.0)
        self.a1 = np.array(self.policy(obs))
        self.clock.advance()
        ref = self.ref(self.clock.cmd, self.clock.phase, self.clock.g)[0]
        self.fix += self.c.ACTION_SMOOTH * (self.a1 - self.fix)
        wanted = (ref + self.c.ACTION_SCALE * self.fix - self.ref.stand) / ACTION_SCALE
        out = (wanted - (1 - SMOOTH) * self.view(t.smooth)) / SMOOTH
        return torch.from_numpy(np.clip(out, -2 * C.ACTION_CLIP, 2 * C.ACTION_CLIP).astype(np.float32))


def teach(env, actor, minutes, report, run=None):
    """report(minutes, error, speed of the pupil alone in cm/s) is called about once a minute."""
    import time
    teacher, size = Teacher(env, run), 1200
    opt = torch.optim.Adam(actor.parameters(), lr=5e-4)
    X, Y, k = [], [], 0
    t0 = last = time.time()
    obs = env.get_observations()
    n = env.num_envs
    lead, left = torch.ones(n, dtype=torch.bool), torch.randint(20, 100, (n,))      # who leads, and for how many more steps
    alone, way = torch.arange(n) < n // 16, [0.0, 0.0]                              # these are always led by the pupil: the exam
    while time.time() - t0 < minutes * 60:
        far = (time.time() - t0) / (minutes * 60)
        want = teacher.advice()
        actor.update_normalization(obs)
        with torch.no_grad():
            mine = actor(obs)
        # The pupil leads for short stretches that get longer. Then the teacher takes over again and shows how to recover the rhythm.
        left -= 1
        over = left <= 0
        lead = torch.where(over, ~lead, lead)
        left = torch.where(over, torch.where(lead, torch.randint(50, 150, (n,)), torch.randint(5, 10 + int(120 * far), (n,))), left)
        lead = lead & ~alone
        shaken = want + 0.25 * torch.randn_like(want) * (torch.arange(n) % 2 == 0)[:, None]
        x, want = obs["actor"][~alone].clone(), want[~alone]
        if len(X) < size:
            X.append(x), Y.append(want)
        else:
            X[k % size], Y[k % size] = x, want
        k += 1
        obs = env.step(torch.where(lead[:, None], shaken, mine))[0]
        go = alone & (env.legs.cmd[:, 0] > 0.06)
        if go.any():
            way[0], way[1] = way[0] + env.legs.vel[go, 0].mean().item(), way[1] + 1
        if k % 4 == 0 and len(X) > 16:
            for _ in range(2):
                i = np.random.randint(0, len(X), 16)
                x, y = torch.cat([X[j] for j in i]), torch.cat([Y[j] for j in i])
                loss = ((actor({"actor": x, "critic": x}) - y) ** 2).mean()
                opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(actor.parameters(), 1.0)
                opt.step()
        if time.time() - last > 60:
            last = time.time()
            report((last - t0) / 60, float(loss.detach()), way[0] / max(way[1], 1) * 100)
            way = [0.0, 0.0]
