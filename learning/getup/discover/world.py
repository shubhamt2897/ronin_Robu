"""Ronin finds its own way to get up. No example movement: points only for being upright, high up and standing still.

Physics: MuJoCo on the CPU, real servo torque. Points after the getup task of mjlab playground (Apache 2.0), helping pull after HoST,
left and right moving together at first after Unified Humanoid Get-Up (MIT). Written new for Ronin.
"""
import copy, pathlib, sys
import mujoco, numpy as np
from mujoco import rollout
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent.parent), str(HERE.parent / "imitation" / "training")]
import env as G
from task import model, grav

DT, SUB = 0.04, 10                    # s per decision, physics steps in it
REACH, SOFT = 1.2, 0.35                # rad per unit of output, share of the way to the wanted pose per decision
HELP = 0.35                           # most pull for the starting places, share of the weight
CALM, SOFTER = 3.0, 1.0               # rad/s a servo may turn for free, weight of the points against hits and haste
LIM, ANKLE = 2.8, 1.4                    # largest output, rad for the ankle servos. Until network N 1.5 and 0.9: too little, the shoulders could not reach the pose of the foot step
VMAX = 4.5                            # rad/s, how fast a servo target may move
STAND = 0.554                         # m, height of the pelvis when standing
GRIP = 15.0                           # N on one gripper that costs nothing
SECONDS = 9.0
STEP, BINS = 0.5, 44                    # s, the starting places are sorted by their time before standing
SIGN, SWAP = np.array([-1, -1, -1, -1, 1, 1, -1, -1, -1, -1.0]), [0, 1, 2, 3, 5, 4, 6, 7, 8, 9]       # left side -> right side


def use(s):
    """Limits a saved network was trained with. Call before World()."""
    global VMAX, LIM, ANKLE; VMAX, LIM, ANKLE = s.get("vmax", 4.5), s.get("lim", 1.5), s.get("ankle", .9)


def sides(a):
    """20 outputs: 10 move both sides together, 10 move them against each other -> 20 servos."""
    s, d = a[..., :10], a[..., 10:]
    return np.concatenate([s + d, (s - d)[..., SWAP] * SIGN], -1)


class World:
    def __init__(self, n, threads=2, seed=0, both=True, help_=0.6, test=False, vary=0.0, torque=1.0, pool=512):
        self.n, self.rng, self.both, self.help, self.test, self.vary = n, np.random.default_rng(seed), both, help_, test, vary
        self.m, base = model(); m = self.m; self.models = [copy.copy(m) for _ in range(n)]
        self.roll, self.datas = rollout.Rollout(nthread=threads), [mujoco.MjData(m) for _ in range(threads)]
        self.ns, self.nq, self.nv, self.ids, self.stand = mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS), m.nq, m.nv, base.ids, base.stand
        a = {m.sensor(i).name: m.sensor_adr[i] for i in range(m.nsensor)}
        self.i_a, self.i_v, self.i_t = (np.array([a[k + x] for x in G.ACT]) for k in ("ang_", "spd_", "trq_"))
        self.i_h, self.i_com, self.i_f = a["torso"] + 2, a["com"], np.array([[a[k] + j for j in range(3)] for k in ("footL", "footR")])
        self.i_g = np.array([[a["grip_" + f] + j for j in range(3)] for f in "lr"])
        m.actuator_forcerange[self.ids] *= torque
        self.lim = m.actuator_forcerange[self.ids, 1].copy(); self.st = self.stand[self.ids].copy()
        lo, hi = np.zeros(20), np.zeros(20)
        for i, k in enumerate(self.ids):
            j = m.actuator_trnid[k, 0]
            lo[i], hi[i] = m.jnt_range[j] if m.actuator_trntype[k] == mujoco.mjtTrn.mjTRN_JOINT else (-ANKLE, ANKLE)
        self.lo, self.hi = lo, hi
        self.weight, self.pelvis = float(m.body_subtreemass[0] * 9.81), m.body("pelvis").id
        self.floor = m.geom("floor").id
        z = lambda *k: np.zeros((n,) + k)
        self.qpos, self.qvel, self.sens, self.warm, self.tgt, self.last = z(m.nq), z(m.nv), z(m.nsensordata), z(m.nv), z(20), z(20)
        self.t, self.pull, self.kind, self.upfor = z(), z(), z().astype(int), z()
        self.q_stand = self.standing(); self.drops = self.make_drops(pool, seed); self.own = []
        f = HERE / "ladder.npz"; self.lad = None                                                    # places to start from, sorted by how many seconds before standing they were
        if f.exists() and not test: z = np.load(f); self.lad = z["q"], z["a"], np.minimum((z["before"] / STEP).astype(int), BINS - 1), (z["v"] if "v" in z.files else np.zeros((len(z["q"]), self.nv))); self.fail = np.linspace(.3, 1, BINS); self.rows = [np.nonzero(self.lad[2] == b)[0] for b in range(BINS)]
        self.bin, self.h0 = np.zeros(n, int), np.zeros(n)
        self.reset(np.arange(n))

    def standing(self):
        m, d = self.m, self.datas[0]; mujoco.mj_resetData(m, d)
        for i in range(m.nu):
            if m.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT: d.qpos[m.jnt_qposadr[m.actuator_trnid[i, 0]]] = self.stand[i]
        d.qpos[:3] = 0; d.qpos[3:7] = [1, 0, 0, 0]; mujoco.mj_forward(m, d)
        d.qpos[2] -= min(d.geom_xpos[m.geom(g).id][2] for g in ("sole_L", "sole_R")) - .006; d.ctrl[:] = self.stand
        for _ in range(750): mujoco.mj_step(m, d)
        return d.qpos.copy()

    def make_drops(self, k, seed):
        """k resting positions: thrown with a random direction and random joints, then left alone."""
        r, m = np.random.default_rng(1000 + seed), self.m; x = np.zeros((k, self.ns)); q = np.tile(m.qpos0, (k, 1)); v = np.zeros((k, m.nv))
        u = r.normal(size=(k, 4)); q[:, 3:7] = u / np.linalg.norm(u, axis=1)[:, None]; ctrl = np.tile(self.stand, (k, 1))
        a = self.lo + (self.hi - self.lo) * r.random((k, 20)); a = np.where(r.random((k, 1)) < .5, self.st + .35 * (a - self.st), a); ctrl[:, self.ids] = a
        for i in range(m.njnt):
            if i and m.jnt_type[i] == 3: q[:, m.jnt_qposadr[i]] = self.q_stand[m.jnt_qposadr[i]]
        q[:, 2] = .6; v[:, :6] = r.uniform(-.5, .5, (k, 6)); x[:, 1:1 + m.nq], x[:, 1 + m.nq:1 + m.nq + m.nv] = q, v
        st, _ = self.roll.rollout(m, self.datas, x, np.repeat(ctrl[:, None], 500, 1)); e = np.nan_to_num(st[:, -1])
        q, v = e[:, 1:1 + m.nq], e[:, 1 + m.nq:1 + m.nq + m.nv]; ok = (np.abs(v).max(1) < 3) & (q[:, 2] < .35) & (q[:, 2] > -.3); q = q.copy(); q[:, :2] = 0
        return q[ok], v[ok] * 0, a[ok]

    def reset(self, ids):
        if not len(ids): return
        u, D = self.rng.random(len(ids)), self.drops; d = self.datas[0]
        if self.lad is not None:                                                                    # most often where it sometimes works and sometimes not
            f = self.fail; p = .04 + 4 * f * (1 - f) + 2 * f * (1 - np.r_[0, f[:-1]]); p[[len(x) == 0 for x in self.rows]] = 0; self.prob = p / p.sum()
        for i, x in zip(ids, u):
            self.kind[i] = 0 if self.test or x < .65 else 1 if (x < .88 and len(self.own) > 100) else 2
            if self.lad is not None: f = getattr(self, 'p_drop', .15); y = (x - f) / (1 - f); self.kind[i] = 0 if x < f else 3 if y < .82 else 2 if y < .92 or len(self.own) <= 100 else 1
            if self.kind[i] == 0:
                k = (i if self.test else self.rng.integers(len(D[0]))) % len(D[0]); q, v, a = D[0][k].copy(), D[1][k].copy(), D[2][k].copy()
            elif self.kind[i] == 1: q, v, a = (y.copy() for y in self.own[self.rng.integers(len(self.own))])
            elif self.kind[i] == 3:
                b = self.bin[i] = self.rng.choice(BINS, p=self.prob); k = self.rng.choice(self.rows[b]); q, v, a = self.lad[0][k].copy(), self.lad[3][k].copy(), self.lad[1][k].copy(); q[7:] += self.rng.normal(0, .02, self.nq - 7); q[2] += .003
            else: q, v, a = self.q_stand.copy(), np.zeros(self.nv), self.st.copy(); v[:6] = self.rng.uniform(-.3, .3, 6)
            self.qpos[i], self.qvel[i], self.tgt[i], self.warm[i], self.last[i], self.t[i], self.upfor[i] = q, v, a, 0, 0, 0, 0
            self.pull[i] = 0 if self.test or self.rng.random() < (.25 if self.lad is None else .5) else self.help * (self.rng.uniform(.6, 1) if self.lad is None else self.rng.random())
            if self.kind[i] == 3 and self.pull[i] > 0: self.pull[i] = HELP * self.fail[self.bin[i]] ** 2 * self.rng.random()     # help only where it still fails
            m = self.models[i]
            if self.vary:
                w = self.vary; m.geom_friction[:] = self.m.geom_friction; m.geom_friction[self.floor, 0] = self.m.geom_friction[self.floor, 0] * self.rng.uniform(1 - .5 * w, 1 + .3 * w)
                m.body_mass[:] = self.m.body_mass * self.rng.uniform(1 - .1 * w, 1 + .1 * w); m.actuator_forcerange[self.ids] = self.m.actuator_forcerange[self.ids] * self.rng.uniform(1 - .1 * w, 1.0)
            d.qpos[:], d.qvel[:], d.ctrl[:] = q, v, self.stand; d.ctrl[self.ids] = a; mujoco.mj_forward(self.m, d); self.sens[i] = d.sensordata; self.h0[i] = d.sensordata[self.i_h]

    def obs(self):
        s, r = self.sens, self.rng; g = grav(self.qpos); noise = (lambda x, w: x) if self.test else (lambda x, w: x + w * r.uniform(-1, 1, x.shape))
        a = np.hstack([noise(g, .03), noise(self.qvel[:, 3:6], .1) * .3, noise(s[:, self.i_a], .01) - self.st, noise(s[:, self.i_v], .2) * .1, self.tgt - s[:, self.i_a], self.last * .5])
        f = s[:, self.i_f].reshape(self.n, 2, 3); com = s[:, self.i_com:self.i_com + 3]
        c = np.hstack([a, s[:, [self.i_h]] * 5, self.qvel[:, :3], (f - com[:, None]).reshape(self.n, 6) * 4, self.pull[:, None], (self.t / SECONDS)[:, None]])
        return a.astype(np.float32), c.astype(np.float32)

    def step(self, act):
        a = np.clip(act, -LIM, LIM)
        if self.both: a = a.copy(); a[:, 10:] = 0
        want = np.clip(self.st + REACH * sides(a), self.lo, self.hi); old = self.tgt.copy()                       # an output is a pose, 0 = standing
        self.tgt = old + np.clip(SOFT * (want - old), -VMAX * DT, VMAX * DT)
        self.tgt = np.clip(self.tgt, self.sens[:, self.i_a] - .7, self.sens[:, self.i_a] + .7)                              # never far ahead of the joint
        ctrl = np.repeat(np.repeat(self.stand[None, None], self.n, 0), SUB, 1); f = (np.arange(SUB) + 1)[None, :, None] / SUB
        ctrl[:, :, self.ids] = old[:, None] * (1 - f) + self.tgt[:, None] * f
        g0 = grav(self.qpos)[:, 2]; P = np.zeros((self.n, SUB, 6 * self.m.nbody))
        P[:, :, 6 * self.pelvis + 2] = (self.pull * self.weight * np.clip((.54 - self.sens[:, self.i_h]) / .05, 0, 1) * np.clip(g0 / .5, 0, 1))[:, None]        # only once the body points up
        x = np.zeros((self.n, self.ns)); x[:, 1:1 + self.nq], x[:, 1 + self.nq:1 + self.nq + self.nv] = self.qpos, self.qvel
        st, se = self.roll.rollout(self.models, self.datas, x, np.concatenate([ctrl, P], 2), initial_warmstart=self.warm, control_spec=int(mujoco.mjtState.mjSTATE_CTRL) | int(mujoco.mjtState.mjSTATE_XFRC_APPLIED))
        bad = ~np.isfinite(st[:, -1]).all(1) | (np.abs(np.nan_to_num(st[:, -1], nan=1e9)).max(1) > 1e3); st, se = np.nan_to_num(st, nan=0., posinf=0., neginf=0.), np.nan_to_num(se, nan=0., posinf=0., neginf=0.)
        self.qpos, self.qvel, self.sens = st[:, -1, 1:1 + self.nq].copy(), st[:, -1, 1 + self.nq:1 + self.nq + self.nv].clip(-60, 60).copy(), se[:, -1].copy()
        s, g = self.sens, grav(self.qpos); h = s[:, self.i_h]; err = ((g - [0, 0, 1]) ** 2).sum(1); foot = s[:, self.i_f].reshape(self.n, 2, 3); com = s[:, self.i_com:self.i_com + 3]
        under = np.exp(-np.linalg.norm(foot[..., :2].mean(1) - com[:, :2], axis=1) / .10); hit = np.linalg.norm(se[:, :, self.i_g], axis=-1).max(-1).max(1); load = np.abs(se[:, :, self.i_t]).mean(1) / self.lim
        fast = np.abs(se[:, :, self.i_v]).max(1).max(1)                                                # the fastest servo, every physics step
        self.hit = hit; high = (h / STAND).clip(0, 1); self.up = (h > .93 * STAND) & (g[:, 2] > .96); self.upfor = np.where(self.up, self.upfor + DT, 0)
        R = dict(upright=.5 * np.exp(-2 * err), high=1.0 * high, feet=.4 * under * (foot[..., 2].max(1) < .08) * (g[:, 2] > .3),
                 pose=.6 * (err < .08) * high ** 4 * np.exp(-((s[:, self.i_a] - self.st) ** 2).mean(1) / .5 ** 2), stand=.8 * self.up,
                 grip=-SOFTER * .08 * (hit / GRIP - 1).clip(0, 5), fast=-SOFTER * .10 * (fast - CALM).clip(0, 4), effort=-.05 * (load ** 2).mean(1), jerky=-.02 * ((a - self.last) ** 2).mean(1), speed=-.0006 * (self.qvel[:, 6:] ** 2).sum(1).clip(0, 400))
        self.last = a.copy(); self.t += DT; late = self.t >= SECONDS; won = late & (self.upfor > 1.0); fell = (h < self.h0 - .12) & (self.kind != 0) & (not self.test) & ~late; done = late | bad | fell       # a try that started higher up ends with the fall
        if not self.test:                                                                       # keeps some half-way states to start from later
            k = np.nonzero((h > .28) & (h < .5) & (g[:, 2] > .5) & (np.abs(self.qvel).max(1) < 4) & (self.rng.random(self.n) < .01))[0]
            for i in k:
                x = (self.qpos[i].copy(), self.qvel[i].copy(), self.tgt[i].copy())
                if len(self.own) < 3000: self.own.append(x)
                else: self.own[self.rng.integers(3000)] = x
        if self.lad is not None:
            for i in np.nonzero(done & (self.kind == 3) & (self.pull < .01))[0]: self.fail[self.bin[i]] += .03 * (1. - won[i] - self.fail[self.bin[i]])
        info = dict(late=late & ~bad, done=done, won=won, terms=R, load=load, kind=self.kind.copy(), pull=self.pull.copy(), h=h.copy(), hit=hit, fast=fast)
        rew = sum(R.values()).astype(np.float32); self.boot = self.obs()[1] if late.any() else None
        if not self.test: self.reset(np.nonzero(done)[0])
        return rew, info
