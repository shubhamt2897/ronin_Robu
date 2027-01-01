"""Ronin learns to get up from random poses on the ground. No planner, no recording, no target pose on the way, no earlier network.

Points only for being upright, high up and standing still. Every start is made here: random drops, random poses that let go in the air, and states the robot itself got into.
Physics: MuJoCo on the CPU, real servo torque. Points after the getup task of mjlab playground (Apache 2.0), helping pull after HoST. Written new for Ronin.
"""
import copy, pathlib, sys
import mujoco, numpy as np
from mujoco import rollout
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parent.parent), str(HERE.parent / "imitation" / "training")]
import env as G
import task
from task import grav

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


def model():
    """The robot with its sensors. Also measures the force that goes through each foot."""
    base = G.Robot(1.0)
    s = task.side_names.load(G.C.robot_file(None), G.C.VERSION)
    for L in (list(s.keys), [g for g in s.geoms if g.type == mujoco.mjtGeom.mjGEOM_MESH], list(s.meshes)):
        for x in L:
            s.delete(x)
    T, O = mujoco.mjtSensor, mujoco.mjtObj
    def add(n, t, o, on):
        x = s.add_sensor(); x.name, x.type, x.objtype, x.objname = n, t, o, on
    add("torso", T.mjSENS_FRAMEPOS, O.mjOBJ_BODY, "pelvis")
    for n, g in (("footL", "sole_L"), ("footR", "sole_R"), ("handL", "hand_l_col"), ("handR", "hand_r_col")):
        add(n, T.mjSENS_FRAMEPOS, O.mjOBJ_GEOM, g)
    for f in "lr":
        t = s.body("hand_" + f).add_site(); t.name = "grip_" + f; add("grip_" + f, T.mjSENS_FORCE, O.mjOBJ_SITE, "grip_" + f)
    for f, g in (("L", "sole_L"), ("R", "sole_R")):
        t = s.geom(g).parent.add_site(); t.name = "load" + f; add("load" + f, T.mjSENS_FORCE, O.mjOBJ_SITE, "load" + f)
    add("com", T.mjSENS_SUBTREECOM, O.mjOBJ_BODY, "pelvis")
    for a in G.ACT:
        for k, t in (("ang_", T.mjSENS_ACTUATORPOS), ("spd_", T.mjSENS_ACTUATORVEL), ("trq_", T.mjSENS_ACTUATORFRC)):
            add(k + a, t, O.mjOBJ_ACTUATOR, a)
    m, b = s.compile(), base.m
    m.opt.timestep, m.opt.integrator, m.opt.iterations = b.opt.timestep, b.opt.integrator, b.opt.iterations
    m.actuator_gainprm[:], m.actuator_biasprm[:], m.actuator_forcerange[:] = b.actuator_gainprm, b.actuator_biasprm, b.actuator_forcerange
    return m, base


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
        self.i_l = np.array([[a["load" + f] + j for j in range(3)] for f in "LR"])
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
        f = HERE / "steps.npz"; self.steps = {k: v for k, v in np.load(f).items()} if f.exists() and not test else None     # moments of its own ways up, made by trace.py
        if self.steps: self.sb = (self.steps["before"] / .1 - .01).astype(int).clip(0, 29); self.sp = np.full(30, .2); self.sp[:3] = .6; self.si = [np.nonzero(self.sb == b)[0] for b in range(30)]      # a step = 0.1 s before standing
        self.lad = None; self.off = m.body_ipos[self.pelvis].copy()
        self.bin, self.h0, self.cls, self.helps = np.zeros(n, int), np.zeros(n), np.zeros(n, int), [help_] * 3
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
        st, se = self.roll.rollout(m, self.datas, x, np.repeat(ctrl[:, None], 500, 1)); e = np.nan_to_num(st[:, -1]); high = se[:, -1, self.i_h]
        q, v = e[:, 1:1 + m.nq], e[:, 1 + m.nq:1 + m.nq + m.nv]; ok = (np.abs(v).max(1) < 3) & (high < .3) & (high > .02) & (grav(q)[:, 2] < .8); q = q.copy(); q[:, :2] = 0
        return q[ok], v[ok] * 0, a[ok]

    def let_go(self):
        """Any joint angles between standing and random, body tilted any way up to 100 degrees, lowest part just above the floor."""
        r, m, d = self.rng, self.m, self.datas[0]; w = r.random() ** .7; a = self.st + w * (self.lo + (self.hi - self.lo) * r.random(20) - self.st); q = self.q_stand.copy()
        for i, k in enumerate(self.ids):
            if m.actuator_trntype[k] == mujoco.mjtTrn.mjTRN_JOINT: q[m.jnt_qposadr[m.actuator_trnid[k, 0]]] = a[i]
        ax = np.r_[r.normal(size=2), 0]; ax /= np.linalg.norm(ax) + 1e-9; t = np.radians(100) * r.random() ** 1.5; q[3:7] = np.r_[np.cos(t / 2), np.sin(t / 2) * ax]
        q[:2] = 0; q[2] = 1; d.qpos[:], d.qvel[:] = q, 0; mujoco.mj_forward(m, d); q[2] -= self.lowest(d) - .005
        return q, r.normal(0, .2, self.nv), a

    def lowest(self, d):
        """Height of the lowest corner of all colliding parts (corners of each part's own box)."""
        m = self.m
        if not hasattr(self, "solid"):
            self.solid = [g for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g]) and m.geom_bodyid[g]]; c = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
            self.corner = np.array([m.geom_aabb[g, :3] + c * m.geom_aabb[g, 3:] for g in self.solid])
        R = d.geom_xmat[self.solid].reshape(-1, 3, 3); return float((np.einsum("gj,gcj->gc", R[:, 2], self.corner) + d.geom_xpos[self.solid][:, None, 2]).min())

    def reset(self, ids):
        if not len(ids): return
        u, D = self.rng.random(len(ids)), self.drops; d = self.datas[0]
        for i, x in zip(ids, u):
            y = i / self.n; self.kind[i] = 0 if self.test or y < .30 else 3 if y < .75 and self.steps else 4 if y < .80 or (y < .9 and len(self.own) < 200) else 1 if y < .9 else 2          # each robot keeps its kind of start, so the shares stay fixed: 30 % drops, 45 % half-high poses, 5 % let go in the air, 10 % own earlier states, 10 % standing
            if self.kind[i] == 0:
                k = (i if self.test else self.rng.integers(len(D[0]))) % len(D[0]); q, v, a = D[0][k].copy(), D[1][k].copy(), D[2][k].copy()
            elif self.kind[i] == 1:                                                                                # all heights alike
                k = self.rng.integers(len(self.own), size=40); z = self.rng.uniform(.28, .5); q, v, a = (x.copy() for x in self.own[min(k, key=lambda b: abs(self.height(self.own[b][0]) - z))])
            elif self.kind[i] == 4: q, v, a = self.let_go()
            elif self.kind[i] == 3:                                                                                # mostly heights that work sometimes, so the practice moves down by itself
                w = np.array([(.03 + 4 * p * (1 - p)) * (len(x) > 5) for p, x in zip(self.sp, self.si)]); self.bin[i] = b = self.rng.choice(30, p=w / w.sum()); k = self.rng.choice(self.si[b]); q, v, a = (self.steps[x][k].copy() for x in "qva")
            else: q, v, a = self.q_stand.copy(), np.zeros(self.nv), self.st.copy(); v[:6] = self.rng.uniform(-.3, .3, 6)
            self.qpos[i], self.qvel[i], self.tgt[i], self.warm[i], self.last[i], self.t[i], self.upfor[i] = q, v, a, 0, 0, 0, 0
            gy = grav(q[None])[0, 1]; self.cls[i] = 0 if gy > .7 else 1 if gy < -.7 else 2                      # on the back, on the front, other
            if self.test: self.pull[i] = 0
            elif self.kind[i] == 0: self.pull[i] = 0 if self.rng.random() < .1 else max(0., self.helps[self.cls[i]] + self.rng.uniform(-.1, .1))      # the pull shrinks for each way of lying on its own, practised on both sides of the limit: only below it there are no successes left to learn from
            else: self.pull[i] = 0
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

    def height(self, q):
        """Pelvis height from a stored pose. qpos[2] is the origin of the model, which lies between the feet; the height used everywhere is the centre of gravity of the torso."""
        return q[2] + (np.array([0, 0, 1.]) @ self.turn(q)) @ self.off

    def turn(self, q):
        R = np.zeros(9); mujoco.mju_quat2Mat(R, q[3:7]); return R.reshape(3, 3)

    def bold(self):
        """Size of the random tries: 1.2 times while lying, 0.35 times near standing. With full size nobody can stand for longer than a second."""
        k = (1.2 - .85 * np.clip((self.sens[:, self.i_h] - .25) / .2, 0, 1) * np.clip(grav(self.qpos)[:, 2] / .8, 0, 1)).astype(np.float32)[:, None]
        return np.where(self.kind[:, None] == 0, k, np.minimum(k, .45)).astype(np.float32)                 # half-high starts need a calm hand too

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
        # Sitting on the floor must not pay: height counts little up to sitting height (22 cm) and a lot above it, being upright counts only with the weight on the feet
        held = self.weight - P[:, 0, 6 * self.pelvis + 2]; self.on = (np.linalg.norm(s[:, self.i_l], axis=-1) - 3.).clip(0).sum(1) / held.clip(.15 * self.weight); on = self.on.clip(0, 1)
        flat = (foot[..., 2].max(1) < .08) * (g[:, 2] > .3); near = np.exp(-np.linalg.norm(foot[..., :2].mean(1) - com[:, :2], axis=1) / .20)
        R = dict(upright=.10 * (g[:, 2] + 1) + .25 * np.exp(-2 * err) * on, high=.25 * (h / .22).clip(0, 1) + 1.0 * ((h - .22) / (STAND - .22)).clip(0, 1), feet=.4 * near * flat + .5 * on * near * flat,
                 pose=.6 * (err < .08) * high ** 4 * np.exp(-((s[:, self.i_a] - self.st) ** 2).mean(1) / .5 ** 2), stand=.8 * self.up,
                 grip=-SOFTER * .08 * (hit / GRIP - 1).clip(0, 5), fast=-SOFTER * .10 * (fast - CALM).clip(0, 4), effort=-.05 * (load ** 2).mean(1), jerky=-.02 * ((a - self.last) ** 2).mean(1), speed=-.0006 * (self.qvel[:, 6:] ** 2).sum(1).clip(0, 400))
        self.last = a.copy(); self.t += DT; late = self.t > SECONDS - DT / 2; won = late & (self.upfor > 1.0); fell = (h < self.h0 - .12) & (self.kind != 0) & (not self.test) & ~late; done = late | bad | fell       # a try that started higher up ends with the fall
        if not self.test:                                                                       # keeps some half-way states to start from later
            k = np.nonzero((h > .28) & (h < .5) & (g[:, 2] > .5) & (np.abs(self.qvel).max(1) < 4) & (self.rng.random(self.n) < .01))[0]
            for i in k:
                x = (self.qpos[i].copy(), self.qvel[i].copy(), self.tgt[i].copy())
                if len(self.own) < 3000: self.own.append(x)
                else: self.own[self.rng.integers(3000)] = x
        info = dict(late=late & ~bad, done=done, won=won, terms=R, load=load, kind=self.kind.copy(), cls=self.cls.copy(), pull=self.pull.copy(), h=h.copy(), hit=hit, fast=fast)
        rew = sum(R.values()).astype(np.float32); self.boot = self.obs()[1] if late.any() else None
        if not self.test and self.steps:
            for i in np.nonzero(done & (self.kind == 3))[0]: self.sp[self.bin[i]] = .98 * self.sp[self.bin[i]] + .02 * won[i]
        if not self.test: self.reset(np.nonzero(done)[0])
        return rew, info
