"""Getting up by imitation: many robots follow the recording of a person that was fitted to Ronin. Physics: MuJoCo on the CPU.

A robot starts at a random moment of the movement (hard moments more often) and earns points for being like the person at every moment.
"""
import copy, pathlib, sys
import mujoco, numpy as np
from mujoco import rollout
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[2])]
import env as G
import side_names

DT, SUB, SCALE, SMOOTH = 0.02, 5, 0.25, 0.2        # s per decision, physics steps in it, rad per unit of output, low-pass of the output
HELP = 0.20                                        # helping hand: at most this share of the body weight, pulls the chest up while it is low
NB = 40                                            # parts of the movement, each with its own count of successes
GRIP = 15.0                                        # N, more than this on one gripper costs points
HOLD = 2.5                                         # s of standing still at the end


def model():
    base = G.Robot(1.0)
    s = side_names.load(G.C.robot_file(None), G.C.VERSION)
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
    add("com", T.mjSENS_SUBTREECOM, O.mjOBJ_BODY, "pelvis")
    for a in G.ACT:
        for k, t in (("ang_", T.mjSENS_ACTUATORPOS), ("spd_", T.mjSENS_ACTUATORVEL), ("trq_", T.mjSENS_ACTUATORFRC)):
            add(k + a, t, O.mjOBJ_ACTUATOR, a)
    m, b = s.compile(), base.m
    m.opt.timestep, m.opt.integrator, m.opt.iterations = b.opt.timestep, b.opt.integrator, b.opt.iterations
    m.actuator_gainprm[:], m.actuator_biasprm[:], m.actuator_forcerange[:] = b.actuator_gainprm, b.actuator_biasprm, b.actuator_forcerange
    return m, base


def grav(q):
    w, x, y, z = np.moveaxis(q[..., 3:7], -1, 0)
    return np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)


class GetUp:
    def __init__(self, n, threads=2, torque=None, seed=0, clip="safe8", start=0.0, spread=0.2):
        self.n, self.rng, self.torque, self.spread = n, np.random.default_rng(seed), torque, spread
        self.m, base = model(); m = self.m
        self.models, self.roll, self.datas = [copy.copy(m) for _ in range(n)], rollout.Rollout(nthread=threads), [mujoco.MjData(m) for _ in range(threads)]
        self.ns, self.nq, self.nv = mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS), m.nq, m.nv
        self.ids, self.stand = base.ids, base.stand
        a = {m.sensor(i).name: m.sensor_adr[i] for i in range(m.nsensor)}
        self.i_z = np.array([a[k] + 2 for k in ("footL", "footR", "handL", "handR")]); self.i_h = a["torso"] + 2; self.i_g = np.array([[a["grip_" + f] + j for j in range(3)] for f in "lr"])
        self.i_a, self.i_v, self.i_t = (np.array([a[k + x] for x in G.ACT]) for k in ("ang_", "spd_", "trq_"))
        self.lim = m.actuator_forcerange[self.ids, 1].copy()
        self.reference(clip, start)
        z = lambda *k: np.zeros((n,) + k)
        self.qpos, self.qvel, self.sens, self.warm = z(m.nq), z(m.nv), z(m.nsensordata), z(m.nv)
        self.last, self.low, self.ph, self.age, self.share, self.first = z(20), z(20), z(), z(), z(), z()
        self.easy = z(); self.weight = float(m.body_subtreemass[1] * 9.81); self.pelvis = m.body("pelvis").id
        self.fail, self.seen = np.ones(NB) * .5, np.zeros(NB)
        self.eval_start = None
        self.load_arrivals(); self.count = 0
        self.reset(np.arange(n))

    def reference(self, clip, start):
        z = np.load(HERE.parent / f"{clip}.npz"); self.T_ARR = float(z["keys"][4]) - start if "keys" in z.files else 5.1; Q, f = z["Q"], float(z["fps"]); Q = Q[int(start * f):]
        C = z["C"][int(start * f):] if "C" in z.files else None          # the servo commands that produced it in physics
        m, d = self.m, mujoco.MjData(self.m); t0 = np.arange(len(Q)) / f; self.T = t0[-1]; t = np.arange(0, self.T, DT)
        Q = np.stack([np.interp(t, t0, Q[:, j]) for j in range(Q.shape[1])], 1); Q[:, 3:7] /= np.linalg.norm(Q[:, 3:7], axis=1)[:, None]
        V = np.zeros((len(Q), m.nv))
        for k in range(1, len(Q) - 1):
            mujoco.mj_differentiatePos(m, V[k], 2 * DT, Q[k - 1], Q[k + 1])
        S = []
        for q, v in zip(Q, V):
            d.qpos[:], d.qvel[:] = q, v; mujoco.mj_forward(m, d); S.append(d.sensordata.copy())
        self.Q, self.V, S = Q, V, np.array(S); self.nr = len(Q)
        self.rA, self.rZ, self.rH, self.rG, self.rV = S[:, self.i_a], S[:, self.i_z], S[:, self.i_h], grav(Q), S[:, self.i_v]
        self.rC = self.rA if C is None else np.stack([np.interp(t, t0, C[:, j]) for j in range(20)], 1)

    def load_arrivals(self):
        """How the robot really arrives on hands and feet, from many lying positions. New files are used as they come."""
        self.arrive = [(z["q"], z["v"], self.T_ARR) for z in map(np.load, sorted((HERE / "arrivals").glob("*.npz")))]
        own = HERE / "arrivals_own.npz"                                  # states the network itself got into, with the moment of the movement (own_states.py)
        self.own = [(q, v, t) for q, v, t in zip(*(np.load(own)[k] for k in ("q", "v", "ph")))] if own.exists() else []

    def k(self, lead=0.):
        return np.clip(((self.ph + lead) / DT).astype(int), 0, self.nr - 1)

    def reset(self, ids):
        if not len(ids):
            return
        p = .06 + 4 * self.fail * (1 - self.fail) + 3 * self.fail * (1 - np.r_[self.fail[1:], 0]) + 1.0 * self.fail * (1 - np.r_[self.fail[2:], 0, 0]); p /= p.sum(); b = self.rng.choice(NB, len(ids), p=p)          # most often where it sometimes works and sometimes not
        ph = (b + self.rng.random(len(ids))) / NB * self.T
        ph[self.rng.random(len(ids)) < .03] = 0
        if self.eval_start is not None:
            ph[:] = self.eval_start
        k = (ph / DT).astype(int).clip(0, self.nr - 1)
        self.ph[ids], self.first[ids], self.age[ids] = ph, ph, 0
        q = self.Q[k].copy(); q[:, 7:] += self.rng.normal(0, .03, q[:, 7:].shape); q[:, 2] += .006
        jaw = [j for j in range(self.m.njnt) if "jaw" in self.m.joint(j).name]
        q[:, [self.m.jnt_qposadr[j] for j in jaw]] = self.Q[0, [self.m.jnt_qposadr[j] for j in jaw]]
        self.qpos[ids], self.qvel[ids], self.warm[ids], self.last[ids], self.low[ids] = q, self.V[k] * .8, 0, 0, 0
        # how easy: 0 = the real robot, 1 = 1.3 times the torque and the full helping hand. Every robot gets its own value
        e = self.rng.random(len(ids)); e[self.rng.random(len(ids)) < .5] = 0
        self.easy[ids] = e if self.torque is None else 0
        self.share[ids] = 1 + .3 * e if self.torque is None else self.torque
        if self.arrive and self.eval_start is None:
            for i in ids[self.rng.random(len(ids)) < .5]:
                L = self.own if self.own and self.rng.random() < .75 else self.arrive; a, v, ph0 = L[self.rng.integers(len(L))]
                self.qpos[i], self.qvel[i] = a, v * .7; self.qpos[i, 7:] += self.rng.normal(0, .02, len(a) - 7); self.qpos[i, 2] += .003
                self.ph[i] = self.first[i] = ph0; self.age[i] = -1.0 if L is self.arrive else 0.                 # a second to settle in before the example is enforced
        d = self.datas[0]
        for i in ids:
            m = self.models[i]; m.actuator_forcerange[self.ids] = self.m.actuator_forcerange[self.ids] * self.share[i]
            d.qpos[:], d.qvel[:], d.ctrl[:] = self.qpos[i], self.qvel[i], self.stand
            mujoco.mj_forward(self.m, d); self.sens[i] = d.sensordata

    def obs(self):
        s, k, k2 = self.sens, self.k(), self.k(.2); g, r = grav(self.qpos), self.rng
        noise = lambda x, w: x + w * r.uniform(-1, 1, x.shape)
        a = np.hstack([noise(g, .03), noise(self.qvel[:, 3:6], .1) * .3, noise(s[:, self.i_a], .01) - self.rA[k], noise(s[:, self.i_v], .2) * .1, self.low * .5,
                       self.rA[k2], self.rG[k2], (self.ph / self.T)[:, None], np.clip((self.ph - self.T) / HOLD, 0, 1)[:, None]])
        c = np.hstack([a, (s[:, [self.i_h]] - self.rH[k][:, None]) * 10, s[:, [self.i_h]] * 3, g - self.rG[k], self.qvel[:, :3], (s[:, self.i_z] - self.rZ[k]) * 10, self.share[:, None], np.minimum(self.age, 1)[:, None]])
        return a.astype(np.float32), c.astype(np.float32)

    def step(self, act):
        self.count += 1
        if self.count % 1500 == 0:
            self.load_arrivals()
        act = np.clip(act, -4, 4); old = self.low.copy(); self.low += SMOOTH * (act - self.low)
        k0, k1 = self.k(), self.k(DT)
        ctrl = np.repeat(np.repeat(self.stand[None, None], self.n, 0), SUB, 1)
        for i in range(SUB):
            f = (i + 1) / SUB
            ctrl[:, i, self.ids] = self.rC[k0] * (1 - f) + self.rC[k1] * f + SCALE * (old * (1 - f) + self.low * f)
        pull = np.zeros((self.n, SUB, 6 * self.m.nbody)); pull[:, :, 6 * self.pelvis + 2] = (HELP * self.weight * self.easy * np.clip((.52 - self.sens[:, self.i_h]) / .05, 0, 1))[:, None]
        x = np.zeros((self.n, self.ns)); x[:, 1:1 + self.nq], x[:, 1 + self.nq:1 + self.nq + self.nv] = self.qpos, self.qvel
        st, se = self.roll.rollout(self.models, self.datas, x, np.concatenate([ctrl, pull], 2), initial_warmstart=self.warm,
                                   control_spec=int(mujoco.mjtState.mjSTATE_CTRL) | int(mujoco.mjtState.mjSTATE_XFRC_APPLIED))
        bad = ~np.isfinite(st[:, -1]).all(1); st = np.nan_to_num(st, nan=0., posinf=0., neginf=0.)
        self.qpos, self.qvel, self.sens = st[:, -1, 1:1 + self.nq].copy(), st[:, -1, 1 + self.nq:1 + self.nq + self.nv].clip(-60, 60).copy(), np.nan_to_num(se[:, -1]).copy()
        self.ph += DT; self.age += DT; k, s = self.k(), self.sens; g = grav(self.qpos)
        dh, dg = s[:, self.i_h] - self.rH[k], np.linalg.norm(g - self.rG[k], axis=1)
        load = np.abs(se[:, :, self.i_t]).mean(1) / self.lim
        R = dict(pose=.30 * np.exp(-((s[:, self.i_a] - self.rA[k]) ** 2).mean(1) / .35 ** 2), lean=.25 * np.exp(-dg ** 2 / .35 ** 2), height=.30 * np.exp(-dh ** 2 / .06 ** 2),
                 limbs=.15 * np.exp(-((s[:, self.i_z] - self.rZ[k]) ** 2).mean(1) / .05 ** 2))
        self.up = (s[:, self.i_h] > .93 * .554) & (g[:, 2] > .96)
        R["stand"] = .5 * (self.up & (self.ph > self.T - 1.5))
        hit = np.linalg.norm(np.nan_to_num(se[:, :, self.i_g]), axis=-1).max(-1).max(1)                     # the harder loaded gripper, every physics step
        R["grip"] = -.06 * (hit / GRIP - 1).clip(0, 4)
        R["effort"] = -.05 * (load ** 2).mean(1); R["jerky"] = -.004 * ((act - self.last) ** 2).mean(1); R["speed"] = -.0004 * (self.qvel[:, 6:] ** 2).sum(1).clip(0, 400)
        self.last = act.copy()
        lost = bad | ((self.age > .4) & ((np.abs(dh) > .13) | (dg > .85)))
        late = self.ph >= self.T + HOLD
        done = lost | late
        won = late & self.up
        info = dict(hit=hit, late=late & ~lost, done=done, won=won, terms=R, load=load, first=self.first[done].copy(), easy=self.easy[done].copy(), won_=won[done].copy())
        real = done & (self.easy < .35)                          # only robots with little or no help count for what is practised most
        for b, w in zip((self.first[real] / self.T * NB).astype(int).clip(0, NB - 1), lost[real]):
            self.fail[b] += .02 * (float(w) - self.fail[b]); self.seen[b] += 1
        ids = np.nonzero(done)[0]; info["where"] = self.ph[lost].copy()
        rew = sum(R.values()).astype(np.float32); self.reset(ids)
        return rew, info
