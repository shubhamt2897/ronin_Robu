"""Gets up by planning ahead: 20 times a second it tries many short continuations in simulation and takes the best (predictive sampling).
Needs no fixed movement, corrects itself, and can start from any position. Too slow for the robot, but a teacher for a policy.

    python mpc.py front|back|kneel|halfkneel|random --seed 0
"""
import argparse, time
import mujoco, numpy as np
from mujoco import rollout
import env as G, search as S

STAND_H = 0.554


class Planner:
    def __init__(self, threads=2, samples=96, horizon=1.0, knots=4, seed=0):
        base = S.robot("front", 1.0)
        self.m = m = self.with_sensors(base)
        self.r, self.rng = base, np.random.default_rng(seed)
        self.d = mujoco.MjData(m)
        self.ids, self.stand = base.ids, base.stand.copy()
        self.lo, self.hi = np.r_[base.lo, np.minimum(base.lo[S.SWAP] * S.SIGN, base.hi[S.SWAP] * S.SIGN)], np.r_[base.hi, np.maximum(base.lo[S.SWAP] * S.SIGN, base.hi[S.SWAP] * S.SIGN)]
        self.N, self.H, self.K, self.every = samples, horizon, knots, 0.05
        self.n = int(round(horizon / m.opt.timestep))
        self.roll, self.datas = rollout.Rollout(nthread=threads), [mujoco.MjData(m) for _ in range(threads)]
        self.tk = np.linspace(0, horizon, knots)
        self.W = np.array([np.interp(np.arange(self.n) * m.opt.timestep, self.tk, e) for e in np.eye(knots)]).T        # time x knots
        one = np.array([.12, .2, .55, .55, .3, .3, .6, .6, .5, .3])
        self.sig = np.r_[one, one]
        self.plan = np.repeat(self.stand[self.ids][None], knots, 0)
        self.wup, self.wfoot, self.bold = 1.5, 1.0, 1.0
        self.ns = mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS)
        a = {m.sensor(i).name: slice(m.sensor_adr[i], m.sensor_adr[i] + m.sensor_dim[i]) for i in range(m.nsensor)}
        self.a = a

    @staticmethod
    def with_sensors(base):
        import side_names
        C, M = G.C, G.M
        s = side_names.load(C.robot_file(None), C.VERSION)
        for k in list(s.keys):
            s.delete(k)
        for g in list(s.geoms):
            if g.type == mujoco.mjtGeom.mjGEOM_MESH:
                s.delete(g)
        for x in list(s.meshes):
            s.delete(x)
        T, O = mujoco.mjtSensor, mujoco.mjtObj
        def add(n, t, o, on):
            x = s.add_sensor(); x.name, x.type, x.objtype, x.objname = n, t, o, on
        for f in "LR":
            add("pos" + f, T.mjSENS_FRAMEPOS, O.mjOBJ_GEOM, "sole_" + f), add("up" + f, T.mjSENS_FRAMEZAXIS, O.mjOBJ_GEOM, "sole_" + f)
        add("torso", T.mjSENS_FRAMEPOS, O.mjOBJ_BODY, "pelvis"), add("up", T.mjSENS_FRAMEZAXIS, O.mjOBJ_XBODY, "pelvis"), add("com", T.mjSENS_SUBTREECOM, O.mjOBJ_BODY, "pelvis")
        m = s.compile()
        b = base.m
        m.opt.timestep, m.opt.integrator, m.opt.iterations = b.opt.timestep, b.opt.integrator, b.opt.iterations
        m.actuator_gainprm[:], m.actuator_biasprm[:], m.actuator_forcerange[:] = b.actuator_gainprm, b.actuator_biasprm, b.actuator_forcerange
        return G.hip_test(m)

    def cost(self, x, v, q):
        """x: sensors (tries, time, n), v: speeds, q: joint positions. Lower is better."""
        a = self.a
        h, up = x[..., a["torso"]][..., 2], x[..., a["up"]][..., 2]
        fl = np.stack([x[..., a["posL"]], x[..., a["posR"]]], -2)
        flat = np.stack([x[..., a["upL"]][..., 2], x[..., a["upR"]][..., 2]], -1).clip(0, 1) ** 2 * np.exp(-(fl[..., 2] - .006).clip(0) / .05)
        com = x[..., a["com"]]
        gap = np.linalg.norm(com[..., None, :2] - fl[..., :2], axis=-1)                                                   # weight to each foot
        both = np.linalg.norm(com[..., :2] - fl[..., :2].mean(-2), axis=-1)
        near = (flat * np.exp(-gap / .10)).max(-1)                                                                         # a flat foot under the weight
        high = (h / STAND_H).clip(0, 1.02)
        foot = (4 * gap.clip(0, .5) + (1 - np.stack([x[..., a["upL"]][..., 2], x[..., a["upR"]][..., 2]], -1)) + 6 * (fl[..., 2] - .006).clip(0, .2)).min(-1)     # best foot: under the weight, flat, down
        c = 6 * (1 - high) ** 2 + self.wup * (1 - up) + 1.0 * (1 - near) + self.wfoot * foot + 0.003 * (v ** 2).sum(-1).clip(0, 100)
        done = ((high - .85) / .1).clip(0, 1) * ((up - .85) / .1).clip(0, 1)                                              # almost up: into the standing pose
        pose = ((q[..., self.qleg] - self.qstand) ** 2).sum(-1)
        c += done * (1.2 * pose + 3 * both + 1.0 * (1 - flat.min(-1))) + (1 - done) * 1.5
        return c

    def step(self, qpos, qvel):
        m, N, K = self.m, self.N, self.K
        keep = self.plan
        P = keep + self.rng.normal(size=(N, K, 20)) * self.sig * self.rng.choice([.08, .25, .6, 1.0], size=(N, 1, 1)) * self.bold
        half = self.rng.random((N, 1, 20)) < .5                                                                            # often only some joints move
        P = np.where(half & (self.rng.random((N, 1, 1)) < .5), keep, P)
        P[0] = keep
        P[1] = self.stand[self.ids]
        for i, l in enumerate(self.library(qpos)):
            P[2 + i] = l
        P = P.clip(self.lo, self.hi)
        ctrl = np.repeat(np.repeat(self.stand[None, None], N, 0), self.n, 1)
        ctrl[:, :, self.ids] = np.einsum("tk,nkj->ntj", self.W, P)
        s0 = np.zeros((N, self.ns))
        s0[:, 1:1 + m.nq], s0[:, 1 + m.nq:1 + m.nq + m.nv] = qpos, qvel
        st, se = self.roll.rollout(m, self.datas, s0, ctrl)
        k = slice(4, None, 10)
        c = self.cost(np.nan_to_num(se[:, k], nan=9.), np.nan_to_num(st[:, k, 1 + m.nq:1 + m.nq + m.nv], nan=99.), st[:, k, 1:1 + m.nq])
        c = c.mean(1) + 1.5 * c[:, -6:].mean(1)
        o = np.argsort(c)[:6]
        w = np.exp(-(c[o] - c[o[0]]) / .03)
        best = (P[o] * w[:, None, None]).sum(0) / w.sum() if c[o[1]] - c[o[0]] < .03 else P[o[0]]
        first = best.copy()
        t = self.tk + self.every                                                                                          # move on in time
        self.plan = np.array([np.interp(t, self.tk, best[:, j]) for j in range(20)]).T
        return first, c[o[0]]

    def library(self, q):
        return self.lib[self.rng.permutation(len(self.lib))[:16]] if len(self.lib) else []

    def run(self, qpos, qvel, seconds=15, keep=True, verbose=False):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[:], d.qvel[:], d.ctrl[:] = qpos, qvel, self.stand
        n, F, A, still = int(self.every / m.opt.timestep + .5), [], [], 0
        best, last, stuck, self.bold, self.wup, self.wfoot = 99, 99, 0, 1.0, 1.5, 1.0
        for i in range(int(seconds / self.every)):
            P, c = self.step(d.qpos.copy(), d.qvel.copy())
            best = min(best * 1.002, c)
            stuck = 0 if c < best * 1.0001 and i and c < last - .03 else stuck + 1
            last = min(last, c) if stuck else c
            if stuck > 16:                                                    # no progress for 0.8 s: bolder tries, being upright counts less, the foot more
                self.bold, self.wup, self.wfoot, stuck, last = min(2.0, self.bold * 1.3), max(.4, self.wup * .75), min(4.0, self.wfoot * 1.4), 0, 99
            elif d.sensordata[self.a["torso"]][2] > .45:
                self.bold, self.wup, self.wfoot = 1.0, 1.5, 1.0
            A.append((d.qpos.copy(), d.qvel.copy(), P))
            for k in range(n):
                d.ctrl[self.ids] = [np.interp(k * m.opt.timestep, self.tk, P[:, j]) for j in range(20)]
                mujoco.mj_step(m, d)
                if k % 5 == 0:
                    F.append(d.qpos.copy())
            h, u = d.sensordata[self.a["torso"]][2], d.sensordata[self.a["up"]][2]
            still = still + 1 if h > .93 * STAND_H and u > .96 else 0
            if verbose and i % 10 == 9:
                print(f"{(i+1)*self.every:.1f} s: torso {h*100:.0f} cm, upright {u:.2f}, cost {c:.2f}", flush=True)
            if still * self.every >= 2.0:
                break
        return still * self.every >= 2.0, (i + 1) * self.every, np.array(F), A

    def prepare(self):
        m = self.m
        n = [f"{s}_{j}" for s in ("left", "right") for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
        self.qleg = [m.jnt_qposadr[m.joint(x).id] for x in n]
        z = np.load(G.HERE / "stand_ok.npz")
        self.qstand = z["qpos"][self.qleg]
        # movements that already work, cut into pieces of one horizon: good guesses among the random ones
        lib = []
        for f in ("kneel", "stand_ok", "roll_0"):
            for t, p in movement(f, self):
                for s in np.arange(0, t[-1], .15):
                    k = np.array([np.interp(s + self.tk, t, p[:, j]) for j in range(20)]).T
                    lib += [k, k[:, np.r_[10:20, 0:10]][:, [0, 1, 2, 3, 5, 4, 6, 7, 8, 9, 10, 11, 12, 13, 15, 14, 16, 17, 18, 19]] * np.r_[S.SIGN, S.SIGN]]        # and mirrored
        self.lib = np.array(lib)
        return self


def movement(f, pl):
    z, st = np.load(G.HERE / f"{f}.npz"), pl.stand[pl.ids]
    x = z["x"]
    if f == "roll_0":
        K, T = 4, 4.5
        P = np.vstack([st, x[:K * 20].reshape(K, 20), st]); t = np.r_[0, np.cumsum(np.clip(np.exp(x[K * 20:]) * .5, .15, 1.2))]; t *= min(1, (T - 1) / t[-1])
    elif f == "kneel":
        K, T = 5, 6.0
        P = x[:K * 10].reshape(K, 10); P = np.vstack([st, np.hstack([P, P[:, S.SWAP] * S.SIGN])]); t = np.r_[0, np.cumsum(np.clip(np.exp(x[K * 10:]) * .6, .12, 1.5))]; t *= min(1, (T - 1.2) / t[-1])
    else:
        K, T = 5, 6.5
        P = np.vstack([np.load(G.HERE / "halfkneel.npz")["ctrl"], x[:K * 20].reshape(K, 20), st]); t = np.r_[0, np.cumsum(np.clip(np.exp(x[K * 20:]) * .6, .12, 1.5))]; t = np.r_[t, t[-1] + .6]; t *= min(1, (T - 1.2) / t[-1])
    n = min(len(t), len(P))
    return [(t[:n], P[:n])]


def start(pl, how, seed=0):
    if how in ("front", "back"):
        return pl.r.drop(how)
    if how == "random":                                                     # thrown to the floor in any pose
        m, d, g = pl.m, pl.d, np.random.default_rng(seed)
        mujoco.mj_resetData(m, d)
        q = g.normal(size=4); d.qpos[3:7] = q / np.linalg.norm(q); d.qpos[2] = .7
        c = pl.stand.copy(); u = g.uniform(size=20); c[pl.ids] = pl.lo + (pl.hi - pl.lo) * (.5 + (u - .5) * .8)
        for i in range(m.nu):
            if m.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT:
                d.qpos[m.jnt_qposadr[m.actuator_trnid[i, 0]]] = c[i]
        d.ctrl[:] = c
        mujoco.mj_forward(m, d)
        low = min(d.geom_xpos[k][2] - m.geom_rbound[k] for k in range(m.ngeom) if m.geom_contype[k] and m.geom_bodyid[k])
        d.qpos[2] += .05 - low
        for _ in range(int(1.5 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        return d.qpos.copy(), d.qvel.copy()
    z = np.load(G.HERE / f"{how}.npz")
    return z["qpos"], z["qvel"]


if __name__ == "__main__":
    p = argparse.ArgumentParser(); p.add_argument("how"); p.add_argument("--seed", type=int, default=0); p.add_argument("--samples", type=int, default=96); p.add_argument("--seconds", type=float, default=15); p.add_argument("--horizon", type=float, default=1.0); p.add_argument("--out")
    a = p.parse_args(); pl = Planner(samples=a.samples, horizon=a.horizon, seed=a.seed).prepare(); t = time.time()
    ok, T, F, A = pl.run(*start(pl, a.how, a.seed), seconds=a.seconds, verbose=True)
    print(a.how, "STANDS after %.1f s" % T if ok else "does not stand", "| computing time %.0f s" % (time.time() - t))
    np.savez(G.HERE / (a.out or f"mpc_{a.how}_{a.seed}.npz"), frames=F, ok=ok, qpos=np.array([x[0] for x in A]), qvel=np.array([x[1] for x in A]), plan=np.array([x[2] for x in A]))
