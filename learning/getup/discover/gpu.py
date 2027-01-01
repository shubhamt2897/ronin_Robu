"""Stage 3: the same task on mjlab, for thousands of robots on an NVIDIA GPU. Everything from world.py, plus what differs between simulation and reality.

    python drops.py                                   # once: resting positions to start from
    python gpu.py --name getup_gpu                    # 4096 robots, 3000 rounds
    python gpu.py --name getup_gpu --start policy.npz # goes on from the network trained in the cloud
    python check.py runs/getup_gpu/policy.npz         # the test, on any PC

On the CPU only for a quick check:  python gpu.py --envs 16 --iterations 2 --device cpu
Points after the getup task of mjlab playground (Apache 2.0), helping pull after HoST (MIT).
"""
import argparse, math
from dataclasses import asdict, dataclass
import mujoco, numpy as np, torch
import world as W
from task import G, side_names

from mjlab.entity import EntityCfg
from mjlab.envs import ManagerBasedRlEnv, ManagerBasedRlEnvCfg
from mjlab.envs.mdp import dr, time_out
from mjlab.managers.action_manager import ActionTerm, ActionTermCfg
from mjlab.managers.event_manager import EventTermCfg, requires_model_fields
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.rl import MjlabOnPolicyRunner, RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlVecEnvWrapper
from mjlab.scene import SceneCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.terrains import TerrainEntityCfg
from mjlab.utils.torch import configure_torch_backends

BACK, SIGN, SWAP = 8, W.SIGN, W.SWAP                       # BACK: old targets kept, for late commands
TERMS = ("upright", "high", "feet", "pose", "stand", "grip", "effort", "jerky", "speed")


def robot_spec():
    """The robot of world.py without floor and meshes, with the softened servos and the sensors."""
    soft = G.build(1.0); s = side_names.load(G.C.robot_file(None), G.C.VERSION)
    for L in (list(s.keys), [g for g in s.geoms if g.type == mujoco.mjtGeom.mjGEOM_MESH], list(s.meshes), list(s.lights)):
        for x in L: s.delete(x)
    s.delete(s.geom("floor"))
    T, O = mujoco.mjtSensor, mujoco.mjtObj
    def add(n, t, o, on): x = s.add_sensor(); x.name, x.type, x.objtype, x.objname = n, t, o, on
    add("torso", T.mjSENS_FRAMEPOS, O.mjOBJ_BODY, "pelvis")
    for n, g in (("footL", "sole_L"), ("footR", "sole_R")): add(n, T.mjSENS_FRAMEPOS, O.mjOBJ_GEOM, g)
    for f in "lr":
        t = s.body("hand_" + f).add_site(); t.name = "grip_" + f; add("grip_" + f, T.mjSENS_FORCE, O.mjOBJ_SITE, "grip_" + f)
    add("com", T.mjSENS_SUBTREECOM, O.mjOBJ_BODY, "pelvis")
    for a in G.ACT:
        for k, t in (("ang_", T.mjSENS_ACTUATORPOS), ("spd_", T.mjSENS_ACTUATORVEL), ("trq_", T.mjSENS_ACTUATORFRC)): add(k + a, t, O.mjOBJ_ACTUATOR, a)
    for a in s.actuators:
        i = soft.actuator(a.name).id; a.gainprm[0], a.biasprm[1] = soft.actuator_gainprm[i, 0], soft.actuator_biasprm[i, 1]
    return s


@dataclass(kw_only=True)
class GetUpCfg(ActionTermCfg):
    both: bool = False
    vary: float = 1.0
    pull: float = .8
    ladder: bool = True
    def build(self, env): return GetUp(self, env)


class GetUp(ActionTerm):
    def __init__(self, cfg, env):
        super().__init__(cfg, env); n, dev, m = self.num_envs, self.device, env.sim.mj_model; self.c = cfg
        T = lambda a: torch.tensor(np.asarray(a), dtype=torch.float32, device=dev); I = lambda a: torch.tensor(np.asarray(a), dtype=torch.long, device=dev)
        name = lambda s: "robot/" + s; z = lambda *k: torch.zeros((n,) + k, device=dev)
        D = np.load(W.HERE / "drops.npz"); self.drop = {k: T(D[k]) for k in ("q", "v", "a")}; self.q0, self.st, self.lo, self.hi = T(D["stand"]), T(D["st"]), T(D["lo"]), T(D["hi"])
        self.ids = I([m.actuator(name(a)).id for a in G.ACT]); self.stand = T(D["ctrl"])[I([W_index(D, m.actuator(i).name) for i in range(m.nu)])]
        a = {m.sensor(i).name.split("/")[-1]: m.sensor_adr[i] for i in range(m.nsensor)}; three = lambda k: [a[k] + j for j in range(3)]
        self.ia, self.iv, self.it = (I([a[k + x] for x in G.ACT]) for k in ("ang_", "spd_", "trq_")); self.ih, self.icom = a["torso"] + 2, I(three("com"))
        self.ifo, self.ig = I([three("footL"), three("footR")]), I([three("grip_l"), three("grip_r")]); self.lim = T(m.actuator_forcerange[self.ids.tolist(), 1])
        self.pelvis, self.weight = m.body(name("pelvis")).id, float(m.body_mass[1:].sum() * 9.81); self.sgn, self.sw = T(SIGN), I(SWAP)
        self._raw, self.last, self.tgt, self.old = z(20), z(20), z(20), z(20); self.sent = z(BACK, 20); self.lag = z().long(); self.off = z(20)
        self.pull, self.help, self.t, self.upfor, self.fallen = z(), cfg.pull, z(), z(), z().bool(); self.k, self.nsub = 0, W.SUB; self.hoff = T(m.body_ipos[self.pelvis]); self.ladder_ = z().bool(); self.hit, self.load = z(), z(20); self.R = {k: z() for k in TERMS}
        f = W.HERE / "ladder.npz"; self.lad = None; self.h0 = z(); self.bin = z().long(); self.fail = torch.linspace(.3, 1, 25, device=dev); self.high0 = z().bool(); self.ends = z().bool()
        if cfg.ladder and f.exists():
            L = np.load(f); b = np.minimum(L["before"].astype(int), 24); o = np.argsort(b, kind="stable"); self.lad = [T(L[k][o]) for k in ("q", "v", "a")]; c = np.bincount(b, minlength=25); self.cnt, self.beg = I(c), I(np.r_[0, np.cumsum(c)[:-1]])
        self.own = [z(m.nq)[:1].repeat(8192, 1), z(m.nv)[:1].repeat(8192, 1), z(20)[:1].repeat(8192, 1)]; self.nown = 0; self.score = [0., 0.]; self.good = 0.

    action_dim = property(lambda s: 20)
    raw_action = property(lambda s: s._raw)

    def begin(self, ids):
        """New try: lying as after a drop, or half-way up, or standing."""
        d, n, dev, w = self._env.sim.data, len(ids), self.device, self.c.vary; r = lambda *k: torch.rand((n,) + k, device=dev)
        u, i = r(), torch.randint(len(self.drop["q"]), (n,), device=dev); q, v, a = self.drop["q"][i].clone(), self.drop["v"][i].clone(), self.drop["a"][i].clone()
        kind = torch.where(u < .65, 0, torch.where((u < .88) & (self.nown > 2000), 1, 2)); s = kind == 2; q[s], v[s], a[s] = self.q0, 0., self.st
        if self.nown > 2000:
            h = kind == 1; j = torch.randint(min(self.nown, 8192), (int(h.sum()),), device=dev); q[h], v[h], a[h] = (x[j] for x in self.own)
        if self.lad is not None:                                   # places on the way up, most often where it sometimes works and sometimes not
            l = r() < .7; k = int(l.sum()); f = self.fail; p = (.04 + 4 * f * (1 - f) + 2 * f * (1 - torch.cat([f[:1] * 0, f[:-1]]))) * (self.cnt > 0); b = torch.multinomial(p, k, replacement=True) if k else self.cnt[:0]
            j = self.beg[b] + (torch.rand(k, device=dev) * self.cnt[b]).long(); q[l], v[l], a[l] = (x[j] for x in self.lad); kind = torch.where(l, 3, kind); self.bin[ids[l]] = b
        self.h0[ids] = self.at_height(q); self.high0[ids] = kind > 0; self.ladder_[ids] = kind == 3
        yaw = 2 * math.pi * r(); c, s_ = torch.cos(yaw / 2), torch.sin(yaw / 2); w0, x0, y0, z0 = q[:, 3:7].unbind(1)               # any direction, turned about the vertical
        q[:, 3:7] = torch.stack([c * w0 - s_ * z0, c * x0 - s_ * y0, c * y0 + s_ * x0, c * z0 + s_ * w0], 1); C, S = torch.cos(yaw), torch.sin(yaw)
        v[:, 0], v[:, 1] = C * v[:, 0] - S * v[:, 1], S * v[:, 0] + C * v[:, 1]; q[:, :2] = 0; q[:, :3] += self._env.scene.env_origins[ids]; q[:, 2] += .002
        d.qpos[ids], d.qvel[ids] = q, v
        self.tgt[ids], self.old[ids], self.sent[ids] = a, a, a[:, None]; self.t[ids], self.upfor[ids], self.last[ids], self._raw[ids], self.fallen[ids] = 0, 0, 0, 0, kind == 0
        self.pull[ids] = torch.where(r() < .25, 0., self.help * (r() if self.lad is not None else .6 + .4 * r())); self.lag[ids] = (r() * (1 + 5 * w)).long().clamp(max=BACK - 1); self.off[ids] = .03 * w * (2 * r(20) - 1)

    def at_height(self, q):
        """Height of the pelvis above the floor from the position alone."""
        c = self.hoff; w0, x, y, z = q[:, 3:7].unbind(1); return q[:, 2] + 2 * (x * z - w0 * y) * c[0] + 2 * (y * z + w0 * x) * c[1] + (1 - 2 * (x * x + y * y)) * c[2]

    def process_actions(self, actions):
        a = actions.clamp(-W.LIM, W.LIM).clone()
        if self.c.both: a[:, 10:] = 0
        self._raw = a; s, d = a[:, :10], a[:, 10:]; both = torch.cat([s + d, (s - d)[:, self.sw] * self.sgn], 1); want = torch.minimum(torch.maximum(self.st + W.REACH * both, self.lo), self.hi)
        self.old = self.tgt.clone(); x = self._env.sim.data.sensordata[:, self.ia]
        t = self.old + (W.SOFT * (want - self.old)).clamp(-W.VMAX * W.DT, W.VMAX * W.DT); self.tgt = torch.minimum(torch.maximum(t, x - .7), x + .7); self.k = 0; self.hit.zero_(); self.load.zero_()

    def apply_actions(self):
        d = self._env.sim.data
        if self.k: self.measure()
        f = (self.k + 1) / self.nsub; self.sent = torch.cat([(self.old * (1 - f) + self.tgt * f)[:, None], self.sent[:, :-1]], 1)             # one entry per physics step (4 ms)
        d.ctrl[:] = self.stand; d.ctrl[:, self.ids] = self.sent[torch.arange(self.num_envs, device=self.device), self.lag] + self.off
        gz = 1 - 2 * (d.qpos[:, 4] ** 2 + d.qpos[:, 5] ** 2); h = d.sensordata[:, self.ih] - self._env.scene.env_origins[:, 2]
        d.xfrc_applied[:, self.pelvis, 2] = self.pull * self.weight * ((.54 - h) / .05).clamp(0, 1) * (gz / .5).clamp(0, 1); self.k += 1

    def measure(self):
        x = self._env.sim.data.sensordata[:]; self.hit = torch.maximum(self.hit, x[:, self.ig].norm(dim=-1).amax(1)); self.load += x[:, self.it].abs() / self.lim / self.nsub

    def update(self):
        """After the physics: the points. Called by the first termination."""
        self.measure(); d = self._env.sim.data; x, q, v = d.sensordata[:], d.qpos[:], d.qvel[:]; w0, X, Y, Z = q[:, 3:7].unbind(1); g = torch.stack([2 * (X * Z - w0 * Y), 2 * (Y * Z + w0 * X), 1 - 2 * (X * X + Y * Y)], 1)
        h = x[:, self.ih] - self._env.scene.env_origins[:, 2]; err = (g[:, :2] ** 2).sum(1) + (g[:, 2] - 1) ** 2; foot, com = x[:, self.ifo], x[:, self.icom]; ang = x[:, self.ia]
        under = torch.exp(-(foot[..., :2].mean(1) - com[:, :2]).norm(dim=1) / .10); high = (h / W.STAND).clamp(0, 1); up = (h > .93 * W.STAND) & (g[:, 2] > .96); self.upfor = torch.where(up, self.upfor + W.DT, 0.); self.t += W.DT
        self.R = dict(upright=.5 * torch.exp(-2 * err), high=high, feet=.4 * under * (foot[..., 2].amax(1) - self._env.scene.env_origins[:, 2] < .08) * (g[:, 2] > .3),
                      pose=.6 * (err < .08) * high ** 4 * torch.exp(-((ang - self.st) ** 2).mean(1) / .25), stand=.8 * up, grip=-.08 * (self.hit / W.GRIP - 1).clamp(0, 5), effort=-.05 * (self.load ** 2).mean(1),
                      jerky=-.02 * ((self._raw - self.last) ** 2).mean(1), speed=-.0006 * (v[:, 6:] ** 2).sum(1).clamp(0, 400)); self.last = self._raw.clone()
        i = ((h > .28) & (h < .5) & (g[:, 2] > .5) & (v.abs().amax(1) < 4) & (torch.rand_like(h) < .01)).nonzero().flatten()
        if len(i):
            j = (torch.arange(len(i), device=self.device) + self.nown) % 8192; p = q[i].clone(); p[:, :3] -= self._env.scene.env_origins[i]
            for S, y in zip(self.own, (p, v[i], self.tgt[i])): S[j] = y
            self.nown += len(i)
        fell = (h < self.h0 - .12) & self.high0 & (self.t > .1)                                  # a try that started higher up ends with the fall
        end = self._env.episode_length_buf >= self._env.max_episode_length - 1; e = (end | fell) & (self.ladder_ if self.lad is not None else self.fallen) & (self.pull > (.5 * self.help if self.lad is not None else 0))            # the pull gets smaller once half of the helped robots stand
        self.score[0] += float((e & end & (self.upfor > 1)).sum()); self.score[1] += float(e.sum())
        if self.score[1] >= max(200, self.num_envs / 4):
            self.good = self.score[0] / self.score[1]; self.help = max(0., self.help - .02) if self.good > (.4 if self.lad is not None else .5) else self.help; self.score = [0., 0.]
        if self.lad is not None:
            i = ((end | fell) & self.ladder_ & (self.pull < .01)).nonzero().flatten()
            if len(i):
                n = torch.bincount(self.bin[i], minlength=25).float(); bad = torch.bincount(self.bin[i], weights=(~(end & (self.upfor > 1))[i]).float(), minlength=25); w = 1 - .97 ** n; self.fail = torch.where(n > 0, (1 - w) * self.fail + w * bad / n.clamp(min=1), self.fail)
        return fell | ~torch.isfinite(q).all(1) | (v.abs().amax(1) > 200)


def W_index(D, name): return list(D["names"]).index(name.split("/")[-1])
def term(env) -> GetUp: return env.action_manager.get_term("getup")
def points(k):
    def f(env): return term(env).R[k] / W.DT                 # mjlab multiplies by the time step
    f.__name__ = k; return f


def actor_obs(env, noisy=True):
    t, d = term(env), env.sim.data; x, q, v = d.sensordata[:], d.qpos[:], d.qvel[:]; w0, X, Y, Z = q[:, 3:7].unbind(1); g = torch.stack([2 * (X * Z - w0 * Y), 2 * (Y * Z + w0 * X), 1 - 2 * (X * X + Y * Y)], 1)
    n = (lambda a, w: a + w * (2 * torch.rand_like(a) - 1)) if noisy else (lambda a, w: a); ang = x[:, self_ia(t)]
    return torch.cat([n(g, .03), n(v[:, 3:6], .1) * .3, n(ang, .01) - t.off - t.st, n(x[:, t.iv], .2) * .1, t.tgt - ang + t.off, t._raw * .5], 1)


def self_ia(t): return t.ia


def critic_obs(env):
    t, d = term(env), env.sim.data; x = d.sensordata[:]; com = x[:, t.icom]
    return torch.cat([actor_obs(env, False), (x[:, [t.ih]] - env.scene.env_origins[:, 2:3]) * 5, d.qvel[:, :3], (x[:, t.ifo] - com[:, None]).flatten(1) * 4, t.pull[:, None], (t.t / W.SECONDS)[:, None]], 1)


@requires_model_fields("actuator_forcerange")
def new_try(env, env_ids):
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None else env_ids.long(); t = term(env)
    if len(ids):
        f = env.sim.get_default_field("actuator_forcerange"); env.sim.model.actuator_forcerange[ids] = f * (1 - .1 * t.c.vary * torch.rand((len(ids), 1, 1), device=env.device)); t.begin(ids)


def config(a):
    w = a.vary; body = SceneEntityCfg("robot", body_names=(".*",))
    events = {"try": EventTermCfg(mode="reset", func=new_try)}
    if w:
        events["friction"] = EventTermCfg(mode="startup", func=dr.geom_friction, params=dict(asset_cfg=SceneEntityCfg("robot", geom_names=(".*",)), operation="abs", ranges=(1 - .6 * w, 1 + .2 * w), shared_random=True))
        events["mass"] = EventTermCfg(mode="startup", func=dr.body_mass, params=dict(asset_cfg=body, operation="scale", ranges=(1 - .08 * w, 1 + .08 * w)))
        events["centre"] = EventTermCfg(mode="startup", func=dr.body_com_offset, params=dict(asset_cfg=SceneEntityCfg("robot", body_names=("pelvis",)), operation="add", ranges=(-.01 * w, .01 * w)))
    return ManagerBasedRlEnvCfg(decimation=W.SUB, episode_length_s=W.SECONDS,
        scene=SceneCfg(num_envs=a.envs, env_spacing=2.0, terrain=TerrainEntityCfg(terrain_type="plane"), entities={"robot": EntityCfg(spec_fn=robot_spec, init_state=EntityCfg.InitialStateCfg(pos=(0, 0, 0), joint_pos={".*": 0.0}))}),
        sim=SimulationCfg(nconmax=60, njmax=260, mujoco=MujocoCfg(timestep=W.DT / W.SUB, integrator="implicitfast", iterations=10, ls_iterations=20)),
        actions={"getup": GetUpCfg(entity_name="robot", both=a.both, vary=w, pull=a.pull, ladder=not a.no_ladder)},
        observations={"actor": ObservationGroupCfg(terms={"robot": ObservationTermCfg(func=actor_obs)}), "critic": ObservationGroupCfg(terms={"truth": ObservationTermCfg(func=critic_obs)})},
        rewards={k: RewardTermCfg(func=points(k), weight=1.0) for k in TERMS}, terminations={"broken": TerminationTermCfg(func=lambda env: term(env).update()), "time_out": TerminationTermCfg(func=time_out, time_out=True)}, events=events)


class Runner(MjlabOnPolicyRunner):
    folder, both = None, False

    def start_from(self, f):
        """Takes over a policy.npz (made by to_npz.py or by an earlier run)."""
        z = np.load(f); p = self.alg.actor; L = [x for x in p.modules() if isinstance(x, torch.nn.Linear)]; assert len(L) == int(z["layers"]) and L[0].weight.shape == z["w0"].shape, "other network size"
        nm = next(x for x in p.modules() if type(x).__name__ == "EmpiricalNormalization"); T = lambda a: torch.tensor(a, dtype=torch.float32, device=self.device)
        with torch.no_grad():
            for i, x in enumerate(L): x.weight.copy_(T(z[f"w{i}"])); x.bias.copy_(T(z[f"b{i}"]))
            nm._mean.copy_(T(z["mean"]).reshape(nm._mean.shape)); nm._std.copy_(T(z["std"]).reshape(nm._std.shape)); nm._var.copy_(nm._std ** 2); nm.count.fill_(1_000_000); p.distribution.log_std_param.fill_(math.log(.15))

    def save(self, path, infos=None):
        super().save(path, infos); p = self.alg.get_policy(); L = [x for x in p.modules() if isinstance(x, torch.nn.Linear)]; nm = next(x for x in p.modules() if type(x).__name__ == "EmpiricalNormalization")
        o = dict(layers=len(L), both=self.both, mean=nm.mean.cpu().numpy().ravel(), std=nm.std.cpu().numpy().ravel())
        for i, x in enumerate(L): o[f"w{i}"], o[f"b{i}"] = x.weight.detach().cpu().numpy(), x.bias.detach().cpu().numpy()
        np.savez(self.folder / "policy.npz", **o); t = term(self.env.unwrapped); print(f"   helping pull {t.help:.2f} of the weight, of the helped robots {100*t.good:.0f} % stand up" + (" | fails without pull, by seconds before standing: " + " ".join(f"{100*x:.0f}" for x in t.fail.tolist()) if t.lad is not None else ""), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument("--name", default="getup_gpu"); p.add_argument("--envs", type=int, default=4096); p.add_argument("--iterations", type=int, default=3000); p.add_argument("--start"); p.add_argument("--both", action="store_true", help="left and right move together")
    p.add_argument("--vary", type=float, default=1.0, help="friction, weight, centre of weight, servo torque, late commands, wrong zero positions. 0: none"); p.add_argument("--pull", type=float, default=.8, help="helping pull at the beginning, share of the weight. 0 when starting from a network that can do it"); p.add_argument("--no-ladder", action="store_true", help="only random drops and standing, no places on the way up"); p.add_argument("--device", default="cuda:0" if torch.cuda.is_available() else "cpu"); p.add_argument("--seed", type=int, default=0)
    a = p.parse_args(); configure_torch_backends(); D = W.HERE / "runs" / a.name; D.mkdir(parents=True, exist_ok=True); cfg = config(a); cfg.seed = a.seed; env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=a.device)); net = dict(hidden_dims=W_HID, activation="elu", obs_normalization=True)
    rl = RslRlOnPolicyRunnerCfg(actor=RslRlModelCfg(**net, distribution_cfg={"class_name": "GaussianDistribution", "init_std": .35, "std_type": "log"}), critic=RslRlModelCfg(**net),
        algorithm=RslRlPpoAlgorithmCfg(value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2, entropy_coef=0.004, num_learning_epochs=5, num_mini_batches=4, learning_rate=1e-3, schedule="adaptive", gamma=0.985, lam=0.95, desired_kl=0.012, max_grad_norm=1.0),
        experiment_name="getup", run_name=a.name, logger="tensorboard", upload_model=False, save_interval=50, num_steps_per_env=24, max_iterations=a.iterations); rl.seed = a.seed
    Runner.folder, Runner.both = D, a.both; r = Runner(env, asdict(rl), str(D), a.device)
    if a.start: r.start_from(a.start)
    r.learn(num_learning_iterations=a.iterations, init_at_random_ep_len=True); env.close(); print("saved in", D)


W_HID = (256, 256, 128)
if __name__ == "__main__": main()
