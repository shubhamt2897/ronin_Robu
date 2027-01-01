"""python verify.py [MODEL.pt]     Checks of the training code, each with a measurement."""
import sys, numpy as np, mujoco, torch, world as W, learn as T
np.set_printoptions(precision=2, suppress=True, linewidth=180); G = W.G; P = lambda *a, **k: print(*a, flush=True, **k)
def put(e, i, q, a=None, v=None, kind=0, pull=0.):
    d = e.datas[0]; a = e.st if a is None else a; d.qpos[:], d.qvel[:], d.ctrl[:] = q, 0 if v is None else v, e.stand; d.ctrl[e.ids] = a; mujoco.mj_forward(e.m, d)
    e.qpos[i], e.qvel[i], e.tgt[i], e.last[i], e.t[i], e.upfor[i], e.kind[i], e.pull[i], e.sens[i], e.h0[i] = q, d.qvel, a, 0, 0, 0, kind, pull, d.sensordata, d.sensordata[e.i_h]
e = W.World(64, 2, 3, both=False, test=True, pool=200); m = e.m
# 1 rollout against plain MuJoCo
q0, v0, a0 = (x[0] for x in e.drops); put(e, 0, q0, a0); A = e.rng.normal(0, .4, (25, 64, 20)); d = mujoco.MjData(m); d.qpos[:], d.qvel[:], d.ctrl[:] = q0, 0, e.stand; err = 0
for k in range(25):
    old = e.tgt[0].copy(); e.step(A[k]); d.qacc_warmstart[:] = 0
    for s in range(W.SUB): f = (s + 1) / W.SUB; d.ctrl[e.ids] = old * (1 - f) + e.tgt[0] * f; mujoco.mj_step(m, d)
    err = max(err, np.abs(d.qpos - e.qpos[0]).max())
P(f"1 physics: largest difference to plain MuJoCo after 1 s {err:.1e}")
# 2 both-sides output gives a mirrored robot
b = np.zeros(20); b[:10] = e.rng.normal(0, .5, 10); w = np.clip(e.st + W.REACH * W.sides(b), e.lo, e.hi); q = e.q_stand.copy(); q[3:7] = [1, 0, 0, 0]
for i, k in enumerate(e.ids):
    if m.actuator_trntype[k] == mujoco.mjtTrn.mjTRN_JOINT: q[m.jnt_qposadr[m.actuator_trnid[k, 0]]] = w[i]
d.qpos[:] = q; mujoco.mj_forward(m, d); s = d.sensordata; y0 = d.xpos[e.pelvis][1]; F = s[e.i_f]; g = [d.geom_xpos[m.geom(n).id] for n in ("hand_l_col", "hand_r_col")]
P("2 mirror: feet L/R", F[0], F[1], "| hands L/R", g[0], g[1], f"| pelvis y {y0:.3f}")
# 3 can the servos reach full torque with the target at most 0.7 rad ahead?
kp = m.actuator_gainprm[e.ids, 0]; P("3 share of the full torque reachable with a target 0.7 rad ahead (still joint):", dict(zip([n.replace('left_', '') for n in G.ACT[:10]], (kp * .7 / e.lim)[:10].round(2))))
P("  range low", e.lo[:10], "high", e.hi[:10], "| reachable by the outputs:", bool(((e.st - W.REACH * W.LIM) <= e.lo).all() and ((e.st + W.REACH * W.LIM) >= e.hi).all()))
# 4 time limit
e2 = W.World(8, 2, 5, both=False, test=True, pool=20); n = 0
while True:
    _, i = e2.step(np.zeros((8, 20))); n += 1
    if i["late"].any() or n > 400: break
P(f"4 a try ends after {n} decisions, check.py makes {int(round(W.SECONDS / W.DT))}")
# 5 floor
D = [];
for k in range(len(e.drops[0])): d.qpos[:] = e.drops[0][k]; mujoco.mj_forward(m, d); D.append(min([d.contact[j].dist for j in range(d.ncon)] + [0]))
P(f"5 drops: {len(D)} settled, deepest contact, mm: median {-1e3*np.median(D):.1f}, worst {-1e3*min(D):.1f}")
# 6 standing without and with random tries (exactly what training does to the robot)
for sd in (0, .05, .1, .2, .3, .45):
    for i in range(64): v = np.zeros(e.nv); v[:6] = e.rng.uniform(-.3, .3, 6); put(e, i, e.q_stand, v=v, kind=2)
    up = np.zeros(64); al = np.ones(64, bool); mv = 0
    for k in range(225): t0 = e.tgt.copy(); e.step(e.rng.normal(0, sd, (64, 20)) * e.bold() if sd else np.zeros((64, 20))); al &= e.sens[:, e.i_h] > e.h0 - .12; up += al * W.DT; mv += np.abs(e.sens[:, e.i_a] - e.st).mean() / 225
    P(f"6 standing pose held, random tries of size {sd}: falls after {np.median(up):.1f} s (median), {int(al.sum())} of 64 last 9 s")
# 7 points: what does a pose earn per decision?
def earn(q, a, n=5):
    put(e, 0, q, a); S = {}
    for _ in range(n): r, i = e.step(np.tile(((a - e.st) / W.REACH) * 0, (64, 1)))
    return {k: round(float(x[0]), 2) for k, x in i["terms"].items()} | {"sum": round(float(r[0]), 2)}
P("7 points standing", earn(e.q_stand, e.st))
# 8 the pull
put(e, 0, e.q_stand, pull=0.); d.qpos[:] = e.q_stand; P(f"8 weight {e.weight:.1f} N; pull reaches the physics:", end=" "); z = []
for pu in (0., .5, 1.):
    q = e.q_stand.copy(); q[2] += .0; put(e, 0, q, pull=pu); e.sens[0, e.i_h] = .3; e.step(np.zeros((64, 20))); z.append(e.qvel[0, 2] )
P("upward speed after one decision with pull 0 / 0.5 / 1:", np.round(z, 3))
# 9 advantage against a slow direct sum
r = np.random.default_rng(0); H = 24; R, V, dn = r.random(H), r.random(H + 1), r.random(H) < .1; g_, l_ = .99, .95; adv, v, out = 0, V[H], []
for t in reversed(range(H)): live = 1 - dn[t]; dl = R[t] + g_ * v * live - V[t]; adv = dl + g_ * l_ * live * adv; out.append(adv); v = V[t]
out = out[::-1]; ref = []
for t in range(H):
    s_, w_ = 0, 1
    for k in range(t, H):
        s_ += w_ * (R[k] + g_ * V[k + 1] * (1 - dn[k]) - V[k])
        if dn[k]: break
        w_ *= g_ * l_
    ref.append(s_)
P(f"9 advantage: largest error {np.abs(np.array(ref) - out).max():.1e}")
# 10 which starts really fill the training data, with the trained network
if len(sys.argv) > 1:
    s = torch.load(sys.argv[1], weights_only=False); W.use(s); f = W.World(512, 2, 11, both=False, help_=s["help"], pool=512); f.own = list(s["own"]); f.reset(np.arange(512)); p = T.Net(f.obs()[0].shape[1], 20); p.load_state_dict(s["pi"]); sd = s["ls"].exp().numpy(); C = {k: 0 for k in (0, 1, 2, 4)}; H = {k: [] for k in C}
    for t in range(300):
        with torch.no_grad(): a = p(torch.from_numpy(f.obs()[0])).numpy()
        kk = f.kind.copy(); _, i = f.step((a + sd * f.bold() * f.rng.normal(size=a.shape)).astype(float))
        if t > 60:
            for k in C: C[k] += int((kk == k).sum()); H[k] += list(i["h"][kk == k][::7])
    n = sum(C.values()); P("10 share of the training data: drops {:.0f} %, own states {:.0f} %, standing {:.1f} %, let go in the air {:.1f} %".format(*(100 * C[k] / n for k in (0, 1, 2, 4))), "| heights cm, median", {k: round(100 * float(np.median(x))) for k, x in H.items() if x})
    h = np.concatenate([np.array(x) for x in H.values()]); P(f"   share of the data above 40 cm: {100*(h>.4).mean():.1f} %, above 50 cm: {100*(h>.5).mean():.1f} % | servo noise really applied: {float(np.sqrt(2)*sd.mean()*W.REACH):.2f} rad per servo")
