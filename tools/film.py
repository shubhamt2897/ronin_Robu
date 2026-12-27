"""Films and close-ups of the newest robot for the main README (docs/images/versions/<version>/).

    MUJOCO_GL=egl python tools/film.py                 # everything. Needs mujoco, numpy, scipy, pillow, ffmpeg
    MUJOCO_GL=egl python tools/film.py movements       # or: joints, details

movements: head, squat and pick-up are simulated with the servo limits of the robot file. The block is held by a fixed
connection once the jaw has closed, so the grip itself is not simulated. The walk is the trained one from `learning`.
joints: shows how the modules go together. Positions only, no simulation.
"""
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parent.parent
VERSION = "v0.12.3"
FOLDER = ROOT / "ronin_stacks" / VERSION
OUT = ROOT / "docs" / "images" / "versions" / VERSION
W, H, BAR, FPS = 1280, 720, 92, 30
INK, SOFT, ORANGE = (24, 32, 46), (92, 104, 122), (240, 98, 20)


def font(size, bold=True):
    for f in ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", "arialbd.ttf" if bold else "arial.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


BIG, SMALL, TAG = font(27), font(18, False), font(19)


def load(stack, change=None, size=(W, H)):
    s = mujoco.MjSpec.from_file(str(FOLDER / f"ronin_{stack}_{VERSION}{'' if stack in ('biped', 'desk_companion') else '_jaw'}_scene.xml"))
    s.visual.global_.offwidth, s.visual.global_.offheight = size
    s.visual.headlight.ambient, s.visual.headlight.diffuse = [.42, .42, .42], [.5, .5, .5]
    s.visual.quality.shadowsize, s.visual.map.znear = 2048, 0.005
    if not any(t.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX for t in s.textures):
        sky = s.add_texture()
        sky.name, sky.type, sky.builtin = "sky", mujoco.mjtTexture.mjTEXTURE_SKYBOX, mujoco.mjtBuiltin.mjBUILTIN_FLAT
        sky.rgb1, sky.rgb2, sky.width, sky.height = [.93, .94, .97], [.93, .94, .97], 64, 384
    for t in s.textures:
        if t.type == mujoco.mjtTexture.mjTEXTURE_2D and t.name == "grid":
            t.rgb1, t.rgb2 = [.86, .88, .93], [.78, .80, .87]
    if change:
        change(s)
    m = s.compile()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    return m, d


def camera(look, dist, az, el):
    c = mujoco.MjvCamera()
    c.lookat[:], c.distance, c.azimuth, c.elevation = look, dist, az, el
    return c


def options():
    o = mujoco.MjvOption()
    o.geomgroup[3] = 0
    o.sitegroup[:] = 0
    return o


class Film:
    def __init__(self, name):
        OUT.mkdir(parents=True, exist_ok=True)
        self.path = OUT / name
        self.p = subprocess.Popen(f"ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s {W}x{H} -r {FPS} -i - -c:v libx264 -pix_fmt yuv420p "
                                  f"-crf 23 -movflags +faststart".split() + [str(self.path)], stdin=subprocess.PIPE)
        self.n = 0

    def add(self, picture, title, note, tag=None, times=1):
        im = Image.new("RGB", (W, H), (252, 253, 252))
        im.paste(Image.fromarray(picture), (0, 0))
        d = ImageDraw.Draw(im)
        d.text((36, H - BAR + 14), title, font=BIG, fill=INK)
        d.text((36, H - BAR + 54), note, font=SMALL, fill=SOFT)
        if tag:
            (x, y), text = tag
            tw = d.textlength(text, font=TAG)
            bx, by = min(x + 110, W - tw - 40), y - 90
            d.line([x, y, bx, by + 18], fill=ORANGE, width=4)
            d.ellipse([x - 13, y - 13, x + 13, y + 13], outline=ORANGE, width=5)
            d.rectangle([bx, by, bx + tw + 24, by + 38], fill=ORANGE)
            d.text((bx + 12, by + 8), text, font=TAG, fill="white")
        for _ in range(times):
            self.p.stdin.write(im.tobytes())
            self.n += 1

    def close(self):
        self.p.stdin.close()
        self.p.wait()
        print(self.path.relative_to(ROOT), f"{self.n / FPS:.0f} s", flush=True)


def gif(name, dst, start=0, secs=None, speed=1.0, width=440, fps=8, colors=64):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", str(start)] + (["-t", str(secs)] if secs else []) + ["-i", str(OUT / name), "-vf",
                    f"setpts=PTS/{speed},fps={fps},scale={width}:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors={colors}[p];"
                    "[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle", str(OUT / dst)], check=True)


def ease(u):
    u = np.clip(u, 0, 1)
    return u * u * (3 - 2 * u)


def path(t, points):
    """points: (time, value). Smooth in between."""
    T = [p[0] for p in points]
    i = int(np.clip(np.searchsorted(T, t, "right") - 1, 0, len(T) - 2))
    a, b = np.asarray(points[i][1], float), np.asarray(points[i + 1][1], float)
    return a + (b - a) * ease((t - T[i]) / (T[i + 1] - T[i]))


# ---------------------------------------------------------------- movements
class Act:
    """The whole robot standing on the floor, moved only by its servos."""
    def __init__(self, change=None):
        self.m, self.d = load("humanoid", change, (W, H - BAR))
        self.q0 = self.d.qpos.copy()
        self.home = self.lengths(self.q0)

    def lengths(self, q):
        """Servo targets that belong to a pose."""
        d = mujoco.MjData(self.m)
        d.qpos[:] = q
        mujoco.mj_forward(self.m, d)
        return d.actuator_length.copy()

    def solve(self, start, joints, error):
        """Joint angles that make error(d) small."""
        m, d = self.m, mujoco.MjData(self.m)
        adr = [m.joint(j).qposadr[0] for j in joints]
        lo, hi = np.array([m.joint(j).range for j in joints]).T
        q = start.copy()

        def f(x):
            q[adr] = x
            d.qpos[:] = q
            mujoco.mj_forward(m, d)
            return np.r_[error(d), 0.002 * (x - start[adr])]
        r = least_squares(f, np.clip(start[adr], lo + 1e-3, hi - 1e-3), bounds=(lo, hi))
        q[adr] = r.x
        return q, np.abs(error(d)).max()

    def run(self, film, title, note, secs, target, cam, every=None, speed=1):
        m, d = self.m, self.d
        k = round(speed / FPS / m.opt.timestep)
        worst = 0
        with mujoco.Renderer(m, H - BAR, W) as r:
            t0, o = d.time, options()
            while d.time - t0 < secs:
                for _ in range(k):
                    d.ctrl[:] = target(d.time - t0)
                    if every:
                        every(d.time - t0)
                    mujoco.mj_step(m, d)
                    worst = max(worst, np.degrees(np.arccos(np.clip(d.body("pelvis").xmat[8], -1, 1))))
                r.update_scene(d, cam(d.time - t0) if callable(cam) else cam, o)
                film.add(r.render(), title, note)
        print(f"  {title}: most tilt of the body {worst:.1f} degrees", flush=True)
        assert worst < 25, "the robot fell"


def movements():
    f = Film("movement_tests.mp4")
    a = Act()
    m = a.m
    iy, it = m.actuator("neck_yaw").id, m.actuator("neck_tilt").id
    ry, rt = m.joint("neck_yaw").range, m.joint("neck_tilt").range
    rest = a.home[[iy, it]]

    def head(t):
        c = a.home.copy()
        c[[iy, it]] = path(t, [(0, rest), (.4, rest), (1.3, (ry[1], 0)), (1.7, (ry[1], 0)), (3.1, (ry[0], 0)), (3.5, (ry[0], 0)), (4.4, (0, 0)),
                               (5.1, (0, rt[1])), (5.5, (0, rt[1])), (6.5, (0, rt[0])), (6.9, (0, rt[0])), (7.6, rest), (8, rest)])
        return c
    f_head = f.n
    a.run(f, "Head: left, right, down and up", "Real speed. 60 degrees each way, 25 down, 20 up", 8, head, camera([0, -.03, .70], .72, 118, -6))

    # squat: feet stay where they are, body 100 mm lower, weight over the feet
    d0 = mujoco.MjData(m)
    d0.qpos[:] = a.q0
    mujoco.mj_forward(m, d0)
    feet = [m.body("foot_l").id, m.body("foot_r").id]
    home = np.array([d0.xpos[b] for b in feet])
    soles = np.mean([d0.geom_xpos[m.geom(g).id][1] for g in ("sole_L", "sole_R")])
    legs = [f"{s}_{j}" for s in ("left", "right") for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]
    poses = []
    q = a.q0.copy()
    drops = np.linspace(0, 0.100, 11)
    for drop in drops:
        q = q.copy()
        q[2] = a.q0[2] - drop

        def err(d):
            e = [(d.xpos[b] - h) for b, h in zip(feet, home)]
            up = [d.xmat[b].reshape(3, 3) @ d0.xmat[b].reshape(3, 3).T - np.eye(3) for b in feet]
            return np.r_[np.ravel(e) * 10, np.ravel([[u[2, 1], u[2, 0], u[1, 0]] for u in up])]
        for _ in range(6):                   # move the body until the weight is over the middle of the feet
            q, e = a.solve(q, legs, err)
            d1 = mujoco.MjData(m)
            d1.qpos[:] = q
            mujoco.mj_forward(m, d1)
            q[1] += soles - d1.subtree_com[m.body("pelvis").id][1]
        q, e = a.solve(q, legs, err)
        poses.append(a.lengths(q))
        assert e < 0.03, f"squat {drop}: {e}"
    poses = np.array(poses)

    def squat(t):
        x = path(t, [(0, 0), (.4, 0), (2.4, .1), (3.0, .1), (5.0, 0), (5.6, 0)]) if t > 1 else 0 * t
        x = float(path(t, [(0, 0), (1.0, 0), (3.0, .1), (3.6, .1), (5.6, 0), (6.2, 0)]))
        c = np.array([np.interp(x, drops, poses[:, i]) for i in range(m.nu)])
        return a.home + (c - a.home) * ease(t / 1.0)
    f_squat = f.n
    a.run(f, "Squat: 100 mm down and up", "Real speed", 6.2, squat, camera([0, -.05, .40], 1.35, 145, -8))
    f_walk = f.n
    walk(f)
    f_pick = f.n
    pick(f)
    f.close()
    gif("movement_tests.mp4", "movement_tests.gif", speed=2.2, width=420, fps=8, colors=56)
    for name, start, stop, sp in (("head_movement.gif", f_head, f_squat, 1.5), ("squat.gif", f_squat, f_walk, 1.3), ("pick_200g.gif", f_pick, None, 1.6)):
        gif("movement_tests.mp4", name, start / FPS, (stop - start) / FPS if stop else None, speed=sp, width=360)


def walk(f):
    """The trained walk, filmed with the test tools of `learning`."""
    keep = sys.argv[:]
    sys.argv = [sys.argv[0]]
    sys.path.insert(0, str(ROOT / "learning"))
    from policy import find_policy
    from sim import Walker
    sys.argv = keep
    w = Walker(find_policy()[0])
    w.reset()
    w.m.vis.global_.offwidth, w.m.vis.global_.offheight = W, H
    look, t_next = np.array([0, 0, .37]), 0.0
    with mujoco.Renderer(w.m, H - BAR, W) as r:
        while w.time < 8:
            w.command(0.12 if w.time < 6.5 else 0)
            w.step()
            look = .9 * look + .1 * np.r_[w.d.qpos[:2], .37]
            while t_next <= w.time:
                r.update_scene(w.d, camera(look, 1.5, 20 + 6 * w.time, -9), options())
                f.add(r.render(), "Walk: 12 cm/s", "Real speed. Learned in simulation, with balance control")
                t_next += 1 / FPS
    assert not w.fallen


def pick(f):
    """Desk height table, a 200 g block (30 x 30 x 70 mm), right arm."""
    TABLE, BLOCK = 0.47, (.015, .015, .035)
    spot, goal = np.array([-0.10, -0.285]), np.array([-0.19, -0.255])

    def add(s):
        t = s.worldbody.add_geom()
        t.name, t.type, t.size, t.pos, t.rgba = "table", mujoco.mjtGeom.mjGEOM_BOX, [.17, .09, .01], [-.13, -.30, TABLE - .01], [.93, .72, .45, 1]
        t.contype, t.conaffinity = 4, 4
        b = s.worldbody.add_body()
        b.name, b.pos = "block", [*spot, TABLE + BLOCK[2] + .0005]
        b.add_freejoint()
        g = b.add_geom()
        g.name, g.type, g.size, g.mass, g.rgba = "block", mujoco.mjtGeom.mjGEOM_BOX, BLOCK, .200, [.85, .2, .16, 1]
        g.contype, g.conaffinity, g.friction = 4, 4, [.8, .005, .0001]
        e = s.add_equality()
        e.name, e.type, e.objtype = "hold", mujoco.mjtEq.mjEQ_WELD, mujoco.mjtObj.mjOBJ_BODY
        e.name1, e.name2, e.active = "hand_r", "block", False
        for k in list(s.keys):
            k.qpos = np.r_[k.qpos, b.pos, 1, 0, 0, 0]
    a = Act(add)
    m, d = a.m, a.d
    arm = [f"right_{j}" for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")]
    ja, jb, hand = m.geom("jaw_a_r").id, m.geom("jaw_b_r").id, m.body("hand_r").id
    grip = m.actuator("right_grip").id
    d0 = mujoco.MjData(m)
    d0.qpos[:] = a.q0
    mujoco.mj_forward(m, d0)
    R0, p0 = d0.xmat[hand].reshape(3, 3), d0.xpos[hand]
    mid = (d0.geom_xpos[ja] + d0.geom_xpos[jb]) / 2
    side = R0.T @ (d0.geom_xpos[ja] - d0.geom_xpos[jb])
    side /= np.linalg.norm(side)
    ahead = R0.T @ (mid - p0)
    ahead -= side * (ahead @ side)
    ahead /= np.linalg.norm(ahead)
    tip = R0.T @ (mid - p0) + ahead * 0.012               # between the jaws, near their front

    def reach(q, xyz, down):
        """Jaws level, pointing forwards and `down` radians downwards."""
        def err(dd):
            R = dd.xmat[hand].reshape(3, 3)
            return np.r_[(dd.xpos[hand] + R @ tip - xyz) * 20, (R @ side)[2], ((R @ ahead)[2] + np.sin(down)) * .5]
        q, e = a.solve(q, arm, err)
        print(f"  reach {np.round(xyz, 3)}: error {e:.4f}")
        assert e < 0.12, "out of reach"
        return q
    z = TABLE + BLOCK[2] + .006
    back = np.array([0, .055, .03])
    q1 = reach(a.q0.copy(), np.r_[spot, z] + back, .35)
    q2 = reach(q1, np.r_[spot, z], .35)
    q3 = reach(q2, np.r_[spot, z + .07], .25)
    q4 = reach(q3, np.r_[goal, z + .07], .25)
    q5 = reach(q4, np.r_[goal, z + .002], .35)
    q6 = reach(q5, np.r_[goal, z] + back + [0, 0, .03], .35)
    L = [a.home] + [a.lengths(q) for q in (q1, q2, q3, q4, q5, q6)]
    shut, open_ = -.62, 0.0
    plan = [(0, L[0]), (2.4, L[1]), (3.4, L[2]), (4.6, L[2]), (6.0, L[3]), (7.6, L[4]), (8.8, L[5]), (9.8, L[5]), (11.0, L[6]), (13, L[0])]
    for t, c in plan:
        c[grip] = 0
    eq = m.equality("hold").id

    def every(t):
        if t > 4.4 and not d.eq_active[eq] and t < 9:
            R, b = d.xmat[hand].reshape(3, 3), m.body("block").id          # hold the block exactly where it is
            q = np.zeros(4)
            n = np.zeros(4)
            mujoco.mju_negQuat(n, d.xquat[hand])
            mujoco.mju_mulQuat(q, n, d.xquat[b])
            m.eq_data[eq, 0:3], m.eq_data[eq, 3:6], m.eq_data[eq, 6:10] = 0, R.T @ (d.xpos[b] - d.xpos[hand]), q
            d.eq_active[eq] = 1
        if t > 9.0 and d.eq_active[eq]:
            d.eq_active[eq] = 0

    def target(t):
        c = path(t, plan).copy()
        c[grip] = path(t, [(0, open_), (.8, open_), (1.6, open_), (3.5, open_), (4.3, shut), (9.0, shut), (9.7, open_), (13, open_)])
        return c
    a.run(f, "Pick up and place a 200 g block", "Shown 1.6 times faster. The grip itself is not simulated", 13, target,
          camera([-.08, -.16, .56], .85, 150, -16), every, speed=1.6)
    end = d.body("block").xpos
    print("  block ends at", np.round(end, 3), "wanted", np.round(goal, 3))
    assert np.linalg.norm(end[:2] - goal) < .03

# ---------------------------------------------------------------- how the modules join
def tree(m, body):
    """All pictures of a body and everything on it."""
    ids, out = {body}, []
    for b in range(body + 1, m.nbody):
        if m.body_parentid[b] in ids:
            ids.add(b)
    return [g for g in range(m.ngeom) if m.geom_bodyid[g] in ids]


def shift(d, geoms, saved, up, turn, centre):
    """Lifts and turns a module without changing the rest."""
    c, s = np.cos(turn), np.sin(turn)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    for g in geoms:
        p, x = saved[g]
        d.geom_xpos[g] = centre + R @ (p - centre) + [0, 0, up]
        d.geom_xmat[g] = (R @ x).ravel()


def on_screen(m, c, p):
    """Pixel of a point in space."""
    a, e = np.radians(c.azimuth), np.radians(c.elevation)
    fwd = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    right = np.array([np.sin(a), -np.cos(a), 0])
    v = p - (np.array(c.lookat) - fwd * c.distance)
    k = (H - BAR) / 2 / np.tan(np.radians(m.vis.global_.fovy) / 2) / (v @ fwd)
    return int(W / 2 + k * (v @ right)), int((H - BAR) / 2 - k * (v @ np.cross(right, fwd)))


def pin_shape(scene, tip, out, back):
    """The M3 x 25 locking pin, `back` metres away from its place."""
    for a, b, r in ((0, .025, .0021), (.025, .029, .0042)):
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CYLINDER, np.zeros(3), np.zeros(3), np.zeros(9), np.array([.94, .38, .08, 1], np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CYLINDER, r, tip + out * (a + back), tip + out * (b + back))
        scene.ngeom += 1


def clip(poly, planes):
    """The part of a polygon inside all planes (direction, distance). Sideways planes stand around the lock centre."""
    for n, dist in planes:
        n = np.array(n, float)
        off = dist if n[2] > 0 else -dist if n[2] < 0 else dist - .011 * n[1]
        h = [p @ n - off for p in poly]
        out = []
        for i, p in enumerate(poly):
            j = (i + 1) % len(poly)
            if h[i] <= 0:
                out.append(p)
            if h[i] * h[j] < 0:
                out.append(p + (poly[j] - p) * h[i] / (h[i] - h[j]))
        poly = out
        if len(poly) < 3:
            return []
    return poly


def ring_only(s):
    """Cuts chest and pelvis down to the lock ring between them."""
    for name, lo, hi in (("chest", .40, .4868), ("pelvis", .4695, .60)):
        full = s.copy().compile()
        d = mujoco.MjData(full)
        mujoco.mj_resetDataKeyframe(full, d, 0)
        mujoco.mj_forward(full, d)
        g = full.geom(name).id
        k = full.geom_dataid[g]
        v = full.mesh_vert[full.mesh_vertadr[k]:][:full.mesh_vertnum[k]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        f = full.mesh_face[full.mesh_faceadr[k]:][:full.mesh_facenum[k]]
        R = .0375 if name == "chest" else .050
        planes = [((0, 0, -1), lo), ((0, 0, 1), hi)] + [((np.cos(q), np.sin(q), 0), R) for q in np.linspace(0, 2 * np.pi, 24, endpoint=False)]
        near = np.hypot(v[f].mean(1)[:, 0], v[f].mean(1)[:, 1]) < .25
        tri = [clip([*t], planes) for t in v[f[near]]]
        tri = np.array([[q[0], q[i], q[i + 1]] for q in tri if len(q) > 2 for i in range(1, len(q) - 1)])
        me = s.add_mesh()
        me.name, me.uservert, me.userface = name + "_ring", tri.ravel(), np.arange(len(tri) * 3)
        me.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        old = s.geom(name)
        old.meshname, old.pos, old.quat = name + "_ring", [0, 0, 0], [1, 0, 0, 0]
    s.delete(s.geom("floor"))


def joints():
    f = Film("module_joints.mp4")
    for scene in SCENES:
        stack, title, parts, hide, centre, far, near, tip, out = scene
        m, d = load(stack, ring_only if hide else None, (W, H - BAR))
        geoms = parts(m)
        if hide:
            for g in range(m.ngeom):
                m.geom_matid[g] = -1
                m.geom_rgba[g] = {"chest": [.93, .66, .12, 1], "pelvis": [.20, .33, .70, .42]}.get(m.geom(g).name, [0, 0, 0, 0])
                m.geom_group[g] = 2 if m.geom(g).name in hide else 3           # group 3 is not drawn
        centre, tip, out = np.array(centre), np.array(tip), np.array(out, float) / np.linalg.norm(out)
        saved = {g: (d.geom_xpos[g].copy(), d.geom_xmat[g].reshape(3, 3).copy()) for g in range(m.ngeom)}
        lift = .035 if hide else .13
        with mujoco.Renderer(m, H - BAR, W) as r:
            for i in range(int(9 * FPS)):
                t = i / FPS
                up = lift * (1 - ease((t - .4) / 1.6))
                turn = -30 * (1 - ease((t - 2.8) / 1.9))               # drops in only when turned by 30 degrees
                back = .05 * (1 - ease((t - 6.0) / 1.4))
                shift(d, geoms, saved, up, np.radians(turn), centre)
                u = ease((t - 4.9) / 1.0)                              # the camera stands still while the module turns
                c = camera(*[np.array(a, float) * (1 - u) + np.array(b, float) * u for a, b in zip(far, near)])
                r.update_scene(d, c, options())
                if t > 5.6:
                    pin_shape(r.scene, tip, out, back)
                k = 0 if t < 2.5 else 1 if t < 5.2 else 2
                note = f"{STEPS[k]}" + (f"   ({abs(turn):.0f} degrees left)" if k == 1 and turn < -.5 else "")
                f.add(r.render(), title, note, (on_screen(m, c, tip + out * .027), "locking pin") if t > 7.4 else None)
                if hide and i == int(8.5 * FPS):
                    Image.fromarray(r.render()).crop((240, 80, 1040, 548)).save(OUT / "locking_pin.png")
    f.close()
    gif("module_joints.mp4", "module_joints.gif", speed=1.6, width=420, fps=8, colors=56)


STEPS = ("1. Lower it, turned 30 degrees", "2. Twist it to the stop. It then faces forward", "3. Push the locking pin (M3 x 25 screw) into the block at the back")
LEGS = ("pelvis", "pelvis_bus_imu", "yaw_servo_l", "yaw_servo_r", "hip_bearing_l", "hip_bearing_r", "hip_ring_l", "hip_ring_r")


def UPPER(m):
    """Everything above the waist."""
    on = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == "pelvis" and m.geom(g).name not in LEGS]
    return on + tree(m, m.body("shoulder_l").id) + tree(m, m.body("shoulder_r").id) + tree(m, m.body("neck").id)


def HEAD(m):
    """The head with its neck."""
    return [m.geom(g).id for g in ("collar", "neck_bearing", "pan_servo", "robu_body_robu_ref_robu_esp32")] + tree(m, m.body("neck").id)


# robot, title, parts that move, lock ring only, centre of the lock, camera far, camera near, tip of the pin, outward.
# Turn, stop and pin were checked against the part shapes: waist, neck and dock drop in at -30 degrees, stop at 0,
# and the pin only fits there.
SCENES = [
    ("humanoid", "How every lock works (waist, only the lock ring shown)", lambda m: [m.geom("chest").id], ("chest", "pelvis"), (0, -.011, .48),
     ((0, .0, .492), .235, -75, -42), ((.004, .006, .480), .19, -80, -36), (.0211, 0, .4765), (0, 1, 0)),
    ("humanoid", "Waist: upper body onto the legs", UPPER, None, (0, -.011, .48),
     ((0, 0, .53), 1.25, -75, -8), ((.02, .03, .50), .42, -75, -4), (.0211, 0, .4765), (0, 1, 0)),
    ("humanoid", "Neck: head onto the chest", HEAD, None, (0, -.011, .64),
     ((0, 0, .70), .80, -75, -12), ((.02, .02, .64), .42, -75, -4), (.0211, 0, .628), (0, 1, 0)),
    ("desk_companion", "Desk dock: the same head on the desk", HEAD, None, (0, 0, .055),
     ((0, 0, .15), .66, -75, -14), ((.02, .02, .07), .36, -75, -10), (.0211, .011, .053), (0, 1, 0)),
]


# ---------------------------------------------------------------- close-ups
VIEWS = dict(
    detail_neck=("humanoid", (0, -.03, .70), .42, 118, -4),
    detail_chest_shoulders=("humanoid", (0, -.05, .60), .80, 110, -12),
    detail_back=("humanoid", (0, .02, .56), .85, -62, -8),
    detail_hip_crank=("humanoid", (0, .0, .42), .36, -65, 2),
    detail_knee_ankle=("biped", (0, -.02, .12), .52, 160, -12),
)


def details():
    size = 900
    for name, (stack, look, dist, az, el) in VIEWS.items():
        m, d = load(stack, None, (size * 2, size * 2))
        with mujoco.Renderer(m, size * 2, size * 2) as r:
            r.update_scene(d, camera(look, dist, az, el), options())
            Image.fromarray(r.render()).resize((size, size), Image.LANCZOS).save(OUT / f"{name}.png")
        print(name, flush=True)



if __name__ == "__main__":
    what = [x for x in sys.argv[1:]] or ["movements", "joints", "details"]
    for x in what:
        globals()[x]()
