"""Generate collision-ready models for every Ronin stack.

    python build_collision.py                  # all four stacks
    python build_collision.py humanoid biped   # some stacks: humanoid | biped | desk_bimanual | desk_companion

Build-time needs: mujoco, numpy, scipy, trimesh (pip install -e ".[build]"). The generated files only need mujoco.
The original ronin_<stack>.xml / .urdf files are never modified.

Output for each stack:
    ronin_<stack>_scene.xml        full MuJoCo model (floor, light, actuators, keyframes) + whole-body collision
    mjlab/ronin_<stack>.xml        robot only (no floor/light/actuators/keyframes), as mjlab expects
    ronin_<stack>_collision.urdf   the URDF with the same primitive collision shapes

Where the collision shapes come from
  1. SO-101 links (shoulder, upper_arm, lower_arm, wrist): the official collision primitives of
     MuJoCo Menagerie's robotstudio_so101 (Apache-2.0), unchanged. The Ronin limbs use the same
     so101_new_calib body frames, so they copy over directly. Left limbs are mirrored across x = 0
     (pos.x -> -pos.x, quat (w,x,y,z) -> (w,x,-y,-z)).
  2. SO-101 gripper on the arms (gripper + moving_jaw): Menagerie's primitive gripper colliders
     (class collision_gripper: condim 6, higher friction, priority 1). Menagerie's three convex
     gripper meshes are left out: their mesh files are not part of this repo.
  3. Ronin custom parts only (pelvis, hip pedestals, ankle housings, feet, torso, shoulder armour,
     arm bases, Robu): fitted primitives. Each part gets its tightest oriented box or capsule. A
     concave part is cut where a cut clearly shrinks the bounding volume, and each piece is fitted
     separately. Internal electronics (*_ref_*) get no collision.
  4. The tuned 70 x 150 mm sole boxes stay the only foot-ground contact. The foot shell collides
     only with the robot itself.

Collision bit masks (two geoms touch if (contype1 & conaffinity2) || (contype2 & conaffinity1)):
    floor                       contype=1 conaffinity=1
    sole_[LR]_collision         contype=1 conaffinity=1   floor + robot
    everything else             contype=2 conaffinity=3   floor + robot (self-collision on)
    foot_[LR]_collision         contype=2 conaffinity=2   robot only
MuJoCo filters parent/child bodies (and everything welded to them) by itself. Body pairs that
overlap in the stack's FIRST keyframe (the default/training pose) are excluded. Overlaps in the
other keyframes are only reported.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
STACKS = ["humanoid", "biped", "desk_bimanual", "desk_companion"]

# --------------------------------------------------------------------------------------------
# Official SO-101 collision (MuJoCo Menagerie robotstudio_so101/so101.xml), body-local frames.
# (type, pos, quat, size). Quats are given unnormalised, as in the source; MuJoCo normalises them.
SO101_LINKS = {
    "shoulder": [("box", "-0.030399 0.000422 -0.0387", "1 1 1 -1", "0.023 0.015 0.01"),
                 ("box", "-0.025 0 0.0", "1 1 -1 1", "0.038 0.025 0.02")],
    "upper_arm": [("box", "-0.06 0 0.02", "0 -1 1 0", "0.01 0.07 0.03"),
                  ("box", "-0.12 -0.014 0.0182", "0 1 0 0", "0.01 0.02 0.015")],
    "lower_arm": [("box", "-0.05 0 0.0182", "0 1 0 0", "0.07 0.01 0.03"),
                  ("box", "-0.125 0.005 0.018", "0 -1 0 0", "0.023 0.013 0.018")],
    "wrist": [("box", "0 -0.0424 0.0256", "1 1 1 -1", "0.029 0.015 0.018"),
              ("box", "0 -0.02 0.0191", "1 -1 -1 -1", "0.027 0.01 0.03")],
}
SO101_GRIPPER = {  # arms only; on the legs these bodies carry the Ronin ankle + foot
    "gripper": [
        ("collision", "box", "0 -0.000218 0.00095", "0 1 0 0", "0.01 0.01 0.018"),
        ("collision_gripper", "box", "-0.0025 0 -0.022", None, "0.0325 0.015 0.015"),
        ("collision_gripper", "box", "-0.024 0 -0.04", None, "0.01 0.015 0.005"),
        ("collision_gripper", "sphere", "-0.0081 0 -0.101", None, "0.00075"),
        ("collision_gripper", "sphere", "-0.0081 0.0035 -0.0975", None, "0.00075"),
        ("collision_gripper", "sphere", "-0.0081 -0.0035 -0.0975", None, "0.00075"),
        ("collision_gripper", "capsule", "-0.009 0 -0.103", "0.707107 0.707107 0 0", "0.0011 0.002"),
        ("collision_gripper", "box", "-0.009 0 -0.0982", None, "0.001 0.004 0.004"),
        ("collision_gripper", "box", "-0.0108 0 -0.0905", None, "0.001 0.005 0.006"),
        ("collision_gripper", "box", "-0.0125 0 -0.0727", None, "0.001 0.009 0.008"),
        ("collision_gripper", "box", "-0.0143 0 -0.053", None, "0.001 0.01 0.008"),
    ],
    "moving_jaw_so101_v1": [
        ("collision_gripper", "box", "0 -0.013 0.019", None, "0.01 0.01 0.015"),
        ("collision_gripper", "sphere", "-0.012 -0.078 0.0192", None, "0.00075"),
        ("collision_gripper", "sphere", "-0.012 -0.0745 0.0225", None, "0.00075"),
        ("collision_gripper", "sphere", "-0.012 -0.0745 0.0155", None, "0.00075"),
        ("collision_gripper", "box", "-0.0113 -0.076 0.01875", None, "0.001 0.004 0.004"),
        ("collision_gripper", "box", "-0.0093 -0.067 0.01875", None, "0.001 0.005 0.006"),
    ],
}

CLASSES = {
    "collision": dict(group="3", contype="2", conaffinity="3", condim="3", rgba="0.2 0.75 0.3 0.45"),
    "collision_gripper": dict(group="3", contype="2", conaffinity="3", condim="6", friction="1 5e-3 5e-4",
                              solref="0.01 1", priority="1", rgba="1 0 0 0.6"),
    "collision_foot": dict(group="3", contype="2", conaffinity="2", condim="3", rgba="0.2 0.5 0.9 0.45"),
}

SKIP_MESH = ("_ref_",)
FOOT_MESH = "legs_foot_"
CAPSULE_SLACK = 1.10   # prefer a capsule if its volume is within +10% of the best box
SPLIT_MIN_SIZE = 0.05  # only parts larger than 5 cm are considered for splitting
SPLIT_GAIN = 0.15      # a cut must shrink the bounding volume by at least 15%
TOL = 1e-3


def split_name(body):
    """'legR_upper_arm' -> ('leg', 'R', 'upper_arm'); None for non-limb bodies."""
    for grp in ("arm", "leg"):
        for side in "LR":
            if body.startswith(grp + side + "_"):
                return grp, side, body[len(grp) + 2:]
    return None


def mirror(pos, quat):
    p = np.array(pos.split(), float); p[0] *= -1
    if quat is None:
        return p, None
    q = np.array(quat.split(), float) * np.array([1, 1, -1, -1])
    return p, q


def fmt(v):
    return " ".join(f"{x:.6g}" for x in np.atleast_1d(v))


def so101_elements(body):
    """Official SO-101 collision geoms for this body, or None if it is not an SO-101 link."""
    s = split_name(body)
    if not s:
        return None
    grp, side, link = s
    if link in SO101_LINKS:
        spec = [("collision",) + t for t in SO101_LINKS[link]]
    elif grp == "arm" and link in SO101_GRIPPER:
        spec = SO101_GRIPPER[link]
    else:
        return None
    out = []
    for i, (cls, kind, pos, quat, size) in enumerate(spec):
        p, q = mirror(pos, quat) if side == "L" else (np.array(pos.split(), float),
                                                       None if quat is None else np.array(quat.split(), float))
        a = {"name": f"{body}_so101_{i}_collision", "class": cls, "type": kind, "size": size, "pos": fmt(p)}
        if q is not None:
            a["quat"] = fmt(q)
        out.append(ET.Element("geom", a))
    return out


# --------------------------------------------------------------------------------------------
# primitive fitting for the custom Ronin parts
class Prim:
    def __init__(s, kind, R, c, size, pts):
        s.kind, s.R, s.c, s.size, s.pts = kind, R, c, np.asarray(size, float), pts  # R columns = local axes

    @property
    def volume(s):
        if s.kind == "box":
            return 8 * np.prod(s.size)
        r, h = s.size
        return np.pi * r * r * 2 * h + 4 / 3 * np.pi * r ** 3

    def contains(s, p, tol=TOL):
        q = (p - s.c) @ s.R
        if s.kind == "box":
            return np.all(np.abs(q) <= s.size + tol, axis=1)
        r, h = s.size
        z = np.clip(q[:, 2], -h, h)
        return np.hypot(q[:, 0], q[:, 1]) ** 2 + (q[:, 2] - z) ** 2 <= (r + tol) ** 2


def fit(points):
    """Tightest of: minimum-volume oriented box, or capsule along that box's longest axis."""
    pts = np.unique(np.round(points, 7), axis=0)
    try:
        hull = trimesh.convex.convex_hull(pts).vertices
        T, ext = trimesh.bounds.oriented_bounds(hull)
        Tinv = np.linalg.inv(T)
        R, c, ext = Tinv[:3, :3], Tinv[:3, 3], np.asarray(ext)
    except Exception:  # flat/degenerate point set: PCA box
        hull = pts
        c0 = pts.mean(0)
        _, _, Vt = np.linalg.svd(pts - c0)
        R = Vt.T
        q = (pts - c0) @ R
        c = c0 + R @ ((q.max(0) + q.min(0)) / 2)
        ext = q.max(0) - q.min(0)
    box = Prim("box", R, c, np.maximum(ext / 2, 1e-3), hull)
    a = int(np.argmax(ext))
    Rc = R[:, [i for i in range(3) if i != a] + [a]].copy()
    if np.linalg.det(Rc) < 0:
        Rc[:, 0] *= -1
    q = (hull - c) @ Rc
    rad = np.hypot(q[:, 0], q[:, 1])
    r = max(rad.max(), 1e-3)
    h = max(0.0, (np.abs(q[:, 2]) - np.sqrt(np.maximum(r * r - rad * rad, 0))).max())
    cap = Prim("capsule", Rc, c, (r, h), hull)
    return cap if cap.volume <= CAPSULE_SLACK * box.volume else box


def best_split(Q):
    """Best axis-aligned cut of points Q: (gain, mask) minimising the two child box volumes."""
    lo, hi = Q.min(0), Q.max(0)
    parent = np.prod(np.maximum(hi - lo, 1e-4))
    best = (0.0, None)
    for ax in range(3):
        o = np.argsort(Q[:, ax])
        Qs = Q[o]
        n = len(Qs)
        pmin, pmax = np.minimum.accumulate(Qs), np.maximum.accumulate(Qs)
        smin, smax = np.minimum.accumulate(Qs[::-1])[::-1], np.maximum.accumulate(Qs[::-1])[::-1]
        for f in np.linspace(0.08, 0.92, 43):
            i = int(f * n)
            v = np.prod(np.maximum(pmax[i - 1] - pmin[i - 1], 1e-4)) + np.prod(np.maximum(smax[i] - smin[i], 1e-4))
            if 1 - v / parent > best[0]:
                mask = np.zeros(n, bool); mask[o[:i]] = True
                best = (1 - v / parent, mask)
    return best


def fit_mesh(V, F, max_parts=6):
    S = np.vstack([trimesh.sample.sample_surface(trimesh.Trimesh(V, F, process=False), 40000, seed=0)[0], V])
    whole = fit(S)
    if np.ptp(V, 0).max() < SPLIT_MIN_SIZE:
        return [whole]
    leaves = [S]
    while len(leaves) < max_parts:
        cands = [(best_split((L - whole.c) @ whole.R), i) for i, L in enumerate(leaves) if len(L) > 200]
        if not cands:
            break
        (gain, mask), i = max(cands, key=lambda c: c[0][0] * np.prod(np.ptp(leaves[c[1]], 0)))
        if gain < SPLIT_GAIN or mask is None:
            break
        L = leaves.pop(i)
        leaves += [L[mask], L[~mask]]
    parts = [fit(L) for L in leaves]
    if sum(p.volume for p in parts) * (1 + 0.05 * (len(parts) - 1)) >= whole.volume:
        return [whole]
    return parts


def custom_prims(m):
    """{body: [(name, class, Prim)]} for the Ronin custom parts (bodies without SO-101 colliders)."""
    out = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
        if so101_elements(body) is not None:
            continue
        mid = m.geom_dataid[g]
        mesh = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, mid)
        if any(s in mesh for s in SKIP_MESH):
            continue
        R = np.zeros(9); mujoco.mju_quat2Mat(R, m.geom_quat[g]); R = R.reshape(3, 3)
        V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]] @ R.T + m.geom_pos[g]
        F = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
        if mesh.startswith(FOOT_MESH):
            base, cls = "foot_" + mesh[-1], "collision_foot"
        else:
            base, cls = m.geom(g).name, "collision"
        prims = fit_mesh(V, F)
        for i, p in enumerate(prims):
            out.setdefault(body, []).append((base + (str(i) if len(prims) > 1 else ""), cls, p))
    for body, lst in out.items():  # drop primitives fully inside a bigger one of the same body
        out[body] = [(n, c, p) for i, (n, c, p) in enumerate(lst)
                     if not any(j != i and q.volume >= p.volume and q.contains(p.pts).all()
                                for j, (_, _, q) in enumerate(lst))]
    return out


def prim_element(p, name, cls):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, p.R.flatten())
    if p.kind == "capsule" and p.size[1] <= 0:
        return ET.Element("geom", {"name": name, "class": cls, "type": "sphere",
                                   "size": fmt(p.size[0]), "pos": fmt(p.c)})
    return ET.Element("geom", {"name": name, "class": cls, "type": p.kind, "size": fmt(p.size),
                               "pos": fmt(p.c), "quat": fmt(q)})


# --------------------------------------------------------------------------------------------
# Pairs whose real meshes never touch over the joint range, but whose fitted primitives do.
# desk_bimanual: the head keeps >= 7 mm from the torso mesh over the full neck yaw (+-1.57 rad),
# while the fitted torso box stopped the neck at +-0.47 rad.
EXTRA_EXCLUDES = {"desk_bimanual": [("torso", "robu_head")]}


def build_scene(stack):
    src = HERE / f"ronin_{stack}.xml"
    m = mujoco.MjModel.from_xml_path(str(src))
    custom = custom_prims(m)

    tree = ET.parse(src)
    root = tree.getroot()
    default = root.find("default")
    for cls, attrs in CLASSES.items():
        ET.SubElement(default, "default", {"class": cls}).append(ET.Element("geom", attrs))

    n_so101 = n_custom = 0
    for body in root.iter("body"):
        name = body.get("name")
        els = so101_elements(name)
        if els is not None:
            n_so101 += len(els)
        else:
            els = [prim_element(p, n + "_collision", c) for n, c, p in custom.get(name, [])]
            n_custom += len(els)
        kids = list(body)
        idx = max([i for i, k in enumerate(kids) if k.tag == "geom"], default=-1) + 1
        for k, e in enumerate(els):
            body.insert(idx + k, e)
    for g in root.iter("geom"):  # keep the tuned sole boxes, rename them for mjlab regexes
        if g.get("name", "").startswith("sole_") and not g.get("name").endswith("_collision"):
            g.set("name", g.get("name") + "_collision")
    # give each position actuator its joint's range, so control sliders (and policies) span the real limits
    jrange = {j.get("name"): j.get("range") for j in root.iter("joint") if j.get("range")}
    for a in root.find("actuator"):
        if a.get("joint") in jrange and not a.get("ctrlrange"):
            a.set("ctrlrange", jrange[a.get("joint")])

    dst =HERE / f"ronin_{stack}_scene.xml"
    ET.indent(tree, "  ")
    tree.write(dst, encoding="unicode")

    m2 = mujoco.MjModel.from_xml_path(str(dst))
    d2 = mujoco.MjData(m2)

    def overlaps(k):
        mujoco.mj_resetDataKeyframe(m2, d2, k)
        mujoco.mj_forward(m2, d2)
        out = {}
        for c in d2.contact[: d2.ncon]:
            b1, b2 = m2.geom_bodyid[c.geom1], m2.geom_bodyid[c.geom2]
            if b1 and b2:
                key = tuple(sorted(mujoco.mj_id2name(m2, mujoco.mjtObj.mjOBJ_BODY, b) for b in (b1, b2)))
                out[key] = max(out.get(key, 0), -c.dist)
        return out

    bad = overlaps(0) if m2.nkey else {}
    for pair in EXTRA_EXCLUDES.get(stack, []):
        bad.setdefault(tuple(sorted(pair)), 0.0)
    if bad:
        contact = ET.Element("contact")
        root.insert(list(root).index(root.find("actuator")), contact)
        for b1, b2 in sorted(bad):
            contact.append(ET.Element("exclude", {"body1": b1, "body2": b2}))
        ET.indent(tree, "  ")
        tree.write(dst, encoding="unicode")

    print(f"{dst.name}: {n_so101} official SO-101 + {n_custom} fitted custom primitives, "
          f"{len(bad)} excluded body pairs")
    for (b1, b2), depth in sorted(bad.items()):
        print(f"    exclude {b1} / {b2} (overlap {depth * 1000:.1f} mm in the default keyframe)")
    for k in range(1, m2.nkey):
        extra = {p: v for p, v in overlaps(k).items() if p not in bad}
        if extra:
            print(f"    note: keyframe '{mujoco.mj_id2name(m2, mujoco.mjtObj.mjOBJ_KEY, k)}' starts in contact "
                  f"(deepest {max(extra.values()) * 1000:.0f} mm): " + ", ".join("/".join(p) for p in sorted(extra)))
    return dst


def build_mjlab(stack, scene):
    tree = ET.parse(scene)
    root = tree.getroot()
    root.find("compiler").set("meshdir", "../meshes")
    for tag in ("actuator", "keyframe"):
        el = root.find(tag)
        if el is not None:
            root.remove(el)
    wb = root.find("worldbody")
    for el in list(wb):
        if el.tag in ("light", "camera") or (el.tag == "geom" and el.get("name") == "floor"):
            wb.remove(el)
    asset = root.find("asset")
    for el in list(asset):
        if el.get("name") == "grid":
            asset.remove(el)
    dst = HERE / "mjlab" / f"ronin_{stack}.xml"
    dst.parent.mkdir(exist_ok=True)
    ET.indent(tree, "  ")
    tree.write(dst, encoding="unicode")
    mujoco.MjModel.from_xml_path(str(dst))
    print(f"    mjlab/{dst.name}: robot only, compiles")


def build_urdf(stack, scene):
    src = HERE / f"ronin_{stack}.urdf"
    if not src.exists():
        return
    m = mujoco.MjModel.from_xml_path(str(scene))
    tree = ET.parse(src)
    for link in tree.getroot().iter("link"):
        for c in link.findall("collision"):
            link.remove(c)
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, link.get("name"))
        if b < 0:
            continue
        for g in range(m.ngeom):
            name = m.geom(g).name
            if m.geom_bodyid[g] != b or not name.endswith("_collision"):
                continue
            R = np.zeros(9); mujoco.mju_quat2Mat(R, m.geom_quat[g]); R = R.reshape(3, 3)
            rpy = fmt(Rotation.from_matrix(R).as_euler("xyz"))
            pos, size, t = m.geom_pos[g], m.geom_size[g], m.geom_type[g]
            parts = []
            if t == mujoco.mjtGeom.mjGEOM_BOX:
                parts.append((pos, ET.Element("box", size=fmt(2 * size))))
            elif t == mujoco.mjtGeom.mjGEOM_SPHERE:
                parts.append((pos, ET.Element("sphere", radius=fmt(size[0]))))
            elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:  # URDF has no capsule: cylinder + 2 spheres
                r, h = size[0], size[1]
                parts.append((pos, ET.Element("cylinder", radius=fmt(r), length=fmt(2 * h))))
                for sgn in (-1, 1):
                    parts.append((pos + sgn * h * R[:, 2], ET.Element("sphere", radius=fmt(r))))
            for i, (p, geom) in enumerate(parts):
                col = ET.SubElement(link, "collision", name=name + (f"_{i}" if len(parts) > 1 else ""))
                ET.SubElement(col, "origin", xyz=fmt(p), rpy=rpy)
                ET.SubElement(col, "geometry").append(geom)
    dst = HERE / f"ronin_{stack}_collision.urdf"
    ET.indent(tree, "  ")
    dst.write_text('<?xml version="1.0"?>\n' + ET.tostring(tree.getroot(), encoding="unicode"))
    print(f"    {dst.name}: written")


if __name__ == "__main__":
    for st in (sys.argv[1:] or STACKS):
        scene = build_scene(st)
        build_mjlab(st, scene)
        build_urdf(st, scene)
