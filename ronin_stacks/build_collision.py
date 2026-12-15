"""Generate collision-ready models for every Ronin stack.

    python build_collision.py              # all four stacks
    python build_collision.py humanoid     # one stack: humanoid | biped | desk_bimanual | desk_companion

Needs mujoco, numpy, scipy and trimesh at build time (pip install trimesh). Only the generated
files are needed afterwards. The original ronin_<stack>.xml / .urdf files are not modified.

Output for each stack:
    ronin_<stack>_scene.xml      complete MuJoCo model (floor, light, actuators, keyframes) with
                                 whole-body collision -> use it for viewing and the joint tools
    mjlab/ronin_<stack>.xml      robot only (no floor, light, actuators or keyframes), as mjlab expects;
                                 actuators and the start pose live in mjlab/ronin_constants.py
    ronin_<stack>_collision.urdf the URDF with the same primitive collision shapes (a capsule becomes
                                 a cylinder plus two spheres, because URDF has no capsule)

How the collision shapes are made:
  * Visual meshes are not changed: they stay in geom group 2 with no contact.
  * Each structural mesh gets the tightest oriented box or capsule around it (min-volume OBB;
    a capsule along the OBB's long axis when it is at most 10% bigger). A loosely fitting concave part
    is split into 2-4 clusters, each with its own primitive, when that is clearly tighter.
  * Internal electronics (*_ref_*) get none, and a primitive that lies entirely inside another
    primitive of the same body is dropped.
  * Collision geoms are named *_collision and use geom group 3 (key 3 in the viewer shows them).

Collision bit masks (two geoms touch if (contype1 & conaffinity2) || (contype2 & conaffinity1)):
    floor                 contype=1 conaffinity=1
    sole_[LR]_collision   contype=1 conaffinity=1  floor + robot (tuned 70x150 mm sole boxes)
    *_collision (body)    contype=2 conaffinity=3  floor + robot (self-collision)
    foot_[LR]_collision   contype=2 conaffinity=2  robot only: the soles do the ground contact
MuJoCo already filters parent/child bodies, and bodies welded to them. Any other body pair whose
primitives overlap in one of the stack's keyframes is added as a <contact><exclude>.
"""

import copy
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
STACKS = ["humanoid", "biped", "desk_bimanual", "desk_companion"]

SKIP_MESH = ("_ref_",)
FOOT_MESH = "legs_foot_"
CAPSULE_SLACK = 1.10      # prefer a capsule if its volume is within +10% of the box
SPLIT_MIN_SIZE = 0.05     # ...and the part is larger than 5 cm
SPLIT_PENALTY = 0.15      # each extra primitive must save at least 15% volume
TOL = 1e-3

CLASSES = {
    "collision": dict(group="3", contype="2", conaffinity="3", condim="3",
                      friction="0.8 0.01 0.001", rgba="0.2 0.75 0.3 0.4"),
    "collision_foot": dict(group="3", contype="2", conaffinity="2", condim="3",
                           rgba="0.2 0.5 0.9 0.4"),
}


# ----------------------------------------------------------------------------- fitting
class Prim:
    def __init__(s, kind, R, c, size, pts):
        s.kind, s.R, s.c, s.size, s.pts = kind, R, c, np.asarray(size), pts  # R: cols = local axes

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
    """Tightest of: min-volume oriented box, capsule along its longest axis."""
    pts = np.unique(np.round(points, 7), axis=0)
    try:
        hull = trimesh.convex.convex_hull(pts).vertices
        T, ext = trimesh.bounds.oriented_bounds(hull)
    except Exception:  # degenerate (flat) point sets
        hull = pts
        c = pts.mean(0)
        _, _, Vt = np.linalg.svd(pts - c)
        T = np.eye(4); T[:3, :3] = Vt; T[:3, 3] = -Vt @ c
        q = (pts - c) @ Vt.T
        ext = q.max(0) - q.min(0)
        T[:3, 3] -= (q.max(0) + q.min(0)) / 2
    Tinv = np.linalg.inv(T)
    R, c = Tinv[:3, :3], Tinv[:3, 3]
    box = Prim("box", R, c, np.maximum(np.asarray(ext) / 2, 1e-3), hull)

    # capsule along the longest axis (MuJoCo capsules run along local z)
    a = int(np.argmax(ext))
    order = [i for i in range(3) if i != a] + [a]
    Rc = R[:, order]
    if np.linalg.det(Rc) < 0:
        Rc[:, 0] *= -1
    q = (hull - c) @ Rc
    rad = np.hypot(q[:, 0], q[:, 1])
    r = max(rad.max(), 1e-3)
    h = max(0.0, (np.abs(q[:, 2]) - np.sqrt(np.maximum(r * r - rad * rad, 0))).max())
    cap = Prim("capsule", Rc, c, (r, h), hull)
    return cap if cap.volume <= CAPSULE_SLACK * box.volume else box


def best_split(Q):
    """Best axis-aligned cut of points Q (in a fixed frame): (gain, mask) minimising child box volumes."""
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
            gain = 1 - v / parent
            if gain > best[0]:
                mask = np.zeros(n, bool); mask[o[:i]] = True
                best = (gain, mask)
    return best


def fit_mesh(V, F, max_parts=6):
    """Primitives covering the mesh: recursively cut the part where a cut clearly shrinks the
    bounding volume (concave parts), then fit each piece with its tightest box or capsule."""
    S = np.vstack([trimesh.sample.sample_surface(trimesh.Trimesh(V, F, process=False), 40000, seed=0)[0], V])
    whole = fit(S)
    if np.ptp(V, 0).max() < SPLIT_MIN_SIZE:
        return [whole]
    Rf, cf = whole.R, whole.c                       # cut in the part's own OBB frame
    leaves = [S]
    while len(leaves) < max_parts:
        cands = [(best_split((L - cf) @ Rf), i) for i, L in enumerate(leaves) if len(L) > 200]
        if not cands:
            break
        (gain, mask), i = max(cands, key=lambda c: c[0][0] * np.prod(np.ptp(leaves[c[1]], 0)))
        if gain < SPLIT_PENALTY or mask is None:
            break
        L = leaves.pop(i)
        leaves += [L[mask], L[~mask]]
    parts = [fit(L) for L in leaves]
    # keep the split only if the fitted primitives really are tighter overall
    if sum(p.volume for p in parts) * (1 + 0.05 * (len(parts) - 1)) >= whole.volume:
        return [whole]
    return parts


# ----------------------------------------------------------------------------- model edit
def fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def prim_element(p, name, cls):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, p.R.flatten())
    size = p.size if p.kind == "box" else p.size if p.size[1] > 0 else p.size[:1]
    if p.kind == "capsule" and p.size[1] <= 0:
        return ET.Element("geom", {"name": name, "class": cls, "type": "sphere",
                                   "size": fmt([p.size[0]]), "pos": fmt(p.c)})
    return ET.Element("geom", {"name": name, "class": cls, "type": p.kind, "size": fmt(size),
                               "pos": fmt(p.c), "quat": fmt(q)})


def collision_prims(m):
    """{body name: [(geom name, cls, Prim), ...]} fitted from the compiled visual meshes."""
    out = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = m.geom_dataid[g]
        mesh = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, mid)
        if any(s in mesh for s in SKIP_MESH):
            continue
        va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        R = np.zeros(9); mujoco.mju_quat2Mat(R, m.geom_quat[g]); R = R.reshape(3, 3)
        V = m.mesh_vert[va:va + vn] @ R.T + m.geom_pos[g]
        F = m.mesh_face[fa:fa + fn]
        body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
        gname = m.geom(g).name
        if mesh.startswith(FOOT_MESH):
            base, cls = "foot_" + mesh[-1], "collision_foot"
        else:
            base, cls = gname, "collision"
        prims = fit_mesh(V, F)
        for i, p in enumerate(prims):
            p.src = V
            out.setdefault(body, []).append((base + (f"{i}" if len(prims) > 1 else ""), cls, p))

    # drop primitives that sit entirely inside another primitive of the same body
    for body, lst in out.items():
        keep = []
        for i, (n, c, p) in enumerate(lst):
            inside = any(j != i and q.volume >= p.volume and q.contains(p.pts).all()
                         for j, (_, _, q) in enumerate(lst))
            if not inside:
                keep.append((n, c, p))
        out[body] = keep
    return out


def build_scene(stack):
    src = HERE / f"ronin_{stack}.xml"
    m = mujoco.MjModel.from_xml_path(str(src))
    prims = collision_prims(m)

    tree = ET.parse(src)
    root = tree.getroot()
    default = root.find("default")
    for cls, attrs in CLASSES.items():
        ET.SubElement(default, "default", {"class": cls}).append(ET.Element("geom", attrs))

    n = 0
    for body in root.iter("body"):
        for name, cls, p in prims.get(body.get("name"), []):
            # insert after the body's last geom so the file stays readable
            kids = list(body)
            idx = max([i for i, k in enumerate(kids) if k.tag == "geom"], default=0) + 1
            body.insert(idx, prim_element(p, name + "_collision", cls))
            n += 1
    for g in root.iter("geom"):  # tuned sole boxes: keep, rename for mjlab regexes
        if g.get("name", "").startswith("sole_"):
            g.set("name", g.get("name") + "_collision")

    dst = HERE / f"ronin_{stack}_scene.xml"
    ET.indent(tree, "  ")
    tree.write(dst, encoding="unicode")

    # Exclude body pairs that already overlap in the FIRST keyframe (the training / default pose).
    # Overlaps in the other keyframes are only reported: excluding them would let limbs pass through
    # each other during training.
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
    for k in range(1, m2.nkey):
        extra = {p: v for p, v in overlaps(k).items() if p not in bad}
        if extra:
            kn = mujoco.mj_id2name(m2, mujoco.mjtObj.mjOBJ_KEY, k)
            print(f"  note: keyframe '{kn}' starts in contact ({len(extra)} body pairs, deepest "
                  f"{max(extra.values()) * 1000:.0f} mm): {', '.join('/'.join(p) for p in sorted(extra))}")
    if bad:
        contact = ET.Element("contact")
        root.insert(list(root).index(root.find("actuator")), contact)
        for b1, b2 in sorted(bad):
            contact.append(ET.Element("exclude", {"body1": b1, "body2": b2}))
        ET.indent(tree, "  ")
        tree.write(dst, encoding="unicode")

    kinds = {}
    for lst in prims.values():
        for _, _, p in lst:
            kinds[p.kind] = kinds.get(p.kind, 0) + 1
    print(f"{dst.name}: {n} collision primitives {kinds}, {len(bad)} excluded body pairs")
    for (b1, b2), depth in sorted(bad.items()):
        print(f"    exclude {b1:28s} {b2:28s} (overlap {depth * 1000:.1f} mm in a keyframe)")
    return dst, prims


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
    mujoco.MjModel.from_xml_path(str(dst))  # must compile on its own
    print(f"mjlab/{dst.name}: robot only, compiles")


def build_urdf(stack, prims, scene):
    src = HERE / f"ronin_{stack}.urdf"
    if not src.exists():
        return
    m = mujoco.MjModel.from_xml_path(str(scene))
    tree = ET.parse(src)
    root = tree.getroot()
    for link in root.iter("link"):
        for c in link.findall("collision"):
            link.remove(c)
        name = link.get("name")
        shapes = [(n, p) for n, _, p in prims.get(name, [])]
        # the sole boxes
        for s in ("L", "R"):
            gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"sole_{s}_collision")
            if gid >= 0 and mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[gid]) == name:
                R = np.zeros(9); mujoco.mju_quat2Mat(R, m.geom_quat[gid])
                shapes.append((f"sole_{s}", Prim("box", R.reshape(3, 3), m.geom_pos[gid].copy(),
                                                 m.geom_size[gid].copy(), None)))
        for n, p in shapes:
            rpy = Rotation.from_matrix(p.R).as_euler("xyz")
            parts = []
            if p.kind == "box":
                parts.append((p.c, ET.Element("box", size=fmt(2 * p.size))))
            else:
                r, h = p.size
                if h > 0:
                    parts.append((p.c, ET.Element("cylinder", radius=f"{r:.6g}", length=f"{2 * h:.6g}")))
                for sgn in ((-1, 1) if h > 0 else (0,)):
                    parts.append((p.c + sgn * h * p.R[:, 2], ET.Element("sphere", radius=f"{r:.6g}")))
            for i, (pos, geom) in enumerate(parts):
                col = ET.SubElement(link, "collision", name=f"{n}_collision" + (f"_{i}" if len(parts) > 1 else ""))
                ET.SubElement(col, "origin", xyz=fmt(pos), rpy=fmt(rpy))
                ET.SubElement(col, "geometry").append(geom)
    dst = HERE / f"ronin_{stack}_collision.urdf"
    ET.indent(tree, "  ")
    dst.write_text('<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode"))
    mujoco.MjModel.from_xml_path(str(dst))  # sanity: MuJoCo can import it
    print(f"{dst.name}: primitive collisions, MuJoCo import OK")


if __name__ == "__main__":
    for st in (sys.argv[1:] or STACKS):
        scene, prims = build_scene(st)
        build_mjlab(st, scene)
        build_urdf(st, prims, scene)
