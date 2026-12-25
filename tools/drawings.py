"""2D drawings of every printed part and of the three robots, made from the STL files.

    python tools/drawings.py              # docs/drawings: PDF sets, one DXF per part (1:1, mm), preview.png
    python tools/drawings.py thigh_r      # one part only
Needs: numpy, numba, pillow, trimesh, scipy, networkx, reportlab, ezdxf, mujoco
"""
import sys
from collections import defaultdict
from pathlib import Path

import ezdxf
import mujoco
import numba
import numpy as np
import trimesh
from PIL import Image, ImageDraw
from reportlab.lib.pagesizes import A3, landscape
from reportlab.pdfgen import canvas

sys.path.insert(0, str(Path(__file__).parent))
from parts import NUMBER, PRINTED, SETS  # noqa: E402

V = "v0.12.3"
ROOT = Path(__file__).resolve().parent.parent
DIR = ROOT / "ronin_stacks" / V
OUT = ROOT / "docs" / "drawings"
MM = 72 / 25.4
W, H = 420.0, 297.0
# view: right and up direction on the paper. The viewer looks along -(right x up)
VIEWS = {"front": ((1, 0, 0), (0, 0, 1)), "from the left": ((0, -1, 0), (0, 0, 1)), "from the right": ((0, 1, 0), (0, 0, 1)),
         "top": ((1, 0, 0), (0, 1, 0)), "bottom": ((1, 0, 0), (0, -1, 0))}
ISO = (np.array([1, 1, 0]) / 2 ** 0.5, np.array([-1, 1, 2]) / 6 ** 0.5)
SCALES = [(k, f"{k:g}:1") for k in (10, 8, 6, 5, 4, 3, 2.5, 2, 1.5, 1.25, 1)] + [(1 / k, f"1:{k:g}") for k in (1.25, 1.5, 1.75, 2, 2.5, 3, 3.5, 4, 5, 6, 8, 10)]
GAP, LABEL, EDGE = 17.0, 6.0, 14.0       # mm between views (room for a dimension), for the view name, and from the sheet's edge


@numba.njit(cache=True)
def fill(z, T, org, px):
    """Depth map: the surface nearest to the viewer at every pixel."""
    for f in range(len(T)):
        x, y = (T[f, :, 0] - org[0]) / px, (T[f, :, 1] - org[1]) / px
        den = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
        if abs(den) < 1e-9:
            continue
        for i in range(int(x.min()), int(x.max()) + 2):
            for j in range(int(y.min()), int(y.max()) + 2):
                a = ((y[1] - y[2]) * (i + 0.5 - x[2]) + (x[2] - x[1]) * (j + 0.5 - y[2])) / den
                b = ((y[2] - y[0]) * (i + 0.5 - x[2]) + (x[0] - x[2]) * (j + 0.5 - y[2])) / den
                if a >= -1e-6 and b >= -1e-6 and a + b <= 1 + 1e-6 and i < z.shape[0] and j < z.shape[1]:
                    h = a * T[f, 0, 2] + b * T[f, 1, 2] + (1 - a - b) * T[f, 2, 2]
                    if h > z[i, j]:
                        z[i, j] = h


def load(path):
    m = trimesh.load(path, process=False)
    m.vertices *= 1000
    m.merge_vertices(merge_tex=True, merge_norm=True, digits_vertex=3)
    m.update_faces(m.nondegenerate_faces())
    return m


class View:
    """Lines of a mesh that can be seen from one side, as segments in mm on the paper."""

    def __init__(self, mesh, right, up, crease=22, step=0.35):
        r, u = np.array(right, float), np.array(up, float)
        n = np.cross(r, u)                       # towards the viewer
        P = mesh.vertices @ np.stack([r, u, n], 1)
        self.lo, self.hi = P[:, :2].min(0), P[:, :2].max(0)
        N = mesh.face_normals @ n
        px = max(np.ptp(P[:, 0]), np.ptp(P[:, 1])) / 1600
        depth, org = self.zbuffer(P, mesh.faces[N > 1e-3], px)
        self.depth, self.org, self.px = depth, org, px
        E, F = mesh.face_adjacency_edges, mesh.face_adjacency
        front = N > 1e-3
        sharp = mesh.face_adjacency_angles > np.radians(crease)
        outline = front[F[:, 0]] != front[F[:, 1]]
        keep = (sharp & (front[F[:, 0]] | front[F[:, 1]])) | outline
        # edges with one or with more than two faces
        ed, cnt = np.unique(mesh.edges_sorted, axis=0, return_counts=True)
        E = np.vstack([E[keep], ed[cnt == 1]])
        A, B = P[E[:, 0]], P[E[:, 1]]
        L = np.linalg.norm(A[:, :2] - B[:, :2], axis=1)
        A, B, L = A[L > px], B[L > px], L[L > px]
        self.lines = []
        k = np.maximum(3, np.ceil(L / max(step, 2 * px)).astype(int) + 1)
        idx = np.repeat(np.arange(len(L)), k)
        t = np.concatenate([(np.arange(i) + 0.5) / i for i in k]) if len(k) else np.zeros(0)
        Q = A[idx] + (B - A)[idx] * t[:, None]
        # visible when nothing lies clearly in front at this pixel or at one of its neighbours
        c = ((Q[:, :2] - org) / px).astype(int)
        tol = 0.12 + 2.5 * px
        seen = np.zeros(len(Q), bool)
        for dx, dy in ((0, 0), (2, 0), (-2, 0), (0, 2), (0, -2)):
            i, j = np.clip(c[:, 0] + dx, 0, depth.shape[0] - 1), np.clip(c[:, 1] + dy, 0, depth.shape[1] - 1)
            seen |= depth[i, j] <= Q[:, 2] + tol
        s = 0
        for a, b, m in zip(A, B, k):
            v = seen[s:s + m]
            s += m
            if v.all():
                self.lines.append((a[:2], b[:2]))
                continue
            d = np.diff(np.r_[0, v.astype(int), 0])
            for p, q in zip(np.where(d == 1)[0], np.where(d == -1)[0]):
                self.lines.append((a[:2] + (b - a)[:2] * p / m, a[:2] + (b - a)[:2] * q / m))

    def zbuffer(self, P, faces, px):
        org = P[:, :2].min(0) - 3 * px
        size = np.ceil((P[:, :2].max(0) + 3 * px - org) / px).astype(int) + 1
        z = np.full((size[0], size[1]), -1e9)
        fill(z, P[faces], org, px)
        return z, org

    def shows(self, p, right, up):
        """Is point p on a surface that can be seen in this view?"""
        q = p @ np.stack([right, up, np.cross(right, up)], 1)
        c = ((q[:2] - self.org) / self.px).astype(int)
        i, j = np.clip(c, 0, np.array(self.depth.shape) - 1)
        return self.depth[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2].min() <= q[2] + 0.4


def holes(mesh):
    """Round holes: closed circular edges with the material outside. Returns centre, axis, diameter."""
    sharp = mesh.face_adjacency_angles > np.radians(35)
    E, F = mesh.face_adjacency_edges[sharp], mesh.face_adjacency[sharp]
    nb, wall = defaultdict(list), {}
    for (a, b), f in zip(E, F):
        nb[a].append(b), nb[b].append(a)
        wall[(min(a, b), max(a, b))] = f
    out, used = [], set()
    for s in list(nb):
        if s in used or len(nb[s]) != 2:
            continue
        loop, prev, cur = [s], None, s
        while len(loop) < 400:
            nxt = [x for x in nb[cur] if x != prev]
            if len(nb[cur]) != 2 or not nxt or nxt[0] == s:
                break
            prev, cur = cur, nxt[0]
            loop.append(cur)
        used.update(loop)
        if len(loop) < 10 or s not in nb[cur]:
            continue
        p = mesh.vertices[loop]
        c = (p.max(0) + p.min(0)) / 2
        _, sv, vt = np.linalg.svd(p - p.mean(0))
        ax = vt[2]
        i = np.argmax(np.abs(ax))
        if abs(ax[i]) < 0.999 or np.abs((p - c) @ ax).max() > 0.03:
            continue
        r = np.linalg.norm(p - c, axis=1)
        if np.ptp(r) > 0.04 * r.mean() + 0.02:
            continue
        # wall of a hole faces the centre
        a, b = loop[0], loop[1]
        f = wall[(min(a, b), max(a, b))]
        mid = (mesh.vertices[a] + mesh.vertices[b]) / 2
        inward = (c - mid) / np.linalg.norm(c - mid)
        best = max(mesh.face_normals[f] @ inward, key=abs)
        if best < 0.7:
            continue
        out.append((c, i, 2 * r.max()))
    return out


def largest_free(used, need=(0, 0), grid=4.0):
    """Largest empty rectangle inside the frame that does not touch the used ones, at least need (width, height)."""
    nx, ny = int((W - 24) / grid), int((H - 24) / grid)
    full = np.zeros((nx, ny), bool)
    for x0, y0, x1, y1 in used:
        i0, i1 = int(np.floor((x0 - 12) / grid)), int(np.ceil((x1 - 12) / grid))
        j0, j1 = int(np.floor((y0 - 12) / grid)), int(np.ceil((y1 - 12) / grid))
        full[max(i0, 0):max(i1, 0), max(j0, 0):max(j1, 0)] = True
    best, area = None, 0
    up = np.zeros(nx, int)
    for j in range(ny):
        up = np.where(full[:, j], 0, up + 1)
        for i in range(nx):
            low = 10 ** 6
            for k in range(i, nx):
                low = min(low, up[k])
                if low == 0:
                    break
                a, b = (k - i + 1) * grid, low * grid
                if a >= need[0] and b >= need[1] and a * b > area:
                    area, best = a * b, (12 + i * grid, 12 + (j - low + 1) * grid, 12 + (k + 1) * grid, 12 + (j + 1) * grid)
    return best


TITLE = (W - 10 - 150, 10, W - 10, 53)


def arrange(size, table, layouts):
    """Largest scale at which all views, the table and a 3D view fit on the sheet. Returns scale, view corners, free areas."""
    for s, label in SCALES:
        for views in layouts(*(x * s for x in size)):
            box = [(x, y, x + a, y + b) for x, y, a, b in views.values()]
            x1, y1 = max(b[2] for b in box), max(b[3] for b in box)
            if x1 > W - EDGE or y1 + LABEL > H - EDGE:
                continue
            used = [(b[0] - 13, b[1] - 11, b[2] + 4, b[3] + LABEL + 1) for b in box]
            if any(u[0] < TITLE[2] and u[2] > TITLE[0] and u[1] < TITLE[3] for u in used):
                continue
            used.append(TITLE)
            t = None
            if table[1]:
                t = largest_free(used, table)
                if not t:
                    continue
                t = (t[2] - table[0], t[3] - table[1], t[2], t[3])       # table in the upper right of its free area
                used.append((t[0] - 3, t[1], t[2], t[3]))
            iso = largest_free(used, (58, 46))
            if iso:
                return s, label, {k: v[:2] for k, v in views.items()}, t, iso
    raise ValueError("does not fit")


def part_layouts(w, d, h):
    x, y, g = EDGE + 12, EDGE + 10, GAP
    a = LABEL + GAP - 5
    # top view below the front view, bottom view beside it
    f = (x + d + g, y + d + a)
    low = {"front": (*f, w, h), "from the right": (x, f[1], d, h), "from the left": (f[0] + w + g, f[1], d, h), "top": (f[0], y, w, d),
           "bottom": (f[0] + w + g, y, w, d)}
    yield low
    yield {**low, "bottom": (f[0] + w + 2 * g + d, f[1], w, d)}
    # the usual cross
    f = (x + d + g, y + d + a)
    yield {"front": (*f, w, h), "from the right": (x, f[1], d, h), "from the left": (f[0] + w + g, f[1], d, h), "top": (f[0], y, w, d),
           "bottom": (f[0], f[1] + h + a, w, d)}
    # tall parts: everything in one row
    q = x + d + g
    yield {"front": (q, y, w, h), "from the right": (x, y, d, h), "from the left": (q + w + g, y, d, h),
           "top": (q + w + d + 2 * g, y + max(0, h - d), w, d), "bottom": (q + w + d + 2 * g, y + max(0, h - 2 * d - a), w, d)} if h >= 2 * d + a else low


def robot_layouts(w, d, h):
    x, y, a = EDGE + 26, EDGE + 10, LABEL + GAP - 5
    yield {"front": (x, y + d + a, w, h), "from the left": (x + w + GAP + 8, y + d + a, d, h), "top": (x, y, w, d)}
    yield {"front": (x, y, w, h), "from the left": (x + w + GAP + 8, y, d, h), "top": (x + w + d + 2 * GAP + 16, y + h - d, w, d)}
    yield {"front": (x, y, w, h), "from the left": (x + w + GAP + 8, y, d, h)}


class Sheet:
    def __init__(self, c, title, info, no, scale):
        self.c = c
        c.setLineCap(1)
        c.setLineWidth(0.7 * MM)
        c.rect(10 * MM, 10 * MM, (W - 20) * MM, (H - 20) * MM)
        x, y, w, h = W - 10 - 150, 10, 150, 42
        c.setLineWidth(0.35 * MM)
        c.rect(x * MM, y * MM, w * MM, h * MM)
        for k in (10, 20, 30):
            c.line(x * MM, (y + k) * MM, (x + w) * MM, (y + k) * MM)
        c.line((x + 75) * MM, y * MM, (x + 75) * MM, (y + 30) * MM)
        self.text(x + 3, y + 33.5, title, 13, True)
        self.text(x + 3, y + 23, info[0], 8), self.text(x + 78, y + 23, info[1], 8)
        self.text(x + 3, y + 13, info[2], 8), self.text(x + 78, y + 13, f"Scale {scale}    Unit mm    First angle    A3", 8)
        self.text(x + 3, y + 3, f"RONIN {V}    2026-12-25", 8), self.text(x + 78, y + 3, no, 8)
        self.text(12, 12, "(c) 2026 Shubham Pradip Tangadpalliwar. All rights reserved. Made from the STL file: check fits on a test print. No tolerances are set.", 6)
        # first-angle symbol
        cx, cy = x + w - 16, y + 35.8
        c.circle(cx * MM, cy * MM, 3 * MM), c.circle(cx * MM, cy * MM, 1.6 * MM)
        p = c.beginPath()
        p.moveTo((cx + 5) * MM, (cy + 1.6) * MM), p.lineTo((cx + 12) * MM, (cy + 3) * MM), p.lineTo((cx + 12) * MM, (cy - 3) * MM), p.lineTo((cx + 5) * MM, (cy - 1.6) * MM), p.close()
        c.drawPath(p)

    def text(self, x, y, s, size=8, bold=False, mid=False, rot=0):
        c = self.c
        c.saveState()
        c.translate(x * MM, y * MM), c.rotate(rot)
        c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
        (c.drawCentredString if mid else c.drawString)(0, 0, s)
        c.restoreState()

    def lines(self, v, at, s, width=0.25):
        c = self.c
        c.setLineWidth(width * MM)
        p = c.beginPath()
        for a, b in v.lines:
            p.moveTo((at[0] + a[0] * s) * MM, (at[1] + a[1] * s) * MM), p.lineTo((at[0] + b[0] * s) * MM, (at[1] + b[1] * s) * MM)
        c.drawPath(p)

    def dim(self, a, b, off, value, vertical=False):
        """Dimension between two paper points on a line at distance off below (or left of) them."""
        c = self.c
        c.setLineWidth(0.13 * MM), c.setFillGray(0)
        L = lambda x1, y1, x2, y2: c.line(x1 * MM, y1 * MM, x2 * MM, y2 * MM)

        def arrow(x, y, dx, dy):
            p = c.beginPath()
            p.moveTo(x * MM, y * MM)
            for q in (0.45, -0.45):
                p.lineTo((x + dx * 2.4 + dy * q) * MM, (y + dy * 2.4 + dx * q) * MM)
            p.close()
            c.drawPath(p, stroke=0, fill=1)
        if vertical:
            x = min(a[0], b[0]) - off
            L(a[0] - 1, a[1], x - 1.5, a[1]), L(b[0] - 1, b[1], x - 1.5, b[1]), L(x, a[1], x, b[1])
            arrow(x, a[1], 0, 1), arrow(x, b[1], 0, -1)
            self.text(x - 1, (a[1] + b[1]) / 2, value, 8, mid=True, rot=90)
        else:
            y = min(a[1], b[1]) - off
            L(a[0], a[1] - 1, a[0], y - 1.5), L(b[0], b[1] - 1, b[0], y - 1.5), L(a[0], y, b[0], y)
            arrow(a[0], y, 1, 0), arrow(b[0], y, -1, 0)
            self.text((a[0] + b[0]) / 2, y + 1, value, 8, mid=True)


def num(x):
    return f"{x:.1f}".rstrip("0").rstrip(".")


def fit(sh, view, box, width=0.18, most=99):
    """Draws a view as large as it goes in a box."""
    size = view.hi - view.lo
    k = min((box[2] - box[0] - 6) / size[0], (box[3] - box[1] - 6) / size[1], most)
    c = ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
    sh.lines(view, (c[0] - (view.lo + view.hi)[0] / 2 * k, c[1] - (view.lo + view.hi)[1] / 2 * k), k, width)


def thumbnail(view, path, px=220):
    im = Image.new("L", (px * 3, px * 3), 255)
    d = ImageDraw.Draw(im)
    k = (px * 3 - 30) / max(view.hi - view.lo)
    o = np.array([px * 1.5, px * 1.5]) - (view.lo + view.hi) / 2 * k
    for a, b in view.lines:
        p, q = o + a * k, o + b * k
        d.line([p[0], 3 * px - p[1], q[0], 3 * px - q[1]], fill=0, width=5)
    path.parent.mkdir(parents=True, exist_ok=True)
    im.resize((px, px), Image.LANCZOS).quantize(16).save(path, optimize=True)


def part_sheet(c, mesh_name, no, dxf=True):
    name, group, mat, walls, fill, alt = PRINTED[mesh_name]
    m = load(DIR / "meshes" / f"{mesh_name}.stl")
    m.vertices -= m.bounds[0]
    w, d, h = m.extents
    # holes: letter for each diameter, table with positions
    H_ = holes(m)
    groups = defaultdict(list)
    for p, ax, dia in H_:
        if 1.5 <= dia <= 80:
            groups[round(dia * 10) / 10].append((p, ax))
    table, k = [], 0
    face = {0: ("from the left", "from the right"), 1: ("front",), 2: ("top", "bottom")}
    for dia in sorted(groups):
        seen = []
        for p, ax in groups[dia]:
            q = np.delete(p, ax)
            if not any(a == ax and np.abs(q - r).max() < 0.15 for a, r, _ in seen):
                seen.append((ax, q, p))
        letter = "ABCDEFGHJKLMNPQRSTUVWXYZ"[k] if k < 24 else "Z" + str(k)
        k += 1
        table.append((letter, dia, seen))
    rows = []
    for letter, dia, seen in table:
        for ax in (0, 1, 2):
            pts = sorted((q for a, q, _ in seen if a == ax), key=lambda q: (round(q[1]), q[0]))
            txt = [f"{num(q[0])}, {num(q[1])}" for q in pts]
            for i in range(0, len(txt), 4):
                rows.append(((letter, num(dia), str(len(pts)), "xyz"[ax]) if i == 0 else ("",) * 4) + ("; ".join(txt[i:i + 4]),))
    size = (112, 14 + 3.6 * len(rows)) if rows else (0, 0)
    s, label, org, tbox, ibox = arrange((w, d, h), size, part_layouts)
    has_left = mesh_name.endswith("_r") or mesh_name.startswith("armr_") or group.endswith("hand")
    setting = f"{walls} walls, {fill} % infill" if walls else "print setting not fixed"
    sh = Sheet(c, name, (f"File {mesh_name}.stl", f"{mat}, {setting}", "Left part: mirror image" if has_left else f"Group: {group}"), no, label)
    v = {k: View(m, *a) for k, a in VIEWS.items()}
    corner = org
    # a view's own zero can lie at its right or upper edge, so move each view into its box
    org = {k: (corner[k][0] - v[k].lo[0] * s, corner[k][1] - v[k].lo[1] * s) for k in v}
    for k, o in org.items():
        sh.lines(v[k], o, s)
        sh.text(corner[k][0] + (v[k].hi - v[k].lo)[0] / 2 * s, corner[k][1] + (v[k].hi - v[k].lo)[1] * s + 2.4, k, 8, mid=True)
    o = corner["front"]
    sh.dim(o, (o[0] + w * s, o[1]), 7, num(w))
    sh.dim(o, (o[0], o[1] + h * s), 7, num(h), True)
    o = corner["top"]
    sh.dim(o, (o[0], o[1] + d * s), 7, num(d), True)
    for letter, dia, seen in table:
        for ax, q, p in seen:
            for vw in face[ax]:
                R, U = (np.array(z, float) for z in VIEWS[vw])
                rims = [e for e, a_, d_ in H_ if a_ == ax and abs(d_ - dia) < 0.06 and np.abs(np.delete(e, ax) - q).max() < 0.15]
                if not any(v[vw].shows(e + (R * np.cos(t) + U * np.sin(t)) * dia * 0.3, R, U) for e in rims for t in (0.4, 2.0, 3.6, 5.2)):
                    continue
                x, y, rad = org[vw][0] + p @ R * s, org[vw][1] + p @ U * s, dia / 2 * s
                c.setStrokeColorRGB(0.1, 0.35, 0.75), c.setFillColorRGB(0.1, 0.35, 0.75), c.setLineWidth(0.1 * MM)
                c.line((x - rad - 1) * MM, y * MM, (x + rad + 1) * MM, y * MM), c.line(x * MM, (y - rad - 1) * MM, x * MM, (y + rad + 1) * MM)
                sh.text(x + rad * 0.72 + 0.4, y + rad * 0.72 + 0.4, letter, 6.5)
                c.setStrokeGray(0), c.setFillGray(0)
    iso = View(m, *ISO)
    fit(sh, iso, ibox)
    thumbnail(iso, ROOT / "docs" / "bom" / "img" / f"{mesh_name}.png")
    if rows:
        tx, ty = tbox[0], tbox[3] - 4
        sh.text(tx, ty, "Round holes, positions from the lower left front corner", 8, True)
        ty -= 5
        for t, x in (("", 0), ("Dia.", 6), ("Qty", 18), ("Along", 27), ("Positions (x, y, z without the hole axis)", 38)):
            sh.text(tx + x, ty, t, 7)
        ty -= 1.2
        c.setLineWidth(0.13 * MM), c.line(tx * MM, ty * MM, tbox[2] * MM, ty * MM)
        ty -= 3.6
        for r in rows:
            for x, t in zip((0, 6, 18, 27, 38), r):
                sh.text(tx + x, ty, t, 7)
            ty -= 3.6
    c.showPage()
    if dxf:
        doc = ezdxf.new("R2010", units=4)
        doc.layers.add("PART", color=7), doc.layers.add("HOLES", color=5), doc.layers.add("TEXT", color=8)
        ms = doc.modelspace()
        pos = {"front": (0, 0), "from the left": (w + d + 20, 0), "from the right": (-d - 20, 0), "top": (0, -d - 20), "bottom": (0, h + 20 + d)}
        for kx, o in pos.items():
            for a, b in v[kx].lines:
                ms.add_line(np.round(np.add(o, a), 2), np.round(np.add(o, b), 2), dxfattribs={"layer": "PART"})
            ms.add_text(kx, height=3, dxfattribs={"layer": "TEXT"}).set_placement((o[0] + v[kx].lo[0], o[1] + v[kx].hi[1] + 3))
        for letter, dia, seen in table:
            for ax, q, p in seen:
                r, u = VIEWS[face[ax][0]]
                o = pos[face[ax][0]]
                ms.add_circle((o[0] + p @ np.array(r), o[1] + p @ np.array(u)), dia / 2, dxfattribs={"layer": "HOLES"})
        (OUT / "dxf").mkdir(parents=True, exist_ok=True)
        doc.saveas(OUT / "dxf" / f"{mesh_name}.dxf")
    return len(H_)


def robot_mesh(name):
    m = mujoco.MjModel.from_xml_path(str(DIR / f"ronin_{name}_scene.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    parts = []
    for g in range(m.ngeom):
        if m.geom_type[g] == 7 and m.geom_group[g] < 3:
            k = m.geom_dataid[g]
            a, n, f, q = m.mesh_vertadr[k], m.mesh_vertnum[k], m.mesh_faceadr[k], m.mesh_facenum[k]
            P = m.mesh_vert[a:a + n] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
            t = trimesh.Trimesh(P * 1000, m.mesh_face[f:f + q], process=False)
            t.merge_vertices(digits_vertex=3)
            t.update_faces(t.nondegenerate_faces())
            parts.append(t)
    axes = [(m.joint(j).name, d.xanchor[j] * 1000, np.degrees(m.jnt_range[j])) for j in range(m.njnt) if m.jnt_type[j] == 3]
    return trimesh.util.concatenate(parts), axes, m.body_mass.sum()


def robot_sheet(c, file, title, no, joints):
    mesh, axes, mass = robot_mesh(file)
    lo = mesh.bounds[0].copy()
    lo[2] = 0
    mesh.vertices -= lo
    w, d, h = mesh.extents
    shown = [(n, p, r) for n, p, r in axes if not (n.startswith("right_") or n.endswith("_r") or "jaw" in n or "ada" in n or r[1] - r[0] < 1)]
    s, label, org, tbox, ibox = arrange((w, d, h), (96, 16 + 5 * len(shown)), robot_layouts)
    sh = Sheet(c, title, (f"File ronin_{file}_scene.xml", f"Mass {mass:.2f} kg (estimate)", "General arrangement"), no, label)
    corner = org
    for k, o in corner.items():
        v = View(mesh, *VIEWS[k], crease=35)
        sh.lines(v, (o[0] - v.lo[0] * s, o[1] - v.lo[1] * s), s, 0.13)
        sh.text(o[0] + (v.hi - v.lo)[0] / 2 * s, o[1] + (v.hi - v.lo)[1] * s + 2.5, k, 8, mid=True)
    o = org["front"]
    sh.dim(o, (o[0] + w * s, o[1]), 7, num(w)), sh.dim(o, (o[0], o[1] + h * s), 24, num(h), True)
    o2 = org["from the left"]
    sh.dim(o2, (o2[0] + d * s, o2[1]), 7, num(d))
    fit(sh, View(mesh, *ISO, crease=35), ibox, 0.13)
    # joint heights on the left of the front view
    last = None
    for label_, key in joints:
        z = next((p[2] for n, p, _ in axes if key in n), None)
        if z is None:
            continue
        if last is not None and abs(z - last) * s < 3:
            continue
        last = z
        y = o[1] + z * s
        c.setLineWidth(0.1 * MM), c.setDash(4, 2), c.line((o[0] - 3) * MM, y * MM, (o[0] + w * s + 3) * MM, y * MM), c.setDash()
        sh.text(o[0] - 20, y - 0.8, f"{label_} {z:.0f}", 6.5)
    tx, ty = tbox[0], tbox[3] - 5
    sh.text(tx, ty, "Joints", 9, True)
    ty -= 6
    for x, t in ((0, "Joint"), (44, "Range (deg)"), (74, "Height (mm)")):
        sh.text(tx + x, ty, t, 8)
    ty -= 1.5
    c.line(tx * MM, ty * MM, tbox[2] * MM, ty * MM)
    for n, p, r in shown:
        ty -= 5
        for x, t in ((0, n.replace("left_", "").replace("_", " ")), (44, f"{r[0]:.0f} to {r[1]:.0f}"), (74, f"{p[2]:.0f}")):
            sh.text(tx + x, ty, t, 8)
    c.showPage()


def main():
    only = sys.argv[1:]
    OUT.mkdir(parents=True, exist_ok=True)
    if only:
        c = canvas.Canvas(str(OUT / "test.pdf"), pagesize=landscape(A3))
        for o in only:
            print(o, part_sheet(c, o, "test", False), "holes")
        c.save()
        return
    n = 0
    for file, groups in SETS:
        c = canvas.Canvas(str(OUT / f"ronin_{V}_{file}.pdf"), pagesize=landscape(A3), pageCompression=1)
        c.setTitle(f"Ronin {V} drawings: {file[2:].replace('_', ' ')}"), c.setAuthor("Shubham Pradip Tangadpalliwar")
        if groups is None:
            J = [("neck", "neck_tilt"), ("shoulder", "shoulder_lift"), ("hip roll", "hip_roll"), ("hip pitch", "hip_pitch"), ("knee", "knee"), ("ankle", "ankle_pitch")]
            for f, t in ((f"humanoid_{V}_jaw", "Humanoid, jaw hands"), (f"humanoid_{V}_three_finger", "Humanoid, three-finger hands"),
                         (f"desk_bimanual_{V}_jaw", "Desk bimanual, jaw hands"), (f"desk_companion_{V}", "Desk companion"),
                         (f"biped_{V}", "Biped, legs only")):
                n += 1
                robot_sheet(c, f, t, f"Drawing RN-012-{n:02d}", J)
        else:
            for k, p in PRINTED.items():
                if p[1] in groups:
                    print(f"RN-012-{NUMBER[k]:02d}", k, part_sheet(c, k, f"Drawing RN-012-{NUMBER[k]:02d}"), "holes", flush=True)
        c.save()


if __name__ == "__main__":
    main()
