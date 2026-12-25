"""Lays every cable of the humanoid through the robot file and makes the 3D view and the cable list.

    pip install mujoco numpy scipy scikit-image trimesh fast-simplification
    python tools/wiring_3d.py      # docs/wiring_3d.html (open it in a browser) and docs/wiring_v0.12.3_cables.csv

Wall supply, Jetson in the chest, standing pose. Arms: SO-101 chain, one thin 3-pin cable from servo to servo with 12 V in it.
Legs: the chain carries only signal and ground between the servo groups, a thicker 12 V cable feeds each group.
Boards, plugs and wire diameters are assumed sizes. Cables are not checked while joints move.
"""
import base64
import csv
import itertools
import json
from pathlib import Path

import fast_simplification
import mujoco
import numpy as np
import trimesh
from scipy.ndimage import distance_transform_edt, gaussian_filter, map_coordinates
from skimage.graph import MCP_Geometric

V = "v0.12.3"
ROOT = Path(__file__).resolve().parent.parent
STACK = ROOT / "ronin_stacks" / V
MM = 2.0                                             # size of one search cell
LO, HI = np.array([-190., -380, -6]), np.array([190., 100, 850])
SIZE = ((HI - LO) / MM).astype(int)
NOT_USED = ("battery", "converter", "chest_hatch", "arm_adapter", "bus_imu")      # wall supply: no battery, other rear door
SOLID = ("computer", "fuse", "servo", "reg_5v", "esp32")
WAIST = np.array([0, -11, 472.6])                    # seat of the chest in the robot file


def cell(p):
    return np.clip(((np.array(p) - LO) / MM).astype(int), 0, SIZE - 1)


class Robot:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(str(STACK / f"ronin_humanoid_{V}_jaw_scene.xml"))
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetDataKeyframe(self.m, self.d, 0)
        mujoco.mj_forward(self.m, self.d)
        self.full = np.zeros(SIZE, bool)
        self.boxes, self.servos = {}, {}
        for g in self.meshes():
            v, f = self.mesh(g)
            name = self.m.mesh(self.m.geom_dataid[g]).name
            self.fill(v, f, any(s in name for s in SOLID))
            if "servo" in name:
                self.servos.setdefault(self.m.body(self.m.geom_bodyid[g]).name, []).append((v.min(0) + v.max(0)) / 2)
        door = trimesh.load(STACK / "options" / "chest_hatch_wall.stl")
        self.door = door.vertices * (1000 if door.extents.max() < 2 else 1), door.faces
        self.fill(self.door[0] + WAIST, self.door[1])

    def meshes(self):
        m = self.m
        return [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                and not any(o in m.mesh(m.geom_dataid[g]).name for o in NOT_USED)]

    def mesh(self, g, placed=True):
        m, k = self.m, self.m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]] * 1000.0
        f = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
        return (v @ self.d.geom_xmat[g].reshape(3, 3).T + self.d.geom_xpos[g] * 1000 if placed else v), f

    def fill(self, v, f, solid=False):
        t = trimesh.Trimesh(v, f, process=False)
        p = trimesh.sample.sample_surface(t, int(min(3e6, max(3000, t.area / MM ** 2 * 9))), seed=0)[0]
        i = np.floor((p - LO) / MM).astype(int)
        i = i[((i >= 0) & (i < SIZE)).all(1)]
        self.full[tuple(i.T)] = True
        if solid:
            self.block(v.min(0) + 1, v.max(0) - 1)

    def block(self, lo, hi):
        a, b = np.maximum(np.floor((lo - LO) / MM).astype(int), 0), np.ceil((hi - LO) / MM).astype(int)
        self.full[a[0]:b[0], a[1]:b[1], a[2]:b[2]] = True

    def box(self, name, centre, size):
        c, s = np.array(centre, float), np.array(size, float)
        self.boxes[name] = c.tolist(), s.tolist()
        self.block(c - s / 2, c + s / 2)

    def place(self, name, size, lo, hi, want, turn=True):
        """Puts a board into the free spot closest to the wanted one."""
        c = np.pad(self.full.astype(np.int32).cumsum(0).cumsum(1).cumsum(2), ((1, 0),) * 3)
        best = None
        for q in sorted(set(itertools.permutations(size))) if turn else [size]:
            s = np.ceil(np.array(q) / MM).astype(int)
            a, b = np.ceil((np.array(lo) - LO) / MM).astype(int), np.floor((np.array(hi) - LO) / MM).astype(int) - s
            if (b < a).any():
                continue
            i = np.stack(np.meshgrid(*[np.arange(a[k], b[k] + 1) for k in range(3)], indexing="ij"), -1).reshape(-1, 3)
            n = sum((-1) ** (3 - x - y - z) * c[i[:, 0] + x * s[0], i[:, 1] + y * s[1], i[:, 2] + z * s[2]]
                    for x, y, z in itertools.product((0, 1), repeat=3))
            i = i[n == 0]
            if len(i):
                p = (i + s / 2) * MM + LO
                far = ((p - want) ** 2).sum(1)
                k = far.argmin()
                if best is None or far[k] < best[0]:
                    best = far[k], p[k], q
        if best is None:
            raise SystemExit(f"No free place for the {name}")
        self.box(name, best[1], best[2])


class Router:
    """Shortest way through free cells that keeps the cable's own width clear of every part."""
    def __init__(self, full):
        self.full = full
        self.gap = distance_transform_edt(~full) * MM
        self.away = np.gradient(gaussian_filter(self.gap, 1.0))
        self.used = np.zeros(SIZE, bool)
        self.cables = []

    def at(self, p, field):
        return map_coordinates(field, ((p - LO) / MM - 0.5).T, order=1)

    def leg(self, a, b, cost):
        ia, ib = cell(a), cell(b)
        lo, hi = np.maximum(np.minimum(ia, ib) - 22, 0), np.minimum(np.maximum(ia, ib) + 23, SIZE)
        g = MCP_Geometric(cost[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]], fully_connected=True)
        g.find_costs([tuple(ia - lo)], [tuple(ib - lo)])
        return (np.array(g.traceback(tuple(ib - lo))) + lo + 0.5) * MM + LO

    def add(self, name, kind, dia, via, start, end, wire):
        cost = np.where(self.full, 60.0, np.where(self.gap < dia / 2 + 1.5, 14.0, 1.0))
        cost += np.clip(self.gap - 14, 0, 40) * 0.12 + self.used * 3.0
        p = [np.array(via[0], float)[None]] + [self.leg(a, b, cost)[1:] for a, b in zip(via[:-1], via[1:])]
        p = np.vstack(p)
        p[-1] = via[-1]
        self.used[tuple(cell(p).T)] = True
        free = np.minimum(np.linalg.norm(p - p[0], axis=1), np.linalg.norm(p - p[-1], axis=1)) > 14
        for _ in range(60):                                    # round the corners, but push away from walls
            q = p.copy()
            q[1:-1] = (p[:-2] + 2 * p[1:-1] + p[2:]) / 4
            d = np.stack([self.at(q, x) for x in self.away], 1)
            push = np.clip(dia / 2 + 1.2 - self.at(q, self.gap), 0, 1.5) * free
            q[1:-1] += (push[:, None] * d / (np.linalg.norm(d, axis=1, keepdims=True) + 1e-6))[1:-1]
            p = q
        long = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
        keep = np.vstack([p[:-1:2] if len(p) > 12 else p[:-1], p[-1]])
        self.cables.append(dict(name=name, kind=kind, d=dia, p=keep.round(1).tolist(), f=start, t=end, wire=wire, len=round(float(long))))

    def tight(self, ends):
        """Places away from plugs and servos where the drawn cable touches a part."""
        for c in self.cables:
            p = np.array(c["p"])
            p = np.vstack([a + (b - a) * np.linspace(0, 1, 6)[:-1, None] for a, b in zip(p[:-1], p[1:])])
            ok = np.min([np.linalg.norm(p - e, axis=1) for e in [*ends, c["p"][0], c["p"][-1]]], 0) > 25
            if ok.any():
                g = self.gap[tuple(cell(p).T)] + np.where(ok, 0, 99)
                k = g.argmin()
                if g[k] < c["d"] / 2 - 0.4:
                    print(f"  tight: {c['name']}, {g[k]:.1f} mm free around its middle, needs {c['d'] / 2:.1f}, at {p[k].round().tolist()}")


def wiring(r):
    b = r.box
    b("fan L", [33, 33, 515], [40, 20, 40]), b("fan R", [-33, 33, 515], [40, 20, 40])
    b("plug legs", [6.5, 34, 519.6], [8, 18, 16]), b("plug arms", [-6.5, 34, 519.6], [8, 18, 16])
    r.place("leg board", (65, 30, 15), [-62, -50, 436], [62, 50, 468], [0, 24, 449], turn=False)
    r.place("IMU", (27, 20, 8), [-40, -60, 436], [40, 40, 468], [0, -20, 458])
    r.place("left arm board", (65, 30, 15), [-56, -12, 494], [56, 24, 547], [0, 2, 538])
    r.place("right arm board", (65, 30, 15), [-56, -12, 494], [56, 24, 547], [0, 2, 516])
    r.place("USB hub", (60, 30, 12), [-60, -55, 590], [60, 40, 622], [0, 0, 600])
    at = lambda n, x=0, y=0, z=0: np.array(r.boxes[n][0]) + [x, y, z]
    jet = lambda x: (x, 35.0, 566.0)
    w = Router(r.full)
    servos = {}
    for s, side, first in ((1, "left", 21), (-1, "right", 31)):
        k = side[0]
        one = lambda n: r.servos[f"{n}_{k}"][0]
        fixed = sorted([c for c in r.servos["pelvis"] if c[0] * s > 30], key=lambda c: c[2])
        shin = sorted(r.servos[f"shin_{k}"], key=lambda c: -c[2])
        leg = [fixed[0], one("yaw"), one("hip"), one("thigh"), *shin]
        arm = [fixed[-1], *(one(n) for n in ("shoulder", "upper_arm", "forearm", "wrist", "hand"))]
        servos[side + " leg"], servos[side + " arm"] = [c.tolist() for c in leg], [c.tolist() for c in arm]
        # ways that exist in the design: waist lock, rib hole, shoulder pod, and a clip on each limb part
        waist, rib, hip, thigh = (s * 5, -10, 476), (s * 19, 4, 457), (s * 22.5, -10, 407), (s * 23.5, -61.5, 299)
        pod, upper, fore = (s * 77, 19, 656), (s * 142.5, -28, 542.5), (s * 144.5, -135, 536.5)
        w.add(f"12 V {side} leg", "legs", 4.6, [(s * 20, -31, 524), waist, rib, hip, leg[1]], "leg fuse, 10 A", f"servo {first + 1}, hip group", "2 x 18 AWG")
        w.add(f"12 V {side} leg, hip to knee", "legs", 4.6, [leg[1], thigh, leg[3]], "hip group", f"servo {first + 3}, knee", "2 x 18 AWG")
        w.add(f"12 V {side} leg, knee to ankle", "legs", 4.6, [leg[3], leg[4]], "knee", f"servo {first + 4}, ankle group", "2 x 18 AWG")
        w.add(f"Leg chain, board to {first}", "signal", 2.6, [at("leg board", s * 28, 0, 6), leg[0]], "leg board", f"servo {first}", "3-pin, red wire left out")
        for i, via in enumerate(([rib, hip], [], [thigh], [], [])):
            inside = i in (0, 1, 4)
            w.add(f"Leg chain {first + i} to {first + i + 1}", "signal", 2.6, [leg[i], *via, leg[i + 1]], f"servo {first + i}", f"servo {first + i + 1}",
                  "3-pin servo cable" if inside else "3-pin, red wire left out")
        board = side + " arm board"
        w.add(f"12 V {side} arm board", "arms", 3.4, [(s * 12, -31, 524), at(board, s * 30)], "arm fuse, 3 A", board, "2 x 20 AWG, round plug")
        w.add(f"Arm chain, board to {side} 1", "arms", 2.6, [at(board), pod, arm[0]], board, "servo 1", "3-pin servo cable")
        for i, via in enumerate(([], [upper], [fore], [], [])):
            w.add(f"Arm chain, {side} {i + 1} to {i + 2}", "arms", 2.6, [arm[i], *via, arm[i + 1]], f"servo {i + 1}", f"servo {i + 2}", "3-pin servo cable")
    w.add("12 V in, legs", "legs", 7, [(6.5, 60, 519.6), (6.5, 24, 519.6), (14, -16, 514)], "desk supply 1, XT60 plug", "leg fuses", "2 x 12 AWG")
    w.add("12 V in, arms", "arms", 7, [(-6.5, 60, 519.6), (-6.5, 24, 519.6), (-14, -16, 514)], "desk supply 2, XT60 plug", "arm and neck fuses", "2 x 12 AWG")
    w.add("12 V in, computer", "comp", 3.6, [(-4, 60, 499), (-4, 40, 499), (-22, -20, 505)], "desk supply 2, before the emergency stop", "computer fuses", "2 x 18 AWG")
    w.add("12 V Jetson", "comp", 3.6, [(-24, -31, 520), jet(-42)], "computer fuse, 5 A", "Jetson, round plug", "2 x 18 AWG")
    w.add("12 V to 5 V regulator", "comp", 3, [(24, -31, 508), (40, -31, 509)], "computer fuse, 3 A", "5 V regulator", "2 x 20 AWG")
    w.add("12 V to 6 V regulator", "six", 3, [(-24, -31, 508), (-40, -31, 509)], "neck fuse, 3 A", "6 V regulator", "2 x 22 AWG")
    w.add("5 V to USB hub", "five", 3, [(50, -25, 511), at("USB hub", 28)], "5 V regulator", "USB hub", "2 x 22 AWG")
    for s, side in ((1, "left"), (-1, "right")):
        w.add(f"5 V {side} fan", "five", 2.4, [(50, -22, 511), (s * 46, 24, 530)], "5 V regulator", f"{side} fan", "2 x 26 AWG")
    w.add("USB Jetson to hub", "usb", 4, [jet(20), at("USB hub", 10, 14)], "Jetson", "USB hub", "USB 2")
    w.add("USB hub to left arm board", "usb", 4, [at("USB hub", 24, -10), at("left arm board", 26)], "USB hub", "left arm board", "USB 2, USB-C")
    w.add("USB hub to right arm board", "usb", 4, [at("USB hub", -24, -10), at("right arm board", -26)], "USB hub", "right arm board", "USB 2, USB-C")
    w.add("USB hub to leg board", "usb", 4, [at("USB hub", -10, 14), (0, 2, 476), at("leg board", 0, 0, 6)], "USB hub", "leg board", "USB 2, USB-C")
    w.add("USB hub to head board", "usb", 4, [at("USB hub", 0, -12), (0, -24, 640)], "USB hub", "ESP32 in the neck", "USB 2")
    w.add("USB camera", "usb", 4, [jet(5), (0, 1, 628), (0, 4, 678), (0, 8, 735), (0, -20, 776)], "Jetson", "depth camera", "USB 2, USB-C, thin")
    w.add("IMU to leg board", "signal", 2.6, [at("IMU"), at("leg board", -20)], "IMU", "leg board", "4 wires, I2C")
    w.add("6 V neck, turn", "six", 2.6, [(-50, -25, 511), (6, -11, 625), (5, -11, 648)], "6 V regulator", "servo 41", "2 x 22 AWG")
    w.add("6 V and signal, turn to nod", "six", 2.6, [(5, -11, 648), (0, -23, 675), (2, -11, 708)], "servo 41", "servo 42", "3 wires")
    w.add("Signal, head board to 41", "signal", 2.6, [(8, -33, 640), (5, -11, 648)], "ESP32", "servo 41", "1 wire")
    w.add("Displays", "signal", 4, [(-8, -33, 640), (-5, -23, 675), (0, -44, 727)], "ESP32", "two round displays", "8 thin wires")
    w.tight([c for v in servos.values() for c in v])
    return dict(cables=w.cables, boxes=r.boxes, servo=servos)


def picture(r):
    """Lighter meshes for the browser."""
    meshes, items = {}, []

    def pack(name, v, f):
        if len(f) > 700:
            v, f = fast_simplification.simplify(v.astype("f"), f, target_count=max(500, int(len(f) * 0.33)))
        t = trimesh.Trimesh(v, f)
        lo = t.vertices.min(0)
        s = (t.vertices.max(0) - lo).max() / 65535
        b64 = lambda a: base64.b64encode(a.astype("<u2").tobytes()).decode()
        meshes[name] = dict(o=lo.round(4).tolist(), s=float(s), v=b64(np.round((t.vertices - lo) / s)), f=b64(t.faces))

    m, d = r.m, r.d
    for g in r.meshes():
        n = m.mesh(m.geom_dataid[g]).name
        if n not in meshes:
            pack(n, *r.mesh(g, placed=False))
        kind = "servo" if "servo" in n else "elec" if any(s in n for s in ("computer", "fuse", "reg_5v", "esp32", "depth_camera", "displays")) else "print"
        rgba = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
        items.append(dict(m=n, n=m.geom(g).name, g=kind, c="#" + "".join(f"{round(float(c) * 255):02x}" for c in rgba[:3]),
                          t=[round(float(x), 4) for x in np.column_stack([d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g] * 1000]).ravel()]))
    pack("rear_door", *r.door)
    items.append(dict(m="rear_door", n="rear door", g="print", c="#1f2b61", t=[1, 0, 0, 0, 0, 1, 0, -11, 0, 0, 1, 472.6]))
    return dict(M=meshes, I=items)


def main():
    r = Robot()
    w = wiring(r)
    page = (Path(__file__).parent / "wiring_3d_page.html").read_text(encoding="utf-8")
    data = json.dumps(dict(robot=picture(r), wires=w), separators=(",", ":"))
    (ROOT / "docs" / "wiring_3d.html").write_text(page.replace("window.DATA=null", "window.DATA=" + data), encoding="utf-8", newline="\n")
    with open(ROOT / "docs" / f"wiring_{V}_cables.csv", "w", newline="", encoding="utf-8-sig") as f:
        out = csv.writer(f)
        out.writerow(["cable", "group", "from", "to", "wire", "drawn length mm", "cut length mm (20 % more, first guess)"])
        for c in w["cables"]:
            out.writerow([c["name"], c["kind"], c["f"], c["t"], c["wire"], c["len"], int(np.ceil(c["len"] * 1.2 / 10) * 10)])
    total = {}
    for c in w["cables"]:
        total[c["kind"]] = total.get(c["kind"], 0) + c["len"]
    print(len(w["cables"]), "cables,", sum(total.values()), "mm:", total)


if __name__ == "__main__":
    main()
