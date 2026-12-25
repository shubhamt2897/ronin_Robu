"""Draws the wiring plan of the humanoid over a front view of the robot file.

    pip install mujoco numpy pillow cairosvg
    python tools/wiring_drawing.py     # docs/wiring_v0.12.3.svg and .pdf, docs/images/versions/v0.12.3/wiring.png

Without a screen (Linux server): MUJOCO_GL=egl python tools/wiring_drawing.py
"""
import base64
import io
from pathlib import Path

import cairosvg
import mujoco
import numpy as np
from PIL import Image

V = "v0.12.3"
ROOT = Path(__file__).resolve().parent.parent
W, H = 1880, 1210
SCALE, X0, Y0 = 1.25, 655, 1165                     # px per mm, middle of the robot, floor
INK, SOFT, LINE = "#171c33", "#6b7286", "#7a8299"
RED, ORANGE, YELLOW, PURPLE, TEAL, BLUE, GREEN = "#d62828", "#ef8012", "#c5a208", "#8e44b8", "#3fb3ae", "#1f6fe0", "#1f9d5b"
BOARD, DARK = "#1f5f9e", "#2b2f3d"
out = []


def text(x, y, s, size=15, color=INK, bold=False, mid=False, end=False, clear=False):
    a = ' text-anchor="middle"' if mid else ' text-anchor="end"' if end else ""
    b = ' font-weight="700"' if bold else ""
    if clear:                                        # pale edge, so that a wire behind the word doesn't disturb
        out.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="#f7f9ff" stroke="#f7f9ff" stroke-width="6" stroke-linejoin="round"{a}{b}>{s}</text>')
    out.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{color}"{a}{b}>{s}</text>')


def box(x, y, w, h, fill, edge="none", r=5):
    out.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{r}" fill="{fill}" stroke="{edge}" stroke-width="1.5"/>')


def label(x, y, w, h, lines, fill, size=15, color="#fff", edge="none"):
    """Box around the point x, y with centred lines of text."""
    box(x - w / 2, y - h / 2, w, h, fill, edge)
    for i, s in enumerate(lines):
        small = i > 0
        text(x, y + size * 0.35 + (i - (len(lines) - 1) / 2) * size * 1.25, s, size - 2 if small else size, color, not small, True)


def wire(points, color, width=4, halo=True):
    """Line with right angles rounded off and a white edge, so that crossings stay readable."""
    p = [np.array(q, float) for q in points]
    p = [q for i, q in enumerate(p) if i == 0 or np.linalg.norm(q - p[i - 1]) > 0.1]
    d = f"M{p[0][0]:.1f},{p[0][1]:.1f}"
    for a, b, c in zip(p, p[1:], p[2:]):
        r = min(12, np.linalg.norm(b - a) / 2, np.linalg.norm(c - b) / 2)
        u, v = b + (a - b) / np.linalg.norm(a - b) * r, b + (c - b) / np.linalg.norm(c - b) * r
        d += f" L{u[0]:.1f},{u[1]:.1f} Q{b[0]:.1f},{b[1]:.1f} {v[0]:.1f},{v[1]:.1f}"
    d += f" L{p[-1][0]:.1f},{p[-1][1]:.1f}"
    style = 'fill="none" stroke-linecap="round" stroke-linejoin="round"'
    if halo:
        out.append(f'<path d="{d}" {style} stroke="#fff" stroke-width="{width + 3.5}"/>')
    out.append(f'<path d="{d}" {style} stroke="{color}" stroke-width="{width}"/>')


def robot():
    """Pale front view, arms held out to the sides, and the place of every servo on the sheet."""
    m = mujoco.MjModel.from_xml_path(str(ROOT / "ronin_stacks" / V / f"ronin_humanoid_{V}_jaw_scene.xml"))
    pw, ph, tall, far = 1900, 2300, 0.92, 60.0
    m.vis.global_.offwidth, m.vis.global_.offheight = pw, ph
    m.vis.global_.fovy = np.degrees(2 * np.arctan(tall / 2 / far))          # from 60 m away the view is as good as parallel
    m.vis.map.znear, m.vis.map.zfar, m.stat.extent = 50, 70, 1
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    for s, side in ((1, "left"), (-1, "right")):
        for j, q in (("shoulder_pan", 0), ("shoulder_lift", LIFT * s), ("elbow_flex", ELBOW * s), ("wrist_flex", 0)):
            d.qpos[m.joint(f"{side}_{j}").qposadr[0]] = q
    mujoco.mj_forward(m, d)
    for g in range(m.ngeom):
        m.geom_matid[g] = -1
        m.geom_rgba[g] = [0.80, 0.82, 0.86, 1] if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else [0, 0, 0, 0]
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance = 90, 0, far
    cam.lookat[:] = [0, 0, 0.42]
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[2] = 1
    r = mujoco.Renderer(m, ph, pw)
    r.update_scene(d, cam, opt)
    k = ph / tall / 1000                                                    # px per mm
    r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = r.scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 0
    im = r.render().copy()
    r.enable_segmentation_rendering()
    r.update_scene(d, cam, opt)
    seen = r.render()[..., 0] >= 0
    im = (255 - (255 - im.astype(float)) * 0.62).astype("uint8")                                 # paler, the wires come first
    im = Image.fromarray(np.dstack([im, (seen * 255).astype("uint8")]))
    w, h = pw / k * SCALE, ph / k * SCALE
    f = io.BytesIO()
    im.resize((round(w * 1.6), round(h * 1.6)), Image.LANCZOS).save(f, "PNG")
    out.append(f'<image x="{X0 - w / 2:.1f}" y="{Y0 - 420 * SCALE - h / 2:.1f}" width="{w:.1f}" height="{h:.1f}" href="data:image/png;base64,{base64.b64encode(f.getvalue()).decode()}"/>')
    at = {}
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and "servo" in m.mesh(m.geom_dataid[g]).name:
            x, _, z = d.geom_xpos[g] * 1000
            at.setdefault(m.body(m.geom_bodyid[g]).name, []).append((X0 + x * SCALE, Y0 - z * SCALE))
    return at


LIFT, ELBOW = 0.75, -0.35


def main():
    text(30, 46, "Ronin wiring", 31, bold=True)
    text(240, 45, "whole humanoid on a wall supply, Jetson as the only computer", 17, SOFT)
    at = robot()
    chest, pelvis = (X0, Y0 - 565 * SCALE), (X0, Y0 - 452 * SCALE)
    cw, ch = 150, 158
    top, low = chest[1] - ch / 2, chest[1] + ch / 2

    px, py, pw, ph = 1262, 62, 592, 762
    for a, b in (((X0 + cw / 2, top), (px, py)), ((X0 + cw / 2, low), (px, py + ph))):
        out.append(f'<path d="M{a[0]},{a[1]} L{b[0]},{b[1]}" stroke="{LINE}" stroke-width="1.3" stroke-dasharray="6 5"/>')

    # limbs
    for s, side, arm_id, leg_id in ((1, "l", 1, 21), (-1, "r", 1, 31)):
        fixed = sorted([p for p in at["pelvis"] if (p[0] - X0) * s > 40], key=lambda p: -p[1])
        shin = sorted(at[f"shin_{side}"], key=lambda p: p[1])
        leg = [fixed[0], at[f"yaw_{side}"][0], at[f"hip_{side}"][0], at[f"thigh_{side}"][0], *shin]
        arm = [fixed[-1], *(at[f"{b}_{side}"][0] for b in ("shoulder", "upper_arm", "forearm", "wrist", "hand"))]
        edge = X0 + s * 122
        wire([(X0 + s * 58, low - 4), (X0 + s * 58, low + 22), (edge, low + 46), (edge, leg[4][1])], RED, 7)
        for i in (1, 3, 4):
            wire([(edge, leg[i][1]), leg[i]], RED, 4, halo=False)
        wire([(X0 + s * 30, pelvis[1] - 22), leg[0]], GREEN, 3.5)
        for a, b in zip(leg, leg[1:]):
            wire([a, b], GREEN, 3.5)
        wire([(X0 + s * (cw / 2 - 6), top + 34), arm[0]], ORANGE, 4.5)
        for a, b in zip(arm, arm[1:]):
            wire([a, b], ORANGE, 4.5)
        for i, p in enumerate(leg):
            label(*p, 38, 25, [str(leg_id + i)], DARK if i != 3 else "#4c5470", 15)
        for i, p in enumerate(arm):
            label(*p, 30, 25, [str(arm_id + i)], DARK, 15)
    # head
    neck = [p for p in at["pelvis"] if abs(p[0] - X0) < 40][0], at["neck"][0]
    wire([(X0 + 26, top + 10), (X0 + 26, neck[1][1])], PURPLE, 4)
    wire([(X0 - 58, top + 10), (X0 - 58, Y0 - 778 * SCALE)], BLUE, 4)
    wire([(X0 - 30, top + 10), (X0 - 30, Y0 - 735 * SCALE)], BLUE, 4)
    wire([(X0 - 30, Y0 - 650 * SCALE), (X0 - 30, Y0 - 735 * SCALE)], GREEN, 3.5)
    for x in (-27, 27):
        out.append(f'<circle cx="{X0 + x * SCALE}" cy="{Y0 - 727 * SCALE}" r="19" fill="{DARK}"/>')
    label(X0 - 30, Y0 - 652 * SCALE, 54, 22, ["ESP32"], BOARD, 13)
    label(X0 + 26, neck[0][1] - 4, 34, 23, ["41"], PURPLE, 14)
    label(X0 + 26, neck[1][1] + 6, 34, 23, ["42"], PURPLE, 14)
    label(X0, Y0 - 778 * SCALE, 104, 25, ["depth camera"], "#34466f", 13)
    # body
    wire([(X0, low), (X0, pelvis[1])], BLUE, 4)
    label(*chest, cw, ch, ["computer, fuses,", "hub, two arm boards"], "#f7f9ff", 15, INK, LINE)
    wire([(X0, pelvis[1] - 25), (X0, pelvis[1] + 8)], GREEN, 3.5)
    label(X0, pelvis[1] - 25, 84, 23, ["leg board"], BOARD, 14)
    label(X0, pelvis[1] + 8, 40, 22, ["IMU"], "#8e2f7d", 13)

    # desk
    dx, dy = 30, 760
    text(dx, dy - 24, "On the desk", 20, bold=True)
    for y, what, color, up in ((dy + 36, "for the legs", RED, 0), (dy + 152, "for arms and computer", ORANGE, 1)):
        wire([(dx + 166, y), (dx + 330, y), (dx + 330, y + (48 if up == 0 else 22)), (X0 - 170 + up * 16, y + (48 if up == 0 else 22)),
              (X0 - 170 + up * 16, low - 44 + up * 18), (X0 - cw / 2, low - 44 + up * 18)], color, 7)
        label(dx + 86, y, 172, 60, ["12 V, 21 A supply", what], DARK, 15)
        label(dx + 246, y, 48, 48, ["relay"], DARK, 14)
    wire([(dx + 130, dy + 180), (dx + 130, dy + 200), (X0 - 138, dy + 200), (X0 - 138, low - 8), (X0 - cw / 2, low - 8)], YELLOW, 4)
    wire([(dx + 246, dy + 62), (dx + 246, dy + 126)], INK, 2)
    wire([(dx + 196, dy + 94), (dx + 246, dy + 94)], INK, 2)
    text(dx + 158, dy + 99, "emergency stop", 15, bold=True, end=True)
    out.append(f'<circle cx="{dx + 184}" cy="{dy + 94}" r="20" fill="#ffd21f"/><circle cx="{dx + 184}" cy="{dy + 94}" r="14" fill="{RED}"/>')
    y = dy + 232
    box(dx, y, 292, 176, "#f7f9ff", BLUE)
    text(dx + 14, y + 26, "Or: Jetson on the desk", 16, bold=True)
    label(dx + 62, y + 72, 92, 60, ["Jetson"], "#20693f", 15)
    for i, s in enumerate(("two USB cables, 3 m:", "hub and camera,", "its own supply")):
        text(dx + 122, y + 56 + i * 20, s, 14)
    for i, s in enumerate(("Same software, same robot. The yellow", "computer cable then only feeds the", "5 V regulator for the USB hub.")):
        text(dx + 14, y + 124 + i * 18, s, 13, SOFT)

    # inside the chest
    box(px, py, pw, ph, "#f7f9ff", LINE, 9)
    text(px + 18, py + 30, "Inside the chest, spread out", 19, bold=True)
    R, right = px + pw, px + pw + 4
    fy = py + 548                                                # fuse row
    hub, la, ra = (px + 330, py + 236), (px + 474, py + 120), (px + 474, py + 208)
    v6, v5 = (px + 330, py + 400), (px + 478, py + 400)
    fuses = dict(legs=(px + 92, ["10 A", "10 A"], RED, "legs"), arms=(px + 274, ["3 A", "3 A", "3 A"], ORANGE, "arms, neck"), comp=(px + 474, ["5 A", "3 A"], YELLOW, "computer"))
    # wires first, boxes on top
    wire([(px + 176, py + 92), (px + 234, py + 92), (px + 234, py + 56), (right, py + 56)], BLUE)                  # camera
    wire([(px + 176, py + 176), (px + 240, py + 176), (px + 240, hub[1]), (hub[0] - 46, hub[1])], BLUE)            # hub
    wire([(hub[0] - 16, hub[1] - 34), (hub[0] - 16, la[1]), (la[0] - 56, la[1])], BLUE)
    wire([(hub[0] + 46, hub[1] - 14), (ra[0] - 56, hub[1] - 14)], BLUE)
    wire([(hub[0] + 46, hub[1] + 14), (px + 440, hub[1] + 14), (px + 440, py + 290), (right, py + 290)], BLUE)      # head board
    wire([(hub[0] - 24, hub[1] + 34), (hub[0] - 24, py + 322), (px - 4, py + 322)], BLUE)                           # leg board
    wire([(la[0] + 56, la[1]), (right, la[1])], ORANGE, 4.5)
    wire([(ra[0] + 56, ra[1]), (right, ra[1])], ORANGE, 4.5)
    ax = fuses["arms"][0]
    wire([(ax - 44, fy), (ax - 44, py + 366), (px + 556, py + 366), (px + 556, py + 160), (la[0] + 24, py + 160), (la[0] + 24, la[1] + 24)], ORANGE)
    wire([(ax, fy), (ax, py + 344), (la[0] + 24, py + 344), (ra[0] + 24, ra[1] + 24)], ORANGE)
    wire([(ax + 44, fy), (ax + 44, v6[1] + 10), (v6[0] - 12, v6[1] + 10)], PURPLE)
    wire([(v6[0] + 46, v6[1] + 6), (px + 402, v6[1] + 6), (px + 402, py + 470), (right, py + 470)], PURPLE)
    cx = fuses["comp"][0]
    wire([(cx - 26, fy), (cx - 26, py + 492), (px + 150, py + 492), (px + 150, py + 196)], YELLOW)
    wire([(cx + 26, fy), (cx + 26, v5[1])], YELLOW)
    wire([(v5[0] - 14, v5[1] - 22), (v5[0] - 14, py + 306), (hub[0] + 14, py + 306), (hub[0] + 14, hub[1] + 34)], TEAL)
    wire([(v5[0] + 46, v5[1]), (px + 566, v5[1]), (px + 566, fy - 14)], TEAL)
    lx = fuses["legs"][0]
    wire([(lx - 28, fy), (lx - 28, py + 432), (px - 4, py + 432)], RED, 6)
    wire([(lx + 28, fy), (lx + 28, py + 404), (px - 4, py + 404)], RED, 6)
    for x, color, width in ((lx, RED, 7), (ax, ORANGE, 7), (cx, YELLOW, 4.5)):
        wire([(x, fy + 70), (x, py + 690)], color, width)
    # boxes
    label(px + 98, py + 130, 160, 128, ["Jetson", "Orin Nano"], "#20693f", 17)
    label(*hub, 92, 66, ["USB hub", "4 ports"], DARK, 15)
    label(*la, 112, 48, ["left arm board", "servos 1 to 6"], BOARD, 14)
    label(*ra, 112, 48, ["right arm board", "servos 1 to 6"], BOARD, 14)
    label(*v6, 92, 50, ["6 V", "regulator"], "#1f7a68", 16)
    label(*v5, 92, 50, ["5 V", "regulator"], "#1f7a68", 16)
    for x, amps, color, name in fuses.values():
        wide = 46 * len(amps) + 18
        box(x - wide / 2, fy - 2, wide, 74, "#eef1fa", LINE)
        for i, a in enumerate(amps):
            label(x + (i - (len(amps) - 1) / 2) * 46, fy + 22, 40, 30, [a], PURPLE if name.startswith("arms") and i == 2 else color, 14)
        text(x, fy + 60, name, 15, bold=True, mid=True)
    label(px + 566, fy + 30, 30, 88, [""], "#8a6448")
    for k in (-20, 20):
        out.append(f'<circle cx="{px + 566}" cy="{fy + 30 + k}" r="12" fill="#cbb09b"/>')
    text(px + 566, fy + 92, "fans", 14, bold=True, mid=True)
    for x, name, fill in ((lx, "plug, legs", "#f2c31b"), (ax, "plug, arms", "#f2c31b"), (cx, "computer", "#4c5470")):
        label(x, py + 702, 44, 32, [""], fill, edge=INK)
        text(x + 32, py + 707, name, 15)
    for x, y, s, end in ((R - 8, py + 48, "camera", 1), (R - 8, la[1] - 10, "arm", 1), (R - 8, ra[1] - 10, "arm", 1), (R - 8, py + 282, "head board", 1),
                         (R - 8, py + 462, "neck", 1), (px + 10, py + 314, "leg board", 0), (px + 10, py + 394, "both legs", 0)):
        text(x, y, s, 14, SOFT, True, end=bool(end), clear=True)

    # key
    ky = py + ph + 42
    text(px, ky, "Cables", 20, bold=True)
    rows = ((RED, 7, "Legs, 12 V", "12 AWG to the fuses, 18 AWG in each leg"), (GREEN, 3.5, "Leg chain", "signal and ground, power only inside a group"),
            (ORANGE, 4.5, "Arm chain", "SO-101 cable: 12 V, ground and signal, 3 A fuse"), (YELLOW, 4, "Computer, 12 V", "18 AWG, not cut by the emergency stop"),
            (PURPLE, 4, "Neck, 6 V", "22 AWG. Never 12 V on servos 41 and 42"), (TEAL, 4, "5 V", "hub and fans"), (BLUE, 4, "USB", "hub, camera, all four boards"))
    for i, (color, width, name, what) in enumerate(rows):
        y = ky + 30 + i * 29
        out.append(f'<path d="M{px + 3},{y} h46" stroke="{color}" stroke-width="{width}" stroke-linecap="round"/>')
        text(px + 64, y + 5, name, 15, bold=True)
        text(px + 206, y + 5, what, 15, SOFT)
    y = ky + 30 + len(rows) * 29 + 10
    text(px, y, "All minus wires are joined in the chest. The two 12 V plus sides are never joined.", 14)
    text(px, y + 20, "Leg groups: 21 to 23, 24, 25 to 26 (right leg 31 to 36). Plan on paper.", 14)
    text(px, y + 40, "Have someone qualified check it before you switch it on.", 14)

    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Inter, Arial, sans-serif">'
           f'<rect width="{W}" height="{H}" fill="#fff"/>' + "\n".join(out) + "</svg>")
    (ROOT / "docs" / f"wiring_{V}.svg").write_text(svg, encoding="utf-8", newline="\n")
    pic = ROOT / "docs" / "images" / "versions" / V
    pic.mkdir(parents=True, exist_ok=True)
    cairosvg.svg2png(bytestring=svg.encode(), write_to=str(pic / "wiring.png"), scale=2)
    cairosvg.svg2pdf(bytestring=svg.encode(), write_to=str(ROOT / "docs" / f"wiring_{V}.pdf"), scale=0.64)


if __name__ == "__main__":
    main()
