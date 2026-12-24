"""Counts every part in the robot files and writes the BOM of the newest version.

    python tools/bom.py        # docs/bom/BOM_v0.11.md and .csv. Needs: mujoco, numpy, trimesh
"""
import csv
import sys
from collections import Counter
from pathlib import Path

import mujoco
import trimesh

sys.path.insert(0, str(Path(__file__).parent))
from parts import DEFAULT_PRINT, DENSITY, PRINT_DENSITY, NUMBER, PAGE, PRINTED, base  # noqa: E402

V = "v0.11"
ROOT = Path(__file__).resolve().parent.parent
DIR = ROOT / "ronin_stacks" / V
COLS = ["Humanoid", "Desk bimanual", "Desk companion", "Biped (legs only)"]


def count(name, keep=lambda m: True):
    m = mujoco.MjModel.from_xml_path(str(DIR / f"ronin_{name}_{V}_scene.xml".replace(f"_jaw_{V}", f"_{V}_jaw").replace(f"_three_finger_{V}", f"_{V}_three_finger")))
    c = Counter()
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_contype[g] == 0 or m.geom_group[g] < 3 and m.geom_type[g] == 7:
            c[m.mesh(m.geom_dataid[g]).name] += 1
    return c


def printed(c):
    out, left = Counter(), Counter()
    for k, n in c.items():
        b, mir = base(k)
        if b:
            out[b] += n
            left[b] += n * mir
    return out, left


def weight(mesh):
    """Filament in g: walls 0.42 mm wide all round, the rest filled as set."""
    name, _, mat, walls, fill, _ = PRINTED[mesh]
    if walls is None:
        walls, fill = DEFAULT_PRINT
    t = trimesh.load(DIR / "meshes" / f"{mesh}.stl")
    vol, skin = abs(t.volume) * 1e6, t.area * 1e4 * walls * 0.042
    if mesh in PRINT_DENSITY:
        return vol * PRINT_DENSITY[mesh]
    skin = min(skin * 0.8, vol)
    return (skin + (vol - skin) * fill / 100) * DENSITY[mat]


# Bought parts: name, use, quantity for humanoid / desk bimanual / desk companion / biped
BOUGHT = [
    ("Servos", [
        ("Feetech STS3215-C018, 12 V, 30 kg cm (not the 7.4 V C001)", "hips, ankles, arms, hands", 22, 12, 0, 10),
        ("Feetech STS3250, 12 V, 50 kg cm", "knees", 2, 0, 0, 2),
        ("Feetech SCS0009 or Waveshare SC09, 6 V, 2.3 kg cm. Never on 12 V", "neck: turn and nod", 2, 2, 2, 0)]),
    ("Bearings, rods and springs", [
        ("Bearing 6806-2RS, 30 x 42 x 7 mm", "hip yaw, shoulders, neck", 5, 3, 1, 2),
        ("Flanged bearing F694ZZ, 4 x 11 x 4 mm", "ankles, hip roll", 12, 0, 0, 12),
        ("Bearing 693ZZ, 3 x 8 x 4 mm", "hip crank links, head nod", 5, 1, 1, 4),
        ("M3 rod with two ball rod ends, 133 mm between centres", "ankle, long rod", 2, 0, 0, 2),
        ("M3 rod with two ball rod ends, 81.8 mm between centres", "ankle, short rod", 2, 0, 0, 2),
        ("Extension spring, 1.1 N/mm, 40 mm free, with a wire hook", "shoulders", 2, 2, 0, 0)]),
    ("Screws and inserts", [
        ("M3 x 25 screw", "locking pins: waist, neck, dock", 2, 2, 1, 0),
        ("M4 x 12 screw", "through the F694ZZ bearings", 12, 0, 0, 12),
        ("M3 x 18 screw", "hip crank links", 4, 0, 0, 4),
        ("M3 x 12 screw", "head nod bearing", 1, 1, 1, 0),
        ("M4 screw and brass insert, length not fixed yet", "shoulder pods, six each", 12, 12, 0, 0),
        ("M4 brass insert", "hip yaw link, front roll screw", 2, 0, 0, 2),
        ("M3 screw, length not fixed yet", "rear hatch", 1, 1, 0, 0),
        ("M3 screw, length not fixed yet", "tilt brackets to the head floor", 4, 4, 4, 0),
        ("M2.5 screw, length not fixed yet", "neck bearing", 3, 3, 3, 0),
        ("M2 screw, length not fixed yet", "neck ring", 4, 4, 4, 0),
        ("Case screw set STS3215: 2.0 mm self-tapping", "one set for each servo", 22, 12, 0, 10),
        ("Case screw set STS3250: M2 machine screws", "one set for each servo", 2, 0, 0, 2)]),
    ("Electronics", [
        ("Raspberry Pi 5", "main computer", 1, 1, 1, 1),
        ("ESP32 board", "round displays and neck servos", 1, 1, 1, 0),
        ("Raspberry Pi Camera Module 3", "head camera", 1, 1, 1, 0),
        ("Pair of round displays", "eyes", 1, 1, 1, 0),
        ("Serial bus servo board (USB)", "servo chains", 1, 1, 0, 1),
        ("Bus board with IMU", "pelvis", 1, 0, 0, 1),
        ("3S battery, 35 x 25 x 106 mm bay", "power", 1, 1, 0, 1),
        ("DC-DC converter, 9 to 13 V in, 12 V 20 A out", "keeps a full pack (12.6 V) off the STS3250", 1, 1, 0, 1),
        ("Fuse, switch and XT30 charge plug", "back panel", 1, 1, 0, 1),
        ("5 V 5 A supply for the Pi (no place in the model yet)", "Pi 5", 1, 1, 1, 1),
        ("6 V supply for the neck servos (no place in the model yet)", "neck", 1, 1, 1, 0)]),
]
HANDS = [("Three-finger hand, for each hand", [
    ("Steel pin 3 x 18 mm", "finger base", 3), ("Steel pin 3 x 14 mm", "knuckle", 3), ("Steel pin 3 x 10 mm", "finger foot", 3),
    ("M3 x 8 screw", "bars and rod", 9), ("M3 x 6 screw", "rod, top", 3), ("NBR O-ring 22 x 1 mm", "finger return", 3)])]


def main():
    jaw = [printed(count(n)) for n in ("humanoid_jaw", "desk_bimanual_jaw", "desk_companion", "biped")]
    guard = printed(count("humanoid"))[0]["arm_guard_r"]
    for i in (0, 1):
        jaw[i][0]["arm_guard_r"], jaw[i][1]["arm_guard_r"] = guard, guard // 2     # not drawn in the matching-hand files
    three = printed(count("humanoid_three_finger"))
    rows, md = [], [f"# Parts list, Ronin {V}", "", "Quantities are counted from the robot files. The desk versions and the biped reuse the same parts as the humanoid.",
                    "The biped has no chest, so its battery and electronics stay on the bench and connect by cable.",
                    "Nothing has been built yet, so check each part before you order. The same table for a spreadsheet: "
                    f"[BOM_{V}.csv](BOM_{V}.csv). Drawings: [drawings](../drawings/README.md).", "", "## Printed parts", "",
                    "Weights are estimates for the given print settings. **L** marks how many of the pieces are mirror images.",
                    "Both hands are always the same: print two jaw hands **or** two three-finger hands.", ""]
    total = [0.0] * 4
    groups = {}
    for k, p in PRINTED.items():
        groups.setdefault(p[1], []).append(k)
    for g, items in groups.items():
        hand = g in ("jaw hand", "three-finger hand")
        md += [f"### {g[0].upper() + g[1:]}" + (" (for two hands)" if hand else ""), "",
               "| | Part | Drawing | Material | Walls / infill | g each | " + " | ".join(COLS) + " |", "|---|---|---|---|---|---:|---:|---:|---:|---:|"]
        for k in items:
            name, _, mat, walls, fill, alt = PRINTED[k]
            src = [three, three, jaw[2], jaw[3]] if g == "three-finger hand" else jaw
            q = [s[0][k] for s in src]
            lef = [s[1][k] for s in src]
            if g == "three-finger hand":
                q[2] = 0
            w = weight(k)
            if g != "three-finger hand":
                total = [t + w * n for t, n in zip(total, q)]
            setting = f"{walls} / {fill} %" if walls else "not fixed"
            cell = [f"{n}" + (f" ({l} L)" if l and n else "") if n else "" for n, l in zip(q, lef)]
            sheet = f"[RN-011-{NUMBER[k]:02d}](../drawings/ronin_{V}_{PAGE[k][0]}.pdf#page={PAGE[k][1]})"
            md.append(f"| <img src=\"img/{k}.png\" width=\"90\"> | **{name}**<br>`{k}.stl` | {sheet} | {mat}{' or ' + alt if alt else ''} | {setting} | {w:.0f} | " + " | ".join(cell) + " |")
            rows.append(["printed", g, name, f"{k}.stl", f"RN-011-{NUMBER[k]:02d}", mat, alt, walls or "", fill or "", round(w, 1), *q, lef[0]])
        md.append("")
    md += [f"Filament with jaw hands, without supports: about {total[0]/1000:.1f} kg humanoid, {total[1]/1000:.1f} kg desk bimanual, {total[2]/1000:.1f} kg desk companion, {total[3]/1000:.1f} kg biped.", "", "## Bought parts", ""]
    for g, items in BOUGHT:
        md += [f"### {g}", "", "| Part | Used for | " + " | ".join(COLS) + " |", "|---|---|---:|---:|---:|---:|"]
        for n, use, *q in items:
            md.append(f"| {n} | {use} | " + " | ".join(str(x) if x else "" for x in q) + " |")
            rows.append(["bought", g, n, "", "", "", use, "", "", "", *q, ""])
        md.append("")
    for g, items in HANDS:
        md += [f"### {g}", "", "| Part | Used for | Per hand |", "|---|---|---:|"]
        for n, use, q in items:
            md.append(f"| {n} | {use} | {q} |")
            rows.append(["bought", g, n, "", "", "", use, "", "", "", q * 2, q * 2, 0, 0, ""])
        md.append("")
    md += ["Cables and plugs: [wiring list](../wiring_v0.10.md), still valid for v0.11.", ""]
    out = ROOT / "docs" / "bom"
    out.mkdir(parents=True, exist_ok=True)
    (out / f"BOM_{V}.md").write_text("\n".join(md), encoding="utf-8")
    with open(out / f"BOM_{V}.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["type", "group", "part", "file", "drawing", "material", "other option or use", "walls", "infill %", "g each (estimate)", *COLS, "of these mirrored (humanoid)"])
        w.writerows(rows)
    unknown = {k for n in ("humanoid", "humanoid_jaw", "humanoid_three_finger", "desk_companion", "desk_bimanual") for k in count(n) if not base(k)[0]}
    print("bought or reference meshes, not in the print list:", sorted(unknown))
    print("total g", total)
    return count("humanoid_jaw"), count("desk_bimanual_jaw"), count("desk_companion")


if __name__ == "__main__":
    for c in main():
        print({k: c[k] + c[k + "_mirrored"] for k in ("yaw_servo_r", "roll_servo_r", "pan_servo", "hip_bearing_r", "roll_pins_r_0", "link_pins_r_0")})
