"""Makes the biped: legs and pelvis only, no upper body and no head. This is the robot to train and test first.

    python make_biped.py        # writes ronin_biped_v0.12.1_scene.xml from the humanoid file

The battery and computer sit on the bench and feed the legs through a cable, as the chest that holds them is missing.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
KEEP = {"pelvis", "pelvis_bus_imu", "yaw_servo_r", "yaw_servo_l", "hip_bearing_r", "hip_bearing_l", "hip_ring_r", "hip_ring_l"}
DENSITY = {"pelvis": 1167.0, "servo": 1500.0, "steel": 3000.0, "other": 1000.0}      # kg/m3 of the finished parts


def main():
    root = ET.parse(HERE / "ronin_humanoid_v0.12.1_jaw_scene.xml").getroot()
    full = mujoco.MjModel.from_xml_path(str(HERE / "ronin_humanoid_v0.12.1_jaw_scene.xml"))
    root.set("model", "ronin_biped_v0.12.1")
    pelvis = next(b for b in root.iter("body") if b.get("name") == "pelvis")
    for b in list(pelvis.findall("body")):
        if b.get("name") not in ("yaw_r", "yaw_l"):
            pelvis.remove(b)
    for g in list(pelvis.findall("geom")):
        if g.get("name") not in KEEP | {"pelvis_col"}:
            pelvis.remove(g)
    pelvis.remove(pelvis.find("inertial"))
    # mass of the bare pelvis, from the volume of its parts
    M, com, I = 0.0, np.zeros(3), np.zeros((3, 3))
    parts = []
    for g in range(full.ngeom):
        n = full.geom(g).name
        if n in KEEP:
            k = "pelvis" if n == "pelvis" else "servo" if "servo" in n else "steel" if "bearing" in n else "other"
            i = full.geom_dataid[g]
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, full.geom_quat[g])
            t = trimesh.load(HERE / "meshes" / (full.mesh(i).name.replace("_mirrored", "") + ".stl"))
            q = np.zeros(4)
            mujoco.mju_negQuat(q, full.mesh_quat[i])
            Rm = np.zeros(9)
            mujoco.mju_quat2Mat(Rm, q)
            R = R.reshape(3, 3) @ Rm.reshape(3, 3)                   # MuJoCo stores meshes turned to their main axes
            pos = full.geom_pos[g] - R @ full.mesh_pos[i]
            m1 = t.volume * DENSITY[k]
            parts.append((m1, pos + R @ t.center_mass, R @ (t.moment_inertia * DENSITY[k]) @ R.T))
    M = sum(p[0] for p in parts)
    com = sum(p[0] * p[1] for p in parts) / M
    for m1, c, J in parts:
        r = c - com
        I += J + m1 * (r @ r * np.eye(3) - np.outer(r, r))
    e = ET.Element("inertial", pos=" ".join(f"{x:.6g}" for x in com), mass=f"{M:.4f}",
                   fullinertia=" ".join(f"{I[i, j]:.6g}" for i, j in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))))
    pelvis.insert(1, e)
    joints = {j.get("name") for j in root.iter("joint")} | {"root"}
    bodies = {b.get("name") for b in root.iter("body")}
    sites = {s.get("name") for s in root.iter("site")}
    for tag, test in (("actuator", lambda e: e.get("joint", next(iter(joints))) in joints),
                      ("equality", lambda e: e.get("joint1") in joints),
                      ("contact", lambda e: e.get("body1") in bodies and e.get("body2") in bodies),
                      ("tendon", lambda e: all(s.get("site") in sites for s in e.findall("site")) and all(j.get("joint") in joints for j in e.findall("joint"))),
                      ("sensor", lambda e: False)):
        t = root.find(tag)
        if t is not None:
            for e in list(t):
                if not test(e):
                    t.remove(e)
            if not len(t):
                root.remove(t)
    names = {t.get("name") for t in root.iter() if t.tag in ("fixed", "spatial") and t.get("name")}
    act = root.find("actuator")
    for e in list(act):
        if e.get("tendon") and e.get("tendon") not in names:
            act.remove(e)
    used = {g.get("mesh") for g in root.iter("geom")}
    for m in list(root.find("asset").findall("mesh")):
        if m.get("name") not in used:
            root.find("asset").remove(m)
    keys = root.find("keyframe")
    names = [k.get("name") for k in keys]
    root.remove(keys)
    out = HERE / "ronin_biped_v0.12.1_scene.xml"
    ET.indent(root)
    ET.ElementTree(root).write(out, encoding="unicode")
    m = mujoco.MjModel.from_xml_path(str(out))
    kf = ET.SubElement(root, "keyframe")
    for i, n in enumerate(names[:1]):
        q, c = np.zeros(m.nq), np.zeros(m.nu)
        for j in range(m.njnt):
            a, b, w = m.jnt_qposadr[j], full.jnt_qposadr[full.joint(m.joint(j).name).id], 7 if m.jnt_type[j] == 0 else 1
            q[a:a + w] = full.key_qpos[i][b:b + w]
        for a in range(m.nu):
            c[a] = full.key_ctrl[i][full.actuator(m.actuator(a).name).id]
        ET.SubElement(kf, "key", name=n, qpos=" ".join(f"{x:.8g}" for x in q), ctrl=" ".join(f"{x:.8g}" for x in c))
    ET.indent(root)
    ET.ElementTree(root).write(out, encoding="unicode")
    m = mujoco.MjModel.from_xml_path(str(out))
    print(out.name, f"{m.body_mass.sum():.2f} kg, pelvis {m.body('pelvis').mass[0]:.2f} kg, {m.nu} servos,", m.njnt - 1, "joints")


if __name__ == "__main__":
    main()
