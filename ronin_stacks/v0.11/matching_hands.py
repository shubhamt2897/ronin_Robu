"""Makes robot files with the same hand on both arms.

The v0.11 files have a parallel jaw on one arm and a three-finger hand on the other. This script mirrors one hand
to the other arm, with its mass, joints and collision shape, and writes for each robot:

    <robot>_jaw_scene.xml            parallel jaw on both arms
    <robot>_three_finger_scene.xml   three-finger hand on both arms

For the humanoid it also writes both with shorter arms: <robot>_..._short_arms_scene.xml

    python matching_hands.py
"""
import copy
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROBOTS = ("ronin_humanoid_v0.11", "ronin_desk_bimanual_v0.11")
JAW, THREE = "jaw", "three_finger"      # in the v0.11 files: jaw on hand_r, three fingers on hand_l


def nums(s):
    return [float(x) for x in s.split()]


def text(v):
    return " ".join(f"{x:.9g}" for x in v)


def mirror(el, src, dst, meshes):
    """Mirror image of one element across the robot's middle plane (x = 0)."""
    for e in el.iter():
        if "pos" in e.attrib:
            x, y, z = nums(e.get("pos"))
            e.set("pos", text((-x, y, z)))
        if "quat" in e.attrib:
            w, x, y, z = nums(e.get("quat"))
            e.set("quat", text((w, x, -y, -z)))
        if "fromto" in e.attrib:
            a = nums(e.get("fromto"))
            e.set("fromto", text((-a[0], a[1], a[2], -a[3], a[4], a[5])))
        if "fullinertia" in e.attrib:
            a = nums(e.get("fullinertia"))
            e.set("fullinertia", text((a[0], a[1], a[2], -a[3], -a[4], a[5])))
        if "axis" in e.attrib:
            x, y, z = nums(e.get("axis"))
            # a hinge turns the other way in a mirror, so the same joint value gives the mirrored movement
            e.set("axis", text((-x, y, z) if e.get("type") == "slide" else (x, -y, -z)))
        if "mesh" in e.attrib:
            meshes.add(e.get("mesh"))
            e.set("mesh", e.get("mesh") + "_mirrored")
        if "name" in e.attrib:
            e.set("name", rename(e.get("name"), src, dst))


def rename(n, src, dst):
    long = {"r": "right", "l": "left"}
    if n.startswith(long[src] + "_"):
        return long[dst] + n[len(long[src]):]
    if f"_{src}_" in n:
        return n.replace(f"_{src}_", f"_{dst}_")
    return n[:-2] + "_" + dst if n.endswith("_" + src) else n + "_" + dst


# Shorter arms, planned for v0.12: 34 cm from shoulder to fingertip instead of 42 cm, and no shoulder spring.
# The parts are only moved closer together here. The real shorter parts still have to be designed.
SHORT = dict(forearm=0.78, wrist=0.74, hand=0.90)


def shorten(root):
    for side in "rl":
        for part, k in SHORT.items():
            b = next(b for b in root.iter("body") if b.get("name") == f"{part}_{side}")
            b.set("pos", text(k * x for x in nums(b.get("pos"))))
        for part, k in (("upper_arm", SHORT["forearm"]), ("forearm", SHORT["wrist"])):
            i = next(b for b in root.iter("body") if b.get("name") == f"{part}_{side}").find("inertial")
            i.set("pos", text(k * x for x in nums(i.get("pos"))))
    for t in root.iter("tendon"):
        for x in list(t):
            if "shoulder_spring" in x.get("name", ""):
                t.remove(x)


def build(robot, kind, short=False):
    path = HERE / f"{robot}_scene.xml"
    old = mujoco.MjModel.from_xml_path(str(path))
    root = ET.parse(path).getroot()
    src, dst = ("r", "l") if kind == JAW else ("l", "r")
    side = {"r": "right", "l": "left"}
    find = lambda n: next(b for b in root.iter("body") if b.get("name") == n)
    a, b = find("hand_" + src), find("hand_" + dst)
    wrist = b.find("joint")
    for c in list(b):
        b.remove(c)
    b.append(wrist)                              # the wrist joint of that arm stays as it is
    meshes = set()
    for c in a:
        if c.tag != "joint":
            c = copy.deepcopy(c)
            mirror(c, src, dst, meshes)
            b.append(c)
    asset = root.find("asset")
    for me in list(asset.findall("mesh")):
        if me.get("name") in meshes:
            k = copy.deepcopy(me)
            s = nums(me.get("scale", "1 1 1"))
            k.set("name", me.get("name") + "_mirrored")
            k.set("scale", text((-s[0], s[1], s[2])))
            asset.append(k)
    eq = root.find("equality")
    for e in list(eq):
        if kind == JAW:
            k = copy.deepcopy(e)
            for t in ("joint1", "joint2"):
                k.set(t, rename(k.get(t), src, dst))
            eq.append(k)
        else:
            eq.remove(e)
    # The arm spring is drawn by MuJoCo as a line that follows the arm. Its coil and cover were fixed pictures that did not.
    for body in root.iter("body"):
        for g in list(body.findall("geom")):
            if (g.get("mesh") or "").startswith(("arm_spring", "arm_guard", "arm_hook")):
                body.remove(g)
    for t in root.iter("spatial"):
        t.set("width", "0.004")
    used = {g.get("mesh") for g in root.iter("geom")}
    for me in list(asset.findall("mesh")):
        if me.get("name") not in used:
            asset.remove(me)
    if short:
        shorten(root)
    name = f"{robot}_{kind}" + ("_short_arms" if short else "")
    root.set("model", name)
    # start pose: same values by joint name, the copied hand takes the values of the original one
    keys = root.find("keyframe")
    old_keys = [(k.get("name"), old.key_qpos[i], old.key_ctrl[i]) for i, k in enumerate(keys)]
    root.remove(keys)
    out = HERE / f"{name}_scene.xml"
    ET.indent(root)
    ET.ElementTree(root).write(out, encoding="unicode")
    m = mujoco.MjModel.from_xml_path(str(out))

    def source(n):
        if n == side[dst] + "_grip":
            return side[src] + "_grip"
        return n[:-2] if n.startswith("jaw_") and n.endswith("_" + dst) else n
    new = ET.SubElement(root, "keyframe")
    for n, q, u in old_keys:
        Q, U = m.qpos0.copy(), np.zeros(m.nu)
        for j in range(m.njnt):
            o = old.joint(source(m.joint(j).name))
            w = 7 if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE else 1
            Q[m.jnt_qposadr[j]:m.jnt_qposadr[j] + w] = q[o.qposadr[0]:o.qposadr[0] + w]
        for k in range(m.nu):
            U[k] = u[old.actuator(source(m.actuator(k).name)).id]
        ET.SubElement(new, "key", name=n or "stance", qpos=text(Q), ctrl=text(U))
    ET.indent(root)
    ET.ElementTree(root).write(out, encoding="unicode")
    m = mujoco.MjModel.from_xml_path(str(out))
    print(f"{out.name}: {m.body_mass.sum():.2f} kg, {m.nu} servos")


if __name__ == "__main__":
    for r in ROBOTS:
        for k in (JAW, THREE):
            build(r, k)
    for k in (JAW, THREE):
        build(ROBOTS[0], k, short=True)
