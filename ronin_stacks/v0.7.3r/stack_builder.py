"""Ronin stacks -> URDF + MJCF + meshes (one shared meshes/ folder).

Modules are separate links whose frames sit on their twist-lock interface:
  dock      : frame on the floor; lock on top at z = 50 mm
  legs      : 'pelvis' frame = legs-module frame (floor level at design height); top lock at (0, -11, 472.6)
  torso     : frame on its bottom lock; top lock at z = 152; arm mounts from so101_placements
  robu      : 'robu_body' frame on its bottom lock; neck yaw joint (pan servo -> pinion -> neck gear) to 'robu_head'
Every module joint is a fixed joint named twistlock_<lower>_<upper>: re-parent it to restack.
SO-101 limbs: official so101_new_calib.xml (TheRobotStudio/SO-ARM100, Apache-2.0). Left limbs = right chain
mirrored across x = 0 (mirrored meshes; a left joint at q mirrors the right joint at -q).
Legs: v0.7.3r (pelvis rear at y = 50, pedestals merged into the pelvis, leg mounts 75 mm forward).
"""
import os, json, shutil, sys
import numpy as np, trimesh, mujoco
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation as Rot

OUT = sys.argv[1] if len(sys.argv) > 1 else '/home/claude/ronin_stacks'
SO = '/home/claude/ext/SO-ARM100/Simulation/SO101/'
PL = json.load(open('/home/claude/out_v073r/so101_placements_v073r.json'))
M = np.diag([-1.0, 1, 1]); RHO = 1.24e-3 * 0.583          # g/mm3 -> kg via /1000 below (printed parts, see README)
REF_MASS = {'torso_ref_battery_3s': 0.190, 'torso_ref_pi5': 0.075, 'torso_ref_bus_hub': 0.025, 'legs_ref_bus_imu': 0.025,
            'dock_ref_pi5': 0.075, 'robu_ref_pan_servo': 0.013, 'robu_ref_picam3': 0.004, 'robu_ref_robu_esp32': 0.010,
            'robu_ref_round_displays': 0.020, 'robu_ref_bearing_6806': 0.025}
COL = {'print': (.82, .80, .74), 'servo': (.12, .12, .12), 'navy': (.12, .17, .38), 'gold': (.78, .60, .15), 'dark': (.18, .18, .2)}
def colour(n):
    if n.startswith('torso_core') or n == 'torso_hatch': return 'navy'
    if any(k in n for k in ('sode', 'crest', 'katana')): return 'gold'
    if any(k in n for k in ('pelvis', 'ref', 'legs_foot', 'armour', 'dock', 'face')): return 'dark'
    return 'print'
q2R = lambda q: Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
def R2q(R): x, y, z, w = Rot.from_matrix(R).as_quat(); return np.array([w, x, y, z])
f = lambda s: np.array([float(v) for v in s.split()])
s3 = lambda v: ' '.join(f'{x:.9g}' for x in np.ravel(v))

os.makedirs(OUT + '/meshes', exist_ok=True)
MESHES = set()
def save_mesh(name, mesh):
    if name not in MESHES:
        mesh.export(f'{OUT}/meshes/{name}.stl'); MESHES.add(name)
    return name

class Node:
    def __init__(s, name, parent=None, pos=(0, 0, 0), quat=(1, 0, 0, 0), joint=None):
        s.name, s.parent, s.pos, s.quat, s.joint = name, parent, np.array(pos, float), np.array(quat, float), joint
        s.vis = []; s.mass = 0.0; s.com = np.zeros(3); s.I = np.zeros((3, 3)); s.kids = []; s.sites = []
        if parent: parent.kids.append(s)
    def add_inertia(s, m, c, I):   # I about c, body axes
        if m <= 0: return
        tot = s.mass + m; cn = (s.mass * s.com + m * c) / tot
        def shift(Ii, mi, ci):
            dvec = ci - cn; return Ii + mi * (np.dot(dvec, dvec) * np.eye(3) - np.outer(dvec, dvec))
        s.I = shift(s.I, s.mass, s.com) + shift(I, m, c); s.mass, s.com = tot, cn

def static_part(node, stack, name, offset_mm, mesh_name=None, src=None):
    """Printed/ref part tessellated from a STEP stack (world mm) -> module-local metres."""
    m = trimesh.load(src or f'/home/claude/parts/{stack}/{name}.stl'); m.vertices -= np.array(offset_mm); m.vertices *= 1e-3
    mesh_name = save_mesh(mesh_name or name, m)
    if name in REF_MASS:
        mass = REF_MASS[name]; c = m.bounds.mean(0); e = m.extents
        I = mass / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2])
    else:
        vol = abs(m.volume) * 1e9 / 1000   # cm3
        mass = vol * 1.24 * 0.583 / 1000
        mp = m.copy(); mp.density = 1.0
        try: c = mp.center_mass; I = mp.moment_inertia / max(abs(mp.volume), 1e-12) * mass
        except Exception: c = m.bounds.mean(0); e = m.extents; I = mass / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2])
        if not m.is_watertight:
            c = m.bounds.mean(0); e = m.extents; I = mass / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2])
    node.vis.append((mesh_name, np.zeros(3), np.array([1, 0, 0, 0.]), colour(name)))
    node.add_inertia(mass, np.asarray(c), np.asarray(I))

# ---------------- SO-101 chain from the official MJCF ----------------
SRC = ET.parse(SO + 'so101_new_calib.xml').getroot().find('worldbody/body')
for fn in os.listdir(SO + 'assets'):
    if fn.endswith('.stl'):
        nm = fn[:-4]
        if nm not in MESHES:
            mm = trimesh.load(SO + 'assets/' + fn); save_mesh(nm, mm)
            mm2 = mm.copy(); mm2.vertices[:, 0] *= -1; mm2.invert(); save_mesh(nm + '_mir', mm2)
DROP = {'waveshare_mounting_plate_so101_v2'}
def so101(parent, pre, mount_R, mount_t, mirror, leg, merged_pedestal=False):
    def rec(el, par, top=False):
        p = np.zeros(3) if top else f(el.get('pos')); q = np.array([1, 0, 0, 0.]) if top else f(el.get('quat'))
        if mirror and not top: p = M @ p; q = R2q(M @ q2R(q) @ M)
        if top: p, q = mount_t, R2q(mount_R)
        jn = None
        for ch in el:
            if ch.tag == 'joint':
                a = f(ch.get('axis')); r = f(ch.get('range'))
                if leg and ch.get('name') == 'gripper': r = np.deg2rad([-14.0, 24.0])   # ankle roll: foot hits the ankle housing (mesh sweep)
                if mirror: a = M @ a; r = -r[::-1]
                jn = dict(name=pre + ch.get('name'), axis=a, range=r)
        n = Node(pre + el.get('name'), par, p, q, jn)
        for ch in el:
            if ch.tag == 'inertial':
                c = f(ch.get('pos')); fi = f(ch.get('fullinertia'))
                I = np.array([[fi[0], fi[3], fi[4]], [fi[3], fi[1], fi[5]], [fi[4], fi[5], fi[2]]])
                if mirror: c = M @ c; I = M @ I @ M
                mass = float(ch.get('mass'))
                if leg and merged_pedestal and el.get('name') == 'base': mass -= 0.0887   # pedestal now printed with the pelvis
                n.add_inertia(mass, c, I)
            elif ch.tag == 'geom' and ch.get('class') == 'visual':
                mesh = ch.get('mesh')
                if mesh in DROP: continue
                if leg and mesh in ('wrist_roll_follower_so101_v1', 'moving_jaw_so101_v1'): continue
                if leg and merged_pedestal and mesh == 'base_so101_v2': continue
                p2, q2 = f(ch.get('pos')), f(ch.get('quat'))
                if mirror: p2 = M @ p2; q2 = R2q(M @ q2R(q2) @ M)
                n.vis.append((mesh + ('_mir' if mirror else ''), p2, q2, 'servo' if 'sts3215' in mesh else 'print'))
            elif ch.tag == 'body':
                rec(ch, n)
        return n
    return rec(SRC, parent, top=True)

def limb(parent, group, key, pre, origin_mm, merged=False):
    L = PL['limbs'][group][key]; R = np.array(L['mount_R']); t = (np.array(L['mount_t_mm']) - np.array(origin_mm)) * 1e-3
    if L['mirror_x']: R = M @ R @ M; t = M @ (t + np.array(origin_mm) * 1e-3) - np.array(origin_mm) * 1e-3 * np.array([-1, 1, 1]) * 0 - 0 * t
    if L['mirror_x']:
        t = M @ (np.array(L['mount_t_mm']) * 1e-3) - np.array(origin_mm) * 1e-3   # mirror in the stack frame, then make module-local
    return so101(parent, pre, R, t, L['mirror_x'], group == 'legs', merged)

FOOTMESH = '/home/claude/ronin_mjcf_v073r/meshes/'
def attach_feet():
    for s in 'RL':
        for nm, bn in [(f'legs_ankle_housing_{s}', f'leg{s}_gripper'), (f'legs_foot_{s}', f'leg{s}_moving_jaw_so101_v1')]:
            n = NODES[bn]; m = trimesh.load(FOOTMESH + nm + '.stl'); save_mesh(nm, m)
            mass = 25.57 * 1.24 * 0.583 / 1000 if 'ankle' in nm else 83.99 * 1.24 * 0.583 / 1000
            n.vis.append((nm, np.zeros(3), np.array([1, 0, 0, 0.]), 'dark' if 'foot' in nm else 'print'))
            c = m.bounds.mean(0); e = m.extents
            n.add_inertia(mass, c, mass / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2]))
            if 'foot' in nm:
                lo, hi = m.bounds
                # sole: bottom 5 mm of the foot in the jaw frame is not axis aligned -> take it from the v073r MJCF
                n.sites.append(('sole_' + s, None))

def all_nodes(root):
    out = [root]
    for k in root.kids: out += all_nodes(k)
    return out

# ---------------- module builders ----------------
def dock_module(parent=None):
    n = Node('dock', parent)
    for p in ['dock', 'dock_sled_pi', 'dock_ref_pi5']: static_part(n, 'desk', p, (0, 0, 0))
    return n, np.array([0, 0, 0.050])            # top lock
def robu_module(parent, lock_xyz, lock_name):
    body = Node('robu_body', parent, lock_xyz, joint=None); body.lock = lock_name
    off = (0, 0, 50)
    for p in ['robu_03_body', 'robu_04_body_lid', 'robu_05_bearing_collar', 'robu_07_pan_pinion', 'robu_13_arm_left',
              'robu_14_arm_right', 'robu_15_katana', 'robu_ref_bearing_6806', 'robu_ref_pan_servo', 'robu_ref_robu_esp32']:
        static_part(body, 'desk', p, off)
    neck_z = 0.0715     # centre of the 6806 bearing above the lock
    head = Node('robu_head', body, (0, 0, neck_z), joint=dict(name='robu_neck_yaw', axis=np.array([0, 0, 1.0]), range=np.deg2rad([-90, 90])))
    for p in ['robu_06_neck_gear', 'robu_08_head', 'robu_09_head_back_cover', 'robu_10a_face_dual_round', 'robu_11a_cam_carrier_picam',
              'robu_12_crest', 'robu_ref_picam3', 'robu_ref_round_displays']:
        static_part(head, 'desk', p, (0, 0, 50 + neck_z * 1000))
    return body
def torso_module(parent, lock_xyz, lock_name, arm_pose):
    t = Node('torso', parent, lock_xyz); t.lock = lock_name
    for p in ['torso_core', 'torso_hatch', 'torso_ref_battery_3s', 'torso_ref_bus_hub', 'torso_ref_pi5', 'torso_shoulder_L', 'torso_shoulder_R', 'torso_sode_L', 'torso_sode_R']:
        static_part(t, 'desk_bimanual', p, (0, 0, 50))
    for s in 'RL': limb(t, arm_pose, f'so101_arm_{s}', f'arm{s}_', (0, 0, 0))
    return t, np.array([0, 0, 0.152])
def legs_module(parent=None):
    p = Node('pelvis', parent)
    static_part(p, 'humanoid', 'legs_pelvis', (0, 0, 0), src='/home/claude/out_v073r/legs_pelvis_v073r_world_mm.stl')
    static_part(p, 'humanoid', 'legs_hip_armour', (0, 0, 0))
    static_part(p, 'humanoid', 'legs_ref_bus_imu', (0, 0, 0), src='/home/claude/out_v073/legs_ref_bus_imu_v073_world_mm.stl')
    for s in 'RL': limb(p, 'legs', f'so101_leg_{s}', f'leg{s}_', (0, 0, 0), merged=True)
    return p, np.array([0, -0.011, 0.4726])

# ---------------- writers ----------------
def rpy(q): return Rot.from_quat([q[1], q[2], q[3], q[0]]).as_euler('xyz')
def write_urdf(root, name, path):
    R = ET.Element('robot', name=name)
    for cn, c in COL.items():
        m = ET.SubElement(R, 'material', name=cn); ET.SubElement(m, 'color', rgba=s3(list(c) + [1]))
    for n in all_nodes(root):
        L = ET.SubElement(R, 'link', name=n.name)
        if n.mass > 0:
            I = ET.SubElement(L, 'inertial'); ET.SubElement(I, 'origin', xyz=s3(n.com), rpy='0 0 0')
            ET.SubElement(I, 'mass', value=f'{n.mass:.6g}')
            ET.SubElement(I, 'inertia', ixx=f'{n.I[0,0]:.6g}', iyy=f'{n.I[1,1]:.6g}', izz=f'{n.I[2,2]:.6g}', ixy=f'{n.I[0,1]:.6g}', ixz=f'{n.I[0,2]:.6g}', iyz=f'{n.I[1,2]:.6g}')
        for mesh, p, q, c in n.vis:
            for tag in ('visual', 'collision'):
                V = ET.SubElement(L, tag); ET.SubElement(V, 'origin', xyz=s3(p), rpy=s3(rpy(q)))
                G = ET.SubElement(V, 'geometry'); ET.SubElement(G, 'mesh', filename=f'meshes/{mesh}.stl')
                if tag == 'visual': ET.SubElement(V, 'material', name=c)
        if n.parent is not None:
            if n.joint:
                J = ET.SubElement(R, 'joint', name=n.joint['name'], type='revolute')
            else:
                J = ET.SubElement(R, 'joint', name=getattr(n, 'lock', f'fixed_{n.parent.name}_{n.name}'), type='fixed')
            ET.SubElement(J, 'parent', link=n.parent.name); ET.SubElement(J, 'child', link=n.name)
            ET.SubElement(J, 'origin', xyz=s3(n.pos), rpy=s3(rpy(n.quat)))
            if n.joint:
                ET.SubElement(J, 'axis', xyz=s3(n.joint['axis']))
                lim = 2.94 if n.joint['name'] != 'robu_neck_yaw' else 0.2
                ET.SubElement(J, 'limit', lower=f"{n.joint['range'][0]:.6g}", upper=f"{n.joint['range'][1]:.6g}", effort=f'{lim}', velocity='4.7')
    ET.indent(R); open(path, 'w').write('<?xml version="1.0"?>\n' + ET.tostring(R, encoding='unicode'))

def write_mjcf(root, name, path, floating, keyq=None, sole_src=None):
    X = ET.Element('mujoco', model=name)
    ET.SubElement(X, 'compiler', angle='radian', meshdir='meshes', autolimits='true')
    ET.SubElement(X, 'option', timestep='0.002', integrator='implicitfast', cone='elliptic')
    v = ET.SubElement(X, 'visual'); ET.SubElement(v, 'global', offwidth='1600', offheight='1200')
    D = ET.SubElement(X, 'default'); ET.SubElement(D, 'geom', contype='0', conaffinity='0', group='2', density='0')
    ds = ET.SubElement(D, 'default', **{'class': 'sts3215'})
    ET.SubElement(ds, 'joint', damping='0.60', frictionloss='0.052', armature='0.028')
    ET.SubElement(ds, 'position', kp='998.22', kv='2.731', forcerange='-2.94 2.94')
    A = ET.SubElement(X, 'asset')
    ET.SubElement(A, 'texture', name='grid', type='2d', builtin='checker', rgb1='.85 .85 .85', rgb2='.75 .75 .75', width='512', height='512')
    ET.SubElement(A, 'material', name='grid', texture='grid', texrepeat='8 8')
    for cn, c in COL.items(): ET.SubElement(A, 'material', name=cn, rgba=s3(list(c) + [1]))
    used = sorted({mm for n in all_nodes(root) for mm, *_ in n.vis})
    for mm in used: ET.SubElement(A, 'mesh', name=mm, file=f'{mm}.stl')
    W = ET.SubElement(X, 'worldbody')
    ET.SubElement(W, 'light', pos='0.3 -1 1.5', dir='-0.3 1 -1.5', diffuse='.8 .8 .8')
    ET.SubElement(W, 'geom', name='floor', type='plane', size='2 2 .05', material='grid', contype='1', conaffinity='1', group='0')
    acts = []
    def emit(n, parent_el):
        b = ET.SubElement(parent_el, 'body', name=n.name, pos=s3(n.pos), quat=s3(n.quat))
        if n.parent is None and floating: ET.SubElement(b, 'freejoint', name='root')
        if hasattr(n, 'lock'): ET.SubElement(b, 'site', name=n.lock, size='0.004', rgba='1 .4 0 1')
        if n.mass > 0:
            I = n.I; ET.SubElement(b, 'inertial', pos=s3(n.com), mass=f'{n.mass:.6g}', fullinertia=s3([I[0,0], I[1,1], I[2,2], I[0,1], I[0,2], I[1,2]]))
        if n.joint:
            kw = {'class': 'sts3215'} if n.joint['name'] != 'robu_neck_yaw' else {}
            ET.SubElement(b, 'joint', name=n.joint['name'], axis=s3(n.joint['axis']), range=s3(n.joint['range']), **kw)
            acts.append(n.joint['name'])
        for i, (mm, p, q, c) in enumerate(n.vis):
            ET.SubElement(b, 'geom', name=f'{n.name}_g{i}', type='mesh', mesh=mm, pos=s3(p), quat=s3(q), material=c)
        if sole_src is not None and n.name in sole_src:
            g = sole_src[n.name]
            ET.SubElement(b, 'geom', name=g['name'], type='box', size=s3(g['size']), pos=s3(g['pos']), quat=s3(g['quat']),
                          contype='1', conaffinity='1', group='3', rgba='1 0 0 .3', friction='0.9 0.01 0.001')
        for k in n.kids: emit(k, b)
    emit(root, W)
    AC = ET.SubElement(X, 'actuator')
    for j in acts:
        if j == 'robu_neck_yaw': ET.SubElement(AC, 'position', name=j, joint=j, kp='2', kv='0.05', forcerange='-0.2 0.2')
        else: ET.SubElement(AC, 'position', name=j, joint=j, **{'class': 'sts3215'})
    ET.indent(X); open(path, 'w').write(ET.tostring(X, encoding='unicode'))
    return acts

def sole_boxes():
    m = mujoco.MjModel.from_xml_path('/home/claude/ronin_mjcf_v073r/ronin_humanoid.xml'); out = {}
    for s in 'RL':
        g = m.geom(f'sole_{s}').id
        out[f'leg{s}_moving_jaw_so101_v1'] = dict(name=f'sole_{s}', size=m.geom_size[g], pos=m.geom_pos[g], quat=m.geom_quat[g])
    return out

STACKS = {}
def build(stack):
    global NODES
    if stack == 'desk_companion':
        root, top = dock_module(); robu_module(root, top, 'twistlock_dock_robu'); floating = False
    elif stack == 'desk_bimanual':
        root, top = dock_module(); t, ttop = torso_module(root, top, 'twistlock_dock_torso', 'torso_work'); robu_module(t, ttop, 'twistlock_torso_robu'); floating = False
    elif stack == 'biped':
        root, top = legs_module(); robu_module(root, top, 'twistlock_pelvis_robu'); floating = True
    elif stack == 'humanoid':
        root, top = legs_module(); t, ttop = torso_module(root, top, 'twistlock_pelvis_torso', 'torso_relaxed'); robu_module(t, ttop, 'twistlock_torso_robu'); floating = True
    NODES = {n.name: n for n in all_nodes(root)}
    if 'legR_base' in NODES: attach_feet()
    write_urdf(root, f'ronin_{stack}', f'{OUT}/ronin_{stack}.urdf')
    write_mjcf(root, f'ronin_{stack}', f'{OUT}/ronin_{stack}.xml', floating, sole_src=sole_boxes() if floating else None)
    add_keys(stack)
    return root

def add_keys(stack):
    path = f'{OUT}/ronin_{stack}.xml'; m = mujoco.MjModel.from_xml_path(path)
    def key(name, sets, z=0.0):
        q = m.qpos0.copy()
        if m.jnt_type[0] == 0: q[2] = z
        for j, v in sets.items(): q[m.jnt_qposadr[m.joint(j).id]] = v
        c = [q[m.jnt_qposadr[m.actuator_trnid[a, 0]]] for a in range(m.nu)]
        return f'    <key name="{name}" qpos="{s3(q)}" ctrl="{s3(c)}" />'
    def limbq(group, pre_fmt):
        out = {}
        for s in 'RL':
            L = PL['limbs'][group][pre_fmt.format(s=s)[0]]
            for j, v in L['q_deg'].items(): out[pre_fmt.format(s=s)[1] + j] = np.deg2rad(-v if L['mirror_x'] else v)
        return out
    legs = {}
    for s in 'RL':
        L = PL['limbs']['legs'][f'so101_leg_{s}']
        for j, v in L['q_deg'].items(): legs[f'leg{s}_{j}'] = np.deg2rad(-v if L['mirror_x'] else v)
    def arms(group, override=None):
        out = {}
        for s in 'RL':
            L = PL['limbs'][group][f'so101_arm_{s}']; qd = dict(L['q_deg'])
            if override: qd.update(override)
            for j, v in qd.items(): out[f'arm{s}_{j}'] = np.deg2rad(-v if L['mirror_x'] else v)
        return out
    keys = []
    if stack == 'desk_companion': keys.append(key('home', {}))
    if stack == 'desk_bimanual': keys += [key('work', arms('torso_work'))]
    if stack == 'biped': keys.append(key('stance', legs, -0.010))
    if stack == 'humanoid':
        keys += [key('stance_walk_arms', {**legs, **arms('torso_relaxed', dict(shoulder_pan=91.2, shoulder_lift=45, elbow_flex=-30))}, -0.010),
                 key('stance_relaxed_arms', {**legs, **arms('torso_relaxed')}, -0.010)]
    x = open(path).read().replace('</mujoco>', '  <keyframe>\n' + '\n'.join(keys) + '\n  </keyframe>\n</mujoco>')
    open(path, 'w').write(x)

if __name__ == '__main__':
    for st in ['desk_companion', 'desk_bimanual', 'biped', 'humanoid']:
        build(st)
        m = mujoco.MjModel.from_xml_path(f'{OUT}/ronin_{st}.xml'); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
        print(f'{st:15s} bodies {m.nbody-1:3d} joints {m.njnt:3d} mass {m.body_subtreemass[0]*1000:6.0f} g  CoM {np.round(d.subtree_com[0]*1000,1)}')
