#!/usr/bin/env python3
"""Build the organized v2 SNU GOM URDF (arms + 6 mm longer hip links).

Inputs (all in this package, edit the CSVs, not the URDF):
  source/v2/final_assembly.urdf      raw Onshape export "FINAL ASSEMBLY v2", unmodified
  source/v2/hip_patch.json           revised hip from tools/v2_hip_patch.py
  config/v2/part_names.csv           raw link -> part name / rigid body / kind (+ geometry check)
  config/v2/component_masses.csv     per-part mass estimates (authoritative)
  config/v2/additional_masses.csv    non-CAD allowances (battery, wiring, ...)
  config/v2/joint_parameters.csv     joint limits, placeholders for effort/speed
Outputs:
  urdf/snu_gom_v2.urdf, urdf/snu_gom_v2_relative.urdf, meshes/v2/*.stl,
  docs/v2/*.csv, docs/v2/VALIDATION.txt

The v1 model (urdf/snu_gom_preview*.urdf, meshes/*.stl, config/*.csv) is not
touched, so existing policies and recorded hashes stay reproducible.

Requires numpy and scipy only. First build needs the raw export meshes:
  python tools/build_v2.py --raw-meshes <unzipped final_assembly/meshes>
Later rebuilds read meshes/v2 through source/v2/mesh_filename_map.csv:
  python tools/build_v2.py
"""
import argparse, copy, csv, hashlib, json, shutil, warnings
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

P = Path(__file__).resolve().parents[1]
SRC, CFG, OUT_MESH, DOCS = P / 'source/v2', P / 'config/v2', P / 'meshes/v2', P / 'docs/v2'
PKG = 'package://snu_gom_description/'

# Raw (exported) joint -> (organized joint, rigid body it moves). +Y = robot left.
MAPPING = {
    'yaw': ('neck_yaw_joint', 'neck_yaw_link'),
    'pitch': ('neck_pitch_joint', 'head_link'),
    'revolute_1': ('right_hip_yaw_joint', 'right_hip_yaw_link'),
    'revolute_3': ('right_hip_roll_joint', 'right_hip_roll_link'),
    'revolute_6': ('right_hip_pitch_joint', 'right_thigh_link'),
    'revolute_5': ('right_knee_pitch_joint', 'right_shank_link'),
    'revolute_4': ('right_ankle_pitch_joint', 'right_foot_link'),
    'revolute_2': ('left_hip_yaw_joint', 'left_hip_yaw_link'),
    'revolute_7': ('left_hip_roll_joint', 'left_hip_roll_link'),
    'revolute_10': ('left_hip_pitch_joint', 'left_thigh_link'),
    'revolute_9': ('left_knee_pitch_joint', 'left_shank_link'),
    'revolute_8': ('left_ankle_pitch_joint', 'left_foot_link'),
    # Arms: exported as Onshape planar mates (2 slides + 1 spin). The spin axis lies on
    # the shoulder servo horn axis (checked against the leg XL330s), so it becomes the joint.
    '평면_11_2': ('left_shoulder_joint', 'left_arm_link'),
    '평면_8_2': ('right_shoulder_joint', 'right_arm_link'),
}
# Paw shells are exported on their own free spin joint off the ankle servo, coaxial with
# the ankle. They are the paw around the foot, so they are fixed to the foot instead.
COUPLED = {'축회전하기_1': 'revolute_4', '축회전하기_3': 'revolute_8'}
# Collision boxes: one per listed part kind / name suffix (part-local mesh-aligned box).
BOX_KINDS = {'leg_motor', 'arm_motor'}
BOX_SUFFIX = ('_paw_shell', '_foot_plate', '_inner_plate', '_outer_plate', '_spacer', '_arm',
              '_shoulder_bracket', '_rail', 'head_shell', 'neck_yaw_motor_part_01', 'neck_pitch_motor_part_01')


def fmt(v): return ' '.join(f'{x:.12g}' for x in np.ravel(v))
def tf(e):
    o = e.find('origin') if e is not None else None; M = np.eye(4)
    if o is not None:
        M[:3, 3] = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
        M[:3, :3] = Rotation.from_euler('xyz', np.fromstring(o.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return M
def set_origin(e, M):
    with warnings.catch_warnings():
        warnings.simplefilter('ignore'); rpy = Rotation.from_matrix(M[:3, :3]).as_euler('xyz')
    o = e.find('origin')
    if o is None: o = ET.SubElement(e, 'origin')
    o.set('xyz', fmt(M[:3, 3])); o.set('rpy', fmt(rpy))
def inertia(e):
    a = {k: float(v) for k, v in e.attrib.items()}
    return np.array([[a['ixx'], a['ixy'], a['ixz']], [a['ixy'], a['iyy'], a['iyz']], [a['ixz'], a['iyz'], a['izz']]])
def read_csv(p):
    with open(p, encoding='utf-8') as f: return list(csv.DictReader(f))
def write_csv(p, rows):
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

DT = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
def stl_triangles(path):
    data = Path(path).read_bytes(); n = int.from_bytes(data[80:84], 'little')
    assert len(data) == 84 + 50 * n, f'{path} is not a binary STL'
    return np.frombuffer(data, dtype=DT, offset=84)['vertices'].astype(float)
def volume_centroid(tri):
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]; v = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6
    return (v[:, None] * (a + b + c) / 4).sum(0) / v.sum(), v.sum()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--raw-meshes', type=Path, help='raw export meshes folder (first build only)')
    args = ap.parse_args()

    root = ET.parse(SRC / 'final_assembly.urdf').getroot()
    LINKS = {e.get('name'): e for e in root.findall('link')}
    JOINTS = {e.get('name'): e for e in root.findall('joint')}
    children = {n: [] for n in LINKS}
    for j in JOINTS.values(): children[j.find('parent').get('link')].append(j)
    parts = read_csv(CFG / 'part_names.csv'); PART = {r['raw_link']: r for r in parts}
    assert len({r['part'] for r in parts}) == len(parts), 'duplicate part names'
    assert set(PART) == {n for n, l in LINKS.items() if l.find('visual') is not None}, \
        'part_names.csv does not cover exactly the exported bodies'

    map_path = SRC / 'mesh_filename_map.csv'
    old_map = {r['raw_mesh']: r['mesh'] for r in read_csv(map_path)} if map_path.exists() else {}
    def raw_mesh_path(fn):
        if args.raw_meshes and (args.raw_meshes / fn).exists(): return args.raw_meshes / fn
        assert fn in old_map, f'{fn}: pass --raw-meshes on the first build'
        return OUT_MESH / old_map[fn]

    LEVEL = {}  # paw shell seating angle about the ankle axis (set in step 2b)

    def fk(q, src_joints):
        T = {'root': np.eye(4)}
        def rec(n):
            for j in children[n]:
                c = j.find('child').get('link'); A = tf(src_joints[j.get('name')])
                name = COUPLED.get(j.get('name'), j.get('name'))
                if name in MAPPING:
                    ax = np.fromstring(j.find('axis').get('xyz'), sep=' '); B = np.eye(4)
                    angle = q.get(MAPPING[name][0], 0) + LEVEL.get(j.get('name'), 0)
                    B[:3, :3] = Rotation.from_rotvec(ax / np.linalg.norm(ax) * angle).as_matrix(); A = A @ B
                T[c] = T[n] @ A; rec(c)
        rec('root'); return T

    # 1. Geometry check of the raw export against the part table (catches re-exports that
    #    shuffle Onshape's auto-generated link names, which happened between v1 and v2).
    patch = json.loads((SRC / 'hip_patch.json').read_text(encoding='utf-8'))
    replaced = {d['raw_green_link'] for d in patch['sides'].values()}
    T_raw = fk({}, JOINTS); worst = 0
    for n, r in PART.items():
        if n in replaced and not args.raw_meshes: continue  # old mesh not kept; checked on first build
        tri = np.concatenate([stl_triangles(raw_mesh_path(v.find('geometry/mesh').get('filename').split('/')[-1]))
                              @ (T_raw[n] @ tf(v))[:3, :3].T + (T_raw[n] @ tf(v))[:3, 3] for v in LINKS[n].findall('visual')])
        c, _ = volume_centroid(tri); d = np.linalg.norm(c * 1000 - [float(r[k]) for k in ('x_mm', 'y_mm', 'z_mm')])
        worst = max(worst, d); assert d < 0.5, f'{n} ({r["part"]}) is {d:.2f} mm from its table position'

    # 2. Hip patch: longer roll->pitch links, hip pitch motors and everything below moved 6 mm out.
    SJ = dict(JOINTS); patched_mesh = {}
    for side, d in patch['sides'].items():
        j = copy.deepcopy(JOINTS[d['raw_pitch_joint']]); o = j.find('origin')
        o.set('xyz', d['pitch_joint_origin_new']['xyz']); o.set('rpy', d['pitch_joint_origin_new']['rpy']); SJ[j.get('name')] = j
        patched_mesh[d['raw_green_link']] = (d['mesh'], d['inertial'])
        assert hashlib.sha256((OUT_MESH / d['mesh']).read_bytes()).hexdigest() == d['mesh_sha256'], \
            f"{d['mesh']} differs from hip_patch.json: rerun tools/v2_hip_patch.py"

    # 2b. Paw shells: their Onshape mate is a free spin about the ankle axis, so the export
    #     leaves each shell at an arbitrary pitch (sole tilted ~2-3 deg). Seat each shell flush:
    #     rotate it about the ankle axis until its flat sole is parallel to the foot plate's.
    #     "Sole" = the largest flat downward face (shell: 36 x 49 mm pad; plate: its underside).
    #     Averaging every downward triangle instead mixes in the shell's rounded rim and
    #     left ~1 deg of tilt.
    T1 = fk({}, SJ)
    def sole_normal(n):
        tri = np.concatenate([stl_triangles(raw_mesh_path(v.find('geometry/mesh').get('filename').split('/')[-1]))
                              @ (T1[n] @ tf(v))[:3, :3].T + (T1[n] @ tf(v))[:3, 3] for v in LINKS[n].findall('visual')])
        w = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); unit = w / np.linalg.norm(w, axis=1, keepdims=True).clip(1e-15)
        down = unit[:, 2] < -0.95
        keys, group = np.unique(np.round(unit[down], 4), axis=0, return_inverse=True)
        area = np.bincount(group.ravel(), weights=np.linalg.norm(w[down], axis=1))
        v = w[down][group.ravel() == area.argmax()].sum(0); return v / np.linalg.norm(v)
    seat_report = {}
    for jn, ankle in COUPLED.items():
        shell = JOINTS[jn].find('child').get('link'); foot = JOINTS[ankle].find('child').get('link')
        ax = T1[shell][:3, :3] @ np.fromstring(JOINTS[jn].find('axis').get('xyz'), sep=' '); ax /= np.linalg.norm(ax)
        a, b = sole_normal(shell), sole_normal(foot)
        a, b = a - (a @ ax) * ax, b - (b @ ax) * ax
        LEVEL[jn] = float(np.arctan2(ax @ np.cross(a, b), a @ b))
        seat_report[PART[shell]['part']] = round(float(np.degrees(LEVEL[jn])), 3)
    T0 = fk({}, SJ)

    # 3. Rigid grouping from the joint tree; must agree with the table.
    GROUP = {'root': 'base_link'}
    def walk(n):
        for j in children[n]:
            c = j.find('child').get('link'); GROUP[c] = MAPPING[j.get('name')][1] if j.get('name') in MAPPING else GROUP[n]; walk(c)
    walk('root')
    for jn, ankle in COUPLED.items():
        shell = JOINTS[jn].find('child').get('link'); GROUP[shell] = MAPPING[ankle][1]
    for n, r in PART.items(): assert GROUP[n] == r['rigid_link'], (n, GROUP[n], r['rigid_link'])

    BASE = np.eye(4); BASE[:3, 3] = T0['trunk_base_躯干底座_1__body1'][:3, 3]  # pelvis center, axes unchanged
    FRAMES = {'base_link': BASE}
    for raw, (_, link) in MAPPING.items(): FRAMES[link] = T0[JOINTS[raw].find('child').get('link')]

    masses = {r['part']: r for r in read_csv(CFG / 'component_masses.csv')}
    assert set(masses) == {r['part'] for r in parts}, set(masses) ^ {r['part'] for r in parts}
    payloads = [p for p in read_csv(CFG / 'additional_masses.csv') if p['enabled'] == '1']
    params = {r['joint']: r for r in read_csv(CFG / 'joint_parameters.csv')}

    # Mesh files: one organized file per raw mesh; shared left/right meshes drop the side prefix.
    # Meshes reused by differently named parts get an explicit shape name.
    SHARED = {'link_v2_v3_3__Body1.stl': 'leg_side_plate', 'link_to_link_v1_1__Body1.stl': 'leg_spacer',
              'xl330_m288_t1_1__Body1.stl': 'hip_xl330_motor'}
    users = {}
    for n, r in PART.items():
        if n in patched_mesh: continue  # replaced by the revised-STEP mesh; raw file unused
        vis = LINKS[n].findall('visual')
        for vi, v in enumerate(vis):
            users.setdefault(v.find('geometry/mesh').get('filename').split('/')[-1], []).append(
                r['part'] if len(vis) == 1 else f"{r['part']}_{vi + 1:02d}")
    mesh_name = {}
    for fn, ps in users.items():
        bare = {p.removeprefix('left_').removeprefix('right_') for p in ps}
        if fn in SHARED: mesh_name[fn] = SHARED[fn] + '.stl'
        elif len(ps) == 1: mesh_name[fn] = ps[0] + '.stl'
        else:
            assert len(bare) == 1, f'{fn} shared by {ps}: add it to SHARED'
            mesh_name[fn] = bare.pop() + '.stl'
    assert len(set(mesh_name.values())) == len(mesh_name), 'mesh name clash'
    assert not set(mesh_name.values()) & {m for m, _ in patched_mesh.values()}, 'raw mesh would overwrite hip patch'
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    for fn, out in mesh_name.items():
        src = raw_mesh_path(fn)
        if src.resolve() != (OUT_MESH / out).resolve(): shutil.copyfile(src, OUT_MESH / out)

    R = ET.Element('robot', name='snu_gom_v2')
    R.append(ET.Comment(' GENERATED by tools/build_v2.py from source/v2 + config/v2. Do not hand-edit. '
                        'PREVIEW MODEL: estimated masses, temporary limits, approximate collision boxes. '
                        'Read docs/v2/V2_CHANGES.md. '))
    ET.SubElement(R, 'link', name='base_reference')
    j = ET.SubElement(R, 'joint', name='base_reference_joint', type='fixed')
    ET.SubElement(j, 'parent', link='base_reference'); ET.SubElement(j, 'child', link='base_link'); set_origin(j, np.eye(4))
    part_map, body_stats, visual_T, n_boxes = [], [], {}, 0
    for g in FRAMES:
        out = ET.SubElement(R, 'link', name=g); inv = np.linalg.inv(FRAMES[g]); terms, boxes = [], []
        for n in sorted((n for n in PART if GROUP[n] == g), key=lambda n: (not n.startswith('shell0'), PART[n]['part'])):
            pr = PART[n]; rel = inv @ T0[n]; iner = LINKS[n].find('inertial'); m = float(masses[pr['part']]['mass_kg'])
            if n in patched_mesh:
                pi = patched_mesh[n][1]; raw_m = pi['mass']; com = np.eye(4); com[:3, 3] = pi['com']
                Ir = np.array([[pi['ixx'], pi['ixy'], pi['ixz']], [pi['ixy'], pi['iyy'], pi['iyz']], [pi['ixz'], pi['iyz'], pi['izz']]])
            else:
                raw_m = float(iner.find('mass').get('value')); com = tf(iner); Ir = inertia(iner.find('inertia'))
            A = rel @ com; terms.append((m, A[:3, 3], A[:3, :3] @ Ir @ A[:3, :3].T * (m / raw_m)))
            vis = LINKS[n].findall('visual')
            for vi, v in enumerate(vis):
                fn = v.find('geometry/mesh').get('filename').split('/')[-1]
                mfile = patched_mesh[n][0] if n in patched_mesh else mesh_name[fn]
                vname = pr['part'] if len(vis) == 1 else f"{pr['part']}_{vi + 1:02d}"
                A = rel @ tf(v); ve = ET.SubElement(out, 'visual', name=vname); set_origin(ve, A)
                ge = ET.SubElement(ve, 'geometry'); ET.SubElement(ge, 'mesh', filename=PKG + 'meshes/v2/' + mfile)
                if v.find('material') is not None: ve.append(copy.deepcopy(v.find('material')))
                visual_T[(n, vi)] = (g, A)
                part_map.append(dict(part=pr['part'], visual=vname, rigid_link=g, kind=pr['kind'], mesh='meshes/v2/' + mfile,
                                     raw_link=n, raw_mesh=fn))
                if pr['kind'] in BOX_KINDS or pr['part'].endswith(BOX_SUFFIX):
                    pts = stl_triangles(OUT_MESH / mfile).reshape(-1, 3)
                    if pr['part'].endswith('_paw_shell'):
                        # The shell's real ground contact is one flat pad (36 x 49 mm) with a rounded
                        # rim around it, so it gets two boxes in the shell mesh frame (whose -Z face
                        # is the pad). 1) Sole box = the pad footprint, bottom on the pad: listed first,
                        # it is the foot contract (support polygon, sole height) used by the walking
                        # code. 2) Rim box = full shell footprint, bottom raised to the lowest point of
                        # the outline, so the rim only touches when the foot tips far over.
                        # The old single box was the whole shell's footprint (70 x 85 mm, ~3.4x the
                        # real pad), which let the policy balance on edges the real foot lacks.
                        lo, hi = pts.min(0), pts.max(0)
                        unit = np.cross(pts.reshape(-1, 3, 3)[:, 1] - pts.reshape(-1, 3, 3)[:, 0],
                                        pts.reshape(-1, 3, 3)[:, 2] - pts.reshape(-1, 3, 3)[:, 0])
                        pad = pts.reshape(-1, 3, 3)[(unit[:, 2] < 0) & (np.abs(pts.reshape(-1, 3, 3)[:, :, 2] - lo[2]).max(1) < 1e-6)]
                        assert len(pad) >= 2, 'paw shell has no flat pad on its -Z face'
                        plo, phi = pad.reshape(-1, 3).min(0), pad.reshape(-1, 3).max(0)
                        outline = pts[(pts[:, 0] < lo[0] + 1e-3) | (pts[:, 0] > hi[0] - 1e-3) |
                                      (pts[:, 1] < lo[1] + 1e-3) | (pts[:, 1] > hi[1] - 1e-3)]
                        rim = outline[:, 2].min()
                        for suffix, blo, bhi in [('', np.r_[plo[:2], lo[2]], np.r_[phi[:2], hi[2]]),
                                                 ('_rim', np.r_[lo[:2], rim], hi)]:
                            B = A.copy(); B[:3, 3] = A[:3, :3] @ ((blo + bhi) / 2) + A[:3, 3]
                            boxes.append((pr['part'] + suffix, B, bhi - blo))
                        continue
                    else:
                        lo, hi = pts.min(0), pts.max(0)
                        B = A.copy(); B[:3, 3] = A[:3, :3] @ ((lo + hi) / 2) + A[:3, 3]
                    boxes.append((pr['part'], B, hi - lo))
        if not boxes:  # link with only small printed parts: one conservative envelope
            pts = np.concatenate([stl_triangles(OUT_MESH / (patched_mesh[n][0] if n in patched_mesh else
                                  mesh_name[v.find('geometry/mesh').get('filename').split('/')[-1]])).reshape(-1, 3)
                                  @ (inv @ T0[n] @ tf(v))[:3, :3].T + (inv @ T0[n] @ tf(v))[:3, 3]
                                  for n in PART if GROUP[n] == g for v in LINKS[n].findall('visual')])
            B = np.eye(4); B[:3, 3] = (pts.min(0) + pts.max(0)) / 2; boxes.append((g + '_envelope', B, np.ptp(pts, 0)))
        for p in payloads:
            if p['rigid_link'] != g: continue
            m = float(p['mass_kg']); x = np.array([float(p[k]) for k in ('x_m', 'y_m', 'z_m')])
            sx, sy, sz = (float(p[k]) for k in ('size_x_m', 'size_y_m', 'size_z_m'))
            terms.append((m, x, m / 12 * np.diag([sy * sy + sz * sz, sx * sx + sz * sz, sx * sx + sy * sy])))
        mass = sum(t[0] for t in terms); c = sum(m * x for m, x, _ in terms) / mass
        I = sum(J + m * ((x - c) @ (x - c) * np.eye(3) - np.outer(x - c, x - c)) for m, x, J in terms)
        eig = np.linalg.eigvalsh(I); assert eig.min() > 0 and eig[-1] <= eig[:2].sum() + 1e-12, g
        ie = ET.Element('inertial'); A = np.eye(4); A[:3, 3] = c; set_origin(ie, A)
        ET.SubElement(ie, 'mass', value=fmt([mass]))
        ET.SubElement(ie, 'inertia', **{k: f'{v:.12g}' for k, v in zip(('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'),
                                                                      (I[0, 0], I[0, 1], I[0, 2], I[1, 1], I[1, 2], I[2, 2]))})
        out.insert(0, ie)
        for i, (name, B, size) in enumerate(boxes):
            ce = ET.SubElement(out, 'collision', name=f'{name}_collision'); set_origin(ce, B)
            ET.SubElement(ET.SubElement(ce, 'geometry'), 'box', size=fmt(size))
        n_boxes += len(boxes)
        body_stats.append(dict(link=g, mass_kg=f'{mass:.9g}', com_x_m=f'{c[0]:.9g}', com_y_m=f'{c[1]:.9g}', com_z_m=f'{c[2]:.9g}',
                               parts=len([n for n in PART if GROUP[n] == g]), collision_boxes=len(boxes)))

    for raw, (name, child) in MAPPING.items():
        src = JOINTS[raw]; parent = GROUP[src.find('parent').get('link')]
        j = ET.SubElement(R, 'joint', name=name, type='revolute')
        ET.SubElement(j, 'parent', link=parent); ET.SubElement(j, 'child', link=child)
        set_origin(j, np.linalg.inv(FRAMES[parent]) @ FRAMES[child])
        ax = np.fromstring(src.find('axis').get('xyz'), sep=' '); ET.SubElement(j, 'axis', xyz=fmt(ax / np.linalg.norm(ax)))
        p = params[name]; lo, hi = np.deg2rad([float(p['lower_deg']), float(p['upper_deg'])]); assert lo < hi
        ET.SubElement(j, 'limit', lower=fmt([lo]), upper=fmt([hi]), effort=p['effort_nm'], velocity=p['velocity_rad_s'])
        ET.SubElement(j, 'dynamics', damping=p['damping_nms_rad'], friction=p['friction_nm'])
    assert set(params) == {v[0] for v in MAPPING.values()}, set(params) ^ {v[0] for v in MAPPING.values()}

    ET.indent(R, space='  ')
    (P / 'urdf').mkdir(exist_ok=True)
    ET.ElementTree(R).write(P / 'urdf/snu_gom_v2.urdf', encoding='utf-8', xml_declaration=True)
    rel = copy.deepcopy(R)
    for m in rel.iter('mesh'): m.set('filename', m.get('filename').replace(PKG, '../'))
    ET.ElementTree(rel).write(P / 'urdf/snu_gom_v2_relative.urdf', encoding='utf-8', xml_declaration=True)

    # FK equivalence against the patched raw export, neutral + 20 random poses.
    kids2 = {}
    for j in R.findall('joint'): kids2.setdefault(j.find('parent').get('link'), []).append(j)
    def fk_new(q):
        T = {'base_reference': np.eye(4)}
        def rec(n):
            for j in kids2.get(n, []):
                A = tf(j)
                if j.get('type') == 'revolute':
                    B = np.eye(4); B[:3, :3] = Rotation.from_rotvec(np.fromstring(j.find('axis').get('xyz'), sep=' ') * q.get(j.get('name'), 0)).as_matrix(); A = A @ B
                T[j.find('child').get('link')] = T[n] @ A; rec(j.find('child').get('link'))
        rec('base_reference'); return T
    shells = {JOINTS[j].find('child').get('link') for j in COUPLED}
    rng = np.random.default_rng(330); err = shell_err = 0
    for t in range(21):
        q = {name: float(rng.uniform(-.3, .3)) if t else 0.0 for name in params}; a = fk(q, SJ); b = fk_new(q)
        for (n, vi), (g, A) in visual_T.items():
            e = float(np.abs(np.linalg.inv(BASE) @ a[n] @ tf(LINKS[n].findall('visual')[vi]) - b[g] @ A).max())
            if n in shells: shell_err = max(shell_err, e)
            else: err = max(err, e)
    assert err < 1e-8, err
    # Paw shells: raw spin axis vs ankle axis differ by export round-off only.
    assert shell_err < 5e-6, shell_err
    total = sum(float(r['mass_kg']) for r in masses.values()) + sum(float(p['mass_kg']) for p in payloads)
    ser = sum(float(l.find('inertial/mass').get('value')) for l in R.findall('link') if l.find('inertial') is not None)
    assert abs(ser - total) < 1e-9

    write_csv(map_path, [dict(raw_mesh=a, mesh=b) for a, b in sorted(mesh_name.items())])
    write_csv(DOCS / 'part_name_map.csv', part_map)
    write_csv(DOCS / 'rigid_body_masses.csv', body_stats)
    rep = (f"V2 BUILD VALIDATION (tools/build_v2.py)\n"
           f"Raw export bodies matched to config/v2/part_names.csv by geometry: {len(PART)} (worst {worst:.3f} mm)\n"
           f"Hip patch: {', '.join(f'{s} pitch joint moved {d['pitch_motor_shift_mm']['applied']} mm' for s, d in patch['sides'].items())}\n"
           f"Paw shells seated flush with the foot plate (rotation about ankle axis, deg): {seat_report}\n"
           f"Physical rigid bodies: {len(FRAMES)}; revolute joints: {len(MAPPING)}; prismatic: 0; continuous: 0\n"
           f"Visual instances: {len(part_map)}; collision boxes: {n_boxes}\n"
           f"CAD part mass: {sum(float(r['mass_kg']) for r in masses.values()):.4f} kg; allowances: "
           f"{sum(float(p['mass_kg']) for p in payloads):.4f} kg ({len(payloads)} enabled); total {total:.4f} kg\n"
           f"FK equivalence vs patched raw export: 21 poses x {len(part_map)} visuals, max matrix error {err:.2e} "
           f"(paw shells, raw spin axis vs ankle axis: {shell_err:.1e})\n"
           f"All rigid-body inertia tensors positive definite and satisfy the triangle inequality.\n"
           f"NOT VALIDATED here: physics import, balance, walking, real masses, servo signs/IDs, mechanical limits.\n")
    (DOCS / 'VALIDATION.txt').write_text(rep, encoding='utf-8'); print(rep)


if __name__ == '__main__':
    main()
