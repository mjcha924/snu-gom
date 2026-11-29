#!/usr/bin/env python3
"""Derive the v2 hip patch from the revised Onshape hip STEP.

The FINAL ASSEMBLY v2 URDF export still carries the old (short) hip roll->pitch
links. The revised skeleton STEP lengthens only those two green links, which
moves each hip pitch motor and everything below it farther from the centerline.

This one-time importer:
  1. reads every solid in the STEP with its name and color,
  2. registers the STEP frame onto the raw URDF frame using the unchanged parts
     (pelvis bridge, hip yaw motors, bearings, yaw->roll brackets, roll motors),
  3. per side, re-anchors on the hip roll motor (the green link is bolted to its
     horn) to remove sub-millimetre registration noise,
  4. writes each new green link mesh in its raw link's visual frame, and
  5. measures the new hip pitch motor pose, i.e. the new fixed-joint origin.

Outputs (consumed by tools/build_v2.py, which needs only numpy/scipy):
  meshes/v2/<side>_hip_roll_to_pitch_link.stl
  source/v2/hip_patch.json

Requires: numpy scipy trimesh rtree cadquery-ocp  (NOT needed to rebuild).
Usage, from snu_gom_description/:
  python tools/v2_hip_patch.py --raw-meshes <unzipped final_assembly/meshes>
"""
import argparse, hashlib, json, os, tempfile
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorType
from OCP.TDF import TDF_ChildIterator, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE

P = Path(__file__).resolve().parents[1]
SRC = P / 'source/v2'

# Raw export link names (this export only). Side: robot frame, +Y = robot left.
RAW = {
    'right': dict(green='xl330_1__body1', pitch_motor='pitch1_1__body1', pitch_joint='fastened_11',
                  roll_motor='xl330_m288_t1_1__body1'),
    'left': dict(green='pitch2_1__body1', pitch_motor='xl3302_1__body1', pitch_joint='fastened_18',
                 roll_motor='xl330_m288_t1_1__body1_3'),
}
# Unchanged parts used for the global registration: STEP name fragment -> raw link per side.
ANCHORS = {
    'xl330-m288-t1': None,  # yaw and roll motors, resolved by position below
    '16×22×4': ('轴承16_22_4_1__body1_1', '轴承16_22_4_1__body1'),
    'errored_part2': ('errored_part2___솔리드_모서리_v1_1__body1', 'errored_part2___솔리드_모서리_v1_1__body1_1'),
    'bearing_roll': ('bearing_roll_轴承滚轮_1__body1_1', 'bearing_roll_轴承滚轮_1__body1'),
}


def T(o):
    M = np.eye(4)
    if o is not None:
        M[:3, 3] = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
        M[:3, :3] = Rotation.from_euler('xyz', np.fromstring(o.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return M


def load_urdf(path):
    r = ET.parse(path).getroot()
    links = {l.get('name'): l for l in r.findall('link')}
    joints = {j.get('name'): j for j in r.findall('joint')}
    kids = {}
    for j in joints.values():
        kids.setdefault(j.find('parent').get('link'), []).append(j)
    W = {}
    def walk(n, M):
        W[n] = M
        for j in kids.get(n, []):
            walk(j.find('child').get('link'), M @ T(j.find('origin')))
    walk('root', np.eye(4))
    return links, joints, W


def link_mesh(links, W, name, mesh_dir):
    parts = []
    for v in links[name].findall('visual'):
        m = trimesh.load(mesh_dir / v.find('geometry/mesh').get('filename').split('/')[-1], force='mesh')
        parts.append(m.apply_transform(W[name] @ T(v.find('origin'))))
    return trimesh.util.concatenate(parts)


def step_parts(path):
    doc = TDocStd_Document(TCollection_ExtendedString('doc'))
    reader = STEPCAFControl_Reader(); reader.SetColorMode(True); reader.SetNameMode(True)
    assert reader.ReadFile(str(path)) == 1, 'cannot read STEP'
    reader.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    def name(l):
        a = TDataStd_Name()
        return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else ''
    def color(shape):
        c = Quantity_Color()
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if ct.GetColor(shape, t, c):
                return (c.Red(), c.Green(), c.Blue())
        e = TopExp_Explorer(shape, TopAbs_FACE)
        while e.More():
            for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
                if ct.GetColor(e.Current(), t, c):
                    return (c.Red(), c.Green(), c.Blue())
            e.Next()
        return None
    out = []; tmp = tempfile.mkdtemp()
    def walk(label, loc, assembly):
        ref = label
        if st.IsReference_s(label):
            ref = TDF_Label(); st.GetReferredShape_s(label, ref)
            loc = loc.Multiplied(st.GetLocation_s(label))
        if st.IsAssembly_s(ref):
            it = TDF_ChildIterator(ref, False)
            while it.More():
                c = it.Value(); it.Next()
                if st.IsComponent_s(c):
                    walk(c, loc, name(ref))
            return
        shape = st.GetShape_s(ref).Moved(loc)
        BRepMesh_IncrementalMesh(shape, 0.02, False, 0.2, True)  # STEP is read in mm
        f = os.path.join(tmp, f'{len(out)}.stl'); StlAPI_Writer().Write(shape, f)
        mesh = trimesh.load(f, force='mesh').apply_scale(1e-3)
        out.append(dict(name=name(ref), assembly=assembly, color=color(st.GetShape_s(ref)), mesh=mesh))
    it = TDF_ChildIterator(st.Label(), False)
    while it.More():
        c = it.Value(); it.Next()
        if st.IsFree_s(c) and st.IsShape_s(c):
            walk(c, TopLoc_Location(), '')
    return out


def kabsch(P_, Q_):
    pc, qc = P_.mean(0), Q_.mean(0); U, _, Vt = np.linalg.svd((P_ - pc).T @ (Q_ - qc))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); Rm = Vt.T @ D @ U.T
    M = np.eye(4); M[:3, :3] = Rm; M[:3, 3] = qc - Rm @ pc; return M


def fmt(v): return ' '.join(f'{x:.12g}' for x in np.ravel(v))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--raw-meshes', type=Path, required=True)
    ap.add_argument('--step', type=Path, default=SRC / 'skeleton_01_v2-1.step')
    a = ap.parse_args()
    links, joints, W = load_urdf(SRC / 'final_assembly.urdf')
    U = lambda n: link_mesh(links, W, n, a.raw_meshes)
    parts = step_parts(a.step)
    green = [p for p in parts if p['color'] and p['color'][1] > p['color'][0] + 0.1]
    assert len(green) == 2, [p['name'] for p in parts]

    # Global registration on unchanged parts, trying both STEP-side assignments.
    raw_side = lambda n: 'left' if W[n][1, 3] > 0 else 'right'
    yaw_m = {raw_side(n): n for n in ('xl330_m288_t1_1__body1_1', 'xl330_m288_t1_1__body1_2')}
    pairs = []  # (step part, raw link per assumed side mapping)
    xs = sorted({round(float(p['mesh'].center_mass[0]), 3) for p in parts if 'xl330-m288' in p['name']})
    best = None
    for flip in (False, True):
        Pp, Qq = [], []
        for p in parts:
            c = p['mesh'].center_mass
            side_step = 0 if c[0] < np.mean(xs) else 1          # STEP lateral axis is X
            side = ('right', 'left')[side_step ^ flip]
            raw = None
            if 'trunk_base' in p['name']:
                raw = 'trunk_base_躯干底座_1__body1'
            elif 'xl330-m288' in p['name']:
                raw = yaw_m[side] if p['assembly'].startswith('01_') else RAW[side]['roll_motor']
            else:
                for k, v in ANCHORS.items():
                    if v and k in p['name']:
                        raw = v[0] if side == 'right' else v[1]
            if raw:
                Pp.append(c); Qq.append(U(raw).center_mass)
        Pp, Qq = np.array(Pp), np.array(Qq); M = kabsch(Pp, Qq)
        res = np.linalg.norm(Pp @ M[:3, :3].T + M[:3, 3] - Qq, axis=1).max()
        if best is None or res < best[0]:
            best = (res, M, flip, len(Pp))
    res, M, flip, n_anchor = best
    assert res < 1e-3, f'registration residual {res*1e3:.2f} mm'

    report = dict(step=a.step.name, step_sha256=hashlib.sha256(a.step.read_bytes()).hexdigest(),
                  raw_urdf_sha256=hashlib.sha256((SRC / 'final_assembly.urdf').read_bytes()).hexdigest(),
                  registration=dict(anchors=n_anchor, max_centroid_residual_mm=round(res * 1e3, 3),
                                    step_to_urdf=M.round(9).tolist()),
                  note=('CAD side labels are viewer-relative: the STEP subassembly named 左髋 (left hip) is '
                        'on the robot RIGHT (-Y) side. Robot-frame names are used here.'),
                  sides={})
    for side, raw in RAW.items():
        xyz = lambda p: p['mesh'].center_mass @ M[:3, :3].T + M[:3, 3]
        on_side = lambda p: (xyz(p)[1] > 0) == (side == 'left')
        g = next(p for p in green if on_side(p))
        motor = next(p for p in parts if on_side(p) and p['name'].split(':')[0] in ('pitch1', 'xl3302'))
        # Re-anchor on the rigid hip-yaw group the green link hangs from (yaw->roll bracket,
        # roll motor, roll bearing plate). The group is asymmetric, so ICP is well conditioned;
        # it starts from the global fit (no principal-axis guess, no reflections).
        grp = [p for p in parts if on_side(p) and (
            'errored_part2' in p['name'] or 'bearing_roll' in p['name'] or
            ('xl330-m288' in p['name'] and not p['assembly'].startswith('01_')))]
        assert len(grp) == 3, [p['name'] for p in grp]
        raw_grp = trimesh.util.concatenate([U(raw['roll_motor']), U(ANCHORS['bearing_roll'][side == 'left']),
                                            U(ANCHORS['errored_part2'][side == 'left'])])
        src = trimesh.util.concatenate([p['mesh'] for p in grp]).apply_transform(M)
        pts = src.sample(6000, seed=330) if 'seed' in trimesh.sample.sample_surface.__code__.co_varnames else src.sample(6000)
        C, _, cost = trimesh.registration.icp(pts, raw_grp, initial=np.eye(4), threshold=1e-9,
                                              max_iterations=200, reflection=False, scale=False)
        cost = float(np.sqrt(np.mean(trimesh.proximity.closest_point(raw_grp, pts @ C[:3, :3].T + C[:3, 3])[1] ** 2)))
        K = C @ M
        new_green = g['mesh'].copy().apply_transform(K)
        new_motor = motor['mesh'].copy().apply_transform(K)
        old_motor = U(raw['pitch_motor']); old_green = U(raw['green'])
        # Same motor model, so a centroid difference is the displacement (ICP on a nearly
        # symmetric servo can lock onto a rotated fit and is not used for this).
        shift = new_motor.center_mass - old_motor.center_mass
        extent_change = np.ptp(new_motor.bounds, 0) - np.ptp(old_motor.bounds, 0)
        # The CAD change is a pure lengthening: keep the measured lateral shift, drop sub-mm noise.
        lateral = np.array([0, shift[1], 0]); Dp = np.eye(4); Dp[:3, 3] = lateral
        gj = joints[raw['pitch_joint']]; assert gj.find('parent').get('link') == raw['green']
        child = gj.find('child').get('link'); assert child == raw['pitch_motor']
        new_origin = np.linalg.inv(W[raw['green']]) @ Dp @ W[child]
        # Green mesh in the raw link's visual frame.
        vis = links[raw['green']].find('visual'); V = W[raw['green']] @ T(vis.find('origin'))
        local = new_green.copy().apply_transform(np.linalg.inv(V))
        out = P / f'meshes/v2/{side}_hip_roll_to_pitch_link.stl'; out.parent.mkdir(parents=True, exist_ok=True)
        local.export(out)
        # Raw-export-style inertial (density 1 kg/m^3, i.e. mass value = volume in m^3), link frame.
        inl = new_green.copy().apply_transform(np.linalg.inv(W[raw['green']]))
        I = inl.moment_inertia
        report['sides'][side] = dict(
            raw_green_link=raw['green'], raw_pitch_joint=raw['pitch_joint'], mesh=out.name,
            mesh_sha256=hashlib.sha256(out.read_bytes()).hexdigest(),
            hip_yaw_group_icp_rms_mm=round(cost * 1e3, 4), icp_correction_deg=round(float(np.degrees(np.linalg.norm(Rotation.from_matrix(C[:3, :3]).as_rotvec()))), 4), icp_correction_mm=(C[:3, 3] * 1e3).round(4).tolist(),
            green_length_mm=dict(old=round(float(np.ptp(old_green.bounds[:, 1])) * 1e3, 2),
                                 new=round(float(np.ptp(new_green.bounds[:, 1])) * 1e3, 2)),
            green_volume_cm3=dict(old=round(old_green.volume * 1e6, 4), new=round(new_green.volume * 1e6, 4)),
            pitch_motor_shift_mm=dict(measured=(shift * 1e3).round(3).tolist(), bbox_extent_change=(extent_change * 1e3).round(3).tolist(),
                                      applied=(lateral * 1e3).round(3).tolist()),
            pitch_joint_origin_old=dict(xyz=gj.find('origin').get('xyz'), rpy=gj.find('origin').get('rpy')),
            pitch_joint_origin_new=dict(xyz=fmt(new_origin[:3, 3]),
                                        rpy=fmt(Rotation.from_matrix(new_origin[:3, :3]).as_euler('xyz'))),
            inertial=dict(mass=float(inl.volume), com=inl.center_mass.tolist(),
                          ixx=I[0, 0], ixy=I[0, 1], ixz=I[0, 2], iyy=I[1, 1], iyz=I[1, 2], izz=I[2, 2]),
        )
    (SRC / 'hip_patch.json').write_text(json.dumps(report, indent=1, ensure_ascii=False))
    for s, d in report['sides'].items():
        print(s, d['green_length_mm'], 'pitch motor shift', d['pitch_motor_shift_mm'])
    print('registration', report['registration']['max_centroid_residual_mm'], 'mm over', n_anchor, 'anchors')


if __name__ == '__main__':
    main()
