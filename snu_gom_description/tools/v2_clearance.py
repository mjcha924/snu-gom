#!/usr/bin/env python3
"""Mesh-vs-mesh clearance sweeps on an organized URDF (v1 or v2).

hip:  <side>_hip_yaw_link vs <side>_thigh_link over hip roll x hip pitch
      (the interference that motivated the longer v2 hip links)
arm:  <side>_arm_link vs every non-adjacent body over the shoulder angle
Uses the CAD visual meshes, not the collision boxes. Discrete samples only.

Requires numpy scipy trimesh python-fcl.  From snu_gom_description/:
  python tools/v2_clearance.py --urdf urdf/snu_gom_v2_relative.urdf --out docs/v2/clearance.json
"""
import argparse, json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation


def tf(e):
    o = e.find('origin'); M = np.eye(4)
    if o is not None:
        M[:3, 3] = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
        M[:3, :3] = Rotation.from_euler('xyz', np.fromstring(o.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return M


class Model:
    def __init__(self, path):
        self.path = Path(path); r = ET.parse(path).getroot()
        self.links = {l.get('name'): l for l in r.findall('link')}
        self.joints = r.findall('joint'); self.parent = {j.find('child').get('link'): j for j in self.joints}
        self.meshes = {}
        for n, l in self.links.items():
            ms = [trimesh.load(self.path.parent / v.find('geometry/mesh').get('filename'), force='mesh').apply_transform(tf(v))
                  for v in l.findall('visual')]
            if ms: self.meshes[n] = trimesh.util.concatenate(ms)

    def fk(self, q):
        T = {'base_reference': np.eye(4)}; pending = list(self.joints)
        while pending:
            for j in pending[:]:
                p = j.find('parent').get('link')
                if p not in T: continue
                A = tf(j)
                if j.get('type') == 'revolute':
                    B = np.eye(4); B[:3, :3] = Rotation.from_rotvec(np.fromstring(j.find('axis').get('xyz'), sep=' ') * q.get(j.get('name'), 0)).as_matrix(); A = A @ B
                T[j.find('child').get('link')] = T[p] @ A; pending.remove(j)
        return T

    def distance(self, a, b, T):
        ma, mb = trimesh.collision.CollisionManager(), trimesh.collision.CollisionManager()
        ma.add_object(a, self.meshes[a], T[a]); mb.add_object(b, self.meshes[b], T[b])
        return float(ma.min_distance_other(mb))


def hip(m, roll_deg, pitch_deg):
    out = {}
    for side in ('left', 'right'):
        rows = []
        for r in roll_deg:
            for p in pitch_deg:
                T = m.fk({f'{side}_hip_roll_joint': np.radians(r), f'{side}_hip_pitch_joint': np.radians(p)})
                rows.append((r, p, m.distance(f'{side}_hip_yaw_link', f'{side}_thigh_link', T)))
        d = np.array(rows); worst = d[d[:, 2].argmin()]
        out[side] = dict(samples=len(rows), intersecting=int((d[:, 2] <= 0).sum()), min_gap_mm=round(worst[2] * 1e3, 3),
                         worst_roll_deg=worst[0], worst_pitch_deg=worst[1],
                         min_gap_by_roll_mm={f'{r:g}': round(float(d[d[:, 0] == r, 2].min()) * 1e3, 3) for r in roll_deg})
    return out


def arm(m, angles):
    out = {}
    for side in ('left', 'right'):
        a = f'{side}_arm_link'; adj = {m.parent[a].find('parent').get('link')}
        others = [n for n in m.meshes if n != a and n not in adj]
        free = []
        for q in angles:
            T = m.fk({f'{side}_shoulder_joint': np.radians(q)})
            hits = {o: m.distance(a, o, T) for o in others}
            o, d = min(hits.items(), key=lambda kv: kv[1])
            free.append(dict(angle_deg=q, closest_body=o, gap_mm=round(d * 1e3, 2)))
        ok = [f['angle_deg'] for f in free if f['gap_mm'] > 0]
        # contiguous collision-free window containing 0
        lo = hi = 0
        while lo - 5 in ok: lo -= 5
        while hi + 5 in ok: hi += 5
        out[side] = dict(free_window_deg=[lo, hi], samples=free)
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--urdf', required=True); ap.add_argument('--out', type=Path)
    ap.add_argument('--roll', type=float, default=30); ap.add_argument('--pitch', type=float, default=45)
    a = ap.parse_args(); m = Model(a.urdf)
    res = dict(urdf=a.urdf, hip=hip(m, np.arange(-a.roll, a.roll + 1e-9, 5), np.arange(-a.pitch, a.pitch + 1e-9, 15)))
    if any(n.endswith('_arm_link') for n in m.links): res['arm'] = arm(m, list(range(-180, 181, 5)))
    for s, v in res['hip'].items():
        print(f"hip {s}: {v['intersecting']}/{v['samples']} intersecting, min gap {v['min_gap_mm']} mm at roll {v['worst_roll_deg']:g} pitch {v['worst_pitch_deg']:g}; by roll {v['min_gap_by_roll_mm']}")
    for s, v in res.get('arm', {}).items():
        print(f"arm {s}: collision-free window {v['free_window_deg']} deg; at 0: {v['samples'][36]}")
    if a.out: a.out.parent.mkdir(parents=True, exist_ok=True); a.out.write_text(json.dumps(res, indent=1, default=float))
