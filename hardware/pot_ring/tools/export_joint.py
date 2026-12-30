#!/usr/bin/env python3
"""Export the arm CAD around one joint into that joint's frame, for OpenSCAD.

    python3 export_joint.py arm_mid_joint OUT_DIR [crop_mm]

Writes OUT_DIR/<joint>_parent.stl (fixed side) and <joint>_child.stl (moving side), in mm,
with Z along the joint axis and the origin at the joint. Uses the URDF in this package
(needs the workspace sourced for xacro). The meshes are the old CAD: check on the real arm.
"""
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
import xacro

PKG = __file__.rsplit('/hardware/', 1)[0]


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def main():
    jn, out = sys.argv[1], sys.argv[2]
    crop = float(sys.argv[3]) if len(sys.argv) > 3 else 200.0
    doc = ET.fromstring(xacro.process_file(PKG + '/urdf/robot_description.urdf.xacro').toxml())
    joints = {}
    for j in doc.findall('joint'):
        o = j.find('origin')
        xyz = np.array([float(v) for v in (o.get('xyz') or '0 0 0').split()])
        r = [float(v) for v in (o.get('rpy') or '0 0 0').split()]
        a = j.find('axis')
        ax = np.array([float(v) for v in a.get('xyz').split()]) if a is not None else np.zeros(3)
        joints[j.find('child').get('link')] = (j.get('name'), j.find('parent').get('link'), xyz, rpy(*r), ax)

    def pose(link):
        if link == 'base_link':
            return np.zeros(3), np.eye(3)
        _, par, xyz, R, _ = joints[link]
        p, Rp = pose(par)
        return p + Rp @ xyz, Rp @ R

    child = next(c for c, v in joints.items() if v[0] == jn)
    _, parent, _, _, ax = joints[child]
    p, R = pose(child)
    z = R @ ax / np.linalg.norm(ax)
    x = np.cross([0, 0, 1], z)
    if np.linalg.norm(x) < 0.1:
        x = np.cross([1, 0, 0], z)
    x /= np.linalg.norm(x)
    M = np.array([x, np.cross(z, x), z])
    for link, tag in ((parent, 'parent'), (child, 'child')):
        d = open(f'{PKG}/meshes/{link}.STL', 'rb').read()
        n = struct.unpack('<I', d[80:84])[0]
        t = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v']
        lp, lR = pose(link)
        t = ((t.reshape(-1, 3, 3).astype(float) @ lR.T + lp) - p) @ M.T * 1000
        t = t[np.all(np.linalg.norm(t, axis=2) < crop, axis=1)]
        nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        with open(f'{out}/{jn}_{tag}.stl', 'wb') as f:
            f.write(b'\0' * 80 + struct.pack('<I', len(t)))
            for a, b in zip(nrm.astype('<f4'), t.astype('<f4')):
                f.write(a.tobytes() + b.tobytes() + b'\0\0')
        print(f'{link} ({tag}): {len(t)} triangles')


if __name__ == '__main__':
    main()
