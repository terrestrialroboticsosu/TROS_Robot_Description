"""Render mesh of the hammer's steel with properly rounded forged edges, from a signed distance field.

    python hammer_mesh.py [out_dir]      (after hammer_cad.py; same venv, plus scikit-image)

hammer_cad.py builds the exact CAD solid (STEP) but OpenCascade cannot fillet the head's long edges
at the radius the photos show (the blade thins to ~2 mm at the tip). Here the same side outline and
thickness profiles define a signed distance field of a "rounded slab" whose edge radius varies
smoothly: ~4 mm on the head (its sides roll into the top and underside, as in the close-up photo),
~3 mm round the striking face, 1.5 mm on the shank, tapering to 0.5 mm at the chisel edge so the
edge stays crisp. Marching cubes turns it into rock_hammer_steel.stl (mm), replacing the CAD STL.
The grip STLs from hammer_cad.py are kept.
"""
import struct
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from skimage import measure

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else 'out')
src = (Path(__file__).parent / 'hammer_cad.py').read_text()
ns = {}
exec(compile(src[:src.index('# ----------------------------------------------------------------------------- steel')]
             .replace('OUT.mkdir(parents=True, exist_ok=True)', ''), 'hammer_cad_defs', 'exec'), ns)
SEG, SPLINES, XS = ns['SEG'], ns['SPLINES'], ns['XS']
thickness_top, thickness_front = ns['thickness_top'], ns['thickness_front']
HEAD_LEN, GRIP_TOP = ns['HEAD_LEN'], ns['GRIP_TOP']

# ----------------------------------------------------------------------------- side outline, sampled
from build123d import Polyline, Spline   # noqa: E402

pts = []
for name in ('face', 'poll', 'under_left', 'collar', 'under_right', 'tip', 'top'):
    p = [(x * XS, -z) for x, z in SEG[name]]
    edge = Spline(*p) if name in SPLINES else Polyline(*p)
    n = max(2, int(edge.length / 0.05))
    pts += [(v.X, v.Y) for v in (edge.position_at(i / n) for i in range(n))]
pts = np.array(pts)                      # (x, z) in mm, closed outline

# ----------------------------------------------------------------------------- 2D signed distance (mm)
FINE = 0.05                              # raster for the 2D distance transform
X0, X1, Z0, Z1 = -6.0, HEAD_LEN + 6.0, GRIP_TOP - 6.0, 6.0
W, H = int((X1 - X0) / FINE), int((Z1 - Z0) / FINE)
img = Image.new('1', (W, H), 0)
ImageDraw.Draw(img).polygon([((x - X0) / FINE, (Z1 - z) / FINE) for x, z in pts], fill=1)
inside = np.asarray(img, dtype=bool)
d2_fine = (ndimage.distance_transform_edt(~inside) - ndimage.distance_transform_edt(inside)) * FINE
# the 1-bit raster makes steep edges a staircase (visible as ridges on polished steel): smooth the
# field by ~0.3 mm, which leaves a straight-edge distance field unchanged
d2_fine = ndimage.gaussian_filter(d2_fine, sigma=6)

# ----------------------------------------------------------------------------- 3D field
STEP = 0.25                              # voxel (mm)
xs = np.arange(X0 + 2, X1 - 2, STEP)
zs = np.arange(Z0 + 2, Z1 - 2, STEP)
ys = np.arange(-13.5, 13.5 + STEP, STEP)
XX, ZZ = np.meshgrid(xs, zs, indexing='ij')                     # (nx, nz)
d2 = ndimage.map_coordinates(d2_fine, [(Z1 - ZZ) / FINE, (XX - X0) / FINE], order=1)
t = np.minimum(np.vectorize(thickness_top)(XX), np.vectorize(thickness_front)(ZZ)) / 2   # half thickness


def smooth(a, b, x):
    u = np.clip((x - a) / (b - a), 0, 1)
    return u * u * (3 - 2 * u)


# edge radius: head top and poll 4 mm; blade underside 1.8 mm (a crisper edge in the close-up
# photo); shank 1.5 mm; striking face 2 mm; chisel edge 0.5 mm
top_pts = sorted((x * XS, -z) for x, z in SEG['top'])
under_pts = sorted((x * XS, -z) for x, z in SEG['under_right'] if x > 90)
top_z = np.interp(XX, [p[0] for p in top_pts], [p[1] for p in top_pts])
under_z = np.interp(XX, [p[0] for p in under_pts], [p[1] for p in under_pts])
mid_z = (top_z + under_z) / 2
r_head = 4.0 + (1.8 - 4.0) * smooth(80, 95, XX) * (ZZ < mid_z)
r = 1.5 + (r_head - 1.5) * smooth(-42, -24, ZZ)
r = r + (3.0 - r) * (1 - smooth(0.0, 16.0, XX))     # striking face: 3 mm, eased in
r = r + (0.5 - r) * smooth(135, HEAD_LEN, XX)
r = np.minimum(r, t - 0.3)

sdf = np.empty((len(xs), len(ys), len(zs)), dtype=np.float32)
for j, y in enumerate(ys):
    qx = d2 + r
    qy = abs(y) - t + r
    sdf[:, j, :] = np.minimum(np.maximum(qx, qy), 0) + np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) - r

verts, faces, _, _ = measure.marching_cubes(sdf, level=0.0, spacing=(STEP, STEP, STEP))
verts += np.array([xs[0], ys[0], zs[0]])
vol = (sdf < 0).sum() * STEP ** 3
print(f'steel above the collar: {vol / 1000:.1f} cm3 (CAD solid: same outline, small rounds), '
      f'{len(faces)} triangles')

# hidden tang inside the grip (as in hammer_cad.py): a box, appended as its own closed mesh
tw, tt = ns['TANG_W'], ns['TANG_T']
cx = ns['SHANK_CX']
zt0, zt1 = GRIP_TOP + 1, ns['GRIP_END'] + 12
bx = np.array([[cx + sx * tw / 2, sy * tt / 2, z] for z in (zt1, zt0) for sy in (-1, 1) for sx in (-1, 1)])
quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
btri = [(a, b, c) for a, b, c, d in quads] + [(a, c, d) for a, b, c, d in quads]


def write_stl(path, tris_v):
    """Binary STL from an (n, 3, 3) array of triangles."""
    tris_v = np.asarray(tris_v, dtype=np.float32)
    n = np.cross(tris_v[:, 1] - tris_v[:, 0], tris_v[:, 2] - tris_v[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris_v), dtype=[('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    rec['n'] = n
    rec['v'] = tris_v.reshape(-1, 9)
    with open(path, 'wb') as f:
        f.write(b'hammer_mesh.py'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris_v)))
        f.write(rec.tobytes())


tris = verts[faces]
# marching cubes winding: make normals point outwards (towards larger sdf)
probe = tris[len(tris) // 2]
c0 = probe.mean(0)
n0 = np.cross(probe[1] - probe[0], probe[2] - probe[0])
ix = np.clip(np.round((c0 + n0 / np.linalg.norm(n0) * 0.5 - [xs[0], ys[0], zs[0]]) / STEP).astype(int), 0,
             np.array(sdf.shape) - 1)
if sdf[tuple(ix)] < 0:
    tris = tris[:, ::-1]
tris = np.concatenate([tris, bx[np.array(btri)]])
write_stl(OUT / 'rock_hammer_steel.stl', tris)
print('wrote', OUT / 'rock_hammer_steel.stl')
