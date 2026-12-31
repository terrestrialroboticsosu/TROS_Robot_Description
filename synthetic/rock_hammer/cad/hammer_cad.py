"""CAD model of the URC 2027 rock pick hammer: KEILEOHO 32 oz brick hammer (Amazon B08C5D2FHD),
from the listing's dimension drawing and product photos.

    python hammer_cad.py [out_dir]

Writes:
    rock_hammer.step              all parts (steel, grip_black, grip_yellow) as one STEP
    rock_hammer_steel.stl         one-piece forged steel head and shank (polished)
    rock_hammer_grip_black.stl    TPR grip: collar ring, body and end cap
    rock_hammer_grip_yellow.stl   TPR grip: upper sleeve and wavy strips down both sides
STLs are in millimetres.

Frame: X along the head (striking face at X=0, chisel tip at X=170), Z along the handle (head top
at Z=0, grip end at Z=-300), Y through the thickness (symmetric).

Known from the listing (dimension drawing): overall 300 mm, head 170 mm, face 25 mm, grip 145 mm,
920 g. Taken from the photos (side view, scaled to those): the side outline of head and shank, the
grip's taper and colour layout. Assumptions (not visible in any photo, set by the 920 g total):
the tang inside the grip, the grip's thickness. Checked against the 920 g total.
"""
import math
import sys
from pathlib import Path

from build123d import (Axis, Box, Compound, Ellipse, Plane, Polyline, Pos, Spline, Wire, export_step,
                       export_stl, extrude, fillet, loft, make_face)

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else '.')
OUT.mkdir(parents=True, exist_ok=True)

# ----------------------------------------------------------------------------- parameters (mm)
HEAD_LEN = 170.0
FACE = 25.0                 # striking face, square
HEAD_T = 25.0               # head thickness (Y) at the face and centre
TIP_T = 20.0                # chisel edge length (thickness at the tip)
SHANK_T = 9.5               # shank thickness (Y): flat forged bar, ~8-10 mm from the 3/4 photos
TANG_W, TANG_T = 14.0, 8.0  # steel inside the grip (side width, thickness) [assumed, hidden]
GRIP_TOP, GRIP_END = -155.0, -300.0   # grip: 145 mm
GRIP_T_RATIO = 0.82         # grip thickness / side width [assumed]
STEEL_DENSITY, TPR_DENSITY = 7.85e-3, 1.15e-3   # g/mm^3

# Side outline (X, Z), traced from the side photo (mm, depth below the head top), X scaled by
# 170/176.6 to the listed head length. Smooth splines between the real corners, so polished steel
# reflects without facets.
SEG = {
    'face': [(0.6, 5.0), (0.0, 7.5), (0.0, 26.5), (0.8, 28.6), (2.5, 29.5)],          # polyline
    'poll': [(2.5, 29.5), (25.0, 29.5), (28.5, 25.0)],                                 # polyline
    'under_left': [(28.5, 25.0), (31.0, 22.5), (35.0, 20.6), (40.0, 19.6), (45.0, 20.1), (49.0, 21.8),
                   (52.5, 25.0), (55.0, 29.5), (56.5, 36.0), (57.4, 45.0), (58.2, 60.0), (59.6, 80.0),
                   (60.3, 100.0), (59.6, 115.0), (57.8, 130.0), (55.6, 145.0), (54.6, 155.0)],   # spline
    'collar': [(54.6, 155.0), (83.4, 155.0)],                                          # polyline
    'under_right': [(83.4, 155.0), (82.6, 145.0), (80.6, 130.0), (78.8, 115.0), (78.2, 100.0),
                    (78.0, 80.0), (78.6, 60.0), (79.3, 45.0), (80.4, 35.0), (82.0, 29.0), (84.5, 24.0),
                    (88.0, 19.8), (92.5, 16.8), (98.0, 15.3), (105.0, 14.8), (120.0, 15.1), (130.0, 15.8),
                    (140.0, 16.7), (150.0, 17.7), (160.0, 18.9), (168.0, 20.0), (174.0, 20.7)],  # spline
    'tip': [(174.0, 20.7), (176.6, 19.8), (176.6, 18.3), (175.0, 17.2)],               # polyline
    'top': [(175.0, 17.2), (168.0, 15.6), (160.0, 13.0), (150.0, 10.3), (140.0, 7.6), (130.0, 5.4),
            (120.0, 3.6), (110.0, 2.1), (100.0, 1.0), (90.0, 0.4), (75.0, 0.0), (60.0, 0.1), (45.0, 0.8),
            (30.0, 1.8), (15.0, 3.0), (5.0, 4.2), (0.6, 5.0)],                          # spline
}
SPLINES = ('under_left', 'under_right', 'top')
XS = HEAD_LEN / 176.6
SHANK_CX = (54.6 + 83.4) / 2 * XS        # handle centre line X at the collar

# Grip side width (X) along Z, from the side photo (symmetrised about the centre line)
GRIP_W = [(-155, 30.0), (-160, 30.5), (-175, 29.6), (-200, 29.6), (-225, 30.6), (-250, 31.6),
          (-265, 32.6), (-275, 34.0), (-285, 37.0), (-293, 39.0), (-300, 39.0)]


def grip_width(z):
    for (z0, w0), (z1, w1) in zip(GRIP_W, GRIP_W[1:]):
        if z1 <= z <= z0:
            return w0 + (w1 - w0) * (z - z0) / (z1 - z0)
    return GRIP_W[-1][1]


def thickness_top(x):
    """Head thickness (Y) along the head: full at the face, chisel blade tapering to the tip."""
    if x < 95:
        return HEAD_T
    u = (x - 95) / (HEAD_LEN - 95)
    return HEAD_T + (TIP_T - HEAD_T) * u * u * (2 - u)     # starts flush with the head, no crease


def thickness_front(z):
    """Thickness (Y) down the handle: full head thickness, blending into the shank."""
    if z > -20:
        return HEAD_T
    if z > -45:
        u = (-20 - z) / 25
        return HEAD_T + (SHANK_T - HEAD_T) * (3 * u * u - 2 * u ** 3)   # smooth blend into the shank
    return SHANK_T


# ----------------------------------------------------------------------------- steel
def prism(plane, pts, amount, both=False):
    """Closed outline on a plane, extruded along the plane normal."""
    return extrude(plane * make_face(Polyline(*pts, close=True)), amount=amount, both=both)


def side_outline():
    edges = []
    for name in ('face', 'poll', 'under_left', 'collar', 'under_right', 'tip', 'top'):
        pts = [(x * XS, -z) for x, z in SEG[name]]
        edges += (Spline(*pts) if name in SPLINES else Polyline(*pts)).edges()
    return make_face(Wire(edges))


# 1. side outline (XZ) through the thickness
side = extrude(Plane.XZ * side_outline(), amount=HEAD_T, both=True)
# 2. top outline: head thickness along X (blade tapers to the chisel edge), through Z
top = [(x, thickness_top(x) / 2) for x in [i * HEAD_LEN / 40 for i in range(41)]]
top_pts = [(-1, top[0][1])] + top + [(HEAD_LEN + 1, top[-1][1]), (HEAD_LEN + 1, -top[-1][1])] + \
    [(x, -y) for x, y in reversed(top)] + [(-1, -top[0][1])]
top_prism = prism(Plane.XY.offset(-320), top_pts, 330)
# 3. front outline: thickness down the handle, through X
zf = [-20 - 25 * i / 8 for i in range(9)]
half = [(thickness_front(z) / 2, z) for z in zf]
_pieces = [Polyline((HEAD_T / 2, 5), half[0]), Spline(*half), Polyline(half[-1], (SHANK_T / 2, -302)),
           Polyline((SHANK_T / 2, -302), (-SHANK_T / 2, -302)),
           Polyline((-SHANK_T / 2, -302), (-half[-1][0], half[-1][1])),
           Spline(*[(-y, z) for y, z in reversed(half)]),
           Polyline((-half[0][0], half[0][1]), (-HEAD_T / 2, 5)), Polyline((-HEAD_T / 2, 5), (HEAD_T / 2, 5))]
front_wire = Wire([e for piece in _pieces for e in piece.edges()])
front_prism = extrude(Plane.YZ.offset(-2) * make_face(front_wire), amount=HEAD_LEN + 4)
steel_part = side & top_prism & front_prism


def sharp_edges(part, min_angle_deg=25.0):
    """Edges where the two faces meet at more than min_angle (real edges, not smooth seams)."""
    out = []
    for e in part.edges():
        faces = [f for f in part.faces() if any(e.is_same(fe) for fe in f.edges())]
        if len(faces) != 2:
            continue
        p = e.position_at(0.5)
        n0, n1 = faces[0].normal_at(p), faces[1].normal_at(p)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, n0.dot(n1)))))
        if ang > min_angle_deg:
            out.append(e)
    return out


def round_edges(part, radius):
    """Round all sharp edges; edges the kernel cannot round at this radius are left sharp."""
    edges = sharp_edges(part)
    try:
        return fillet(edges, radius=radius), len(edges), 0
    except Exception:  # noqa: BLE001
        pass
    ok = []
    for e in edges:
        try:
            fillet([e], radius=radius)
            ok.append(e)
        except Exception:  # noqa: BLE001
            pass
    try:
        return fillet(ok, radius=radius), len(ok), len(edges) - len(ok)
    except Exception:  # noqa: BLE001
        return part, 0, len(edges)


for r in (1.5, 1.0):     # forged edges are visibly rounded in the photos
    rounded, n_ok, n_bad = round_edges(steel_part, r)
    if n_ok:
        steel_part = rounded
        print(f'steel: rounded {n_ok} edges at r={r} mm, {n_bad} left sharp')
        break
else:
    print('steel: edge rounding failed; edges left sharp')
# tang inside the grip (hidden; for the mass and so the grip is not hollow)
steel_part = steel_part + Pos(SHANK_CX, 0, (GRIP_TOP + 1 + GRIP_END + 12) / 2) * \
    Box(TANG_W, TANG_T, (GRIP_TOP + 1) - (GRIP_END + 12))

# ----------------------------------------------------------------------------- grip
zs = [GRIP_TOP, -160, -175, -200, -225, -250, -265, -275, -285, -293, GRIP_END]
sections = [Plane.XY.offset(z) * Pos(SHANK_CX, 0) * Ellipse(grip_width(z) / 2, grip_width(z) * GRIP_T_RATIO / 2)
            for z in zs]
grip_solid = loft(sections)
try:
    grip_solid = fillet(grip_solid.edges().group_by(Axis.Z)[0], radius=3)   # rounded grip end
except Exception as e:  # noqa: BLE001
    print('grip end rounding skipped:', e)
grip_part = grip_solid - steel_part

# Yellow regions: the full sleeve under the collar, and a wavy strip down each broad side.
COLLAR_LEN, SLEEVE_END, CAP_TOP = 6.0, -182.0, -283.0
n = 60
zw = [SLEEVE_END + 2 - (SLEEVE_END + 2 - (CAP_TOP + 4)) * i / n for i in range(n + 1)]
# the strip pinches and widens symmetrically (both edges together), ~20 mm period, as in the photos
left = [(SHANK_CX + 0.6 - (6.2 + 1.6 * math.sin(2 * math.pi * (z - SLEEVE_END) / 20.0)), z) for z in zw]
right = [(SHANK_CX + 0.6 + (6.2 + 1.6 * math.sin(2 * math.pi * (z - SLEEVE_END) / 20.0)), z) for z in zw]
strip = prism(Plane.XZ, left + list(reversed(right)), 40, both=True)
sleeve = Pos(SHANK_CX, 0, (GRIP_TOP - COLLAR_LEN + SLEEVE_END) / 2) * \
    Box(60, 60, (GRIP_TOP - COLLAR_LEN) - SLEEVE_END)
yellow_zone = sleeve + strip
yellow_part = grip_part & yellow_zone
black_part = grip_part - yellow_zone
for name, part in (('steel', steel_part), ('grip black', black_part), ('grip yellow', yellow_part)):
    b = part.bounding_box()
    print(f'{name:12s} X {b.min.X:7.1f}..{b.max.X:6.1f}  Y {b.min.Y:6.1f}..{b.max.Y:5.1f}  Z {b.min.Z:7.1f}..{b.max.Z:6.1f}')

# ----------------------------------------------------------------------------- report + export
m_steel = steel_part.volume * STEEL_DENSITY
m_grip = grip_part.volume * TPR_DENSITY
bb = (steel_part + grip_part).bounding_box()
print(f'steel {steel_part.volume / 1000:.1f} cm3 = {m_steel:.0f} g, grip {grip_part.volume / 1000:.1f} cm3 = '
      f'{m_grip:.0f} g, total {m_steel + m_grip:.0f} g (listing: 920 g)')
print(f'bounding box mm: X {bb.size.X:.1f}, Y {bb.size.Y:.1f}, Z {bb.size.Z:.1f} (listing: 170 x 25 x 300)')
export_step(Compound(children=[steel_part, black_part, yellow_part]), str(OUT / 'rock_hammer.step'))
for name, part in (('steel', steel_part), ('grip_black', black_part), ('grip_yellow', yellow_part)):
    export_stl(part, str(OUT / f'rock_hammer_{name}.stl'), tolerance=0.05, angular_tolerance=0.2)
print('written to', OUT.resolve())
