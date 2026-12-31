#!/usr/bin/env python3
"""Write the elbow camera bracket as exact STEP (bracket alone, and with the camera fitted).

Same dimensions as ../elbow_camera_mount.scad: keep the two in step. Needs OpenCascade
for Python and scipy (pip install cadquery-ocp scipy, e.g. in a virtual environment).

    python3 tools/make_step.py elbow_camera_mount.step elbow_camera_mount_with_camera.step B0322.STEP

B0322.STEP is Arducam's model of the camera (uctronics.com/download/Mechanical_Drawing/B0322.STEP).
"""
import sys, numpy as np
from scipy.spatial import ConvexHull
from OCP.gp import gp_Pnt, gp_Trsf, gp_Ax2, gp_Dir, gp_Vec, gp_Circ
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Sewing,
                                BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Transform, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire)
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
from OCP.GC import GC_MakeArcOfCircle
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.TopAbs import TopAbs_SHELL, TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRep import BRep_Builder
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs, STEPControl_Reader
from OCP.Interface import Interface_Static
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepCheck import BRepCheck_Analyzer

out_bracket, out_assy, cam_step = sys.argv[1:4]
base_t, base_u, base_w = 6.0, (-25.0, 44.0), (42.0, 98.0)
plate_holes = [(36.8, 50.2), (36.8, 70.4), (36.8, 90.2)]
reliefs = [(19.6, 42.9, 10), (-2.8, 44.6, 11), (17.3, 68.9, 12)]
board, pitch, pilot, board_back, post_len, holder_t = 38.0, 33.86, 2.2, -2.62, 5.0, 4.0
conn = ((-12.0, -17.0), (-2.0, -10.5))
cam_pos = np.array([-6.6, 59.7, 57.9])
R = np.array([[0.054, 0.042, 0.998], [-0.997, -0.060, 0.057], [0.062, -0.997, 0.039]])
U_, _, Vt = np.linalg.svd(R); R = U_ @ Vt                        # make it an exact rotation
hz1 = board_back - post_len; hz0 = hz1 - holder_t

def box(x0, y0, z0, x1, y1, z1): return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()
def cyl(x, y, z0, z1, d): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), d / 2, z1 - z0).Shape()
def fuse(a, b): return BRepAlgoAPI_Fuse(a, b).Shape()
def cut(a, b): return BRepAlgoAPI_Cut(a, b).Shape()
trsf = gp_Trsf(); trsf.SetValues(*R[0], cam_pos[0], *R[1], cam_pos[1], *R[2], cam_pos[2])
def to_plate(s): return BRepBuilderAPI_Transform(s, trsf, True).Shape()
def cam_pt(p): return R @ np.asarray(p) + cam_pos

def rounded_square(h, r, z0, z1):
    """Square -h..h with corner radius r, extruded z0..z1 (camera frame)."""
    pts = [(h - r, -h), (h, -h + r), (h, h - r), (h - r, h), (-h + r, h), (-h, h - r), (-h, -h + r), (-h + r, -h)]
    ctr = [(h - r, -h + r), (h - r, h - r), (-h + r, h - r), (-h + r, -h + r)]
    w = BRepBuilderAPI_MakeWire()
    for i in range(4):
        a, b = pts[2 * i], pts[2 * i + 1]
        c = ctr[i]; mid_ang = np.arctan2((a[1] + b[1]) / 2 - c[1], (a[0] + b[0]) / 2 - c[0])
        m = (c[0] + r * np.cos(mid_ang), c[1] + r * np.sin(mid_ang))
        arc = GC_MakeArcOfCircle(gp_Pnt(a[0], a[1], z0), gp_Pnt(m[0], m[1], z0), gp_Pnt(b[0], b[1], z0)).Value()
        w.Add(BRepBuilderAPI_MakeEdge(arc).Edge())
        nxt = pts[(2 * i + 2) % 8]
        w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(b[0], b[1], z0), gp_Pnt(nxt[0], nxt[1], z0)).Edge())
    f = BRepBuilderAPI_MakeFace(w.Wire()).Face()
    return BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, z1 - z0)).Shape()

def convex_solid(points):
    """Exact convex hull solid (planar faces) of a point set."""
    pts = np.asarray(points); hull = ConvexHull(pts)
    sew = BRepBuilderAPI_Sewing(1e-6)
    # merge coplanar hull triangles into one polygon per plane
    eq = np.round(hull.equations, 6); done = set()
    for i, e in enumerate(eq):
        key = tuple(e)
        if key in done: continue
        done.add(key)
        idx = np.unique(hull.simplices[np.all(eq == e, axis=1)].ravel())
        P = pts[idx]; n = e[:3]; c = P.mean(0)
        a = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0]); a /= np.linalg.norm(a); b = np.cross(n, a)
        order = np.argsort(np.arctan2((P - c) @ b, (P - c) @ a))
        poly = BRepBuilderAPI_MakePolygon()
        for p in P[order]: poly.Add(gp_Pnt(*p))
        poly.Close(); sew.Add(BRepBuilderAPI_MakeFace(poly.Wire(), True).Face())
    sew.Perform(); ex = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL); mk = BRepBuilderAPI_MakeSolid()
    while ex.More(): mk.Add(TopoDS.Shell(ex.Current())); ex.Next()
    return mk.Solid()

# web: hull of a patch on the base behind the camera and the holder plate (rounded corners)
patch = [(x, y, z) for x in (base_u[0], base_u[0] + 9) for y in (base_w[0] + 4, base_w[1] - 4) for z in (0, base_t)]
h, r = board / 2 + 3, 4.0
holder_pts = []
for cx, cy in [(h - r, h - r), (-h + r, h - r), (-h + r, -h + r), (h - r, -h + r)]:
    for a in np.linspace(0, 2 * np.pi, 24, endpoint=False):
        for z in (hz0, hz0 + holder_t): holder_pts.append(cam_pt((cx + r * np.cos(a), cy + r * np.sin(a), z)))
web = convex_solid(np.array(patch + holder_pts))

body = fuse(box(base_u[0], base_w[0], 0, base_u[1], base_w[1], base_t), web)
body = fuse(body, to_plate(rounded_square(h, r, hz0, hz0 + holder_t)))
for sx in (-1, 1):
    for sy in (-1, 1):
        body = fuse(body, to_plate(cyl(sx * pitch / 2, sy * pitch / 2, hz1 - 0.01, board_back, 6.5)))
for x, y in plate_holes: body = cut(body, cyl(x, y, -1, base_t + 1, 4.5))
for x, y, d in reliefs: body = cut(body, cyl(x, y, -1, 3, d))
for sx in (-1, 1):
    for sy in (-1, 1):
        body = cut(body, to_plate(cyl(sx * pitch / 2, sy * pitch / 2, hz0 - 1, board_back + 1, pilot)))
body = cut(body, to_plate(box(conn[0][0], conn[0][1] - 40, -80, conn[1][0], conn[1][1], hz1 + 0.01)))
u = ShapeUpgrade_UnifySameDomain(body, True, True, False); u.Build(); body = u.Shape()

gp_ = GProp_GProps(); BRepGProp.VolumeProperties_s(body, gp_)
nf = 0; e = TopExp_Explorer(body, TopAbs_FACE)
while e.More(): nf += 1; e.Next()
print(f'bracket B-rep: {nf} faces, valid {BRepCheck_Analyzer(body).IsValid()}, volume {gp_.Mass() / 1000:.2f} cm3')
Interface_Static.SetCVal_s('write.step.unit', 'MM'); Interface_Static.SetCVal_s('write.step.schema', 'AP214')
w = STEPControl_Writer(); w.Transfer(body, STEPControl_AsIs); w.Write(out_bracket)
rd = STEPControl_Reader(); rd.ReadFile(cam_step); rd.TransferRoots()
camera = BRepBuilderAPI_Transform(rd.OneShape(), trsf, True).Shape()
comp = TopoDS_Compound(); bb = BRep_Builder(); bb.MakeCompound(comp); bb.Add(comp, body); bb.Add(comp, camera)
w = STEPControl_Writer(); w.Transfer(comp, STEPControl_AsIs); w.Write(out_assy)
