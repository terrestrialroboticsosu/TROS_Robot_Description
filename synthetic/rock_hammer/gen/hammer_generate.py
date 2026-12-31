import blenderproc as bproc  # noqa: I001  (must be the first import for `blenderproc run`)

"""
Synthetic data generator for the URC 2027 rock pick hammer (BlenderProc), based on the FOD
pipeline's synth/generate.py (ground, HDRI lighting, clutter, labels and clean-up are reused as is).

Each "scene":
  * random Poly Haven HDRI  -> lighting + sky only
  * displaced ground patch with a random Poly Haven ground texture, flat ring to the horizon
  * the hammer (hammer_cad.py / hammer_mesh.py meshes) with randomised brushed-steel and TPR
    materials, lying on one side, settled onto the ground (no physics: a convex hull would rest
    the T-shaped hammer wrongly), sometimes partly sunk; no hammer in some scenes
  * clutter: procedural pebbles and twigs, Poly Haven rocks/branches, look-alike tools at real size
  * several near-horizontal views from the rover's chassis camera, or closer ones from the elbow
    camera (the rover's cameras rarely look down)
Outputs per frame: PNG image + YOLO label txt (class 0 = rock_hammer, box from the visible mask).

Run:  blenderproc run hammer_generate.py --config hammer_config.yaml --start-index 0 --num-scenes 10
"""

import argparse
import glob
import json
import math
import os
import random
import sys
import time
import traceback
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector, noise

try:
    import yaml
except ImportError:  # Blender's bundled Python may lack PyYAML
    from blenderproc.python.utility.SetupUtility import SetupUtility
    SetupUtility.setup_pip(["pyyaml"])
    import yaml

try:
    from PIL import Image
except ImportError:
    from blenderproc.python.utility.SetupUtility import SetupUtility
    SetupUtility.setup_pip(["pillow"])
    from PIL import Image


# --------------------------------------------------------------------------- args / config
parser = argparse.ArgumentParser()
parser.add_argument("--config", required=True)
parser.add_argument("--start-index", type=int, default=0, help="index of the first scene (for file names)")
parser.add_argument("--num-scenes", type=int, default=5)
parser.add_argument("--seed", type=int, default=None)
parser.add_argument("--out", default=None, help="override paths.output_dir")
args = parser.parse_args()

CFG_PATH = Path(args.config).resolve()
CFG = yaml.safe_load(CFG_PATH.read_text(encoding="utf-8"))


def cfg_path(p):
    p = Path(p)
    return p if p.is_absolute() else (CFG_PATH.parent / p).resolve()


ASSET_DIRS = [cfg_path(p) for p in CFG["paths"]["assets_dirs"]]
HAMMER_DIR = cfg_path(CFG["paths"]["hammer_dir"])
METAL_DIR = cfg_path(CFG["paths"]["metal_dir"])
OUT = cfg_path(args.out or CFG["paths"]["output_dir"])
(OUT / "images").mkdir(parents=True, exist_ok=True)
(OUT / "labels").mkdir(parents=True, exist_ok=True)
(OUT / "meta").mkdir(parents=True, exist_ok=True)

SEED = args.seed if args.seed is not None else 1000 + args.start_index
random.seed(SEED)
np.random.seed(SEED)


def U(r):
    """uniform sample from [lo, hi] (or return a scalar unchanged)"""
    if isinstance(r, (list, tuple)):
        return random.uniform(float(r[0]), float(r[1]))
    return float(r)


def RI(r):
    return random.randint(int(r[0]), int(r[1]))


def log(*a):
    print("[hammer]", *a, flush=True)


# --------------------------------------------------------------------------- init / renderer
bproc.init()

rc = CFG["render"]
# GPU rendering: OPTIX (RTX cards) or CUDA. Fails loudly instead of silently falling back to CPU.
gpu_type = rc.get("gpu_device", "OPTIX")
if gpu_type and str(gpu_type).upper() != "CPU":
    bproc.renderer.set_render_devices(desired_gpu_device_type=gpu_type)
    _cprefs = bpy.context.preferences.addons["cycles"].preferences
    _used = [f"{d.name} [{d.type}]" for d in _cprefs.devices if d.use and d.type != "CPU"]
    if bpy.context.scene.cycles.device != "GPU" or not _used:
        sys.exit(f"GPU rendering requested ({gpu_type}) but no GPU device is active - check NVIDIA driver")
    log(f"rendering on GPU: {', '.join(_used)} via {_cprefs.compute_device_type}")
else:
    bproc.renderer.set_render_devices(use_only_cpu=True)
    log("rendering on CPU")
bproc.renderer.set_max_amount_of_samples(int(rc["samples"]))
bproc.renderer.set_noise_threshold(float(rc["noise_threshold"]))
bproc.renderer.set_denoiser(rc.get("denoiser", "INTEL"))
mb = int(rc.get("max_bounces", 4))
bproc.renderer.set_light_bounces(diffuse_bounces=mb, glossy_bounces=mb, max_bounces=mb,
                                 transmission_bounces=mb, transparent_max_bounces=8)
# reads the custom property `category_id` (hammer: 1, everything else 0 - set before each render)
bproc.renderer.enable_segmentation_output(map_by=["category_id", "instance"],
                                          default_values={"category_id": 0})

W = H = None   # render size of the current camera (set per scene)


def setup_camera(kind):
    """Intrinsics of the rover camera `kind` ('chassis' or 'arm'), scaled to render_width."""
    global W, H
    c = CFG["cameras"][kind]
    rw = int(CFG["cameras"]["render_width"])
    s = rw / c["native_width"]
    W, H = rw, int(round(c["native_height"] * s))
    fx = (c["native_width"] / 2) / math.tan(c["hfov_rad"] / 2) * s
    K = np.array([[fx, 0, W / 2], [0, fx, H / 2], [0, 0, 1]])
    bproc.camera.set_intrinsics_from_K_matrix(K, W, H, clip_start=0.02, clip_end=2000)
    return fx


# --------------------------------------------------------------------------- asset discovery
HDRIS = sorted({h for d in ASSET_DIRS for h in glob.glob(str(d / "hdris" / "*" / "*.hdr"))})
TEX_EXCLUDE = set(CFG["scene"].get("texture_exclude", []))
TEX_DIRS = sorted({p for d in ASSET_DIRS if (d / "textures").exists() for p in (d / "textures").glob("*")
                   if p.is_dir() and p.name not in TEX_EXCLUDE})
if not HDRIS:
    sys.exit(f"No HDRIs under {[str(d / 'hdris') for d in ASSET_DIRS]}")
if not TEX_DIRS:
    sys.exit(f"No textures under {[str(d / 'textures') for d in ASSET_DIRS]}")
log(f"{len(HDRIS)} HDRIs, {len(TEX_DIRS)} ground textures")


def tex_maps(d: Path):
    def find(*keys):
        for k in keys:
            hits = sorted(d.glob(f"*_{k}_*.*"))
            if hits:
                return str(hits[0])
        return None
    meta = {}
    if (d / "meta.json").exists():
        meta = json.loads((d / "meta.json").read_text())
    dims = meta.get("dimensions") or [2000, 2000]
    return dict(name=d.name, diff=find("diff", "col"), rough=find("rough"), nor=find("nor_gl"),
                disp=find("disp", "height"), size_m=(float(dims[0]) / 1000.0, float(dims[1]) / 1000.0))


TEXTURES = [t for t in (tex_maps(d) for d in TEX_DIRS) if t["diff"]]


# --------------------------------------------------------------------------- helpers: bpy objects
# NAMES of bpy objects created for the current scene (deleted afterwards). Names, not references:
# BlenderProc's physics step runs operators that invalidate Python references to objects.
SCENE_OBJS = []


def link(ob):
    bpy.context.scene.collection.objects.link(ob)
    SCENE_OBJS.append(ob.name)
    return ob


def new_material(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    return m, m.node_tree.nodes, m.node_tree.links, m.node_tree.nodes["Principled BSDF"]


def set_in(bsdf, name, value):
    if name in bsdf.inputs:
        bsdf.inputs[name].default_value = value


IMG_CACHE = {}


def load_image(path, non_color):
    img = bpy.data.images.load(path, check_existing=True)
    if non_color:
        img.colorspace_settings.name = "Non-Color"
    return img


def load_height(path, size_m, mesh_res):
    """
    Displacement map -> height array normalised so the 1st..99th percentile spans 1.0 (centred on
    the median), low-pass filtered to the mesh vertex spacing so the geometry is not aliased.
    Detail finer than the mesh is carried by the normal map instead.
    Rows run bottom->top, matching Blender's pixel order and UV v.
    """
    key = (path, round(mesh_res, 4))
    if key in IMG_CACHE:
        return IMG_CACHE[key]
    img = load_image(path, True)
    w, h = img.size
    px = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    bpy.data.images.remove(img)
    arr = px.reshape(h, w, 4)[..., 0].astype(np.float64)
    f = max(1, w // 1024)  # 1k is plenty after low-pass filtering
    if f > 1:
        arr = arr[: (h // f) * f, : (w // f) * f].reshape(h // f, f, w // f, f).mean(axis=(1, 3))
    h, w = arr.shape
    # Gaussian low-pass with wrap-around (texture tiles), sigma ~ half the vertex spacing
    sx = 0.5 * mesh_res / size_m[0] * w
    sy = 0.5 * mesh_res / size_m[1] * h
    fy = np.fft.fftfreq(h)[:, None]
    fx = np.fft.fftfreq(w)[None, :]
    arr = np.real(np.fft.ifft2(np.fft.fft2(arr) * np.exp(-2 * np.pi ** 2 * ((fx * sx) ** 2 + (fy * sy) ** 2))))
    lo, med, hi = np.percentile(arr, [1, 50, 99])
    arr = ((arr - med) / max(1e-6, hi - lo)).astype(np.float32)
    IMG_CACHE[key] = arr
    return arr


MEAN_CACHE = {}


def mean_color(path):
    """linear-space mean colour of a diffuse texture (for the far-ground fade)"""
    if path not in MEAN_CACHE:
        img = load_image(path, False)
        w, h = img.size
        px = np.empty(w * h * 4, dtype=np.float32)
        img.pixels.foreach_get(px)  # sRGB-encoded values for 8-bit sRGB images
        a = px.reshape(-1, 4)[::7, :3].astype(np.float64)
        if not img.is_float:
            a = np.where(a <= 0.04045, a / 12.92, ((a + 0.055) / 1.055) ** 2.4)
        MEAN_CACHE[path] = tuple(float(c) for c in a.mean(0))
    return MEAN_CACHE[path]


def sample_wrap(arr, u, v):
    h, w = arr.shape
    x = (u % 1.0) * w - 0.5
    y = (v % 1.0) * h - 0.5
    x0 = np.floor(x).astype(np.int64)
    y0 = np.floor(y).astype(np.int64)
    fx, fy = x - x0, y - y0
    x0 %= w
    y0 %= h
    x1 = (x0 + 1) % w
    y1 = (y0 + 1) % h
    return (arr[y0, x0] * (1 - fx) * (1 - fy) + arr[y0, x1] * fx * (1 - fy)
            + arr[y1, x0] * (1 - fx) * fy + arr[y1, x1] * fx * fy)


# --------------------------------------------------------------------------- ground
class Ground:
    """Heightfield z = f(x, y), shared between the mesh and object placement."""

    def __init__(self, tex):
        sc = CFG["scene"]
        self.tex = tex
        self.half = sc["patch_size_m"] / 2
        self.fade = sc["edge_fade_m"]
        self.tex_size = tex["size_m"]  # (u, v) metres covered by one texture tile
        self.theta = random.uniform(0, 2 * math.pi)
        self.off = np.random.uniform(0, 100, 2)
        # peak-to-peak relief (1..99th pct) proportional to the tile's real size, clamped
        self.disp_amp = min(U(sc["displacement_rel"]) * max(self.tex_size), sc["displacement_max_m"])
        self.disp = load_height(tex["disp"], self.tex_size, sc["patch_resolution_m"]) if tex["disp"] else None
        if self.disp is None:
            self.disp_amp = 0.0
        und = U(sc["undulation_m"])
        self.waves = []
        for _ in range(4):
            lam = random.uniform(1.0, 7.0)
            ang = random.uniform(0, 2 * math.pi)
            self.waves.append((2 * math.pi / lam * math.cos(ang), 2 * math.pi / lam * math.sin(ang),
                               random.uniform(0, 2 * math.pi), und / 4 * random.uniform(0.5, 1.5)))
        self.ruts = []  # pairs of tyre ruts; several pairs can cross (multiple passes)
        if random.random() < sc["rut_prob"]:
            base = random.uniform(0, math.pi)
            for _ in range(random.choice([1, 1, 2, 3])):
                ang = base + random.gauss(0, 0.25)
                self.ruts.append(dict(n=np.array([-math.sin(ang), math.cos(ang)]),
                                      c=random.uniform(-2.5, 2.5), gauge=random.uniform(1.2, 2.6),
                                      width=random.uniform(0.12, 0.4), depth=U(sc["rut_depth_m"]),
                                      berm=random.uniform(0.0, 0.5)))

    def uv(self, x, y):
        c, s = math.cos(self.theta), math.sin(self.theta)
        xr, yr = c * x - s * y, s * x + c * y
        return xr / self.tex_size[0] + self.off[0], yr / self.tex_size[1] + self.off[1]

    def height(self, x, y):
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        z = np.zeros_like(x)
        if self.disp is not None:
            u, v = self.uv(x, y)
            z += self.disp_amp * sample_wrap(self.disp, u, v)
        for kx, ky, ph, a in self.waves:
            z += a * np.sin(kx * x + ky * y + ph)
        for r in self.ruts:
            d = r["n"][0] * x + r["n"][1] * y - r["c"]
            for o in (-r["gauge"] / 2, r["gauge"] / 2):
                t = np.abs(d - o) / (r["width"] / 2)
                groove = (1 - np.clip(t, 0, 1) ** 2) ** 2
                berm = np.exp(-((t - 1.4) / 0.35) ** 2)  # pushed-up soil beside the groove
                z += r["depth"] * (r["berm"] * berm - groove)
        edge = np.minimum(self.half - np.abs(x), self.half - np.abs(y))
        w = np.clip(edge / self.fade, 0, 1)
        return z * w * w * (3 - 2 * w)

    def collider(self, center, radius, res):
        """hidden heightfield mesh around `center` for physics only"""
        n = int(round(2 * radius / res))
        xs = np.linspace(center[0] - radius, center[0] + radius, n + 1)
        ys = np.linspace(center[1] - radius, center[1] + radius, n + 1)
        X, Y = np.meshgrid(xs, ys)
        Z = self.height(X, Y)
        verts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
        idx = np.arange((n + 1) ** 2).reshape(n + 1, n + 1)
        quads = np.stack([idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel()], 1)
        me = bpy.data.meshes.new("collider")
        me.from_pydata(verts.tolist(), [], quads.tolist())
        me.update()
        ob = link(bpy.data.objects.new("collider", me))
        ob.hide_render = True
        return bproc.types.MeshObject(ob)

    def build(self):
        sc = CFG["scene"]
        mat = self.material()
        # detailed patch
        n = int(round(sc["patch_size_m"] / sc["patch_resolution_m"]))
        mesh = bpy.data.meshes.new("ground_patch")
        bm = bmesh.new()
        bmesh.ops.create_grid(bm, x_segments=n, y_segments=n, size=1.0)
        bm.to_mesh(mesh)
        bm.free()
        co = np.empty(len(mesh.vertices) * 3)
        mesh.vertices.foreach_get("co", co)
        co = co.reshape(-1, 3)
        for i in (0, 1):  # rescale exactly to the patch extent
            lo, hi = co[:, i].min(), co[:, i].max()
            co[:, i] = (co[:, i] - lo) / (hi - lo) * 2 * self.half - self.half
        co[:, 2] = self.height(co[:, 0], co[:, 1])
        mesh.vertices.foreach_set("co", co.ravel())
        self._set_uvs(mesh, co)
        self._smooth(mesh)
        mesh.materials.append(mat)
        patch = link(bpy.data.objects.new("ground_patch", mesh))
        # flat ring out to the horizon (hole where the patch is)
        O, I = sc["far_ground_m"], self.half
        verts = [(-O, -O, 0), (O, -O, 0), (O, O, 0), (-O, O, 0), (-I, -I, 0), (I, -I, 0), (I, I, 0), (-I, I, 0)]
        faces = [(0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        fm = bpy.data.meshes.new("ground_far")
        fm.from_pydata(verts, [], faces)
        fm.update()
        self._set_uvs(fm, np.array(verts, dtype=np.float64))
        fm.materials.append(mat)
        link(bpy.data.objects.new("ground_far", fm))
        self.patch = bproc.types.MeshObject(patch)
        return self.patch

    def _set_uvs(self, mesh, co):
        uvl = mesh.uv_layers.new(name="UVMap") if not mesh.uv_layers else mesh.uv_layers[0]
        vi = np.empty(len(mesh.loops), dtype=np.int64)
        mesh.loops.foreach_get("vertex_index", vi)
        u, v = self.uv(co[vi, 0], co[vi, 1])
        uvl.data.foreach_set("uv", np.stack([u, v], 1).astype(np.float32).ravel())

    @staticmethod
    def _smooth(mesh):
        try:
            mesh.shade_smooth()
        except AttributeError:
            mesh.polygons.foreach_set("use_smooth", np.ones(len(mesh.polygons), dtype=bool))

    def material(self):
        t = self.tex
        tint = CFG["scene"]["texture_tint"]
        m, nodes, links, bsdf = new_material(f"ground_{t['name']}")
        uvn = nodes.new("ShaderNodeTexCoord")
        diff = nodes.new("ShaderNodeTexImage")
        diff.image = load_image(t["diff"], False)
        links.new(uvn.outputs["UV"], diff.inputs["Vector"])
        hsv = nodes.new("ShaderNodeHueSaturation")
        hsv.inputs["Hue"].default_value = 0.5 + random.uniform(-0.15, 0.15) * tint
        hsv.inputs["Saturation"].default_value = 1 + random.uniform(-2, 2) * tint
        hsv.inputs["Value"].default_value = 1 + random.uniform(-2.5, 2.5) * tint
        # far away, fade the tiled texture into its mean colour (hides the visible repetition / moire)
        geo = nodes.new("ShaderNodeNewGeometry")
        sep = nodes.new("ShaderNodeSeparateXYZ")
        links.new(geo.outputs["Position"], sep.inputs[0])
        comb = nodes.new("ShaderNodeCombineXYZ")
        links.new(sep.outputs["X"], comb.inputs["X"])
        links.new(sep.outputs["Y"], comb.inputs["Y"])
        dist = nodes.new("ShaderNodeVectorMath")
        dist.operation = "LENGTH"
        links.new(comb.outputs[0], dist.inputs[0])
        mr = nodes.new("ShaderNodeMapRange")
        mr.inputs["From Min"].default_value = self.half + 2.0
        mr.inputs["From Max"].default_value = self.half + 40.0
        links.new(dist.outputs["Value"], mr.inputs["Value"])
        mix = nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        links.new(mr.outputs[0], mix.inputs[0])
        links.new(diff.outputs["Color"], mix.inputs[6])
        mix.inputs[7].default_value = (*mean_color(t["diff"]), 1.0)
        links.new(mix.outputs[2], hsv.inputs["Color"])
        links.new(hsv.outputs["Color"], bsdf.inputs["Base Color"])
        if t["rough"]:
            r = nodes.new("ShaderNodeTexImage")
            r.image = load_image(t["rough"], True)
            links.new(uvn.outputs["UV"], r.inputs["Vector"])
            links.new(r.outputs["Color"], bsdf.inputs["Roughness"])
        else:
            set_in(bsdf, "Roughness", 0.9)
        if t["nor"]:
            nimg = nodes.new("ShaderNodeTexImage")
            nimg.image = load_image(t["nor"], True)
            links.new(uvn.outputs["UV"], nimg.inputs["Vector"])
            nm = nodes.new("ShaderNodeNormalMap")
            nm.inputs["Strength"].default_value = random.uniform(0.6, 1.2)
            links.new(nimg.outputs["Color"], nm.inputs["Color"])
            links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
        set_in(bsdf, "Specular IOR Level", 0.3)
        return m


# --------------------------------------------------------------------------- FOD templates
def import_mesh(path):
    before = set(bpy.data.objects)
    ext = Path(path).suffix.lower()
    if ext == ".stl":
        if hasattr(bpy.ops.wm, "stl_import"):
            bpy.ops.wm.stl_import(filepath=path)
        else:
            bpy.ops.import_mesh.stl(filepath=path)
    elif ext == ".obj":
        if hasattr(bpy.ops.wm, "obj_import"):
            bpy.ops.wm.obj_import(filepath=path)
        else:
            bpy.ops.import_scene.obj(filepath=path)
    elif ext == ".ply":
        if hasattr(bpy.ops.wm, "ply_import"):
            bpy.ops.wm.ply_import(filepath=path)
        else:
            bpy.ops.import_mesh.ply(filepath=path)
    elif ext in (".gltf", ".glb"):
        bpy.ops.import_scene.gltf(filepath=path)
    elif ext == ".fbx":
        bpy.ops.import_scene.fbx(filepath=path)
    else:
        raise ValueError(f"unsupported mesh format {path}")
    new = [o for o in bpy.data.objects if o not in before]
    meshes = [o for o in new if o.type == "MESH"]
    if not meshes:
        raise RuntimeError(f"no mesh in {path}")
    # bake parent transforms, drop empties, join
    for o in meshes:
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = mw
    for o in new:
        if o.type != "MESH":
            bpy.data.objects.remove(o, do_unlink=True)
    bpy.ops.object.select_all(action="DESELECT")
    for o in meshes:
        o.select_set(True)
    bpy.context.view_layer.objects.active = meshes[0]
    if len(meshes) > 1:
        bpy.ops.object.join()
    ob = bpy.context.view_layer.objects.active
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    return ob


def make_template(ob, scale_to=None, unit_scale=1.0):
    """Apply scale, centre the origin on the bbox, hide. Returns (bproc obj, max_dim)."""
    me = ob.data
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3) * unit_scale
    co -= (co.min(0) + co.max(0)) / 2
    dims = co.max(0) - co.min(0)
    if scale_to:
        co *= scale_to / dims.max()
        dims = co.max(0) - co.min(0)
    me.vertices.foreach_set("co", co.ravel())
    me.update()
    # Dense CAD meshes (threads etc.) make Bullet's convex hull + every render slower and are
    # invisible at robot-camera distances -> decimate to a face budget.
    max_faces = int(CFG.get("max_template_faces", 15000))
    if len(me.polygons) > max_faces:
        n0 = len(me.polygons)
        mod = ob.modifiers.new("decimate", "DECIMATE")
        mod.ratio = max_faces / n0
        with bpy.context.temp_override(object=ob, active_object=ob, selected_objects=[ob]):
            bpy.ops.object.modifier_apply(modifier=mod.name)
        log(f"  decimated {ob.name}: {n0} -> {len(ob.data.polygons)} faces")
    ob.location = (0, 0, -100)
    ob.rotation_euler = (0, 0, 0)
    ob.scale = (1, 1, 1)
    ob.hide_render = True
    ob.hide_viewport = True
    return bproc.types.MeshObject(ob), dims



# --------------------------------------------------------------------------- hammer template
def _smooth_and_weight(ob, angle_deg=35):
    """Smooth shading with sharp edges kept, and face-area weighted normals (applied)."""
    with bpy.context.temp_override(object=ob, active_object=ob, selected_objects=[ob],
                                   selected_editable_objects=[ob]):
        try:
            bpy.ops.object.shade_smooth_by_angle(angle=math.radians(angle_deg))
        except Exception:  # noqa: BLE001
            bpy.ops.object.shade_smooth()
        wn = ob.modifiers.new("weighted_normals", "WEIGHTED_NORMAL")
        wn.mode = "FACE_AREA"
        wn.keep_sharp = True
        bpy.ops.object.modifier_apply(modifier=wn.name)


def build_hammer_template():
    """The three hammer parts joined into one object with 3 material slots:
    0 steel, 1 grip black, 2 grip yellow. Model frame (m): X along the head (face at 0, chisel tip
    at 0.17), Z down the handle (head top 0, grip end -0.3), Y through the thickness."""
    parts = []
    for slot, name in enumerate(("steel", "grip_black", "grip_yellow")):
        ob = import_mesh(str(HAMMER_DIR / f"rock_hammer_{name}.stl"))
        me = ob.data
        bm = bmesh.new()
        bm.from_mesh(me)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)          # STL is unwelded (mm)
        bm.to_mesh(me)
        bm.free()
        co = np.empty(len(me.vertices) * 3)
        me.vertices.foreach_get("co", co)
        me.vertices.foreach_set("co", co * 0.001)                         # mm -> m
        me.update()
        target = int(CFG["hammer"]["decimate_steel_to"])
        if name == "steel" and len(me.polygons) > target:
            n0 = len(me.polygons)
            mod = ob.modifiers.new("decimate", "DECIMATE")
            mod.ratio = target / n0
            with bpy.context.temp_override(object=ob, active_object=ob, selected_objects=[ob]):
                bpy.ops.object.modifier_apply(modifier=mod.name)
            log(f"  hammer steel decimated {n0} -> {len(ob.data.polygons)} faces")
        _smooth_and_weight(ob)
        me = ob.data
        me.materials.clear()
        me.materials.append(bpy.data.materials.new(f"hammer_slot_{name}"))
        parts.append(ob)
    with bpy.context.temp_override(active_object=parts[0], object=parts[0], selected_objects=parts,
                                   selected_editable_objects=parts):
        bpy.ops.object.join()
    ob = parts[0]
    ob.name = "tmpl_rock_hammer"
    me = ob.data
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    pts = co.reshape(-1, 3)
    pts = pts[:: max(1, len(pts) // 6000)].copy()                         # for settling on the ground
    ob.location = (0, 0, -100)
    ob.hide_render = True
    ob.hide_viewport = True
    log(f"hammer template: {len(me.polygons)} faces, {len(me.materials)} materials, "
        f"size (m) {np.round(pts.max(0) - pts.min(0), 3).tolist()}")
    return bproc.types.MeshObject(ob), pts


HAMMER_T, HAMMER_PTS = build_hammer_template()
HAMMER_CENTRE = np.array([0.085, 0.0, -0.15])                             # roughly mid-hammer (model frame)

METAL_IMGS = {}
for _k in ("Color", "Roughness", "NormalGL"):
    _f = sorted(METAL_DIR.glob(f"*_{_k}.*"))
    if not _f:
        sys.exit(f"no *_{_k} map in {METAL_DIR}")
    METAL_IMGS[_k] = str(_f[0])


def srgb_to_linear(c):
    c = c / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def add_dust(nodes, links, tc, base_out, rough_out, metal_val, amount):
    """Mix towards dry dirt (colour, matte, non-metal) through a noise mask. Returns new sockets."""
    nz = nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = random.uniform(80, 400)
    nz.inputs["Detail"].default_value = 6
    links.new(tc.outputs["Object"], nz.inputs["Vector"])
    ramp = nodes.new("ShaderNodeMapRange")
    ramp.inputs["From Min"].default_value = random.uniform(0.45, 0.6)
    ramp.inputs["From Max"].default_value = 0.78
    ramp.inputs["To Max"].default_value = amount
    links.new(nz.outputs["Fac"], ramp.inputs["Value"])
    dirt = (random.uniform(0.2, 0.42), random.uniform(0.15, 0.32), random.uniform(0.1, 0.22), 1)
    mc = nodes.new("ShaderNodeMix")
    mc.data_type = "RGBA"
    links.new(ramp.outputs[0], mc.inputs[0])
    links.new(base_out, mc.inputs[6])
    mc.inputs[7].default_value = dirt
    mr = nodes.new("ShaderNodeMix")
    mr.data_type = "FLOAT"
    links.new(ramp.outputs[0], mr.inputs[0])
    if isinstance(rough_out, float):
        mr.inputs[2].default_value = rough_out
    else:
        links.new(rough_out, mr.inputs[2])
    mr.inputs[3].default_value = 0.95
    mm = nodes.new("ShaderNodeMix")
    mm.data_type = "FLOAT"
    links.new(ramp.outputs[0], mm.inputs[0])
    mm.inputs[2].default_value = metal_val
    mm.inputs[3].default_value = 0.0
    return mc.outputs[2], mr.outputs[0], mm.outputs[0]


def steel_material(dust):
    """Brushed forged steel: desaturated Metal011 maps, box-projected, grain along the head on the
    head and down the handle on the shank (same as render_hammer.py), randomised."""
    sc = CFG["hammer"]["steel"]
    m, nodes, links, bsdf = new_material("hammer_steel")
    tc = nodes.new("ShaderNodeTexCoord")
    sep = nodes.new("ShaderNodeSeparateXYZ")
    links.new(tc.outputs["Object"], sep.inputs[0])
    head_w = nodes.new("ShaderNodeMapRange")
    head_w.inputs["From Min"].default_value = -0.032
    head_w.inputs["From Max"].default_value = -0.018
    links.new(sep.outputs["Z"], head_w.inputs["Value"])
    s = 1.0 / U(sc["grain_tile_m"])
    off = tuple(random.uniform(0, 10) for _ in range(3))

    def projected(kind, shank):
        mp = nodes.new("ShaderNodeMapping")
        mp.inputs["Scale"].default_value = (s, s, s)
        mp.inputs["Location"].default_value = off
        if shank:
            mp.inputs["Rotation"].default_value = (0, math.radians(90), 0)
        links.new(tc.outputs["Object"], mp.inputs[0])
        im = nodes.new("ShaderNodeTexImage")
        im.image = load_image(METAL_IMGS[kind], kind != "Color")
        im.projection = "BOX"
        im.projection_blend = 0.25
        links.new(mp.outputs[0], im.inputs["Vector"])
        return im

    def by_region(kind, data_type):
        mix = nodes.new("ShaderNodeMix")
        mix.data_type = data_type
        links.new(head_w.outputs[0], mix.inputs[0])
        a_in, b_in, out = {"RGBA": (6, 7, 2), "FLOAT": (2, 3, 0)}[data_type]
        links.new(projected(kind, True).outputs["Color"], mix.inputs[a_in])
        links.new(projected(kind, False).outputs["Color"], mix.inputs[b_in])
        return mix.outputs[out]

    gray = nodes.new("ShaderNodeHueSaturation")
    gray.inputs["Saturation"].default_value = 0.0
    links.new(by_region("Color", "RGBA"), gray.inputs["Color"])
    col = nodes.new("ShaderNodeVectorMath")
    col.operation = "SCALE"
    links.new(gray.outputs["Color"], col.inputs[0])
    col.inputs["Scale"].default_value = U(sc["color_scale"])
    rough = nodes.new("ShaderNodeMath")
    rough.operation = "ADD"
    rough.use_clamp = True
    links.new(by_region("Roughness", "FLOAT"), rough.inputs[0])
    rough.inputs[1].default_value = U(sc["roughness_offset"])
    base_out, rough_out, metal_out = col.outputs[0], rough.outputs[0], None
    if dust > 0:
        base_out, rough_out, metal_out = add_dust(nodes, links, tc, base_out, rough_out, 1.0, dust)
    links.new(base_out, bsdf.inputs["Base Color"])
    links.new(rough_out, bsdf.inputs["Roughness"])
    if metal_out is not None:
        links.new(metal_out, bsdf.inputs["Metallic"])
    else:
        bsdf.inputs["Metallic"].default_value = 1.0
    nm = nodes.new("ShaderNodeNormalMap")
    nm.inputs["Strength"].default_value = random.uniform(0.4, 0.8)
    links.new(by_region("NormalGL", "RGBA"), nm.inputs["Color"])
    links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
    tang = nodes.new("ShaderNodeMix")
    tang.data_type = "VECTOR"
    links.new(head_w.outputs[0], tang.inputs[0])
    tang.inputs[4].default_value = (0, 0, 1)
    tang.inputs[5].default_value = (1, 0, 0)
    vt = nodes.new("ShaderNodeVectorTransform")
    vt.vector_type = "VECTOR"
    vt.convert_from = "OBJECT"
    vt.convert_to = "WORLD"
    links.new(tang.outputs[1], vt.inputs[0])
    links.new(vt.outputs[0], bsdf.inputs["Tangent"])
    set_in(bsdf, "Anisotropic", U(sc["anisotropic"]))
    return m


def rubber_material(name, srgb, jitter, dust):
    gc = CFG["hammer"]["grip"]
    m, nodes, links, bsdf = new_material(name)
    j = random.uniform(-jitter, jitter)
    col = tuple(srgb_to_linear(min(255, max(0, c + j + random.uniform(-3, 3)))) for c in srgb)
    bsdf.inputs["Metallic"].default_value = 0.0
    set_in(bsdf, "Specular IOR Level", 0.5)
    tc = nodes.new("ShaderNodeTexCoord")
    rgb = nodes.new("ShaderNodeRGB")
    rgb.outputs[0].default_value = (*col, 1)
    rough = U(gc["roughness"])
    base_out, rough_out = rgb.outputs[0], rough
    if dust > 0:
        base_out, rough_out, _ = add_dust(nodes, links, tc, base_out, rough, 0.0, dust)
        links.new(rough_out, bsdf.inputs["Roughness"])
    else:
        bsdf.inputs["Roughness"].default_value = rough
    links.new(base_out, bsdf.inputs["Base Color"])
    nz = nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 900
    links.new(tc.outputs["Object"], nz.inputs["Vector"])
    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.05
    links.new(nz.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    return m


def _rot(axis, ang):
    return np.array(Matrix.Rotation(ang, 3, axis))


def place_hammer(ground, center):
    """Hammer lying on one side at `center`, tilted to the local slope and lowered onto the ground.
    Returns (bproc object, (x, y) centre) or (None, None) for an empty scene."""
    hc = CFG["hammer"]
    if random.random() < hc["empty_scene_prob"]:
        return None, None
    o = HAMMER_T.duplicate(linked=False)
    ob = o.blender_obj
    SCENE_OBJS.append(ob.name)
    ob.hide_render = False
    ob.hide_viewport = False
    dust = U(hc["dust_amount"]) if random.random() < hc["dust_prob"] else 0.0
    gc = hc["grip"]
    mats = (steel_material(dust), rubber_material("hammer_grip_black", gc["black_srgb"], gc["black_jitter"], dust),
            rubber_material("hammer_grip_yellow", gc["yellow_srgb"], gc["yellow_jitter"], dust))
    by_part = dict(zip(("steel", "grip_black", "grip_yellow"), mats))
    for slot in ob.material_slots:                  # slot order after the join is not guaranteed
        part = next(k for k in by_part if slot.material.name.startswith(f"hammer_slot_{k}"))
        slot.material = by_part[part]
    o.set_cp("category_id", 1)
    # orientation: on one side (thickness axis vertical), handle end lifted by the thicker grip
    side = random.choice((1, -1))
    tilt = math.radians(90 + hc["side_tilt_deg"])
    R = _rot("Z", random.uniform(0, 2 * math.pi)) @ _rot("X", side * tilt)
    # tilt to the local slope
    e = 0.15
    gx = (ground.height(center[0] + e, center[1]) - ground.height(center[0] - e, center[1])) / (2 * e)
    gy = (ground.height(center[0], center[1] + e) - ground.height(center[0], center[1] - e)) / (2 * e)
    n = Vector((-float(gx), -float(gy), 1.0)).normalized()
    R = np.array(Vector((0, 0, 1)).rotation_difference(n).to_matrix()) @ R
    t = np.array([center[0], center[1], 0.0]) - R @ HAMMER_CENTRE
    pts = HAMMER_PTS @ R.T + t
    t[2] -= float(np.min(pts[:, 2] - ground.height(pts[:, 0], pts[:, 1])))      # touch the ground
    if random.random() < hc["bury_prob"]:
        t[2] -= U(hc["bury_frac"]) * 0.025
    M = Matrix.Identity(4)
    M.translation = Vector(t.tolist())
    for i in range(3):
        for k in range(3):
            M[i][k] = float(R[i, k])
    ob.matrix_world = M
    return o, np.array(center[:2])


# --------------------------------------------------------------------------- distractor templates
TOOL_NAMES = set(CFG["distractors"].get("tool_models", []))
DIS_TEMPLATES, TOOL_TEMPLATES = [], []
for gl in sorted({Path(g).stem: g for d in ASSET_DIRS for g in glob.glob(str(d / "models" / "*" / "*.gltf"))}.values()):
    stem = Path(gl).stem
    try:
        ob = import_mesh(gl)
        ob.rotation_mode = "XYZ"        # glTF import leaves QUATERNION, which ignores rotation_euler
        ob.rotation_euler = (0, 0, 0)
        if stem in TOOL_NAMES:
            ob.name = f"tool_{stem}"
            t, dims = make_template(ob)                     # real size (Poly Haven models are in metres)
            TOOL_TEMPLATES.append((t, dims))
        else:
            ob.name = f"dis_{stem}"
            t, _ = make_template(ob, scale_to=1.0)
            DIS_TEMPLATES.append(t)
    except Exception as e:  # noqa: BLE001
        log(f"skip distractor {gl}: {e}")
log(f"{len(DIS_TEMPLATES)} clutter models, {len(TOOL_TEMPLATES)} look-alike tools")


def clutter_material():
    m, nodes, links, bsdf = new_material("clutter")
    attr = nodes.new("ShaderNodeAttribute")
    attr.attribute_name = "pcol"
    nz = nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 60
    mr = nodes.new("ShaderNodeMapRange")
    mr.inputs["To Min"].default_value = 0.6
    mr.inputs["To Max"].default_value = 1.3
    links.new(nz.outputs["Fac"], mr.inputs["Value"])
    mul = nodes.new("ShaderNodeMix")
    mul.data_type = "RGBA"
    mul.blend_type = "MULTIPLY"
    mul.inputs[0].default_value = 1.0
    links.new(attr.outputs["Color"], mul.inputs[6])
    links.new(mr.outputs[0], mul.inputs[7])
    links.new(mul.outputs[2], bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", random.uniform(0.55, 0.95))
    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.15
    links.new(nz.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    return m


# --------------------------------------------------------------------------- placement
def disk_points(center, radius, n, min_dist, avoid=()):
    pts = []
    for _ in range(n * 40):
        if len(pts) >= n:
            break
        r = radius * math.sqrt(random.random())
        a = random.uniform(0, 2 * math.pi)
        p = np.array([center[0] + r * math.cos(a), center[1] + r * math.sin(a)])
        if all(np.linalg.norm(p - q) >= min_dist for q in pts) and \
                all(np.linalg.norm(p - np.array(c)) >= rr for c, rr in avoid):
            pts.append(p)
    return pts


def build_clutter(ground, center, avoid):
    dc = CFG["distractors"]
    bm = bmesh.new()
    colors = []  # (n_verts_added, rgba)
    R = dc["scatter_radius_m"]
    n_peb = RI(dc["pebbles"])
    for p in disk_points(center, R, n_peb, 0.0, avoid):
        s = math.exp(random.uniform(math.log(dc["pebble_size_m"][0]), math.log(dc["pebble_size_m"][1]))) / 2
        sx, sy, sz = s * random.uniform(0.7, 1.3), s * random.uniform(0.7, 1.3), s * random.uniform(0.35, 0.9)
        z = float(ground.height(p[0], p[1])) + sz * random.uniform(-0.1, 0.5)
        M = Matrix.Translation((p[0], p[1], z)) @ Matrix.Rotation(random.uniform(0, 6.3), 4, "Z") \
            @ Matrix.Diagonal((sx, sy, sz, 1))
        res = bmesh.ops.create_icosphere(bm, subdivisions=2, radius=1.0, matrix=Matrix())
        off = Vector(np.random.uniform(0, 100, 3))
        amp = random.uniform(0.1, 0.35)
        for v in res["verts"]:
            v.co = M @ (v.co * (1 + amp * noise.noise(v.co * 1.5 + off)))
        if random.random() < dc["dark_pebble_frac"]:
            val = random.uniform(0.02, 0.07)
            col = (val, val * random.uniform(0.9, 1.05), val * random.uniform(0.85, 1.0), 1)
        else:
            val = random.uniform(0.08, 0.45)
            col = (val, val * random.uniform(0.8, 1.0), val * random.uniform(0.65, 0.95), 1)
        colors.append((len(res["verts"]), col))
    for p in disk_points(center, R, RI(dc["sticks"]), 0.0, avoid):
        L = U(dc["stick_length_m"])
        r = L * random.uniform(0.02, 0.05)
        z = float(ground.height(p[0], p[1])) + r * 0.6
        M = Matrix.Translation((p[0], p[1], z)) @ Matrix.Rotation(random.uniform(0, 6.3), 4, "Z") \
            @ Matrix.Rotation(math.pi / 2 + random.gauss(0, 0.05), 4, "Y")
        res = bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=7,
                                    radius1=r, radius2=r * random.uniform(0.5, 0.9), depth=L, matrix=M)
        val = random.uniform(0.05, 0.35)
        colors.append((len(res["verts"]), (val * 1.1, val * 0.85, val * 0.6, 1)))
    if colors:
        me = bpy.data.meshes.new("clutter")
        bm.to_mesh(me)
        attr = me.color_attributes.new(name="pcol", type="FLOAT_COLOR", domain="POINT")
        cols = np.concatenate([np.tile(c, (n, 1)) for n, c in colors]).astype(np.float32)
        attr.data.foreach_set("color", cols.ravel())
        me.materials.append(clutter_material())
        Ground._smooth(me)
        link(bpy.data.objects.new("clutter", me))
    bm.free()
    # Poly Haven models
    if DIS_TEMPLATES:
        for p in disk_points(center, R, RI(dc["models"]), 0.0, avoid):
            t = random.choice(DIS_TEMPLATES)
            o = t.duplicate(linked=True)
            SCENE_OBJS.append(o.blender_obj.name)
            o.blender_obj.hide_render = False
            o.blender_obj.hide_viewport = False
            s = U(dc["model_size_m"])
            o.set_scale([s, s, s])
            o.set_rotation_euler([random.gauss(0, 0.1), random.gauss(0, 0.1), random.uniform(0, 6.3)])
            bb = np.array(t.get_bound_box()) - np.array(t.get_location())
            zmin = bb[:, 2].min() * s
            o.set_location([p[0], p[1], float(ground.height(p[0], p[1])) - zmin - random.uniform(0, 0.3) * s * 0.3])


def place_tools(ground, center, avoid):
    """Look-alike tools at real size, lying flat (thinnest axis vertical), near the hammer."""
    dc = CFG["distractors"]
    if not TOOL_TEMPLATES:
        return []
    out = []
    pts = disk_points(center, dc["scatter_radius_m"] * 0.6, RI(dc["tools"]), 0.3, avoid)
    for p in pts:
        if np.linalg.norm(p - np.asarray(center[:2])) < dc["tool_min_dist_m"]:
            continue
        t, dims = random.choice(TOOL_TEMPLATES)
        o = t.duplicate(linked=True)
        SCENE_OBJS.append(o.blender_obj.name)
        o.blender_obj.hide_render = False
        o.blender_obj.hide_viewport = False
        thin = int(np.argmin(dims))
        base = {0: (0, math.pi / 2, 0), 1: (math.pi / 2, 0, 0), 2: (0, 0, 0)}[thin]
        flip = math.pi if random.random() < 0.5 else 0.0
        rot = Matrix.Rotation(random.uniform(0, 2 * math.pi), 3, "Z") @ \
            Matrix.Rotation(flip, 3, "X") @ \
            Euler_(base)
        o.blender_obj.rotation_mode = "XYZ"
        o.blender_obj.rotation_euler = rot.to_euler()
        z = float(ground.height(p[0], p[1])) + dims[thin] / 2 - random.uniform(0, 0.2) * dims[thin]
        o.set_location([p[0], p[1], z])
        out.append((p, 0.5 * float(np.max(dims))))
    return out


def Euler_(xyz):
    from mathutils import Euler
    return Euler(xyz).to_matrix()


def camera_poses(ground, target, kind, fx):
    """Near-horizontal views of `target` (x, y) from the chosen rover camera."""
    cc = CFG["cameras"]
    c = cc[kind]
    hfov = c["hfov_rad"]
    vfov = 2 * math.atan((H / 2) / fx)
    lim = ground.half - 0.5
    poses = []
    tz = float(ground.height(target[0], target[1]))
    while len(poses) < int(cc["views_per_scene"]):
        lo, hi = c["target_dist_m"]
        d = math.exp(random.uniform(math.log(lo), math.log(hi)))
        az = random.uniform(0, 2 * math.pi)
        cam_xy = np.array(target[:2]) + d * np.array([math.cos(az), math.sin(az)])
        if np.any(np.abs(cam_xy) > lim):
            continue
        h = U(c["height_m"])
        cam = np.array([cam_xy[0], cam_xy[1], float(ground.height(*cam_xy)) + h])
        to = np.array([target[0], target[1], tz]) - cam
        yaw = math.atan2(to[1], to[0])
        if random.random() < cc["miss_prob"]:
            yaw += random.choice((-1, 1)) * random.uniform(hfov / 2 + 0.2, math.pi)
        else:
            yaw += random.uniform(-1, 1) * cc["yaw_jitter_frac"] * hfov / 2
        dep = math.degrees(math.atan2(-to[2], math.hypot(to[0], to[1])))     # target below the horizon
        half_v = math.degrees(vfov / 2) * 0.85
        p_lo, p_hi = max(c["pitch_deg"][0], dep - half_v), min(c["pitch_deg"][1], dep + half_v)
        pitch = random.uniform(p_lo, p_hi) if p_lo <= p_hi else c["pitch_deg"][1]
        pr = math.radians(pitch)
        fwd = np.array([math.cos(pr) * math.cos(yaw), math.cos(pr) * math.sin(yaw), -math.sin(pr)])
        R = bproc.camera.rotation_from_forward_vec(fwd, inplane_rot=math.radians(random.uniform(-c["roll_deg"], c["roll_deg"])))
        bproc.camera.add_camera_pose(bproc.math.build_transformation_mat(cam, R))
        poses.append(dict(kind=kind, pos=cam.round(3).tolist(), height=round(h, 3), pitch_deg=round(pitch, 1),
                          dist_m=round(d, 2)))
    return poses


# --------------------------------------------------------------------------- labels
def yolo_lines(inst, attrs):
    lc = CFG["labels"]
    lines = []
    if os.environ.get("FOD_DEBUG"):
        ids, counts = np.unique(inst, return_counts=True)
        log("debug attrs:", [a for a in attrs if a.get("category_id", 0) > 0] or attrs[:5],
            "| inst shape", inst.shape, "| pixel ids", dict(zip(ids.tolist()[:40], counts.tolist()[:40])))
    for a in attrs:
        cat = int(a.get("category_id", 0))
        if cat <= 0:
            continue
        ys, xs = np.nonzero(inst == a["idx"])
        if len(xs) < lc["min_pixels"]:
            continue
        x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
        if min(x1 - x0, y1 - y0) < lc["min_box_side_px"]:
            continue
        lines.append(f"{cat - 1} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} {(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}")
    return lines


# --------------------------------------------------------------------------- cleanup
def cleanup():
    for name in SCENE_OBJS:
        ob = bpy.data.objects.get(name)
        if ob is not None:
            bpy.data.objects.remove(ob, do_unlink=True)
    SCENE_OBJS.clear()
    # safety net: per-scene copies of templates are named "tmpl_x.001" / "dis_x.001"
    for ob in list(bpy.data.objects):
        if ob.name.startswith(("tmpl_", "dis_", "tool_")) and "." in ob.name:
            bpy.data.objects.remove(ob, do_unlink=True)
    for me in list(bpy.data.meshes):
        if me.users == 0:
            bpy.data.meshes.remove(me)
    for m in list(bpy.data.materials):
        if m.users == 0:
            bpy.data.materials.remove(m)
    for img in list(bpy.data.images):
        if img.users == 0:
            bpy.data.images.remove(img)
    bproc.utility.reset_keyframes()



# --------------------------------------------------------------------------- main loop
meta_f = open(OUT / "meta" / f"meta_{args.start_index:07d}.jsonl", "a")
for si in range(args.start_index, args.start_index + args.num_scenes):
    t0 = time.time()
    try:
        cams = CFG["cameras"]
        kind = "chassis" if random.random() < cams["chassis"]["prob"] / (cams["chassis"]["prob"] + cams["arm"]["prob"]) else "arm"
        fx = setup_camera(kind)
        tex = random.choice(TEXTURES)
        hdri = random.choice(HDRIS)
        bproc.world.set_world_background_hdr_img(hdri, strength=U(CFG["lighting"]["hdri_strength"]),
                                                 rotation_euler=[0, 0, random.uniform(0, 2 * math.pi)])
        T = {}
        tp = time.time()
        ground = Ground(tex)
        ground.build()
        T['ground'] = time.time() - tp; tp = time.time()
        lim = ground.half - ground.fade - 3.0
        center = np.random.uniform(-lim, lim, 2) * 0.5
        hammer, hxy = place_hammer(ground, center)
        T['hammer'] = time.time() - tp; tp = time.time()
        avoid = [(center, 0.2)] if hammer is not None else []
        tools = place_tools(ground, center, avoid + [(center, CFG["distractors"]["tool_min_dist_m"])])
        build_clutter(ground, center, avoid + tools)
        T['clutter'] = time.time() - tp; tp = time.time()
        poses = camera_poses(ground, center, kind, fx)
        # BlenderProc only assigns pass indices when segmentation is enabled; objects created
        # since then would all be 0 (= background), so re-index every mesh before rendering.
        for i, ob in enumerate(o for o in bpy.context.scene.objects if o.type == "MESH"):
            ob.pass_index = i + 1
            if "category_id" not in ob:
                ob["category_id"] = 0  # ground / clutter / tools / templates = background
        data = bproc.renderer.render()
        T['render'] = time.time() - tp; tp = time.time()
        n_boxes = 0
        for vi in range(len(poses)):
            stem = f"{si:07d}_{vi:02d}"
            Image.fromarray(np.asarray(data["colors"][vi], dtype=np.uint8)).save(OUT / "images" / f"{stem}.png")
            lines = yolo_lines(data["instance_segmaps"][vi], data["instance_attribute_maps"][vi])
            n_boxes += len(lines)
            (OUT / "labels" / f"{stem}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
            meta_f.write(json.dumps(dict(frame=stem, scene=si, hdri=Path(hdri).stem, ground=tex["name"],
                                         hammer=hammer is not None, n_tools=len(tools), n_boxes=len(lines),
                                         camera=poses[vi])) + "\n")
        meta_f.flush()
        T['save'] = time.time() - tp
        log(f"scene {si}: {kind} | {tex['name']} | {Path(hdri).stem} | hammer={hammer is not None} tools={len(tools)} "
            f"boxes={n_boxes}/{len(poses)} | {time.time() - t0:.1f}s (" + ", ".join(f"{k} {v:.1f}" for k, v in T.items()) + ")")
    except Exception:  # noqa: BLE001
        log(f"scene {si} FAILED:\n{traceback.format_exc()}")
    finally:
        tc = time.time()
        cleanup()
        log(f"cleanup {time.time() - tc:.1f}s")
meta_f.close()
log("done")
