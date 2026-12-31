import blenderproc as bproc  # noqa: I001  (must be the first import for `blenderproc run`)

"""Look-check renders of the rock pick hammer model (hammer_cad.py output), for comparing with the
product photos before the model is used for training data.

    blenderproc run render_hammer.py --stl-dir out --out renders --metal-dir <ambientCG Metal011 folder>
        [--assets H:/FODData/assets] [--skip-studio]

Renders:
  studio_*.png   white studio like the product photos: side, 3/4 from below, head and grip close-ups
  outdoor_*.png  lying on Poly Haven ground under Poly Haven HDRIs (needs --assets), seen from the
                 rover's chassis camera height and close up from the arm camera

Materials (from the product photos):
  steel   one-piece forged carbon steel, brushed/ground satin finish: ambientCG Metal011 (CC0, brushed
          steel) colour, roughness (~0.54) and normal maps, box-projected with the grain along the head
          on the head and down the handle on the shank; slight anisotropy along the grain
  yellow  TPR rubber, about sRGB (231, 190, 56); satin sheen
  black   TPR rubber, about sRGB (40, 40, 40); satin sheen (reads ~62 in the photos with the sheen)
"""
import argparse
import glob
import math
import random
from pathlib import Path

import bmesh
import bpy

ap = argparse.ArgumentParser()
ap.add_argument('--stl-dir', default='out')
ap.add_argument('--out', default='renders')
ap.add_argument('--assets', default=None, help='Poly Haven assets dir (hdris/, textures/) for outdoor views')
ap.add_argument('--samples', type=int, default=256)
ap.add_argument('--gpu', default='OPTIX')
ap.add_argument('--metal-dir', required=True, help='unzipped ambientCG Metal011_1K-JPG (brushed steel maps)')
ap.add_argument('--grain-tile-m', type=float, default=0.12, help='real size of one texture tile (m)')
ap.add_argument('--skip-studio', action='store_true')
args = ap.parse_args()
OUT = Path(args.out).resolve()        # Blender's working directory is not the shell's
STL_DIR = Path(args.stl_dir).resolve()
METAL_DIR = Path(args.metal_dir).resolve()
OUT.mkdir(parents=True, exist_ok=True)

bproc.init()
bproc.renderer.set_render_devices(desired_gpu_device_type=args.gpu)
scene = bpy.context.scene
scene.cycles.samples = args.samples
scene.cycles.use_denoising = True
scene.cycles.max_bounces = 12
scene.cycles.glossy_bounces = 8
scene.render.image_settings.file_format = 'PNG'


def srgb_to_linear(c):
    c = c / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


# ----------------------------------------------------------------------------- import
def import_part(name):
    path = str(STL_DIR / f'rock_hammer_{name}.stl')
    before = set(bpy.data.objects)
    bpy.ops.wm.stl_import(filepath=path)
    ob = [o for o in bpy.data.objects if o not in before][0]
    ob.name = f'hammer_{name}'
    me = ob.data
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)    # STL is unwelded (mm units here)
    bm.to_mesh(me)
    bm.free()
    for v in me.vertices:
        v.co *= 0.001                                          # mm -> m
    me.update()
    # smooth shading with sharp edges kept: essential for metal reflections
    bpy.ops.object.select_all(action='DESELECT')
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    try:
        bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35))
    except Exception:  # noqa: BLE001  (older Blender)
        bpy.ops.object.shade_smooth()
        me.use_auto_smooth = True
        me.auto_smooth_angle = math.radians(35)
    # flat faces are long thin CAD triangles: weight normals by face area so the flats shade flat
    wn = ob.modifiers.new('weighted_normals', 'WEIGHTED_NORMAL')
    wn.mode = 'FACE_AREA'
    wn.keep_sharp = True
    return ob


def principled(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    return m, nt.nodes, nt.links, nt.nodes['Principled BSDF']


def metal_map(kind):
    f = sorted(METAL_DIR.glob(f'*_{kind}.*'))
    if not f:
        raise SystemExit(f'no *_{kind} map in {METAL_DIR}')
    return bpy.data.images.load(str(f[0]), check_existing=True)


def steel_material():
    m, nodes, links, bsdf = principled('forged_steel_brushed')
    bsdf.inputs['Metallic'].default_value = 1.0
    tc = nodes.new('ShaderNodeTexCoord')
    sep = nodes.new('ShaderNodeSeparateXYZ')
    links.new(tc.outputs['Object'], sep.inputs[0])
    # 1 on the head, 0 on the shank: picks the grain direction
    head_w = nodes.new('ShaderNodeMapRange')
    head_w.inputs['From Min'].default_value = -0.032
    head_w.inputs['From Max'].default_value = -0.018
    links.new(sep.outputs['Z'], head_w.inputs['Value'])
    s = 1.0 / args.grain_tile_m
    imgs = {k: metal_map(k) for k in ('Color', 'Roughness', 'NormalGL')}
    for k in ('Roughness', 'NormalGL'):
        imgs[k].colorspace_settings.name = 'Non-Color'

    def projected(kind, shank):
        """Box-projected map; the image's grain (horizontal) runs along X, or along Z on the shank."""
        mp = nodes.new('ShaderNodeMapping')
        mp.inputs['Scale'].default_value = (s, s, s)
        if shank:
            mp.inputs['Rotation'].default_value = (0, math.radians(90), 0)
        links.new(tc.outputs['Object'], mp.inputs[0])
        im = nodes.new('ShaderNodeTexImage')
        im.image = imgs[kind]
        im.projection = 'BOX'
        im.projection_blend = 0.25
        links.new(mp.outputs[0], im.inputs['Vector'])
        return im

    def by_region(kind, data_type):
        mix = nodes.new('ShaderNodeMix')
        mix.data_type = data_type
        links.new(head_w.outputs[0], mix.inputs[0])
        a_in, b_in, out = {'RGBA': (6, 7, 2), 'FLOAT': (2, 3, 0)}[data_type]
        links.new(projected(kind, True).outputs['Color'], mix.inputs[a_in])
        links.new(projected(kind, False).outputs['Color'], mix.inputs[b_in])
        return mix.outputs[out]

    # colour: the map's variation around a physically plausible steel F0 (~0.58 linear). The map is
    # slightly blue (B/R ~1.13); the real steel is neutral (photos: R=G=B), so desaturate it first.
    gray = nodes.new('ShaderNodeHueSaturation')
    gray.inputs['Saturation'].default_value = 0.0
    links.new(by_region('Color', 'RGBA'), gray.inputs['Color'])
    col = nodes.new('ShaderNodeVectorMath')
    col.operation = 'SCALE'
    links.new(gray.outputs['Color'], col.inputs[0])
    col.inputs['Scale'].default_value = 1.6        # map averages ~0.36 linear -> ~0.58
    links.new(col.outputs[0], bsdf.inputs['Base Color'])
    links.new(by_region('Roughness', 'FLOAT'), bsdf.inputs['Roughness'])
    nm = nodes.new('ShaderNodeNormalMap')
    nm.inputs['Strength'].default_value = 0.6
    links.new(by_region('NormalGL', 'RGBA'), nm.inputs['Color'])
    links.new(nm.outputs['Normal'], bsdf.inputs['Normal'])
    # slight anisotropy along the grain
    tang = nodes.new('ShaderNodeMix')
    tang.data_type = 'VECTOR'
    links.new(head_w.outputs[0], tang.inputs[0])
    tang.inputs[4].default_value = (0, 0, 1)
    tang.inputs[5].default_value = (1, 0, 0)
    vt = nodes.new('ShaderNodeVectorTransform')
    vt.vector_type = 'VECTOR'
    vt.convert_from = 'OBJECT'
    vt.convert_to = 'WORLD'
    links.new(tang.outputs[1], vt.inputs[0])
    links.new(vt.outputs[0], bsdf.inputs['Tangent'])
    bsdf.inputs['Anisotropic'].default_value = 0.4
    return m


def rubber_material(name, srgb, roughness):
    m, nodes, links, bsdf = principled(name)
    bsdf.inputs['Base Color'].default_value = (*[srgb_to_linear(c) for c in srgb], 1)
    bsdf.inputs['Metallic'].default_value = 0.0
    bsdf.inputs['Roughness'].default_value = roughness
    bsdf.inputs['Specular IOR Level'].default_value = 0.5
    # faint moulding texture
    tc = nodes.new('ShaderNodeTexCoord')
    nz = nodes.new('ShaderNodeTexNoise')
    nz.inputs['Scale'].default_value = 900
    links.new(tc.outputs['Object'], nz.inputs['Vector'])
    bump = nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = 0.05
    links.new(nz.outputs['Fac'], bump.inputs['Height'])
    links.new(bump.outputs['Normal'], bsdf.inputs['Normal'])
    return m


parts = {n: import_part(n) for n in ('steel', 'grip_black', 'grip_yellow')}
parts['steel'].data.materials.append(steel_material())
parts['grip_black'].data.materials.append(rubber_material('tpr_black', (40, 40, 40), 0.45))
parts['grip_yellow'].data.materials.append(rubber_material('tpr_yellow', (231, 190, 56), 0.45))
hammer = bpy.data.objects.new('hammer', None)
bpy.context.scene.collection.objects.link(hammer)
for ob in parts.values():
    ob.parent = hammer

# ----------------------------------------------------------------------------- cameras
cam_ob = bpy.context.scene.camera or bpy.data.objects.new('cam', bpy.data.cameras.new('cam'))
if cam_ob.name not in bpy.context.scene.collection.objects:
    bpy.context.scene.collection.objects.link(cam_ob)
scene.camera = cam_ob


def look(eye, target, lens_mm=85, res=(1200, 1200), roll_deg=0.0):
    from mathutils import Vector
    cam_ob.location = eye
    d = Vector(target) - Vector(eye)
    q = d.to_track_quat('-Z', 'Y')
    cam_ob.rotation_euler = q.to_euler()
    cam_ob.rotation_euler.rotate_axis('Z', math.radians(roll_deg))
    cam_ob.data.lens = lens_mm
    cam_ob.data.clip_start = 0.01
    scene.render.resolution_x, scene.render.resolution_y = res


def render_to(name, steel_stats=False):
    scene.render.filepath = str(OUT / f'{name}.png')
    bpy.ops.render.render(write_still=True)
    print('wrote', scene.render.filepath, flush=True)
    if steel_stats:
        # same measure as for the product photos: grey (unsaturated) pixels, not backdrop or black
        import numpy as np
        im = bpy.data.images.load(scene.render.filepath)
        im.colorspace_settings.name = 'Non-Color'      # raw 8-bit values, as in the photos
        a = np.array(im.pixels[:], dtype=np.float32).reshape(im.size[1], im.size[0], 4)[..., :3] * 255
        bpy.data.images.remove(im)
        sat, lum = a.max(2) - a.min(2), a.mean(2)
        m = (sat < 22) & (lum < 240) & (lum > 25)
        v = lum[m]
        if v.size:
            p = np.percentile(v, [5, 25, 50, 75, 95]).round().astype(int).tolist()
            rgb = a[m].mean(0).round(1).tolist()
            print(f'STEEL_STATS {name}: px {int(m.sum())} p5/p25/p50/p75/p95 {p} mean RGB {rgb} '
                  f'(photos: p5 85-133, p50 143-209, p95 219-235, RGB neutral)', flush=True)


# ----------------------------------------------------------------------------- studio (like the photos)
def studio():
    world = scene.world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    # The camera sees a white backdrop like the product photos, but reflections and lighting see a
    # dim grey studio: a uniformly white world makes polished steel reflect pure white everywhere.
    seen = nt.nodes.new('ShaderNodeBackground')
    seen.inputs['Color'].default_value = (1, 1, 1, 1)
    seen.inputs['Strength'].default_value = 1.0
    dim = nt.nodes.new('ShaderNodeBackground')
    dim.inputs['Color'].default_value = (1, 1, 1, 1)
    dim.inputs['Strength'].default_value = 0.12
    lp = nt.nodes.new('ShaderNodeLightPath')
    mix = nt.nodes.new('ShaderNodeMixShader')
    nt.links.new(lp.outputs['Is Camera Ray'], mix.inputs[0])
    nt.links.new(dim.outputs[0], mix.inputs[1])
    nt.links.new(seen.outputs[0], mix.inputs[2])
    out = nt.nodes.new('ShaderNodeOutputWorld')
    nt.links.new(mix.outputs[0], out.inputs[0])
    lights = []
    # softboxes: key (front left, high), fill (right), rim/top (behind); these make the bright
    # bands on the steel, the dim world between them the darker bands
    for loc, size, power in (((-0.6, -0.8, 0.5), 1.0, 14), ((0.8, -0.4, 0.3), 0.6, 11),
                             ((0.0, 0.6, 0.9), 1.2, 15)):
        ld = bpy.data.lights.new('softbox', 'AREA')
        ld.size = size
        ld.energy = power
        lo = bpy.data.objects.new('softbox', ld)
        lo.location = loc
        from mathutils import Vector
        lo.rotation_euler = (Vector((0.085, 0, -0.15)) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()
        scene.collection.objects.link(lo)
        lights.append(lo)
    scene.view_settings.view_transform = 'Standard'
    return lights


if not args.skip_studio:
    lights = studio()
    hammer.location = (0, 0, 0)
    hammer.rotation_euler = (0, 0, 0)
    c = (0.085, 0.0, -0.15)        # hammer centre (m)
    look((0.085, -1.1, -0.05), c, lens_mm=85)
    render_to('studio_side', steel_stats=True)
    look((-0.35, -0.75, -0.35), c, lens_mm=85)
    render_to('studio_three_quarter_below', steel_stats=True)
    look((-0.05, -0.28, -0.12), (0.06, 0, -0.03), lens_mm=85)
    render_to('studio_head_closeup', steel_stats=True)
    look((0.25, -0.3, -0.1), (0.068, 0, -0.24), lens_mm=85)
    render_to('studio_grip_closeup')
    for lo in lights:
        bpy.data.objects.remove(lo, do_unlink=True)

# ----------------------------------------------------------------------------- outdoor
if args.assets:
    A = Path(args.assets)
    hdris = sorted(glob.glob(str(A / 'hdris' / '*' / '*.hdr')))
    texs = [d for d in sorted((A / 'textures').glob('*')) if d.is_dir()]
    random.seed(3)
    prefer = [t for t in texs if any(k in t.name for k in ('sand', 'dry_ground', 'gravel', 'rocky', 'laterite'))]
    texs = prefer or texs
    # BlenderProc's HDRI loader needs a world with exactly one Background node: reset it
    wnt = scene.world.node_tree
    wnt.nodes.clear()
    wnt.links.new(wnt.nodes.new('ShaderNodeBackground').outputs[0], wnt.nodes.new('ShaderNodeOutputWorld').inputs[0])
    # ground plane with the texture
    bpy.ops.mesh.primitive_plane_add(size=60, location=(0, 0, 0))   # edge out of view
    ground = bpy.context.active_object
    scene.view_settings.view_transform = 'AgX' if 'AgX' in [i.identifier for i in
                                                            scene.view_settings.bl_rna.properties['view_transform'].enum_items] else 'Filmic'
    # hammer lying on its side (thickness axis vertical), resting on the ground
    # Lying on its side: the thicker grip (32 mm) lifts the handle end, so tilt 0.75 deg until the
    # head side also touches, then lower it until the lowest point is on the ground.
    hammer.rotation_euler = (math.radians(90.75), 0, math.radians(25))
    hammer.location = (0, 0, 0)
    bpy.context.view_layer.update()
    zmin = min((ob.matrix_world @ v.co).z for ob in parts.values() for v in ob.data.vertices)
    hammer.location = (0, 0, -zmin)
    for k in range(3):
        hdri = random.choice(hdris)
        bproc.world.set_world_background_hdr_img(hdri, strength=1.0, rotation_euler=[0, 0, random.uniform(0, 6.28)])
        t = random.choice(texs)
        m = bpy.data.materials.new(f'ground_{t.name}')
        m.use_nodes = True
        nodes, links = m.node_tree.nodes, m.node_tree.links
        bsdf = nodes['Principled BSDF']
        tcn = nodes.new('ShaderNodeTexCoord')
        mp = nodes.new('ShaderNodeMapping')
        # tile at the texture's real size (Poly Haven meta.json, mm), so the grain is to scale
        tile_m = 2.0
        meta = t / 'meta.json'
        if meta.exists():
            import json
            dims = json.loads(meta.read_text()).get('dimensions') or [2000, 2000]
            tile_m = float(dims[0]) / 1000.0
        mp.inputs['Scale'].default_value = (60 / tile_m, 60 / tile_m, 1)
        links.new(tcn.outputs['UV'], mp.inputs[0])
        for key, sock, noncolor in (('diff', 'Base Color', False), ('rough', 'Roughness', True),
                                    ('nor_gl', 'Normal', True)):
            f = sorted(t.glob(f'*_{key}_*.*'))
            if f:
                im = nodes.new('ShaderNodeTexImage')
                im.image = bpy.data.images.load(str(f[0]), check_existing=True)
                if noncolor:
                    im.image.colorspace_settings.name = 'Non-Color'
                links.new(mp.outputs[0], im.inputs['Vector'])
                if sock == 'Normal':
                    nm = nodes.new('ShaderNodeNormalMap')
                    links.new(im.outputs['Color'], nm.inputs['Color'])
                    links.new(nm.outputs['Normal'], bsdf.inputs['Normal'])
                else:
                    links.new(im.outputs['Color'], bsdf.inputs[sock])
        ground.data.materials.clear()
        ground.data.materials.append(m)
        name = f'{Path(hdri).stem}__{t.name}'
        look((-1.3, -0.9, 0.8), (0.05, 0.05, 0.0), lens_mm=26, res=(1600, 1200))     # chassis camera ~0.8 m
        render_to(f'outdoor_{k}_rover_cam__{name}')
        look((0.0, -0.25, 0.30), (0.05, 0.05, 0.0), lens_mm=24, res=(1600, 1200))    # arm camera, close
        render_to(f'outdoor_{k}_arm_cam__{name}')
print('done', flush=True)
