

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


