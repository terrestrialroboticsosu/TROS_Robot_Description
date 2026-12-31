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


