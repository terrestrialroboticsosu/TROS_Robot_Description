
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


