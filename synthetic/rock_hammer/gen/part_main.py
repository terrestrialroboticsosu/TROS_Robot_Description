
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
