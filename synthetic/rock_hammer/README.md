# Rock pick hammer: model and synthetic training data

Detector training data for the URC 2027 Autonomy "Fetch" task (rule 1.e.viii): pick up the rock pick
hammer. The rules link to a **KEILEOHO 32 oz brick hammer** (Amazon B08C5D2FHD):
- one-piece forged steel with a brushed or ground satin finish
- a chisel blade, with the edge running across the head's thickness, and a square striking face
- a yellow and black TPR grip

Size, from the listing's dimension drawing: 300 mm overall, a 170 mm head, a 25 mm face and a 145 mm
grip, 920 g.

Rendering runs on a PC with an NVIDIA GPU (BlenderProc). The scripts here only define the model,
materials and scenes.

## Model (`cad/`)

| Script | What it does |
|---|---|
| `hammer_cad.py` | Exact CAD solid (build123d / OpenCascade). The side outline is traced from the side product photo, scaled to the listed sizes and corrected for perspective, then intersected with the thickness profiles: head 25 mm, chisel blade tapering to 20 mm, shank a 9.5 mm flat bar. Writes `rock_hammer.step` and STLs for the steel and the two grip colours. Prints the mass check: 980 g modelled against the listed 920 g. |
| `hammer_mesh.py` | The steel render mesh, from a signed distance field with the same outline. It has the rolled edges the photos show (head top and poll 4 mm, blade underside 1.8 mm, face 3 mm, shank 1.5 mm, chisel edge 0.5 mm), which OpenCascade can't fillet on this shape. It replaces the steel STL. |
| `render_hammer.py` | Look-check renders, for comparing with the product photos. Studio shots like the photos print steel brightness statistics. Outdoor shots use Poly Haven HDRIs and ground. |

```
python hammer_cad.py out        # venv with build123d
python hammer_mesh.py out       # + scikit-image
blenderproc run render_hammer.py --stl-dir out --out renders --metal-dir <Metal011_1K-JPG> --assets <Poly Haven assets>
```

### Materials, checked against the product photos
- **Steel:** ambientCG Metal011 (CC0, brushed steel) colour, roughness (about 0.54) and normal maps.
  - The colour map is desaturated: the photos show neutral steel (R = G = B), while the map is slightly blue.
  - Box-projected, with the grain along the head on the head and down the handle on the shank, plus slight anisotropy.
  - Photo steel (unsaturated pixels): median brightness 143-209, darkest 5% at 85-133, brightest 5% at 219-235.
  - The v4 studio renders, steel only, had medians of 155-176.
- **Grip:** yellow about sRGB (231, 190, 56) and black about (40, 40, 40), both satin, roughness about 0.45. The photos read brighter because the studio lights clip them.

## Training data (`gen/`)

`hammer_generate.py` is the FOD pipeline's BlenderProc generator (ground patch, HDRI lighting,
clutter, labels), adapted for the hammer:
- **Hammer:** one per scene, none in 12% of scenes.
  - Randomised steel and grip materials, sometimes dusty.
  - Lies on one side, tilted to the slope and lowered onto the ground, sometimes partly sunk.
- **Look-alike tools** from Poly Haven at real size as hard negatives: cross-pein hammer, wrenches, screwdrivers, pliers, hatchet, crowbar and others.
- **Rover cameras, mostly near-horizontal:**
  - chassis camera: 1600×1200, 69° field of view, 0.65-0.95 m high, 0-20° down, hammer 1.2-10 m away
  - elbow camera: 75° field of view, 0.25-0.6 m high, 5-30° down, 0.4-2 m away
- **Labels:** YOLO boxes, class 0 `rock_hammer`.

`assemble.py` builds `hammer_generate.py` from the FOD project's `synth/generate.py` (reused
sections) and the `part_*.py` files. `hammer_generate.py` is included as assembled.
`make_dataset.py` splits the renders by scene into a YOLO dataset.

```
python assemble.py <FODModel>/synth/generate.py
python <FODModel>/scripts/download_polyhaven.py --config hammer_config.yaml    # tools, desert textures
blenderproc run hammer_generate.py --config hammer_config.yaml --start-index 0 --num-scenes 500
python make_dataset.py --config hammer_config.yaml
```

## First run
- 500 scenes, 6 views each, 3000 images, about 45 s per scene on an RTX 2080 Super.
- 14 scenes on the `rocky_terrain_02` ground (green moss, not desert) were left out of the dataset
  afterwards, and that ground is now excluded in `hammer_config.yaml`.
- Dataset: 2772 train and 144 val images, split by scene, 2278 with the hammer.
- Box height at 1280 wide: median 33 px, 10% at 7 px or less. Far hammers are small, so the
  detector is trained at image size 1280, with YOLO26s.
- Scene numbers used: 100-599 for training. **Scenes 600-649 are a held-out test set: never reuse
  them for training.** Start new training runs at 650 or above (`--start-index`).
- Test on scenes 600-649 (300 images, 241 hammers, synthetic): at confidence 0.5 it found 236 and
  made 3 false detections. The only misses were hammers under 8 px high; the false detections were
  look-alike tools, a pebble and a stick, all 15 px high or less. 0.5 is the starting cutoff, to be
  checked again on real photos.

## Still to check
- Against the real hammer, once the team has one: measure the thicknesses (the shank and the hidden
  tang are inferred) and photograph it outdoors to compare the steel finish.
- A real validation set of hammer photos, labelled from scratch, before trusting any synthetic-only
  score.
