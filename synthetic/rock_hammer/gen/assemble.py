"""Build hammer_generate.py from the FOD pipeline's synth/generate.py (reused sections, verbatim
apart from 6 small edits) and the new parts in this folder.

    python assemble.py <path to FODModel/synth/generate.py>
"""
import hashlib
import sys
from pathlib import Path

here = Path(__file__).parent
fod = Path(sys.argv[1]).read_text(encoding='utf-8').splitlines(keepends=True)


def lines(a, b):
    return ''.join(fod[a - 1:b])


def edit(text, old, new):
    assert text.count(old) == 1, old
    return text.replace(old, new)


args_init = lines(49, 118)
args_init = edit(args_init, 'ASSETS = cfg_path(CFG["paths"]["assets_dir"])\nMODELS_DIR = cfg_path(CFG["paths"]["models_dir"])\n',
                 'ASSET_DIRS = [cfg_path(p) for p in CFG["paths"]["assets_dirs"]]\n'
                 'HAMMER_DIR = cfg_path(CFG["paths"]["hammer_dir"])\nMETAL_DIR = cfg_path(CFG["paths"]["metal_dir"])\n')
args_init = edit(args_init, 'print("[fod]", *a, flush=True)', 'print("[hammer]", *a, flush=True)')
args_init = edit(args_init, '# reads the custom property `category_id` (FOD: class+1, everything else 0 - set before each render)',
                 '# reads the custom property `category_id` (hammer: 1, everything else 0 - set before each render)')
ground_part = lines(140, 428)
# Blender's image.pixels are sRGB-encoded for 8-bit sRGB images (not linear): convert before averaging,
# otherwise the far ground comes out about twice too bright (a pale band at the horizon)
ground_part = edit(ground_part, '        img.pixels.foreach_get(px)  # Blender returns linear values for sRGB images\n'
                   '        MEAN_CACHE[path] = tuple(float(c) for c in px.reshape(-1, 4)[::7, :3].mean(0))\n',
                   '        img.pixels.foreach_get(px)  # sRGB-encoded values for 8-bit sRGB images\n'
                   '        a = px.reshape(-1, 4)[::7, :3].astype(np.float64)\n'
                   '        if not img.is_float:\n'
                   '            a = np.where(a <= 0.04045, a / 12.92, ((a + 0.055) / 1.055) ** 2.4)\n'
                   '        MEAN_CACHE[path] = tuple(float(c) for c in a.mean(0))\n')
clutter_part = lines(598, 637)
# softer bump on pebbles and twigs (ridged, shell-like look up close)
clutter_part = edit(clutter_part, '    bump.inputs["Strength"].default_value = 0.4\n',
                    '    bump.inputs["Strength"].default_value = 0.15\n')
labels_cleanup = edit(lines(768, 812), 'if ob.name.startswith(("tmpl_", "dis_")) and "." in ob.name:',
                      'if ob.name.startswith(("tmpl_", "dis_", "tool_")) and "." in ob.name:')
new = {n: (here / f'part_{n}.py').read_text(encoding='utf-8')
       for n in ('new_header', 'camera_assets', 'hammer', 'tools_cameras', 'main')}
out = (new['new_header'] + args_init + new['camera_assets'] + ground_part + lines(429, 506) + new['hammer']
       + clutter_part + lines(686, 745) + new['tools_cameras'] + labels_cleanup + new['main'])
(here / 'hammer_generate.py').write_text(out, encoding='utf-8', newline='\n')
print('hammer_generate.py', len(out.splitlines()), 'lines, sha256', hashlib.sha256(out.encode()).hexdigest())
