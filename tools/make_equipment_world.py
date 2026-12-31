#!/usr/bin/env python3
"""Build the Equipment Servicing typing setup for Gazebo.

Writes, from one set of measurements:
  models/k552_keyboard/   Redragon K552: 87 keys, each a spring-loaded slider
  models/urc_lander/      lander front panel, the four corner ArUco markers,
                          the display, and the glyph textures it shows
  world/equipment_servicing.sdf
  config/keyboard_k552.yaml   every key's position, the markers and the
                              display, in the keyboard's own frame and in the
                              world. Used by the keyboard_sim node and by
                              anything that has to find a key.

    python3 tools/make_equipment_world.py
    python3 tools/make_equipment_world.py --height 1.1 --switch blue

Sources (rules 1.d.ii, Equipment Servicing, "Autonomous Typing"):
- Keyboard: Redragon K552, 87-key tenkeyless US layout, 354 x 123 x 37 mm.
  Mounted vertically. Key travel 4 mm; actuation about 2 mm at 40-55 g
  (Outemu red; the blue variant is about 2.3 mm at 60 g, see --switch).
- Markers: 2 x 2 cm, DICT_4X4_50, "by the corners". Measured from the rules'
  picture (page 5, scaled by the keyboard's 354 mm width): id 1 top-left,
  4 top-right, 2 bottom-left, 3 bottom-right, centres 187 mm either side of the
  keyboard centre and 71 mm above/below it, i.e. diagonally outside each corner
  (about 10 mm past the end and the top/bottom edge). The 2 cm includes the
  white border, so the black square is 15 mm. The real placement may differ a
  little.
- Display: the rules link a Waveshare 4.2 inch e-ink display (Amazon
  B074NR1SW2; 400 x 300, active area about 85 x 64 mm, module board about
  103 x 78.5 mm). Dark text on a light, non-glowing background, placed above
  the keyboard (its real position is not given). --display picks other sizes.
  keyboard_sim delays each screen update, as e-ink refreshes slowly.

Keyboard frame K (used throughout config/keyboard_k552.yaml): origin at the
centre of the case's back face, x to the right and y up as you face the keys,
z out of the key tops towards you. A key's joint position is how far it is
pushed in, 0 to 4 mm.

Needs Pillow, NumPy, SciPy and OpenCV (for the ArUco images).
"""
import argparse
import os

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation
import yaml

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
U = 0.01905                                  # one key unit, m
CASE = (0.354, 0.123, 0.025)                 # case width, height, thickness
KEY_TOP_Z = 0.037                            # key tops, unpressed, above the back face
KEYCAP_DEPTH = 0.008
FN_ROW_GAP = 0.15                            # extra gap under the function row, in units
SWITCHES = {
    # name: (actuation mm, release mm, force at rest N, force at bottom N)
    'red': (2.0, 1.6, 0.32, 0.56),
    'blue': (2.3, 1.9, 0.40, 0.70),
}
# E-ink panel sizes (Waveshare-style modules), m: active area and outline.
DISPLAYS = {
    '2.9': dict(active=(0.0669, 0.0291), outline=(0.0790, 0.0367)),
    '4.2': dict(active=(0.0848, 0.0636), outline=(0.1030, 0.0785)),   # the rules' display
    '7.5': dict(active=(0.1632, 0.0979), outline=(0.1702, 0.1112)),
}
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
MONO = '/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf'


# ------------------------------------------------------------------ layout
def k552_layout():
    """List of keys: name, legend, char, shifted char, row, left edge, width (units)."""
    keys = []

    def add(name, label, x, row, w=1.0, char=None, shift=None):
        keys.append(dict(name=name, label=label, row=row, x_u=x, width_u=w,
                         char=char, shift=shift))

    add('esc', 'Esc', 0, 0)
    for i in range(12):
        add(f'f{i + 1}', f'F{i + 1}', 2 + i + 0.5 * (i // 4), 0)
    for i, (n, label) in enumerate([('print', 'PrtSc'), ('scroll', 'ScrLk'),
                                    ('pause', 'Pause')]):
        add(n, label, 15.25 + i, 0)

    names = ['grave', '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', 'minus', 'equal']
    for i, (n, c, s) in enumerate(zip(names, '`1234567890-=', '~!@#$%^&*()_+')):
        add(n, f'{s}\n{c}' if not c.isdigit() else f'{s}\n{c}', i, 1, char=c, shift=s)
    add('backspace', 'Bksp', 13, 1, 2.0, char='\b', shift='\b')
    for i, (n, label) in enumerate([('insert', 'Ins'), ('home', 'Home'), ('pageup', 'PgUp')]):
        add(n, label, 15.25 + i, 1)

    add('tab', 'Tab', 0, 2, 1.5)
    row = list('qwertyuiop') + ['lbracket', 'rbracket']
    for i, (n, c, s) in enumerate(zip(row, 'qwertyuiop[]', 'QWERTYUIOP{}')):
        add(n, c.upper() if c.isalpha() else f'{s}\n{c}', 1.5 + i, 2, char=c, shift=s)
    add('backslash', '|\n\\', 13.5, 2, 1.5, char='\\', shift='|')
    for i, (n, label) in enumerate([('delete', 'Del'), ('end', 'End'), ('pagedown', 'PgDn')]):
        add(n, label, 15.25 + i, 2)

    add('capslock', 'Caps', 0, 3, 1.75)
    row = list('asdfghjkl') + ['semicolon', 'quote']
    for i, (n, c, s) in enumerate(zip(row, "asdfghjkl;'", 'ASDFGHJKL:"')):
        add(n, c.upper() if c.isalpha() else f'{s}\n{c}', 1.75 + i, 3, char=c, shift=s)
    add('enter', 'Enter', 12.75, 3, 2.25, char='\n', shift='\n')

    add('lshift', 'Shift', 0, 4, 2.25)
    row = list('zxcvbnm') + ['comma', 'period', 'slash']
    for i, (n, c, s) in enumerate(zip(row, 'zxcvbnm,./', 'ZXCVBNM<>?')):
        add(n, c.upper() if c.isalpha() else f'{s}\n{c}', 2.25 + i, 4, char=c, shift=s)
    add('rshift', 'Shift', 12.25, 4, 2.75)
    add('up', '^', 16.25, 4)

    for n, label, x, w in [('lctrl', 'Ctrl', 0, 1.25), ('lwin', 'Win', 1.25, 1.25),
                           ('lalt', 'Alt', 2.5, 1.25), ('space', '', 3.75, 6.25),
                           ('ralt', 'Alt', 10, 1.25), ('fn', 'Fn', 11.25, 1.25),
                           ('menu', 'Menu', 12.5, 1.25), ('rctrl', 'Ctrl', 13.75, 1.25)]:
        add(n, label, x, 5, w, char=' ' if n == 'space' else None,
            shift=' ' if n == 'space' else None)
    for i, (n, label) in enumerate([('left', '<'), ('down', 'v'), ('right', '>')]):
        add(n, label, 15.25 + i, 5)

    assert len(keys) == 87, len(keys)
    width_u = 18.25
    height_u = 6 + FN_ROW_GAP
    for k in keys:
        top_u = 0.0 if k['row'] == 0 else k['row'] + FN_ROW_GAP
        k['x'] = (k['x_u'] + k['width_u'] / 2) * U - width_u * U / 2
        k['y'] = height_u * U / 2 - (top_u + 0.5) * U
    return keys


# --------------------------------------------------------------- textures
def legend_texture(label, width_u, path):
    """Red legend on a black keycap top, as on the K552."""
    px = 96
    image = Image.new('RGB', (int(px * width_u), px), (14, 14, 16))
    draw = ImageDraw.Draw(image)
    lines = label.split('\n') if label else []
    size = 46 if len(lines) == 1 and len(label) <= 1 else 26 if len(lines) == 2 else 24
    font = ImageFont.truetype(FONT, size)
    for i, line in enumerate(lines):
        w = draw.textlength(line, font=font)
        y = (px - size) / 2 if len(lines) == 1 else 12 + i * 40
        draw.text(((image.width - w) / 2, y - 4), line, font=font, fill=(235, 30, 35))
    image.save(path)


def aruco_texture(marker_id, path, px_per_cell=40):
    """4x4_50 marker with a one-cell white border (6 cells black, 8 with border)."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    marker = draw(dictionary, marker_id, 6 * px_per_cell)
    image = np.full((8 * px_per_cell, 8 * px_per_cell), 255, np.uint8)
    image[px_per_cell:7 * px_per_cell, px_per_cell:7 * px_per_cell] = marker
    cv2.imwrite(path, image)


EINK_PAPER = (205, 205, 198)                 # light grey "paper"


def glyph_texture(ch, path, size=(60, 96)):
    image = Image.new('RGB', size, EINK_PAPER)
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype(MONO, 80)
    w = draw.textlength(ch, font=font)
    draw.text(((size[0] - w) / 2, -2), ch, font=font, fill=(20, 20, 22))
    image.save(path)


GLYPHS = ''.join(chr(c) for c in range(33, 127))


# ------------------------------------------------------------------ helpers
def inertia(mass, sx, sy, sz):
    return (f'<inertial><mass>{mass:.6f}</mass><inertia>'
            f'<ixx>{mass * (sy * sy + sz * sz) / 12:.3e}</ixx><iyy>{mass * (sx * sx + sz * sz) / 12:.3e}</iyy>'
            f'<izz>{mass * (sx * sx + sy * sy) / 12:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>'
            '</inertia></inertial>')


def pose(xyz, rpy=(0, 0, 0)):
    return '<pose>' + ' '.join(f'{v:.6f}' for v in (*xyz, *rpy)) + '</pose>'


def textured_plane(name, xyz, size, texture, rpy=(0, 0, 0), emissive=False):
    glow = '<emissive>0.6 0.6 0.6 1</emissive>' if emissive else ''
    return (f'<visual name="{name}">{pose(xyz, rpy)}<geometry><plane><normal>0 0 1</normal>'
            f'<size>{size[0]:.5f} {size[1]:.5f}</size></plane></geometry><material>'
            f'<diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>{glow}<pbr><metal>'
            f'<albedo_map>{texture}</albedo_map><metalness>0</metalness><roughness>1</roughness>'
            '</metal></pbr></material></visual>')


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', newline='\n') as f:
        f.write(text)


# --------------------------------------------------------------- keyboard
def write_keyboard(keys, switch):
    act, rel, f_rest, f_bottom = SWITCHES[switch]
    travel = 0.004
    stiffness = (f_bottom - f_rest) / travel
    reference = -f_rest / stiffness                # pre-load holds the key out
    folder = os.path.join(ROOT, 'models', 'k552_keyboard')
    textures = os.path.join(folder, 'materials', 'textures')
    os.makedirs(textures, exist_ok=True)

    parts = [f'<link name="case">{pose((0, 0, CASE[2] / 2))}{inertia(0.8, *CASE)}'
             f'<collision name="c"><geometry><box><size>{CASE[0]} {CASE[1]} {CASE[2]}</size></box>'
             '</geometry></collision><visual name="v"><geometry><box>'
             f'<size>{CASE[0]} {CASE[1]} {CASE[2]}</size></box></geometry><material>'
             '<ambient>0.08 0.08 0.09 1</ambient><diffuse>0.1 0.1 0.11 1</diffuse>'
             '</material></visual></link>',
             '<joint name="mount" type="fixed"><parent>world</parent><child>case</child></joint>']
    for k in keys:
        sx, sy = k['width_u'] * U - 0.0012, U - 0.0012
        z = KEY_TOP_Z - KEYCAP_DEPTH / 2
        legend_texture(k['label'], k['width_u'], os.path.join(textures, f'key_{k["name"]}.png'))
        parts.append(
            f'<link name="cap_{k["name"]}">{pose((k["x"], k["y"], z))}'
            f'{inertia(0.004, sx, sy, KEYCAP_DEPTH)}'
            f'<collision name="c"><geometry><box><size>{sx:.5f} {sy:.5f} {KEYCAP_DEPTH}</size>'
            '</box></geometry><surface><friction><ode><mu>0.6</mu></ode></friction></surface>'
            '</collision><visual name="cap"><geometry><box>'
            f'<size>{sx:.5f} {sy:.5f} {KEYCAP_DEPTH}</size></box></geometry><material>'
            '<ambient>0.05 0.05 0.06 1</ambient><diffuse>0.07 0.07 0.08 1</diffuse>'
            '</material></visual>'
            + textured_plane('legend', (0, 0, KEYCAP_DEPTH / 2 + 0.0002),
                             (sx - 0.002, sy - 0.002),
                             f'model://k552_keyboard/materials/textures/key_{k["name"]}.png')
            + '</link>'
            f'<joint name="key_{k["name"]}" type="prismatic"><parent>case</parent>'
            f'<child>cap_{k["name"]}</child><axis><xyz>0 0 -1</xyz>'
            f'<limit><lower>0</lower><upper>{travel}</upper><effort>100</effort>'
            '<velocity>1</velocity></limit><dynamics><damping>0.5</damping>'
            f'<spring_reference>{reference:.6f}</spring_reference>'
            f'<spring_stiffness>{stiffness:.3f}</spring_stiffness></dynamics></axis></joint>')
    parts.append('<plugin filename="gz-sim-joint-state-publisher-system" '
                 'name="gz::sim::systems::JointStatePublisher">'
                 '<topic>/keyboard/joint_state</topic><update_rate>200</update_rate></plugin>')
    write(os.path.join(folder, 'model.sdf'),
          '<?xml version="1.0" ?>\n<sdf version="1.8">\n'
          '  <!-- Redragon K552. Generated by tools/make_equipment_world.py; do not edit.\n'
          '       Frame: origin at the centre of the back face, x right, y up, z out of\n'
          f'       the keys. Each key slides 0-4 mm along -z on a spring ({switch} switch:\n'
          f'       {f_rest * 102:.0f} g at rest, {f_bottom * 102:.0f} g at the bottom). -->\n'
          '  <model name="k552_keyboard">\n    ' + '\n    '.join(parts)
          + '\n  </model>\n</sdf>\n')
    write(os.path.join(folder, 'model.config'),
          '<?xml version="1.0"?>\n<model><name>k552_keyboard</name><version>1.0</version>'
          '<sdf version="1.8">model.sdf</sdf><description>Redragon K552 with 87 '
          'spring-loaded keys.</description></model>\n')
    return dict(actuation_mm=act, release_mm=rel, rest_force_n=f_rest,
                bottom_force_n=f_bottom, travel_mm=travel * 1000)


# ----------------------------------------------------------------- lander
def write_lander(k_rot, k_pos, display):
    """Static lander front with markers and the display, placed around K."""
    folder = os.path.join(ROOT, 'models', 'urc_lander')
    textures = os.path.join(folder, 'materials', 'textures')
    os.makedirs(textures, exist_ok=True)
    rpy = k_rot.as_euler('xyz')

    def in_world(p):
        return k_rot.apply(p) + k_pos

    body = (1.0, 1.6, 1.5)
    visuals = [f'<collision name="body_collision">{pose((body[0] / 2, 0, body[2] / 2))}<geometry><box>'
               f'<size>{body[0]} {body[1]} {body[2]}</size></box></geometry></collision>'
               f'<visual name="body">{pose((body[0] / 2, 0, body[2] / 2))}<geometry><box>'
               f'<size>{body[0]} {body[1]} {body[2]}</size></box></geometry><material>'
               '<ambient>0.55 0.55 0.52 1</ambient><diffuse>0.7 0.7 0.66 1</diffuse>'
               '</material></visual>']
    # Black backing board behind the keyboard and markers, as in the rules' picture.
    board = (0.46, 0.17)
    visuals.append(f'<visual name="board">{pose(in_world((0, 0, 0.0004)), rpy)}<geometry>'
                   f'<plane><normal>0 0 1</normal><size>{board[0]} {board[1]}</size></plane>'
                   '</geometry><material><ambient>0.02 0.02 0.02 1</ambient>'
                   '<diffuse>0.03 0.03 0.03 1</diffuse></material></visual>')
    markers = {}
    mx, my = 0.1873, 0.0710                  # centres, from the rules' picture
    white = 0.02                             # 2 cm including the white border
    black = white * 6 / 8                    # the 6-cell black square (15 mm)
    for marker_id, (x, y), corner in [(1, (-mx, my), 'top_left'), (4, (mx, my), 'top_right'),
                                      (2, (-mx, -my), 'bottom_left'),
                                      (3, (mx, -my), 'bottom_right')]:
        aruco_texture(marker_id, os.path.join(textures, f'aruco_4x4_50_{marker_id}.png'))
        visuals.append(textured_plane(
            f'marker_{marker_id}', in_world((x, y, 0.0008)), (white, white),
            f'model://urc_lander/materials/textures/aruco_4x4_50_{marker_id}.png', rpy))
        markers[marker_id] = dict(corner=corner, size_m=round(black, 4), center_k=[x, y, 0.0008],
                                  center_world=in_world((x, y, 0.0008)).round(5).tolist())

    # Display: module outline and the e-ink area; keyboard_sim adds the text.
    bezel = (*display['outline'], 0.008)
    dc = (0, display['center_y'], bezel[2] / 2)
    visuals.append(f'<visual name="display_bezel">{pose(in_world(dc), rpy)}<geometry><box>'
                   f'<size>{bezel[0]} {bezel[1]} {bezel[2]}</size></box></geometry><material>'
                   '<ambient>0.05 0.05 0.05 1</ambient><diffuse>0.06 0.06 0.06 1</diffuse>'
                   '</material></visual>'
                   f'<collision name="display_bezel_collision">{pose(in_world(dc), rpy)}<geometry><box>'
                   f'<size>{bezel[0]} {bezel[1]} {bezel[2]}</size></box></geometry></collision>')
    screen_z = bezel[2] + 0.0003
    # Blank "paper" texture, so the screen is lit exactly like the letters on it.
    Image.new('RGB', (16, 16), EINK_PAPER).save(os.path.join(textures, 'eink_paper.png'))
    visuals.append(textured_plane(
        'display_screen', in_world((0, display['center_y'], screen_z)),
        (display['width'], display['height']),
        'model://urc_lander/materials/textures/eink_paper.png', rpy))
    for ch in GLYPHS:
        glyph_texture(ch, os.path.join(textures, f'glyph_{ord(ch):02x}.png'))

    write(os.path.join(folder, 'model.sdf'),
          '<?xml version="1.0" ?>\n<sdf version="1.8">\n'
          '  <!-- Lander front for Equipment Servicing. Generated by\n'
          '       tools/make_equipment_world.py; do not edit. Front face at x = 0,\n'
          '       body behind it. Corner markers 2 x 2 cm, DICT_4X4_50. -->\n'
          '  <model name="urc_lander">\n    <static>true</static>\n    <link name="link">\n      '
          + '\n      '.join(visuals) + '\n    </link>\n  </model>\n</sdf>\n')
    write(os.path.join(folder, 'model.config'),
          '<?xml version="1.0"?>\n<model><name>urc_lander</name><version>1.0</version>'
          '<sdf version="1.8">model.sdf</sdf><description>Mock lander front panel with the '
          'typing keyboard markers and display.</description></model>\n')
    # Text layout on the screen, for keyboard_sim: two lines of text at most.
    char_h = min(0.012, display['height'] / 2.6)
    char_w = 0.6 * char_h
    cols = int((display['width'] - 0.004) / char_w)
    rows = max(1, int((display['height'] - 0.002) / (char_h * 1.25)))
    origin = (-display['width'] / 2 + 0.002 + char_w / 2,
              display['center_y'] + display['height'] / 2 - 0.002 - char_h / 2,
              screen_z + 0.0004)
    return markers, dict(
        size_m=[display['width'], display['height']], center_k=[0, display['center_y'], screen_z],
        center_world=in_world((0, display['center_y'], screen_z)).round(5).tolist(),
        char_size_m=[char_w, char_h], line_spacing=1.25, columns=cols, rows=rows,
        first_char_k=list(origin), glyph_uri='model://urc_lander/materials/textures/glyph_%02x.png',
        type='e-ink', panel_inch=display['inch'], refresh_s=display['refresh_s'],
        note='Waveshare 4.2 inch e-ink per the rules link; position above the keyboard '
             'and the font are assumptions.')


def write_world(k_rot, k_pos, rover_start):
    rpy = k_rot.as_euler('xyz')
    world = f'''<?xml version="1.0" ?>
<sdf version="1.8">
  <!-- URC 2027 Equipment Servicing Mission (rules 1.d). Generated by
       tools/make_equipment_world.py; edit that, not this file.
       Flat ground in front of a mock lander. The lander's front face is the
       plane x = 0, facing -x; the K552 is mounted vertically on it with the
       four 2 cm corner markers and a display above it. The rover starts at
       x = {rover_start[0]}, facing the lander.
       Only the typing task is modelled so far. -->
  <world name="equipment_servicing">
    <physics name="2ms" type="ignored">
      <!-- 2 ms steps: the keys are light and their springs stiff. -->
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <!-- Near the Mars Desert Research Station. -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>38.4064</latitude_deg>
      <longitude_deg>-110.7920</longitude_deg>
      <elevation>1350</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.62 0.74 0.88 1</background>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0 0 0 1</specular>
      <direction>0.4 0.3 -0.85</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material>
            <ambient>0.62 0.52 0.42 1</ambient>
            <diffuse>0.72 0.6 0.48 1</diffuse>
            <specular>0 0 0 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <include>
      <uri>model://urc_lander</uri>
      <name>urc_lander</name>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <!-- Must match config/keyboard_k552.yaml (keyboard_pose_world). -->
    <include>
      <uri>model://k552_keyboard</uri>
      <name>k552_keyboard</name>
      <pose>{k_pos[0]:.5f} {k_pos[1]:.5f} {k_pos[2]:.5f} {rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}</pose>
    </include>
  </world>
</sdf>
'''
    write(os.path.join(ROOT, 'world', 'equipment_servicing.sdf'), world)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--height', type=float, default=0.80,
                        help='keyboard centre height above the ground, m (rules: up to 1.5)')
    parser.add_argument('--switch', choices=sorted(SWITCHES), default='red')
    parser.add_argument('--display', choices=sorted(DISPLAYS), default='4.2',
                        help='e-ink panel size, inches')
    parser.add_argument('--refresh', type=float, default=0.5,
                        help='seconds before a keystroke shows on the e-ink display')
    parser.add_argument('--rover-start', type=float, default=-2.0,
                        help='rover start x, m (the lander face is at x = 0)')
    args = parser.parse_args()

    keys = k552_layout()
    # K -> world: x_K = -y, y_K = +z, z_K = -x (keys face the rover, which looks along +x).
    k_rot = Rotation.from_matrix(np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float))
    k_pos = np.array([0.0, 0.0, args.height])
    switch = write_keyboard(keys, args.switch)
    panel = DISPLAYS[args.display]
    display = dict(width=panel['active'][0], height=panel['active'][1],
                   outline=panel['outline'], inch=float(args.display), refresh_s=args.refresh,
                   center_y=CASE[1] / 2 + 0.03 + panel['outline'][1] / 2)
    markers, display_info = write_lander(k_rot, k_pos, display)
    write_world(k_rot, k_pos, (args.rover_start, 0.0))

    out = {
        'about': 'Generated by tools/make_equipment_world.py. Frame K: origin at the centre '
                 'of the keyboard back face, x right, y up, z out of the keys. Key x/y are '
                 'the keycap centres; key_top_z_k is the unpressed keycap top.',
        'model': 'Redragon K552 (87-key TKL, US)',
        'switch': dict(type=args.switch, **switch),
        'key_unit_m': U,
        'case_size_m': list(CASE),
        'key_top_z_k': KEY_TOP_Z,
        'keyboard_pose_world': dict(position=k_pos.round(5).tolist(),
                                    rpy=[round(float(v), 6) for v in k_rot.as_euler('xyz')]),
        'markers': markers,
        'display': display_info,
        'keys': [dict(name=k['name'], joint=f'key_{k["name"]}', label=k['label'],
                      char=k['char'], shift=k['shift'], width_u=k['width_u'],
                      center_k=[round(k['x'], 5), round(k['y'], 5)],
                      top_center_world=k_rot.apply([k['x'], k['y'], KEY_TOP_Z]).__add__(
                          k_pos).round(5).tolist())
                 for k in keys],
    }
    write(os.path.join(ROOT, 'config', 'keyboard_k552.yaml'),
          yaml.safe_dump(out, sort_keys=False, allow_unicode=True, width=100))
    print(f'Wrote models/k552_keyboard, models/urc_lander, world/equipment_servicing.sdf, '
          f'config/keyboard_k552.yaml ({len(keys)} keys, {args.switch} switches, keyboard '
          f'centre {args.height:.2f} m up, {args.display} inch e-ink display)')


if __name__ == '__main__':
    main()
