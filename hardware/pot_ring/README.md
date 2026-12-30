# Potentiometer ring encoder (arm joints)

An add-on sensor that tells each arm joint its **absolute angle at power-up**, without
changing the arm. A printed ring gear goes around the joint on its moving side and turns a
small gear on a 10-turn potentiometer, held by a printed bracket on the fixed side. The
potentiometer's middle pin goes straight to the Talon SRX's analog input.

![The elbow with the ring fitted, from four sides](img/elbow_on_cad.png)

*Elbow from the URDF CAD: upper-arm side (fixed) blue, forearm (moves) green, ring gear
orange, pinion gold, bracket magenta, potentiometer black, joint axis red.*

**Status:** elbow designed and checked against the CAD. Shoulder, turret and wrist are not
done, and nothing has been printed or fitted yet. All dimensions come from the URDF meshes,
which are an older version of the arm, so **measure the real joint before printing** (see
[Settings](#settings-to-check-on-the-real-arm)).

## Why this design

| Requirement | How it's met |
|---|---|
| Arm is already built: add-on only | The ring clamps around the joint in two halves; the bracket screws to an existing wall. At most a few small holes are drilled. |
| Cheap | About $5–20 per joint. No microcontroller: the potentiometer is read by the Talon. |
| Absolute at power-up | Over the whole joint travel the potentiometer turns less than its 10 turns, so every angle has its own reading. |
| Works with Talon closed loop | The Talon still runs its loop on the **motor encoder**. The potentiometer only sets the starting position. |

Options that were looked at and rejected:

- **AS5600 magnetic encoder on the joint axis** (`../as5600_mount/`): on this arm the moving
  part wraps around the end of each joint axis, so there's nothing fixed nearby to hold the
  sensor. Rendered on the CAD, it can't work at the elbow or shoulder.
- **CTRE CANcoder as the Talon's feedback:** the Talon SRX can't use a CANcoder as its
  feedback sensor (Phoenix 5 limitation).
- **Commercial ring encoders** (e.g. RLS AksIM): $200–500 per joint, and they need a
  microcontroller to read them.
- **Coarse potentiometer plus the motor encoder's angle within a turn:** at about 625:1
  overall, one motor turn is only 0.58° of joint movement. The potentiometer would have to be
  within ±0.29° to pick the right turn, and it isn't.
- **Home switches:** they would give about 0.05°, but each joint would move at every
  start-up. Not used.

## Accuracy

| | Joint angle | Gripper tip, keyboard ~1 m away |
|---|---|---|
| Potentiometer as fitted | about ±1.2° | about 2 cm |
| After calibration | about ±0.5° | about 1 cm |
| Typing needs | about 0.15° per joint | 5 mm |

Error budget behind the first line: potentiometer linearity (±0.25% of 3600° for the Bourns
part, about ±0.8° at the joint with the elbow ratio), the Talon's 10-bit input (about 0.3° at
the joint per step), printed-gear backlash (0.1–0.2°) and any off-centring of the ring.

So the potentiometer is for a safe, roughly-correct start. **Typing accuracy comes from the
gripper camera:** near the keyboard the arm is steered by what the camera sees, and the
motor encoders make those small moves very precisely (at 625:1, even a 12-count motor encoder
gives about 0.012° per count).
The camera is an Arducam 1080p low-distortion USB board (IMX323, M12 manual-focus lens, about
$40). Global shutter isn't needed, because the arm stops before each picture.

## How the gearing is chosen

The potentiometer should use as many of its 10 turns as possible: the more it turns per
joint degree, the smaller its errors at the joint. The model sets the pinion's tooth count
from `joint_range` so the potentiometer turns about 9.4 times over the travel, rounding up,
and never fewer than 11 teeth:

```
pinion_T = ceil(ring_T × joint_range / (360 × 9.4))
ratio    = ring_T / pinion_T
```

| Joint travel | Pinion | Ratio | Potentiometer turns |
|---|---|---|---|
| 360° | 14 T | 9.3 | 9.3 |
| **300° (elbow default)** | **12 T** | **10.8** | **9.0** |
| 270° | 11 T | 11.8 | 8.9 |

The ring has 130 teeth at module 1 (pitch diameter 130 mm). With the elbow default the
potentiometer shaft is 71 mm from the joint axis. **Measure the real travel:** a smaller range
gives a finer reading. If the joint can turn further than `joint_range` (even by hand with the
power off), the potentiometer hits its end stop and may break.

## Parts

![The three printed parts](img/parts.png)

| Part | Qty | Size | Notes |
|---|---|---|---|
| `ring_half` | 2 | 132 × 68 × 6 mm | Identical halves of a 130-tooth gear, split between teeth. Three counterbored M3 holes each, and a small mark at 90° for lining up. |
| `pinion` | 1 | 14 mm across, 11 mm tall | 12 teeth, 1/4" bore, hub with an M3 grub screw and nut trap |
| `bracket` | 1 | 30 × 32 × 36 mm | L-shape: a plate with a slot for the potentiometer (±1 mm to set the mesh), and a web with two M3 holes. Gussets between them. |

Print in **PETG** (PLA creeps near warm motors), 4 walls, 40% infill.
- Ring halves: flat, teeth up.
- Pinion: hub up.
- Bracket: lying on its side, no supports.

The pinion has only about 1.5 mm of plastic between its teeth and the shaft. If it cracks,
raise `m` (the module) and `ring_T` together, or have one machined.

### Bought parts, per joint

| Part | Approx. cost | Notes |
|---|---|---|
| 10-turn 10 kΩ potentiometer, 22 mm body, 3/8"-32 bushing | $3–15 | Bourns 3590S-2-103L (±0.25% linearity) or a 3590S clone (cheaper, worse linearity, often a 6 mm shaft) |
| M3 × 8 screws | 6 | ring to the moving face; or VHB tape instead |
| M3 screws | 2 | bracket to the fixed wall |
| M3 grub screw and M3 nut | 1 each | pinion |
| 3-core cable | | to the Talon's data port |

## Making the STL files

Set the joint's numbers at the top of `pot_ring.scad`, then:

```
cd hardware/pot_ring
openscad -D 'part="ring_half"' -o ring_half.stl pot_ring.scad    # print two
openscad -D 'part="pinion"'    -o pinion.stl    pot_ring.scad
openscad -D 'part="bracket"'   -o bracket.stl   pot_ring.scad
```

OpenSCAD prints the pinion size, ratio, turns used and potentiometer position. It stops
with a message if:
- the potentiometer would run out of turns
- the ring is too narrow
- the pot shaft is too short to reach the pinion
- the pot body would hit the bracket's web

Opening `pot_ring.scad` on its own shows the whole set assembled.

### Checking the fit against the arm CAD

```
# from the package root, with the workspace sourced (needs xacro)
python3 hardware/pot_ring/tools/export_joint.py arm_mid_joint hardware/pot_ring/tools/cad
openscad hardware/pot_ring/tools/elbow_scene.scad
```

`export_joint.py` writes the CAD on each side of any joint (`arm_mid_joint` = elbow,
`arm_base_turret_joint` = shoulder, `arm_turret_joint` = turret) in that joint's frame, so the
parts can be placed around it. Generated STLs are ignored by git.

## Elbow: where everything goes

The model's frame has Z along the joint axis and **z = 0 on the forearm face** the ring sits on;
the upper-arm side is towards +Z.

| Item | Position |
|---|---|
| Ring gear | On the forearm face (z 0–6 mm), from 43 to 66 mm off the axis. It clears the harmonic drive housing (40 mm radius) by 3 mm. |
| Pinion | 1 mm above the forearm face, 71 mm off the axis |
| Potentiometer | Body z 22–42 mm, beside the upper-arm bracket. Its own bushing and nut hold it in the plate. |
| Bracket | Web against the upper-arm bracket's flat side wall, 50 mm from the axis; screws at z = 44 mm. Must sit in the clear zone, about 70–110° around the axis from the forearm tube's direction (see the top-left view above). |

Checked against the CAD, with the forearm swept through every angle in 2° steps:
- no part comes within 1 mm of either side of the arm
- the bracket's web sits flat on the wall

The forearm face doesn't reach all the way under the ring (it's missing on the forearm-tube
side). That's why the ring's screw holes are at 30°, 90° and 120° in each half, so all six
land on solid material.

## Settings to check on the real arm

All lengths in mm, from the joint axis or the moving face.

| Parameter | Elbow default | Meaning |
|---|---|---|
| `joint_range` | 300 | Degrees the joint travels, end stop to end stop |
| `housing_r` | 40 | Radius of the fixed housing the ring must clear |
| `wall_r` | 50 | Axis to the fixed wall the bracket screws to |
| `wall_hole_z`, `wall_top_z` | 44, 55 | Height of the bracket screws, and of the top of that wall |
| `ring_screw_a` | 30, 90, 120 | Screw angles in each half, where the face has material under the ring |
| `shaft_d`, `shaft_out` | 6.35, 22 | Potentiometer shaft diameter, and length beyond the bushing (needs about 12 mm) |
| `body_d`, `body_l`, `bushing_d`, `bushing_l` | 22.2, 20, 9.5, 9.5 | Potentiometer body and bushing |

Also check that there's about **30 mm** between the forearm face and the upper-arm bracket all
the way round. The CAD has 33 mm.

## Fitting

1. **Centre the potentiometer.** Put the joint in the middle of its travel, and turn the
   potentiometer to the middle of its range (5 turns from either end). Fit the pinion and
   tighten the grub screw. If you skip this, the potentiometer hits an end before the joint does.
2. **Fit the ring.** Place the two halves around the housing on the moving face, teeth
   outward, with the joints between them pressed tight. Centre it on the axis as well as you
   can (0.5 mm off-centre is about 0.4° of error), then screw or tape it down.
3. **Fit the bracket and potentiometer.** Pass the bushing through the slot and add the nut.
   Screw the bracket to the wall. Slide the potentiometer until the gears mesh with a little
   play, without binding, then tighten the nut.
4. **Check.** Move the joint slowly through its whole travel. The reading must change
   smoothly, and the potentiometer must never reach an end.

## Wiring (Talon SRX data port)

| Potentiometer pin | Talon data port |
|---|---|
| One end | 3.3 V |
| Other end | GND |
| Middle (wiper) | Analog In |

Check against CTRE's data-port pinout. The motor encoder uses the same port, so make a small
splitter or tap the ribbon cable. The Talon reads 0–1023 over 0–3.3 V. If the reading goes
the wrong way, swap the two end wires or flip the sign in software.

## Calibration (once per joint)

The shoulder and elbow turn about horizontal axes, so a digital level or a phone inclinometer
on each link gives its real angle.

1. At 6–10 angles across the travel, record the Talon's analog reading and the measured
   joint angle (link angle minus the link below it).
2. Save the table in the arm's config.

At start-up the software interpolates in that table. This removes the potentiometer's
non-linearity, ring off-centring and the zero offset, taking about ±1.2° down to about ±0.5°.
Redo it if the ring or pinion is taken off.

## Software (not written yet)

At start-up, for each joint, the Talon ros2_control hardware interface will:
1. read the analog input
2. convert it to a joint angle through the calibration table
3. multiply by the motor-to-joint ratio (about 625) and the encoder counts per motor turn
4. load that into the Talon as its current sensor position, then enable closed loop

## Still to do

- **Shoulder:** the gap faces down towards the turret: 17.5 mm at its narrowest, about
  40 mm over half the circle. The ring goes on the underside of the upper-arm bracket, and
  the bracket needs a foot on the turret's top surface instead of a wall mount.
- **Turret** (under 360°, vertical axis) and **wrist** (differential: the potentiometers
  would go on its two drive gears).
- Measure the real joints and print a test set.
- The start-up code above.
