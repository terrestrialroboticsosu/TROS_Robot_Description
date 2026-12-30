# AS5600 joint encoder mount

Two printed parts per joint, set up in `as5600_mount.scad`:

- **magnet_cap**: goes on the rotating part, centred on the joint axis, and holds
  the diametric magnet. It either fits over a round cover or hub (`cap_style = "rim"`,
  no drilling) or clamps under existing bolts (`"bolts"`).
- **sensor_bracket**: an L-bracket bolted to the non-rotating part, holding the
  Adafruit AS5600 board (product 6357) chip-down over the magnet with a 1 mm gap.
  The magnet sits on a raised boss so the board's STEMMA connectors clear the cap.
  Slots in the foot allow ±4 mm of adjustment to centre it.

The encoder only sets each joint's position at power-up (the Talon's loop runs on the
motor encoder), so modest accuracy is enough.

## Parts per joint (about $8)

- Adafruit AS5600 breakout, product 6357 ($5.95)
- A 6 × 2.5 mm **diametric** magnet (about $1; not included with the board, and
  Adafruit's own disc magnets are axial, which won't work)
- 4 × M2.5 × 6 mm screws (self-tap into the bracket from the chip side), 2 bolts
  for the bracket foot; VHB tape or CA glue for a slip-over cap
- 3-core cable (VIN, GND, OUT) to the Talon

## Measure on the arm, then set

| Parameter | What to measure |
|---|---|
| `cap_style`, `cover_d` or `bolt_circle_d`/`bolt_count` | the rotating face you'll put the magnet on |
| `reach` | from the joint axis to where the bracket's foot can bolt down |
| `mount_depth` | from that mounting face up to the top of the magnet boss (positive if the mounting face sits lower) |
| `rotating_r` | radius of anything turning under the bracket (e.g. a gear's tip radius) |

OpenSCAD stops with a message if the bracket would hit a rotating part. Print in PETG
if you can (PLA creeps near warm motors), with 4 walls.

## Fitting

1. Press the magnet into the boss; fit the cap with its notch lined up with a pen mark
   on the joint, so it always goes back at the same angle.
2. Solder the three wires to VIN, GND and OUT from the back of the board, pass them
   up through the slot, then screw the board into the pocket, chip facing out.
   Bolt the bracket loosely, slide it until the chip is over the magnet (the small hole
   in the bracket marks the chip centre), then tighten.
3. Turn the joint through its range: the reading must change smoothly with no jumps
   other than the single wrap point.

## Wiring to the Talon SRX

- **VIN** to the Talon data port's **+5 V**. The board regulates it down to 3.3 V
  for the chip, so OUT spans a clean 0–3.3 V; feeding VIN 3.3 V instead would drop
  it slightly through the regulator.
- **OUT** (analog, 0–3.3 V over one turn) to the data port's **Analog In**.
- **GND** to GND.

Check the pins against CTRE's Talon SRX data port pinout. The motor encoder already
uses that port, so make a small splitter (or tap the ribbon cable). Counting direction
is clockwise by default; cutting the DIR jumper on the back reverses it, or just flip
the sign in software.

Software (to do): at start-up the ros2_control interface reads each joint's angle,
converts it to motor encoder counts through the gear ratio, and loads that into the
Talon as its current position.
