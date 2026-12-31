# Elbow camera bracket (Arducam B0322, OV2311)

A printed bracket that holds the arm camera on the forearm's flat elbow plate, looking down the
forearm towards the gripper. From there the camera keeps the keyboard's top two ArUco markers in
view while the gripper presses keys (Equipment Servicing, autonomous typing).

![Arm with the bracket and camera, pressing G](img/arm_with_camera.png)

![Close-ups from the gripper side](img/closeups.png)

![Bracket with the camera](img/bracket.png)

![On the forearm, upper arm shown blue](img/on_forearm.png)

## Fitting

- Bolts through **three of the elbow plate's existing 4.4 mm holes**: the column 36.8 mm along
  the plate from its origin, at 50.2, 70.4 and 90.2 mm. Replace those screws with M4s 6 mm
  longer (the base is 6 mm thick). No new holes.
- The camera board screws to four printed posts with **4 × M2.5 self-tapping screws** through
  its 3.0 mm corner holes (33.9 mm square). The posts clear the parts on the board's back.
- The USB cable plugs into the board's back and runs out through a slot in the bracket,
  towards the elbow.
- Print in PETG, lying on the base, with supports under the camera holder.
- Focus the lens at about 0.75 m (keyboard distance while typing).

```
openscad -o elbow_camera_mount.stl elbow_camera_mount.scad
openscad -D 'show="assembly"' elbow_camera_mount.scad    # needs B0322.stl from the STEP file
```

STEP files (mm, plate frame, exact geometry with real cylinders, rebuilt from the same
dimensions as the OpenSCAD model):

- `elbow_camera_mount.step`: the bracket.
- `elbow_camera_mount_with_camera.step`: the bracket with the Arducam B0322 model (from
  Arducam's STEP) in place.

They're written by `tools/make_step.py` (usage at its top). It repeats the OpenSCAD model's
dimensions, so change both together and regenerate the STEP files.

The model is in the plate's frame (X along the forearm to the wrist, Y along the elbow axis,
Z out of the face). The camera pose is `cam_pos` and `cam_R` at the top of the file. The same
pose is in the URDF (`arm_camera_mount_link`, `arm_camera_link`, `arm_camera_optical_link`),
and the bracket mesh is copied to `meshes/elbow_camera_mount.stl`.

## Why here

Placement study on the URDF arm, with the rover in front of the simulated keyboard:

- **Gripper camera:** a few centimetres from the keys while pressing, so it sees only a few
  keys and can't hold the markers.
- **Elbow camera:** from about 0.75 m it sees the keyboard, the fingertip and the key being
  pressed.
- **Only the top two markers can be in view while typing.** In the rules' picture each
  marker's black square starts only 2–3 mm past the edge of a keyboard that sticks out
  25–37 mm, so the keyboard hides the bottom markers from a camera above it. Seeing all four
  would need the camera level with the keyboard, about a metre away. Two markers (8 known
  corners) plus `config/keyboard_k552.yaml` still give the keyboard's full pose.
- Clears the upper arm, turret and rover by at least 33 mm over the arm's motion and in the
  stowed pose. No part of the bracket is in the camera's view.

## Tested in Gazebo

With the rover parked 1.0 m from the panel, the arm on seven keys (Esc, Backspace, G, P,
Left Shift, Z, Right), OpenCV's default ArUco detector found markers **1 and 4 (top left,
top right) in every frame**. At 0.8 m the gripper hid marker 4 on some keys, so park at
about 1.0 m.

![Elbow camera in the sim: pressing Esc, G and Right](img/sim_view.png)

## Caveats

- The arm, panel and marker positions are from the old URDF and the sim; check the view on
  the real arm.
- The real keyboard sits in a recess behind a hinged door (URC 2018 footage). The recess
  walls don't block a camera roughly centred in front, but the recess is shaded, so the
  camera's exposure needs to cope (or add a light).
