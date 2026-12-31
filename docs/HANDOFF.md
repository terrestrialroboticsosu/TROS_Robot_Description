# Autonomy handoff note

Last updated 2026-11-14. Tested on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo. Unlike the first version of this note, what is described
here **has been run in Gazebo**; "Test results" says exactly what was measured
and "Still open" says what was not.

## Where things stand

- The sim builds, launches, and the rover drives on real terrain from the
  competition area (1024 m square, from a lidar DEM, with an aerial photo).
- Localisation works: dual EKF with wheel odometry, IMU and GPS.
- **The Route-Finding mission runs end to end in the sim.** A route planned
  from the DEM on the base station is sent to the rover as one small packet;
  the rover drives it on GPS, locks onto the post's ArUco tag when it comes
  into view, and drives in to stop with its closest point 0.6 to 0.7 m from
  each post (rule: within 1 m).
- Experimental: a lidar terrain cost layer (off by default).
- **Equipment Servicing typing setup is simulated:** the K552 keyboard with
  87 spring-loaded keys, the corner markers and the e-ink display, in its own
  world. The arm does not type yet.
- Not started: the radio link itself, the LED, returning or retracing,
  anything for the Astronaut Assistance half.

## How to run it

There is one world per mission (`config/worlds.yaml`): `autonomy` (default),
`delivery`, `astrobiology` and `equipment_servicing`. Pick one with
`world:=`, e.g. `ros2 launch tros_sldworks_pkg view_gazebo.launch.py
world:=equipment_servicing`. Delivery and Astrobiology are the site terrain
with nothing on it yet.

```
colcon build
source install/setup.bash
ros2 launch tros_sldworks_pkg view_gazebo.launch.py    # sim, EKFs, RViz
ros2 launch tros_sldworks_pkg nav2.launch.py           # Nav2 + ArUco detector
ros2 run tros_sldworks_pkg gps_mission --ros-args \
    -p route_file:=$PWD/config/route_2027.yaml         # planned route + tag approach
```

The mission takes about seven minutes. Without `route_file` the rover drives
straight lines to the posts instead. The distances it prints on arrival are
its own estimates, not the truth.

To plan a new route (base station; needs the DEM, which is not in the repo):

```
ros2 run tros_sldworks_pkg plan_route ~/Downloads/output.tin.tif --out route.yaml
```

## Hardware this is planned around

Jetson Orin Nano, Raspberry Pi 5, Velodyne VLP-16, one OV2311 (mono, global
shutter), one colour global-shutter camera, a u-blox ZED-F9P GNSS receiver
(multi-band, RTK) with a u-blox ANN-MB-00 antenna on a ground plane plus the
team's own RTK base station at the C2 station, a BNO055 IMU (possibly replaced
later).

The rover's left and right sides pivot independently so it can conform to
rocks. With the current weight distribution it rests nose-down against the
pivot stops, about 4 to 5 degrees. The sim reproduces this; the angle is set
by `rotatable_link_limit` in the xacro (5 degrees). It is not a bug. Anything
using the lidar or camera must take roll and pitch from the IMU, not assume a
level chassis.

## URC 2027 Autonomy Mission (rules section 1.e)

Rules: <https://urc.marssociety.org/home/requirements-guidelines> (PDF linked
there). The Q&A page under it is binding and changes through the year.

40 minutes, two halves of 50 points, in either order. This is **not** the older
"GNSS waypoints, ArUco posts, find a mallet and bottle" format.

**Astronaut Assistance (50)**

| Task | Points | Requirement |
|---|---|---|
| EVA suit with camera and microphone | 5 | Monitored from the command station |
| Drive to astronaut's GNSS location | 5 | Stop within 3 m |
| Follow | up to 15 | Follow, stop within 3 m when they stop |
| Stay | 5 | Hold still while astronaut walks >20 m away |
| Fetch | 10 | Autonomously pick up a rock pick hammer |
| Come | 5 | Drive to astronaut, stop within 3 m |
| Give | 5 | Put down or drop the hammer on command |

Follow points depend on the command method: 5 for a carried device or a sign
(may be an AR tag), 10 for a spoken word, 15 for a silent beckoning gesture.

**Route-Finding (50, 25 per target)**

- Teleoperate to a start point on flat ground, then navigate autonomously.
- Two ArUco posts in hilly terrain. Stop within 1 m, measured from the post to
  the closest point of the rover.
- One is on a hill where only some approaches are drivable; the other is behind
  the hill, out of radio line of sight.
- Post coordinates are exact (Q&A). Organisers aim to provide a DEM at 1 m or
  better.
- Tags: 4x4_50, 20 cm faces, 2.5 cm cells (15 cm black marker), same tag on
  three sides, 0.5 to 1.5 m off the ground.

**Other rules that shape the design**

- LED on the back of the rover: red autonomous, blue teleoperation, flashing
  green on arrival.
- Commanded stop or autonomous return: 20% off that task. Teleoperating back:
  50%. If the rover stops itself there is no penalty and it may be reprogrammed.
- RTK needs your own base station; public correction networks are not allowed.

## Sensor plan

| Sensor | Job |
|---|---|
| GPS | Global position; heading from course-over-ground while moving |
| BNO055 | Yaw rate and roll/pitch only. Do not trust its magnetometer heading |
| Wheel encoders | Forward velocity. Skid-steer yaw is poor on loose soil |
| VLP-16 | Traversability, range to posts and to the astronaut |
| OV2311 | ArUco detection; also suits a wrist camera for the hammer grasp |
| Colour camera | Astronaut tracking, hammer detection, gesture recognition |

Key points:

- **Final approach uses the tag, not GPS.** Without corrections the GPS is
  consistent from fix to fix but offset from the truth by about a metre, and
  the offset cannot be filtered out. Post coordinates are true coordinates, so
  the rover ends up offset by the same amount. RTK fixes this wherever the base
  station's corrections reach (post 0 in the sim), but they drop out at the
  target behind the hill, which the rules place out of radio line of sight.
- With the current lens the 15 cm marker reads to roughly 5 to 6 m (7 m in
  the sim, whose camera is narrower). That is enough because coordinates are
  exact.
- **The camera cannot see the tag from closer than about 2.5 m:** it is
  mounted low and level, and the rover's nose-down rest pitch tilts it down
  further. The final approach copes by locking the post position while the
  tag is visible and finishing on wheel odometry. Tilting the camera up 15 to
  20 degrees, or mounting it higher, would still be better.
- **Terrain planning is the core problem.** Plan the global route over a slope
  cost map from the DEM before the run; use lidar elevation mapping locally.
  Do not flatten the VLP-16 to a 2D scan. The test runs below show why: the
  straight line to post 1 took the rover to 44 degrees of roll.
- The sim lidar sits about 0.56 m above the ground and 0.4 m behind
  `base_link`. Mount it high; the ground close in front is otherwise unseen.
- The rover must be self-contained at the hidden target: arrive, signal, and
  retrace its recorded path with no radio link.
- Compute split: Orin Nano for lidar, cameras, detection, Nav2, mission logic.
  Pi 5 for motor control, IMU and GPS drivers, LED. Sync clocks with chrony.
- GNSS: ZED-F9P with RTK from the team's base station (decided 2026-12-30). A
  second receiver in moving-base mode would also give heading. A better IMU
  matters mainly if lidar-inertial odometry is added.

Order of work:

1. ~~GPS navigation~~, ~~DEM route planning~~, ~~tag final approach~~: working
   in the sim. Next: the radio link, LED, and testing on hardware.
2. Lidar traversability (started, experimental).
3. Person following with a sign command, plus Stay.
4. Autonomous hammer pickup and drop.
5. Gesture recognition.

Open question for the organisers: may the rover follow a beacon carried by the
astronaut instead of tracking them by sight? The rules only grade how the
command is given.

## What is in the sim

**Terrain** (`models/urc_terrain`, built by `tools/make_terrain.py`)

- 1024 m square cut from the lidar DEM (`~/Downloads/output.tin.tif`, 0.22 m
  grid, not in the repo), sampled at 1 m. World origin is the tile centre,
  38.4166050 N, -110.7761587 E.
- World z = 0 is the lowest point of the tile, so the ground at the origin is
  at z = 31.47. The launch file reads `terrain.yaml` to spawn the rover at the
  right height. Use `python3 tools/make_terrain.py --height-at X Y` to get the
  ground height for placing a prop.
- Ground photo: ArcGIS World Imagery, 0.25 m per pixel, read from a `.tpkx`
  tile package with `--imagery`. Without that option the tool downloads USGS
  NAIP (public domain, 0.6 m). **The repo is public and the World Imagery
  texture is Esri's; nobody has checked that their terms allow it to be
  there.**
- 8% of the tile had no DEM data and was filled by interpolation.

**Props** (`world/autonomy.sdf`, mirrored in `config/mission_2027.yaml`)

- Start at the origin. Post 0 at (110, -100) on a knoll that is steep on its
  north and east sides. Post 1 at (164, -100), behind the knoll.
- No hammer or astronaut model in the world (the hammer was removed 2026-12-30;
  `models/rock_hammer` is still in the package).

**Rover model changes** (`urdf/robot_description.urdf.xacro`)

- Wheel collisions are cylinders, not the 38,000-triangle meshes, which sank
  into the heightmap.
- One link had all-zero inertia; it now has a placeholder. Replace with CAD
  values.
- Lidar publishes in `lidar_link`. IMU reports orientation in world ENU
  (yaw 0 = east) and is parented to `base_link`.
- Camera 15 Hz, GPS 1 Hz, physics step 5 ms.

**GPS error model** (`tros_sldworks_pkg/gps_covariance.py`)

Gazebo publishes the true position on `/gps/fix_raw`. The node adds the error
and a covariance and republishes on `/gps/fix`. It models the rover's u-blox
ZED-F9P (multi-band) with an ANN-MB-00 antenna on a ground plane. The error is
a slowly drifting offset plus faster parts, not independent noise on each fix.

`mode` picks the accuracy, from the ZED-F9P datasheet:

| Mode | Datasheet (horizontal CEP) | Measured in the model (2 h stationary, 6 runs) |
|---|---|---|
| `rtk` (default) | 0.01 m + 1 ppm of the baseline | 0.011 m CEP, 95% within 0.025 m (1 km baseline) |
| `sbas` | 1.0 m | 0.88 m CEP, 95% within 1.8 m |
| `standalone` | 1.5 m | 1.44 m CEP, 95% within 2.9 m |

The RTK base station is at the C2 station, which for the Autonomy Mission is at
the start area (Q&A Autonomy Q4). Its antenna must be within 5 m of the C2
station and at most 3 m high (rule 2.c.iv). In the sim it's at the world origin
with a 3 m antenna (`base_station_x`, `base_station_y`, `base_station_antenna_m`).

Corrections reach the rover only while it has line of sight to the base
station over the terrain height map. When they stop, the receiver holds a
degrading RTK solution for 60 s (`correction_timeout_s`, the ZED-F9P default),
then falls back to SBAS accuracy. When they return it converges back to an RTK
fix over 10 s. The covariance and fix status follow the state, and each change
is logged.

On the autonomy course, post 0 has line of sight and post 1 doesn't. A
simulated drive (start, post 0, post 1 and back) gave a median error of 7 mm
while fixed. Corrections dropped 10 m past post 0, and the error at post 1 was
0.3–0.9 m.

These are datasheet figures and estimates, **not measurements of the team's
hardware**. The hold time, degradation rate and SBAS fallback are rough. All
are node parameters. Set them from logs of the real receiver: an hour
stationary in each mode, and a drive out of the base station's sight.

**Localisation** (`config/ekf.yaml`)

- Local EKF (odom to base_link): wheel odometry and IMU.
- Global EKF (map to odom): wheel odometry, IMU including absolute yaw, GPS.
- `diff_cont` takes speed from wheel velocity; differencing wheel position
  read high and noisy in Gazebo.

**Navigation** (`config/nav2_params.yaml`, `launch/nav2.launch.py`)

- Nav2 servers only: controller (Regulated Pure Pursuit, 0.8 m/s), planner,
  behaviours, velocity smoother, BT navigator, waypoint follower.
- Both costmaps are empty by default; the terrain knowledge comes from the
  DEM route instead. The global costmap is a 600 m window that follows the
  rover; a goal must be within 300 m.
- Velocity goes controller -> velocity smoother -> `/diff_cont/cmd_vel` as
  `TwistStamped`, which is the only type the drive controller accepts.
- `max_angular_accel` is 10 on purpose. The rover is skid-steer and turns at
  well under half the commanded rate; with the old value of 1.5 the controller
  never built up a turn command and the rover crept round at about 2 deg/s.

**DEM route** (`tros_sldworks_pkg/dem_route.py`, run as `plan_route`)

- Runs on the base station. Resamples the DEM to 1 m and, for every move
  between neighbouring cells, works out the rover's pitch (along the move) and
  roll (across it). Moves over `--max-pitch` (20) or `--max-roll` (15) are
  forbidden; ground steeper than both is avoided by `--clearance` (2 m) to
  allow for GPS error. **These limits are placeholders, not the rover's real
  ones.**
- Not a Nav2 planner on purpose: a costmap holds one value per cell and
  cannot tell climbing a slope from driving across it.
- The cheapest path is reduced to waypoints and packed into a packet of about
  5 bytes per waypoint with a CRC: 68 bytes for the current two-leg route
  (`config/route_2027.yaml`, picture in `docs/route_2027_preview.png`). The
  whole route goes to the rover in one packet before the run, so the rover
  does not need the radio once it has started.
- Each leg after the first starts from the previous post, because the tag
  approach leaves the rover there.

**Mission** (`tros_sldworks_pkg/gps_mission.py`)

- Reads the targets from `mission_2027.yaml`. With `route_file` it decodes the
  packet and gives each leg to Nav2's controller as one continuous path;
  without it, it drives straight to a point `standoff_m` short of each post.
- **Final approach:** every sighting of the target's tag within 7 m becomes a
  post-centre position in the odom frame (which does not jump with GPS). Five
  agreeing sightings lock it; GPS navigation is cancelled and the rover turns
  to the post and drives in, stopping when its front (`front_reach_m`, 0.45 m
  ahead of `base_link`) is `stop_gap_m` (0.5 m) from the post centre. If GPS
  navigation ends without a lock it turns on the spot, and if that fails backs
  up 2 m and turns again.

**ArUco detector** (`tros_sldworks_pkg/aruco_detector.py`)

- Ported from Team Mountaineers' `ros2_aruco` (MIT licence, notice in the
  file). Their version crashes on OpenCV 5, publishes positions with two axes
  swapped (about 1.5 m wrong after a TF transform), and gives every marker in
  an image the first marker's id. All three are fixed, and it works with
  OpenCV 4.6 (Ubuntu's) and 5.
- Publishes `vision_msgs/Detection3DArray` on `/aruco/detections` (class_id is
  the marker id) and a PoseArray on `/aruco/poses` for RViz.

**Lidar terrain** (`tros_sldworks_pkg/lidar_terrain.py`, experimental)

- Builds an elevation map from the VLP-16 (levelled with IMU roll and pitch)
  and scores slope and steps per cell into both costmaps. Turn on with
  `nav2.launch.py use_lidar_terrain:=true`.
- Gave no false obstacles on gentle ground and scored the knoll's rim as
  steep, but it has not completed a mission. Both times it stalled at a crest
  the controller was also hitting the turning problem fixed above, so it
  needs testing again.

**Equipment Servicing typing** (`tools/make_equipment_world.py` writes
`models/k552_keyboard`, `models/urc_lander`, `world/equipment_servicing.sdf`
and `config/keyboard_k552.yaml`; edit the tool, not its output)

- Redragon K552 (rules 1.d.ii): 87-key US layout, 354 x 123 x 37 mm, mounted
  vertically on a lander front with its centre 0.8 m up (`--height`). Each key
  is a spring-loaded slider: 4 mm travel, registers at 2.0 mm and about 0.44 N
  (red switch; `--switch blue` for the 60 g variant).
- Corner markers: 2 x 2 cm, DICT_4X4_50, ids as in the rules' picture: 1 top
  left, 4 top right, 2 bottom left, 3 bottom right. Their exact positions
  "by the corners" are a guess.
- Display: Waveshare 4.2 inch e-ink (the rules' link). Its position above the
  keyboard and the font are guesses.
- `keyboard_sim` turns key movement into text like a real keyboard and
  computer: a key registers past 2.0 mm and resets above 1.6 mm; holding a key
  repeats it after 0.5 s at 30 per second; Shift, Caps Lock, Backspace and
  Enter work. Text on `/keyboard/text`, key events on `/keyboard/events`,
  `/keyboard/clear` empties it. The text appears on the e-ink display 0.5 s
  later, so a camera can read it.
- `config/keyboard_k552.yaml` has every key's centre in the keyboard frame and
  in the world, and the marker and display positions: the starting point for
  the typing code.

## Astronaut tracker

`astronaut_tracker` finds the team's astronaut with the lidar (person-sized objects, all
round) and the chassis camera (lime-green suit colour). It tracks them, outside the camera
view too, and publishes `/astronaut/pose` for the state machine.

In the sim, with the walking astronaut model (`astronaut_sim`), Follow, Stay and Come driven
by it all stopped within 3 m (1.6-2.1 m), with a median position error of 0.08 m. Details and
next steps (gestures, objects to pick up): [`PERCEPTION.md`](PERCEPTION.md).

## Astronaut gestures

`gesture_recognizer` turns the astronaut's body keypoints into commands:
- beckon = follow
- T = stay
- Y = come
- L = fetch
- X = give

The gestures are chosen so standing or walking can't trigger them. Poses are held 2 s, and
the beckon is repeated 3 times.

In the sim, with stand-in keypoints from the moving-arm astronaut, the whole sequence ran on
gestures alone with no false triggers. While waiting, the rover eases back to 3.5 m so raised
arms stay in the camera. The URDF chassis camera is now 0.5 m higher (about 0.8 m up), as on
the real robot.

Next: the real pose model, tested on team videos. Details: [`PERCEPTION.md`](PERCEPTION.md).

## Robot state machine

`robot_state_machine` runs the rover in all four missions:
- **Mission layer:** choose the mission, then setup, running (with the rules' clock) and
  finished. Each mission has its own allowed autonomous tasks and a checklist of its scored
  sub-tasks.
- **Control layer:** who is in control (scored by the judges) and the LED.
- **Tasks:** Route-Finding, Astronaut Assistance, typing, goto, area search, pick and place,
  arm poses, Astrobiology panorama, site record, sample, analyse and cache, and returns.
- **Recovery:** faults and radio loss are handled the way the rules score them.

Full description, diagrams, interfaces and test results:
[`STATE_MACHINE.md`](STATE_MACHINE.md).

**Works in the sim:** Route-Finding, the returns, goto, area search, arm poses, the
Astrobiology panorama and site records, and Follow / Stay / Come (given an astronaut
position).

**Not built yet:**
- the person tracker, command recognition and object detectors
- pick and place, and typing
- the science hardware steps
- the LED driver

## Arm (MoveIt)

`moveit.launch.py` runs MoveIt's `move_group` for the arm, with its config in
`config/moveit/`. `nav2.launch.py` starts it by default. Named poses are the group states in
`config/moveit/tros_rover.srdf`: `stowed` (folded for driving) and `ready` (all zeros).
`ros2 run tros_sldworks_pkg arm_pose <pose>` moves there.

`gps_mission` moves the arm to `stowed` before it drives. If MoveIt isn't running it warns and
drives with the arm where it is.

Tested 2026-12-30 in the autonomy world: the arm reached `stowed` within 0.5° on every joint,
5 s after the mission started. It held the pose while the rover drove about 90 m of the route.

The pose was chosen from the URDF CAD and is shown in `docs/arm_stowed.png`. The arm joints are
`continuous` in the URDF, so MoveIt doesn't enforce angle limits; set real limits once known.

## Real robot (ros2_control)

The same robot description runs the real robot with `use_sim:=false`
(default `true` keeps the Gazebo setup unchanged):

- **Wheels:** four MKS XDrive Mini (ODrive v3.6 clone, firmware 0.5.1) each
  driving a REV NEO v1.1 through a 25:1 planetary, using
  `odrive_hardware_interface` (in `~/ros2_workspace/src/odrive_ros2_control`,
  extended with gear ratio and a SocketCAN transport). `wheel_transport:=usb`
  with `*_serial`, or `wheel_transport:=can` with `*_node_id`; a wheel with
  neither stays mocked. XDrive setup, findings and status:
  `~/ros2_workspace/tools/xdrive/HANDOFF.md`.
- **Arm:** Talon SRX with closed loop, planned; until then the arm joints are
  mocked. The side pivots are passive: reported, never commanded.
- `config/real_controllers.yaml`: the sim controllers with wall-clock time, the
  real 0.86 m track, `wheel_separation_multiplier: 2.5` for skid steer (tune
  on the ground) and `cmd_vel_timeout: 0.5`.
- `launch/real_robot.launch.py`, e.g.
  `ros2 launch tros_sldworks_pkg real_robot.launch.py wheel_transport:=can front_left_node_id:=0 ...`
  Drive with `TwistStamped` on `/diff_cont/cmd_vel`.

## Test results

### 2026-11-14: simulated keyboard

Pressing with a 1 cm round-tipped finger on a slide, counting key-down
events:

| Finger stiffness | Registers once pushed past the key top by | 5 mm off centre | 8 mm off / between two keys |
|---|---|---|---|
| Stiff (5000 N/m) | 2.5 mm | correct key | **types both keys** |
| Springy (400 N/m) | 3.0 mm | correct key | types nothing |

- Every registered press typed exactly once; holding 1 s typed 13 letters.
- The finger must land within about 5 mm of a key's centre, and push about
  3 to 4 mm past the key top; the key bottoms out at 4 mm, so some give in the
  finger is useful.
- From the rover's start, 2 m away, the 2 cm markers are too small to detect;
  from 0.8 m all four read correctly. One false detection (id 17) appeared on
  the keys, so the typing code must accept only ids 1 to 4 in the expected
  rectangle.
- The world runs at about 45 to 65% of real time with the keyboard.

### 2026-11-14: full mission, planned route and tag approach

Two runs, start to post 0 to post 1, realistic GPS model. Distances are from
the post centre to the closest point of the rover's body and wheels, from the
sim's ground truth.

| | Run 1 | Run 2 (next leg starts at the post) |
|---|---|---|
| Posts reached | 2 of 2 | 2 of 2 |
| Closest point to post 0 / post 1 | 0.56 m / 0.59 m | 0.60 m / 0.71 m |
| Tag approach started from | 4.9 m / 3.4 m | 3.6 m / 4.3 m |
| Largest roll / pitch, leg to post 0 | 6 / 12 deg | 8 / 11 deg |
| Largest roll / pitch, leg to post 1 | 25 / 27 deg | 15 / 25 deg |
| Largest roll / pitch, tag approaches | under 5 / 8 deg | under 6 / 7 deg |

- In run 1 the leg to post 1 started from the end of the previous leg's
  waypoints, 2.5 m short of post 0, so the stretch from where the rover
  actually stopped was unplanned and crossed steep ground. Run 2 is with that
  fixed.
- Pitch on the leg to post 1 is still over the planner's 20 degree limit. The
  measured pitch includes the 5 degree rest pitch, and the rover strays up to
  about 2 m from the planned line.
- In run 2 the rover reached the end of the leg to post 1 without having seen
  the tag; the search turn found it within 2 seconds.

**ArUco detector accuracy** (rover placed straight in front of post 0):

| Distance | 3 m | 4 m | 5 m | 6 m | 7 m | 8 m+ |
|---|---|---|---|---|---|---|
| Position error | 0.05 m | 0.12 m | 0.10 m | 0.17 m | 0.27 m | not detected |

The error is mostly range, which reads about 4% long; the cause has not been
checked. From 2 m the tag is above the top of the camera image.

### 2026-11-12

**Sensor checks**, done on the earlier flat world, before the terrain went in:

| Check | Result |
|---|---|
| Lidar cloud | Ground at z = 0.00 +/- 0.03 m in the world frame; a post seen within 5 cm of its true position |
| Heading | Facing north reads 90.2 degrees (true 90.3); facing east reads 0.0 |
| Tags | Id 0 detected by OpenCV from 3.5 m, and not when the image is mirrored. Only the south face of post 0 was checked |

These were not repeated on the terrain.

**GPS mission on the terrain**, start to post 0 to post 1, one run each:

| | Old GPS (independent 1 m noise) | New GPS model |
|---|---|---|
| Targets reached | 2 of 2 | 2 of 2 |
| Time | 224 s + 140 s | 228 s + 118 s |
| True stop distance, post 0 | about 3.2 m | 2.4 m |
| True stop distance, post 1 | 2.8 m | 2.1 m |
| Rover's own estimate | 2.80 m, 2.95 m | 2.97 m, 2.85 m |
| Largest roll / pitch | 27 / 29 degrees | 44 / 38 degrees |

Reading these:

- Stopping 2 to 3 m out is the 2.5 m standoff plus the 0.5 m goal tolerance
  plus GPS error. It is by design, not a miss.
- With the new GPS model the rover's estimate and the truth disagreed by up to
  0.8 m. That gap is the GPS offset, and the rover cannot see it.
- The roll and pitch are the result of driving a straight line over the knoll.
  44 degrees is not a safe angle for the real rover. The two runs differ
  because the GPS offset shifted the line slightly; it is one run each, so do
  not read more into the difference than that.
- Nav2 reported no aborts or recovery behaviours in the second run.

## Still open

- **Radio link.** Nothing yet sends the route packet over the RFD900x or
  receives it on the rover. The rover should save it to disk and echo its CRC
  back, so the operator knows it arrived intact before starting.
- **Losing the radio.** The route and tag approach need no link, but nothing
  yet lets the rover come back on its own (no return leg in the packet,
  nothing retraces the driven path).
- **Rover limits.** The planner's 20 / 15 degree pitch and roll limits are
  placeholders. The real rover's limits are needed, and the rover strays up
  to 2 m from the planned line, which the limits should allow for.
- **Blind driving.** Nothing stops the rover for a rock the DEM cannot show.
  The lidar terrain layer is the start of this.
- **LED** (red / blue / flashing green) is not driven.
- **EKFs** still run with `two_d_mode: true`, worth revisiting on slopes.
- **Typing.** Nothing moves the arm to type yet. The arm in the URDF is an old
  version; its wrist is a differential (two motors drive bend and spin
  together), which should be modelled with ros2_control's
  `DifferentialTransmission` on the hardware side. The rest of the Equipment
  Servicing tasks (drawer, latch, key lock, hose, valve, switches) are not in
  the world.
- **Sim realism.** The IMU's absolute yaw is exact, so heading is better than
  it will be on hardware. Wheel slip on loose soil is not modelled.
- **Astronaut Assistance.** Nothing built. No astronaut model; the mission
  file only has a GNSS point for them.
- `mission_2027.yaml` has LED colours and stop radii that nothing reads yet.
- `config/ov2311_config.yaml` decodes MJPEG to RGB at 50 fps for a mono
  sensor; mono at 15 to 20 fps with short exposure would be cheaper.
- The `models/aruco_marker_0` folder is unused.
