# tros_sldworks_pkg

ROS 2 package for the Ohio State **TROS** rover, built for the **University Rover Challenge
(URC) 2027**. It contains:

- **The robot description:** the URDF/xacro from the team's SolidWorks model, used by both the
  sim and the real robot.
- **A Gazebo simulation:** one world per URC mission, including the real competition terrain
  and a working keyboard for the typing task.
- **Autonomy:** localisation (two EKFs), Nav2, route planning over the terrain map, and the
  ArUco-tag final approach for the Route-Finding mission.
- **A robot state machine for all four missions:**
  - mission setup, clock and checklist
  - who is in control, and the LED
  - operator and astronaut commands
  - autonomous tasks per mission, recovery and returns

  Details in [`docs/STATE_MACHINE.md`](docs/STATE_MACHINE.md).
- **Arm motion planning with MoveIt:** named poses such as `stowed`, which the autonomy
  mission moves to before driving.
- **Real-robot bringup through ros2_control:** the same description drives the real wheels.
- **Add-on hardware designs** for the arm (`hardware/`).

Repository: <https://github.com/terrestrialroboticsosu/TROS_Robot_Description>.
Detailed status, test results and design reasoning: [`docs/HANDOFF.md`](docs/HANDOFF.md).

## Status

| Area | State |
|---|---|
| Simulation (Gazebo, site terrain, four mission worlds) | Working |
| Localisation (wheel odometry + IMU + GPS, two EKFs) | Working in the sim |
| Route-Finding mission: DEM route, GPS driving, ArUco final approach | Runs end to end in the sim; stops 0.6–0.7 m from each post (rule: 1 m) |
| Lidar terrain cost layer | Experimental, off by default |
| Arm: MoveIt with named poses (`stowed`, `ready`); mission stows the arm before driving | Working in the sim |
| Astronaut tracker (lidar + camera, lime-green suit) | Working in the sim: Follow / Stay / Come driven by it, within 3 m every time |
| Astronaut gestures (rule-based classifier on body keypoints) | Working in the sim on stand-in keypoints: all four commands by gesture, no false triggers; real pose model not yet |
| Robot state machine, all four missions: mission clock and checklists, Route-Finding, returns, goto, area search, arm poses, Follow / Stay / Come, Astrobiology panorama and site records | Working in the sim. Not built yet: astronaut tracking, command recognition, object detectors, pick and place, typing, science hardware steps |
| Equipment Servicing: simulated keyboard, markers, e-ink display | Working; **the arm does not type yet** |
| Real robot, wheels (4× MKS XDrive Mini + REV NEO, over CAN or USB) | Tested on one motor and on a virtual CAN bus with four emulated drives |
| Real robot, arm (Talon SRX closed loop) | Planned; the arm joints are mocked for now |
| Arm absolute position sensors (`hardware/pot_ring`) | Designed for the elbow; not printed yet |
| Radio link, LED, autonomous return, Astronaut Assistance | Not in this package / not started (radio link work is in `~/ros2_workspace`) |

## Requirements

Ubuntu 24.04, ROS 2 **Jazzy**, Gazebo **Harmonic** (installed with `ros-jazzy-ros-gz`).

```bash
sudo apt install \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 ros-jazzy-robot-localization ros-jazzy-navigation2 \
  ros-jazzy-cv-bridge ros-jazzy-vision-msgs ros-jazzy-joy ros-jazzy-teleop-twist-joy \
  ros-jazzy-moveit \
  python3-opencv python3-scipy python3-numpy python3-yaml
```

Only for the tools that rebuild the terrain: `python3-gdal` and `python3-pil`.
For the real robot: the `odrive_hardware_interface` package from `~/ros2_workspace` (see
[Real robot](#real-robot)). For the hardware designs: `openscad`.

## Build

```bash
cd ~/tros_sldworks_pkg
colcon build
source install/setup.bash
```

Rebuild after changing anything in `launch/`, `config/`, `urdf/`, `world/` or `models/`: the
launch files read the installed copies.

## Quick start

### Simulation

```bash
ros2 launch tros_sldworks_pkg view_gazebo.launch.py                          # Autonomy world
ros2 launch tros_sldworks_pkg view_gazebo.launch.py world:=equipment_servicing
```

This starts Gazebo, the rover, ros2_control with all three controllers, the GPS error model,
both EKFs and RViz. Worlds (from `config/worlds.yaml`):

| `world:=` | Contents |
|---|---|
| `autonomy` (default) | Competition terrain with the two ArUco posts and the astronaut (moved by `astronaut_sim`) |
| `delivery`, `astrobiology` | Competition terrain, nothing placed yet |
| `equipment_servicing` | Lander front with the K552 keyboard, corner markers and e-ink display; also starts `keyboard_sim` |

### Driving with an Xbox controller (sim)

The controllers are spawned by the launch file, so only the joystick nodes are needed:

```bash
ros2 run joy joy_node
ros2 run teleop_twist_joy teleop_node --ros-args \
  -r /cmd_vel:=/diff_cont/cmd_vel -p publish_stamped_twist:=true \
  --params-file ~/tros_sldworks_pkg/config/xbox_controller_config.yaml
```

Hold **RB** and steer with the **left stick** (full stick = 1.5 m/s, 3.14 rad/s). The drive
controller only accepts `geometry_msgs/TwistStamped` on `/diff_cont/cmd_vel`.

### Route-Finding mission (sim)

With the sim running, in two more terminals:

```bash
ros2 launch tros_sldworks_pkg nav2.launch.py           # Nav2 + MoveIt + ArUco detector
ros2 run tros_sldworks_pkg gps_mission --ros-args \
    -p route_file:=$PWD/config/route_2027.yaml         # drive the planned route, then approach each tag
```

The mission first folds the arm into its `stowed` pose with MoveIt (about 5 s), then drives.
It takes about seven minutes. Without `route_file` the rover drives straight lines to the posts.
The distances it prints are its own estimates, not the truth.

To plan a new route on the base station (needs the competition DEM, which is not in the repo):

```bash
ros2 run tros_sldworks_pkg plan_route ~/Downloads/output.tin.tif --out route.yaml
```

### Nav2 with the lidar terrain layer and a DEM route (sim)

The two terrain sources work together:
- **The DEM route** is planned before the run and avoids slopes over the rover's limits across
  the whole site.
- **The lidar terrain layer** scores the ground the rover can actually see (within 15 m) for
  slope and steps, so it can react to things the 1 m DEM can't show.

```bash
# 1. Sim (terminal 1)
ros2 launch tros_sldworks_pkg view_gazebo.launch.py

# 2. Plan the route from the DEM (base station; once per site or limit change).
#    Limits are degrees of rover pitch/roll; clearance is metres kept from ground steeper than both.
ros2 run tros_sldworks_pkg plan_route ~/Downloads/output.tin.tif --out ~/route.yaml \
    --max-pitch 20 --max-roll 15 --clearance 2.0

# 3. Nav2 with the lidar layer (terminal 2): starts lidar_terrain and uses nav2_params_lidar.yaml
ros2 launch tros_sldworks_pkg nav2.launch.py use_lidar_terrain:=true

# 4. Drive the DEM route, with the lidar layer active (terminal 3)
ros2 run tros_sldworks_pkg gps_mission --ros-args -p route_file:=$HOME/route.yaml
```

To skip step 2, use the route already in the repo: `-p route_file:=$PWD/config/route_2027.yaml`
(run from the package folder).

What the lidar layer changes:
- **With a route file**, the rover follows the DEM route. With the lidar layer on, it slows down
  on rough or sloped cells and **stops** rather than drive into a cell scored as impassable. It
  doesn't re-plan around such a cell; that's the next step for this layer.
- **Without a route file**, Nav2's planner plans to each post over the lidar costmap, so it
  steers around steep ground it has seen. Ground it hasn't seen yet counts as free.

To see the layer, add a Map display in RViz on `/terrain/cost`. The thresholds are parameters of
`lidar_terrain`:

| Parameter | Default | Meaning |
|---|---|---|
| `slope_free_deg` | 8 | slope that still costs nothing |
| `slope_lethal_deg` | 30 | slope treated as impassable |
| `step_lethal_m` | 0.30 | step height treated as impassable |
| `max_range_m` | 15 | lidar returns used out to this range |
| `map_size_m` | 160 | side of the square remembered around the rover |
| `cell_m` | 0.25 | cell size |

**The lidar layer is experimental.** It gave no false obstacles on gentle ground and correctly
scored the knoll's rim as steep. It hasn't completed a full mission yet: in both tries the rover
stalled at a crest while a controller turning problem was also present, since fixed. It needs
testing again (see `docs/HANDOFF.md`).

### Running everything through the state machine

With the sim and `nav2.launch.py` running:

```bash
ros2 run tros_sldworks_pkg robot_state_machine --ros-args -p use_sim_time:=true \
    -p route_file:=$PWD/config/route_2027.yaml
ros2 topic pub --once /robot/command std_msgs/msg/String "{data: 'start route'}"
ros2 topic echo /robot/state          # e.g. auto.route.goto; /robot/led gives the LED colour
```

Choose the mission first, e.g. `mission autonomy`, then `mission start`. That starts the
mission clock and checklist, published on `/robot/mission`. Other commands:
- **Control:** `stop`, `teleop`, `return retrace|start`.
- **Autonomy and Equipment:** `start astro`, `start typing KEY`.
- **Delivery:** `start goto LAT LON`, `start search LAT LON RADIUS OBJECT`.
- **Astrobiology:** `start panorama SITE`, `start site`.
- **Arm:** `start arm POSE`.
- **Checklist:** `check ITEM`, `intervention NOTE`.

Astronaut commands go on `/astronaut/command` (`follow gesture`, `stay voice`, ...).
Everything is in [`docs/STATE_MACHINE.md`](docs/STATE_MACHINE.md).

### Moving the arm with MoveIt

The arm's named poses are in `config/moveit/tros_rover.srdf`:

| Pose | What |
|---|---|
| `stowed` | Folded for driving: upper arm back over the rear box, forearm folded forward above it |
| `ready` | All joints at zero: upper arm upright, forearm pointing forward |

```bash
ros2 launch tros_sldworks_pkg moveit.launch.py      # not needed if nav2.launch.py is running
ros2 run tros_sldworks_pkg arm_pose stowed --ros-args -p use_sim_time:=true
ros2 run tros_sldworks_pkg arm_pose ready  --ros-args -p use_sim_time:=true
```

MoveIt plans a collision-free path (including against the rover's own body) and runs it on
`arm_cont`. Add `rviz:=true` to `moveit.launch.py` and a MotionPlanning display in RViz to
plan by dragging the gripper.

![The stowed pose: side, top, angled and front views](docs/arm_stowed.png)

How `stowed` was chosen: a search over the arm's joint angles on the URDF CAD for the lowest
pose that:
- keeps at least 30 mm from the rover's body (it has 36 mm) and stays inside its outline
- keeps out of the chassis camera's view
- blocks as little of the lidar as possible

The result is turret 15°, shoulder 75°, elbow −75°, wrist 0°. It lowers the top of the arm from
1.06 m to 0.60 m, and blocks 16° of the lidar's view (the upright arm blocks 14°). The arm in
the URDF is an older version, so check the pose on the real arm.

### Real robot

```bash
# all four wheels over CAN (node IDs as set on the XDrives)
ros2 launch tros_sldworks_pkg real_robot.launch.py wheel_transport:=can \
  front_left_node_id:=0 front_right_node_id:=1 rear_left_node_id:=2 rear_right_node_id:=3
```

Drive it like the sim, with `TwistStamped` on `/diff_cont/cmd_vel`. See [Real robot](#real-robot).

### Just the model in RViz

`view_robot.launch` (sliders for each joint) is currently **broken**: it reads
`urdf/robot_description.urdf`, which no longer exists now that the description is a xacro.
Use the sim, or run `robot_state_publisher` on the xacro output yourself.

## Launch files

| File | Starts | Arguments |
|---|---|---|
| `view_gazebo.launch.py` | Gazebo, rover, gz bridge, `gps_covariance`, controllers (`joint_broad`, `diff_cont`, `arm_cont`), local and global EKF, navsat transform, RViz | `world` (default `autonomy`), `use_sim_time` (default `true`) |
| `nav2.launch.py` | Nav2 servers (controller, planner, behaviours, velocity smoother, BT navigator, waypoint follower) and lifecycle manager; MoveIt; ArUco detector; optional lidar terrain layer | `use_moveit` (`true`), `use_aruco` (`true`), `use_lidar_terrain` (`false`), `image_topic`, `camera_info_topic`, `use_sim_time` |
| `moveit.launch.py` | MoveIt's `move_group` for the arm, optionally RViz | `use_sim_time` (`true`), `use_sim` (`true`; `false` for the real rover's description), `rviz` (`false`) |
| `real_robot.launch.py` | `robot_state_publisher`, `ros2_control_node`, spawners for `joint_broad`, `diff_cont` and optionally `arm_cont` | See below |
| `view_robot.launch` | Model in RViz with joint sliders | Broken, see above |

`real_robot.launch.py` arguments:

| Argument | Default | Meaning |
|---|---|---|
| `wheel_transport` | `usb` | `usb` or `can` |
| `can_interface` | `can0` | SocketCAN interface (`vcan0` for testing) |
| `front_left_node_id` … `rear_right_node_id` | empty | CAN node ID per wheel; empty = that wheel is mocked |
| `front_left_serial` … `rear_right_serial` | empty | USB serial number (hex) per wheel; empty = mocked |
| `wheel_gear_ratio` | `25.0` | NEO to wheel |
| `wheel_torque_constant` | `0.01748` | N·m/A, from the NEO's Kv 473 |
| `left_wheel_direction`, `right_wheel_direction` | `1` | Set to `-1` to reverse a side |
| `wheel_watchdog_timeout` | `0.1` | s |
| `spawn_arm` | `true` | Spawn `arm_cont` (arm joints are mocked) |

## Nodes

All in `tros_sldworks_pkg/`, run with `ros2 run tros_sldworks_pkg <name>`.

| Executable | Does | Main topics |
|---|---|---|
| `gps_covariance` | Models the rover's u-blox ZED-F9P: RTK from the base station at the C2 station (about 1 cm) while the rover has line of sight to it, falling back to SBAS (about 1 m) 60 s after the corrections stop. `mode:=sbas` or `standalone` for the other datasheet accuracies | `/gps/fix_raw` in, `/gps/fix` out |
| `gps_mission` | Route-Finding mission: stows the arm with MoveIt (`stow_arm`, `stow_pose`, `stow_timeout_s`; if MoveIt isn't running it warns and drives on), then drives each leg of the planned route through Nav2, locks onto the post's tag and drives in until its front is 0.5 m from the post centre | Nav2 actions, `/aruco/detections` |
| `plan_route` | Base station: plans a route over the DEM with separate pitch and roll limits, packs it into a ~5-byte-per-waypoint packet with a CRC | Writes a route YAML |
| `aruco_detector` | ArUco detection and pose (DICT_4X4_50); works with OpenCV 4.6 and 5 | `/aruco/detections` (Detection3DArray), `/aruco/poses` |
| `lidar_terrain` | Experimental: elevation map from the VLP-16, levelled with the IMU, scored for slope and steps into the costmaps | Lidar in, costmap layer out |
| `robot_state_machine` | The rover's state machine for all four missions: mission clock and checklist, control mode, LED, autonomous tasks, returns, recovery ([docs](docs/STATE_MACHINE.md)) | `/robot/command`, `/astronaut/command`, `/astronaut/pose`, `/search/found` in; `/robot/state`, `/robot/mission`, `/robot/led`, `/mission/mode_request` out |
| `astronaut_tracker` | Finds and tracks the team's astronaut: lidar person candidates, suit colour from the camera ([docs](docs/PERCEPTION.md)) | `/velodyne_points`, `/chassis_camera/*` in; `/astronaut/pose`, `/astronaut/status`, `/astronaut/image_box` out |
| `astronaut_pose` | Body keypoints of the tracked astronaut from a YOLO pose model, on the real rover (the sim uses `astronaut_sim`'s stand-in) ([docs](docs/PERCEPTION.md)) | `/chassis_camera/image_raw`, `/astronaut/image_box` in; `/astronaut/keypoints` out |
| `gesture_recognizer` | Astronaut gestures to commands: beckon = follow, T = stay, Y = come, L = fetch, X = give ([docs](docs/PERCEPTION.md)) | `/astronaut/keypoints` in; `/astronaut/command` out |
| `astronaut_sim` | Sim only: walks and gestures the astronaut model along `config/astronaut_scenario.yaml`, and publishes stand-in keypoints | `/astronaut/true_pose`, `/astronaut/keypoints` out |
| `arm_pose` | Moves the arm to a named pose from the SRDF through MoveIt: `arm_pose stowed` | `/move_action` (MoveIt) |
| `keyboard_sim` | Turns simulated key presses into text like a real keyboard (register at 2.0 mm, no auto-repeat as at URC, Shift, Caps Lock, Backspace, Enter) and shows it on the e-ink display | `/keyboard/text`, `/keyboard/events`, `/keyboard/clear` |

## Configuration

| File | Contents |
|---|---|
| `config/worlds.yaml` | Worlds and where the rover spawns in each |
| `config/mission_2027.yaml` | Mission layout in world metres and lat/lon: posts and tag IDs (read by `gps_mission`), plus LED colours and Astronaut Assistance points that nothing reads yet |
| `config/route_2027.yaml` | The planned two-leg route packet (picture: `docs/route_2027_preview.png`) |
| `config/ekf.yaml` | Local EKF (odom → base_link) and global EKF (map → odom) and navsat transform |
| `config/nav2_params.yaml` | Nav2 with empty costmaps (terrain comes from the DEM route); Regulated Pure Pursuit at 0.8 m/s |
| `config/nav2_params_lidar.yaml` | Same, with the lidar terrain layer |
| `config/test_controller.yaml` | Sim controllers: `diff_cont`, `arm_cont`, `joint_broad` |
| `config/real_controllers.yaml` | Real-robot controllers: wall-clock time, 0.86 m track, `wheel_separation_multiplier: 2.5` (skid steer; tune on the ground), `cmd_vel_timeout: 0.5` |
| `config/moveit/` | MoveIt: `tros_rover.srdf` (arm group, named poses, collision pairs), `kinematics.yaml`, `joint_limits.yaml` (speeds; scaled to 30% by default), `moveit_controllers.yaml` (sends trajectories to `arm_cont`) |
| `config/gz_bridge.yaml` | Gazebo ↔ ROS topic bridge |
| `config/keyboard_k552.yaml` | Every key's centre, the marker and display positions (generated) |
| `config/camera_calibration.yaml`, `config/ov2311_config.yaml` | Chassis camera calibration (1600 × 1200) and driver settings |
| `config/xbox_controller_config.yaml` | `teleop_twist_joy` mapping |

## Package layout

```
urdf/robot_description.urdf.xacro   robot description, sim and real (use_sim:=true/false)
meshes/                             STL meshes from SolidWorks
launch/                             launch files (above)
config/                             parameters (above)
world/                              one SDF world per mission, plus the DEM used for terrain
models/                             Gazebo models: terrain, ArUco posts, keyboard, lander, hammer
rviz/default_view.rviz
tros_sldworks_pkg/                  the nodes (above)
tools/                              generators: make_terrain.py, make_aruco_posts.py,
                                    make_equipment_world.py (edit these, not their output)
hardware/                           3D-printed add-on parts for the arm (OpenSCAD)
docs/HANDOFF.md                     status, design notes, test results, open items
```

## Robot description

`urdf/robot_description.urdf.xacro` serves both the sim and the real robot. The `use_sim` xacro
argument (default `true`) picks the ros2_control hardware:

| Joint group | Sim (`use_sim:=true`) | Real (`use_sim:=false`) |
|---|---|---|
| Four drive wheels | Gazebo | `odrive_hardware_interface` (XDrive), or mocked per wheel |
| Left/right side pivots | Gazebo | Passive: reported, never commanded (mocked) |
| Arm (turret, shoulder, elbow, two wrist motors) | Gazebo | Mocked until the Talon SRX interface exists |

Things to know about the model:
- **The rover rests about 4–5° nose-down.** Its left and right sides pivot independently, and
  the weight distribution tips it onto the pivot stops. This matches the hardware; it's not a
  bug. Anything using the lidar or cameras must take roll and pitch from the IMU.
- **The arm in the URDF is an older version** of the real arm. Its wrist is a differential (two
  motors make bend and spin together).
- Wheel collisions are simple cylinders: the detailed meshes sank into the terrain.
- The sim IMU reports orientation in world ENU (yaw 0 = east). Camera 15 Hz, GPS 1 Hz,
  physics step 5 ms.

## Simulation details

- **Terrain:** 1024 m square from the competition area's lidar DEM, 1 m grid, with an aerial
  photo. World origin is 38.4166050 N, −110.7761587 E. World z = 0 is the lowest point, so
  the ground at the origin is at z = 31.47 m. Rebuild with `tools/make_terrain.py`; get the
  ground height for placing a prop with `python3 tools/make_terrain.py --height-at X Y`. The
  source DEM (`~/Downloads/output.tin.tif`) is not in the repo.
- **Posts** (autonomy world): post 0 at (110, −100) on a knoll, post 1 at (164, −100) behind
  it. Tags are 4x4_50, as in the rules.
- **Keyboard** (equipment_servicing world): Redragon K552, 87 spring-loaded keys (4 mm travel,
  register at 2 mm), mounted vertically 0.8 m up. Marker and display positions are best guesses
  from the rules. Generated by `tools/make_equipment_world.py`.
- The sim runs at roughly 45–65% of real time in the keyboard world.

## Real robot

**Drive:** four MKS XDrive Mini controllers (single-axis ODrive v3.6 clones, firmware 0.5.1),
each driving a REV NEO v1.1 through a 25:1 planetary. They use `odrive_hardware_interface`
from `~/ros2_workspace/src/odrive_ros2_control`, extended there with the gear ratio, a SocketCAN
transport and a safe stop (all drives go idle) if a drive stops answering.

Before the drives work over CAN, each needs a one-time setup over USB: CAN at 1 Mbit/s (to share
the bus with the Talons), its node ID, and the watchdog enabled. Setup notes and tools are in
`~/ros2_workspace/tools/xdrive/` (`HANDOFF.md`, `xdrive_util.py`). To test without hardware,
`odrive_can_emulator.py` there fakes the drives on `vcan0`.

Still to check on the real rover: wheel directions (the right side probably needs
`right_wheel_direction:=-1`), CAN bus load, and tuning `wheel_separation_multiplier`.

**Arm:** Talon SRX motor controllers with closed loop running on the Talons, through a ros2_control
interface that hasn't been written yet. MoveIt sends its trajectories to `arm_cont`, so it will
drive the real arm unchanged once that interface exists (`moveit.launch.py use_sim_time:=false
use_sim:=false`; until then the arm joints are mocked). The two wrist motors will be combined with ros2_control's
`DifferentialTransmission`. The joints have harmonic drives, about 625:1 motor to joint overall.

**Related code outside this package** (in `~/ros2_workspace`, not in this repo): the radio
link and base station (`gps_goal_nav`, `rfd_bridge`), the current standalone Talon drive node
(`talon_hw_interface`), and the XDrive tools.

## Hardware designs (`hardware/`)

| Folder | What | Status |
|---|---|---|
| [`hardware/pot_ring/`](hardware/pot_ring/README.md) | Potentiometer ring encoder: a printed split ring gear around each arm joint turns a 10-turn potentiometer read by the Talon, giving the joint's absolute angle at power-up (about ±1°) | Elbow designed and checked against the CAD; shoulder, turret and wrist to do |
| `hardware/as5600_mount/` | AS5600 magnetic encoder mount for the end of a joint axis | **Not used:** on this arm nothing fixed sits near the axis ends |

Typing needs about 5 mm at the gripper, which the potentiometers can't give. The plan is a
camera on the gripper (an Arducam 1080p IMX323 USB board with a manual-focus M12 lens) that
guides the last few centimetres.

## Known issues

- `view_robot.launch` is broken (see [Just the model in RViz](#just-the-model-in-rviz)).
- The arm model is out of date, and one link has placeholder inertia.
- The arm joints are `continuous` in the URDF, so MoveIt and Gazebo ignore their angle limits.
  The elbow's listed limit is ±150°, a placeholder (the real elbow goes past ±90°). Set the
  real limits, as `revolute` joints, once they're measured.
- The route planner's pitch and roll limits (20° and 15°) are placeholders, not the rover's
  real limits.
- The sim IMU's heading is perfect, so heading is better in the sim than it will be on the
  rover. Wheel slip on loose soil isn't modelled.
- The terrain's aerial photo is Esri World Imagery. The repo is public and nobody has checked
  that Esri's terms allow it there.
- `models/aruco_marker_0` is unused.

More open items, and the test results behind the numbers above, are in
[`docs/HANDOFF.md`](docs/HANDOFF.md).
