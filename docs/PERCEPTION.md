# Perception: camera + lidar

Three jobs, all built on fusing the VLP-16 lidar with the cameras:

| Job | Used for | State |
|---|---|---|
| **Astronaut tracking** | Drive to the astronaut, Follow, Stay, Come (rules 1.e.v-ix) | Working in the sim: `astronaut_tracker` |
| **Astronaut gestures** | Follow by beckoning gesture (15 points, 1.e.vi), and the other four commands | Classifier and recogniser working in the sim on stand-in keypoints; pose model node (`astronaut_pose`) written and checked on spacesuit photos, not yet on team videos or the Jetson |
| **Objects to pick up** | Fetch the hammer (1.e.viii), Delivery objects (1.c.iii) | Not started; meant to reuse the tracker's ground removal and clusters |

## Astronaut tracker (`astronaut_tracker`)

```
ros2 run tros_sldworks_pkg astronaut_tracker --ros-args -p use_sim_time:=true
```

**1. People from the lidar** (all round, any light):
- The cloud goes into the odom frame, which is level.
- The ground is the lowest point in each 1 m cell and its neighbours.
- A point belongs to an object if it's well above the ground, or if its 0.2 m column of
  points stands at least 0.3 m tall. The second test keeps people far away, where only two
  or three lidar rings hit them and no beam reaches the ground beside them. At 30 m the
  astronaut was 8 points on two rings.
- Object points are grouped into clusters. A cluster showing 0.5-2.4 m of height and under
  1 m across is a candidate.
- Judges, spectators and ArUco posts are candidates too; the colour check decides.

**2. Which one is ours, from the chassis camera:**
- Each candidate in view is projected into the image.
- Its colour score is the share of its box in the suit colour.
- A score of at least 0.08 locks on.
- The rules let the team choose the suit's colours and patterns (Q&A Autonomy Q12).

**3. Tracking:**
- Once locked, the astronaut is followed scan to scan with a constant-velocity filter and a
  distance gate. This includes outside the camera's 70° view, using the lidar alone.
- The track is dropped after 3 s with no matching cluster, or if the camera repeatedly sees
  the predicted spot without the suit colour (someone else).

**Outputs:**
- `/astronaut/pose`: PoseStamped in odom, while tracked. The state machine's Follow, Come
  and search use it.
- `/astronaut/status`, e.g. `tracking (colour 0.0 s ago, 1 candidates)`.
- `/astronaut/image_box`: JSON box in the camera image, for gesture recognition.
- `/astronaut/markers`: RViz markers, candidates grey, the astronaut green.

**Parameters:**
- `suit_hsv_low` / `suit_hsv_high` (OpenCV HSV, H 0-180; default lime green [30,120,90] to
  [55,255,255])
- `min_colour_score` (0.08), `gate_m` (1.5), `lost_after_s` (3.0), `max_range_m` (40)
- `cloud_topic`, `image_topic`, `camera_info_topic`

### Suit colour

**Fluorescent lime green coveralls.** MDRS is reds, browns and greys under a blue sky. Orange
or red would match the soil, and blue the sky. Lime green almost never occurs there. Keep
the helmet white and the gloves and boots dark; the tracker only needs the coveralls.

**Before relying on it:** check the HSV range on photos of the real suit in desert light,
at noon and late afternoon. Then set `suit_hsv_low` and `suit_hsv_high`.

## Simulated astronaut

- **`models/astronaut`:** a 1.75 m figure in lime-green coveralls with a white helmet. It's
  placed in the autonomy world at the astronaut's start point (8, −6). It's rigid for now;
  gesture work will need moving arms.
- **`astronaut_sim`:** moves it along `config/astronaut_scenario.yaml`, timed keyframes in
  world metres, through Gazebo's set_pose service. It stands on the terrain, faces the way it
  walks, and publishes the true position on `/astronaut/true_pose` (map) for scoring the
  tracker.

The default walk follows the Astronaut Assistance sequence:
1. Wait at the start point.
2. Walk 15 m (Follow).
3. Stop.
4. Walk 20 m away (Stay).
5. Wait (Come).

```
ros2 launch tros_sldworks_pkg view_gazebo.launch.py
ros2 launch tros_sldworks_pkg nav2.launch.py
ros2 run tros_sldworks_pkg astronaut_tracker --ros-args -p use_sim_time:=true
ros2 run tros_sldworks_pkg robot_state_machine --ros-args -p use_sim_time:=true -p mission:=autonomy
ros2 run tros_sldworks_pkg astronaut_sim --ros-args -p use_sim_time:=true
ros2 topic pub --once /robot/command std_msgs/msg/String "{data: 'start astro'}"
# then, as the astronaut walks: /astronaut/command "follow gesture", "stay voice", "come voice"
```

## Tested 2026-12-30 (sim, autonomy world)

**Tracker alone, rover parked:**
- It saw the astronaut as a lidar candidate from the start, though they were outside the
  camera's view.
- It locked on when they walked into view, and tracked them within about 0.3 m.
- The first version lost them at about 20 m (too few lidar rings); fixed as described above.

**Full chain, real tracker feeding the state machine:**

| Step | Result |
|---|---|
| Drive to the astronaut | Locked on during the drive, stopped 1.6 m away, turned to face them, flashed green |
| Follow | 2-3.5 m behind while they walked 15 m; stopped 2.0 m away |
| Stay | Held still while they walked 21.7 m away, still tracked |
| Come | Drove 20 m and stopped 2.1 m away |
| Tracker error vs truth | median 0.08 m, 95% within 0.88 m, worst 3.4 m (26,000 samples) |

## Astronaut gestures (`gesture_classifier`, `gesture_recognizer`)

Five gestures, chosen so standing, walking or handling things can never look like one. Every
gesture has both wrists at or above the shoulders, poses must be held, and the beckon must be
repeated. The shapes come from aircraft marshalling and flag semaphore. Arm and torso only,
as the rules require (Q&A Autonomy Q11).

| Command | Gesture | Recognised when |
|---|---|---|
| Follow | **Beckon:** both arms straight up, pulled down to the chest, up again | 3 up-down cycles within 4 s |
| Stay | **T:** both arms straight out sideways at shoulder height | held 2 s |
| Come | **Y:** both arms straight up and apart | held 2 s |
| Fetch | **L:** one arm straight up, the other straight out sideways | held 2 s |
| Give | **X:** forearms crossed above the helmet | held 2 s |

**How it decides** (plain rules, no training, in `gesture_classifier.py`):
- Per frame it takes the shoulder, elbow, wrist and hip keypoints and measures everything in
  shoulder widths, so distance doesn't matter.
- It computes each arm's elevation, elbow angle, wrist height above the shoulders and the
  wrist separation, then picks the pose those fall in.
- A pose fires its command when it fills 85% of the hold time.

**Guards against false triggers:**
- Only frames while the tracker has the astronaut in the lime suit count.
- The astronaut must face the camera (seen side-on is ignored).
- A command that isn't the next one in the rules' order (Q13) needs a 3 s hold, or 4 beckon
  cycles.
- After a command, nothing fires until the arms come down, and for at least 3 s.

**Interfaces:**
- In: `/astronaut/keypoints` (JSON: `{"stamp", "keypoints": {"left_shoulder": [u, v,
  confidence], ...}}`), the same from the real pose model or the sim; `/astronaut/status`;
  `/robot/state`.
- Out: `/astronaut/command` (`"follow gesture"` etc.) and `/astronaut/gesture` (the pose
  seen now).

**Camera view:** the gestures with raised arms reach about 2.15 m. The chassis camera sees
±27° vertically.
- On the real robot the camera is about 0.8 m up, so raised arms are fully in frame from
  about 2.5-2.9 m. The URDF now has the camera there.
- While waiting for a command, the rover faces the astronaut and eases back to
  `watch_distance_m` (3.5 m).
- During Stay it only turns on the spot.

**Sim:** the Gazebo astronaut has moving arms: four segment models posed by `astronaut_sim`
from `astronaut_body.py`. Its script (`config/astronaut_scenario.yaml`) includes gestures and
everyday motions. `astronaut_sim` also publishes stand-in keypoints, the joints projected into
the chassis camera with pixel noise; joints outside the image have confidence 0. Real pose
models don't recognise the blocky Gazebo figure, so the pose model gets tested on team videos
and BlenderProc renders instead.

### Pose model (`astronaut_pose`, `pose_estimator.py`)

On the rover, `astronaut_pose` produces `/astronaut/keypoints` from the camera. In the sim,
`astronaut_sim` does that instead, so don't run both.
- It crops the tracker's box (`/astronaut/image_box`) out of the chassis camera image and runs
  a YOLO pose model (default `yolo26s-pose.pt`) on the crop. Only the astronaut in the lime
  suit is posed, so nobody else can command the rover.
- The tracker's box is the lidar column, about 0.6 m wide. The crop is widened to 1.5x the
  box height for arms out in a T, and raised 30% of its height for arms up.
- The crop is scaled to the model's input (`imgsz` 640), so a far astronaut stays big enough.
  At 15 m the astronaut is about 140 px tall in the 1600x1200 chassis image.
- If more than one person is in the crop, it picks the one that best overlaps the tracker's
  box.
- Parameters: `model`, `imgsz` (640), `conf` (0.15), `rate_hz` (10), `box_max_age_s` (0.5),
  `image_topic`, `device`.
  - `conf` is low on purpose: the tracker has already found a suit-coloured person there, and
    suited people often score only 0.3-0.6.
- It needs `pip install ultralytics`. On the Jetson, export the model to TensorRT once and pass
  the engine as `model`:
  `yolo export model=yolo26s-pose.pt format=engine half=True imgsz=640`
  On a laptop CPU it takes about 200 ms per frame.

**Checked 2026-12-31 on photos, not yet on video or the Jetson:**
- **NASA spacesuit field tests** (14 public-domain photos of JETT 5 in the Arizona desert and of
  Artemis suit tests):
  - The pose model found every suited astronaut, with sensible skeletons.
  - The suits are bulky, with helmets, backpacks and gloves.
  - Detection confidence was 0.36-0.93, with arm keypoints mostly over 0.9.
  - None of their everyday work (walking, kneeling, using tools, pushing the cart, holding the
    flag) was classed as a gesture.
- **The same path as the node** (a narrow tracker-style box, then crop, pose and classifier)
  gave the same result. A ROS test through the node itself (an rgb8 image plus a box in, then
  `/astronaut/keypoints` out) gave keypoints in the right place.
- **Flag-semaphore photos:** the keypoints followed the arms correctly, including one arm out
  and one raised. Those aren't our gestures, and none was classed as one.
- **Warning, full animal costumes:** people in mascot costumes in a clear T-pose were not
  detected at all, even cropped and at confidence 0.01.
  - The normal object detector called them teddy bears.
  - A spacesuit is human-shaped and works, as above. But if the competition suit hides the
    body shape (very baggy, an odd helmet), check it early.
  - The fix would be fine-tuning the pose model on BlenderProc renders of the suit, which come
    with exact keypoints from the rig.

**Recorded videos:** `tools/gesture_video.py` runs the same pose code and the classifier on the
team's clips ([GESTURE_RECORDING.md](GESTURE_RECORDING.md)).
- It writes a keypoints file and a per-frame pose/command CSV for each clip, plus an annotated
  video with `--annotate`.
- It prints each command with its time.
- Rerunning it on the saved `.keypoints.jsonl` files repeats only the classifier, in seconds,
  for tuning thresholds.

### Tested 2026-12-30

**Unit tests (`test/test_gesture_classifier.py`, 13 pass):**
- Each gesture fires its command, and the full rules sequence fires in order.
- Two beckon cycles, a short pose, and a T seen side-on fire nothing.
- Everyday motions fire nothing: standing, walking, waving, hands on hips, arms crossed,
  scratching the helmet, one arm up, fiddling.
- The sim astronaut's script works at 4, 10 and 20 m.

**Sim, Astronaut Assistance commanded only by gestures:**

| Step | Result |
|---|---|
| Waving at judges, hands on hips | nothing triggered |
| Beckon | Follow; followed 15 m, stopped 2-3.5 m away |
| T | Stay; held while the astronaut walked 22 m away |
| Hand on helmet, then waving from 22 m | nothing triggered |
| Y at 22 m | Come; drove back, arrived 2.4 m away, eased back to 3.5 m |
| X | Give received; the rover then stopped itself because putting the hammer down isn't built |

Fetch (L) is in the unit tests only: picking up the hammer isn't built, so in the sim the
rover would stop itself.

## Next

- **Gestures, the real pose model:**
  - Run `tools/gesture_video.py` on team videos in normal clothes, recorded following
    [GESTURE_RECORDING.md](GESTURE_RECORDING.md), then tune the thresholds.
  - Export to TensorRT on the Jetson and time it.
  - The labelling script for the spoken cues in the videos.
  - BlenderProc renders of Mixamo characters in a lime suit doing the gestures, rendered on
    the main PC with the NVIDIA GPU. They test the pose model on the actual suit look, and
    can fine-tune it if needed.
- **Objects:**
  - A detector for the rock pick hammer (and Delivery objects) on the camera.
  - The lidar clusters on the ground give its exact position for the arm.
- **Real hardware:**
  - Tune the suit colour.
  - Check the tracker with the real VLP-16 mounted high.
  - Check it with judges and spectators walking nearby.
