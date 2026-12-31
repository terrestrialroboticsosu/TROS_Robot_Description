# Robot state machine

One node, `robot_state_machine`, runs the rover in all four URC 2027 missions:
- which mission it is, its setup, clock and checklist of scored sub-tasks
- who is in control (operator or autonomy), which the judges score
- the LED on the back
- which autonomous task runs
- how it reacts to operator commands, astronaut commands, faults and loss of the radio link

Code:
- `tros_sldworks_pkg/robot_logic.py`: the decisions, plain Python with no ROS.
  `test/test_robot_logic.py` checks them against the rules (27 scenarios).
- `tros_sldworks_pkg/robot_behaviours.py`: what each task runs.
- `tros_sldworks_pkg/robot_state_machine.py`: the ROS node.

Written against the URC 2027 rules (identical to the PDF on the URC site) and the Q&A as of
its last update, 2026-11-12. Section and Q&A numbers below refer to those.

## Two layers

```mermaid
stateDiagram-v2
    state "Mission layer" as M {
        none --> setup: mission NAME
        setup --> running: mission start [minutes]
        running --> finished: time up, or mission end
        finished --> setup: mission NAME
    }
    state "Control layer" as C {
        [*] --> stopped: power on
        stopped --> teleop: teleop
        teleop --> stopped: stop, radio lost
        stopped --> auto: start TASK
        teleop --> auto: start TASK
        auto --> stopped: stop
        auto --> teleop: teleop
        state auto {
            [*] --> task
            task --> self_stopped: fault, or could not recover
            self_stopped --> task: start again
        }
    }
```

**Mission layer:**

| Phase | What happens |
|---|---|
| `setup` | the 15 minutes from getting the C2 station to being ready (1.a.ii) |
| `running` | the mission clock runs, with a warning 5 minutes before the end |
| `finished` | the rover stops; 10 minutes to pack up, radios off at once (1.a.ii) |

Choosing a mission sets which autonomous tasks are allowed and loads its checklist.
`/robot/mission` publishes the mission, phase, clock and checklist as JSON.

**Control layer:**

| State | In control | LED | `rover_link` mode |
|---|---|---|---|
| `stopped` | operator, not moving | blue | stop |
| `teleop` | operator, driving | blue | teleop |
| `auto.<task>.<step>` | rover | red | auto |
| arrival steps (`*.arrived`, `route.done`, `goto.done`) | rover, at a target | flashing green | auto |

- **LED:** required only in the Autonomy Mission (1.e.ii). It shows the field judge whether
  the operators have taken over (Q&A Autonomy Q9). The state machine sets it in every
  mission; a driver for the physical light (Pi GPIO) is still to be written.
- **Free recovery first.** Stopping or returning on its own costs nothing; an operator STOP or
  RETURN costs 20% of that task and teleop back 50% (1.e.xi, 1.e.xviii, Q30, Q32). So the
  rover first recovers by itself (retry, search, return to the astronaut), then stops itself
  (`auto.<task>.self_stopped`, LED still red). Driving tasks (goto, return, search) and
  Route-Finding targets retry once.
- **Restarting.** While stopped, operators may reprogram and start again (1.e.iii, Q32). A
  restarted task continues where it left off.
- **Radio link.** Losing it stops teleop (nobody is driving) but not autonomy. Parts of the
  Autonomy and Delivery courses are deliberately out of radio line of sight (1.c.ii,
  1.e.xvi, 3.d.ii).
- **Interventions.** Anyone touching the rover in the field costs 20% of the mission each,
  adding up (3.e.viii). `intervention NOTE` records one so the running penalty is visible.

## The four missions

| Mission | Rule | Clock | Mini-rover | Autonomous tasks allowed |
|---|---|---|---|---|
| `autonomy` | 1.e | 40 min | yes | route, astro, goto, return, arm, pick, place |
| `equipment` | 1.d | 30 min | yes | typing, goto, arm, pick, place, return |
| `delivery` | 1.c | 30-60 min (staged; script published before) | **no** (1.c.i) | goto, search, pick, place, arm, return |
| `astrobiology` | 1.b | 20-30 min (given at the field briefing) | yes | goto, panorama, site, sample, analyse, cache, arm, return |

**No drone.** The team doesn't field one; drones are optional and full points are possible
without (2.b.i). `has_drone` is false by default, so nothing drone-related appears. The rule
data for each mission still records whether a drone would be allowed, should that change
(`has_drone:=true`).

Mission `none` (the default) allows every task, for testing.

### Autonomy (1.e)

Checklist:

| Item | Points |
|---|---|
| `eva_suit` | 5 |
| `drive_to_astronaut` | 5 |
| `follow` (device or sign 5, voice 10, gesture 15) | up to 15 |
| `stay` | 5 |
| `fetch` | 10 |
| `come` | 5 |
| `give` | 5 |
| `post_1` (on the hill) | 25 |
| `post_2` (behind the hill, no radio) | 25 |

The state machine ticks `drive_to_astronaut`, `fetch`, `come`, `give`, `post_1` and `post_2`
when they succeed. The operators tick the rest.

**Route-Finding:**

```mermaid
stateDiagram-v2
    [*] --> prepare: start route
    prepare --> goto: arm stowed, Nav2 up, route loaded
    goto --> arrived: post reached
    goto --> goto: failed, retry
    goto --> self_stopped: failed again
    arrived --> goto: after arrived_hold_s, next post
    arrived --> done: after the last post
    goto --> returning: return retrace|start (operator)
    returning --> self_stopped: back
```

- **Arrival:** stop within 1 m of each post, measured from the post to the closest point of
  the rover (Q29), and flash green (1.e.xvii). The hold (`arrived_hold_s`, default 10 s)
  gives the field judge time to see it. A C2 indication for the visible post is recommended
  (Q18); `/robot/status` says "arrived".
- **`return retrace`** drives back along the recorded path, with no radio needed.
- **`return start`** drives to the start, as required after aborting a first attempt (Q4).
- **Penalty for either return:** 20% on the post being attempted.

**Astronaut Assistance:**

```mermaid
stateDiagram-v2
    [*] --> drive_to: start astro
    drive_to --> facing: 2 m from the GNSS point
    facing --> arrived: astronaut found and faced
    arrived --> waiting
    waiting --> follow: follow
    follow --> stay: stay
    stay --> fetch: fetch
    fetch --> waiting: hammer lifted
    waiting --> come: come
    come --> arrived: within 3 m
    waiting --> give: give
    give --> done: hammer released
    follow --> searching: astronaut lost
    come --> searching: astronaut lost
    searching --> follow: found
    searching --> come: found
    searching --> self_stopped: not found
```

- **Commands** come from the astronaut (Q7) on `/astronaut/command`, e.g. `follow gesture`.
  The rules' order is Follow, Stay, Fetch, Come, Give (Q13); any command switches to its
  behaviour, which is also how a command is re-given after a stop.
- **Follow and Come** stop 2 m from the astronaut (rule: within 3 m).
- **Fetch** must lift the hammer off the ground; **Give** must leave it detached (Q31).
- **`return astronaut`** (operator) drives back to the astronaut, at 20% on that task.

### Equipment Servicing (1.d)

Checklist:
- `drive_to_lander`: up to 100 m over flat ground
- `tube_in_cache`: sample tube into the cache container, close the lid, turn the lock
- `cache_to_lander`: carry the cache (handle at least 10 cm long, under 5 kg)
- `drawer`: open it, insert the cache, close it
- `latch_panel`: undo the latch on the hinged panel and open it
- `typing`: autonomously type the 3-6 letter launch key
- `key_lock`: move the key from one tubular lock to another and turn it
- `hose`: push the 1.5" cam-lock hose fitting onto the lander
- `valve`: turn the ¼-turn lever valve
- `controls`: push buttons, flip switches, turn knobs

**What's autonomous:** everything except typing is teleoperated. The arm can be sent to named
MoveIt poses (`start arm POSE`), and `goto` can drive to the lander. Typing must be autonomous:

```mermaid
stateDiagram-v2
    [*] --> locate: start typing KEY (after telling the C2 judge)
    locate --> type: keyboard found from its ArUco markers
    type --> done: launch key typed
    locate --> self_stopped
    type --> self_stopped
```

**Typing rules:**
- Operators announce entering and leaving autonomy, and may only intervene to abort or
  restart (1.d.ii).
- Aborting costs nothing, and the best attempt counts (Q&A Equipment Q6).
- Touching any part of the keyboard while driving by hand is penalised (Equipment Q2).
- No auto-repeat (Equipment Q3).
- The mission can start as soon as 10 minutes after the Autonomy Mission, from the same C2
  station (1.a.iv).

### Delivery (1.c)

Checklist (the real list comes in the published script):
- `stage_1`: stage 1 tasks, reaching the minimum score to go on
- `open_box`: open a box with a hinged lid
- `pick_deliver`: pick up, carry and deliver objects (up to 5 kg, grip at most 7.5 cm)
- `read_sign`: read a sign carried by an astronaut or placed in the field
- `find_equipment`: find a piece of equipment in a large search area
- `poor_radio_find`: find objects in an area with poor radio reception
- `stage_2`: stage 2 tasks

**Tasks:**
- **Mostly teleop.** The autonomous helpers follow.
- **`goto LAT LON`:** drive to a pickup or delivery point. The rules give approximate GNSS
  coordinates (1.c.iv).
- **`search LAT LON RADIUS [OBJECT]`:**
  - Sweeps a square around the point in lanes `search_lane_m` apart (8 m).
  - Stops when a detector publishes the object's name on `/search/found`, then flashes green.
  - It keeps going if the radio drops, which suits the poor-radio search.
- **`return retrace`:** comes back out along the driven path, for example to regain radio.
- **`pick OBJECT`, `place OBJECT`:** with the arm.

```mermaid
stateDiagram-v2
    [*] --> searching: start search
    searching --> arrived: /search/found (green)
    searching --> searching: failed, retry
    searching --> self_stopped: pattern done, nothing found
    arrived --> done
```

### Astrobiology (1.b)

Checklist:
- per site (at least two): `site_N_panorama`, `site_N_closeup`, `site_N_gnss`
- `sample`: from at least 10 cm deep, at least 5 g, depth known
- `life_detection`: two methods, one a bioassay
- `cache_sealed`
- `cache_returned`: to the C2 station
- `cache_removed`: and handed to the judges within 5 minutes
- `debrief`

**Tasks:**
- **Mostly teleop**, within 0.5 km of the C2 station. The helpers follow.
- **`panorama [SITE]`:**
  - Turns on the spot in 8 steps, saving a frame and its compass heading at each.
  - Writes them to `data_dir/SITE/panorama_*/` with `panorama.json`.
  - Stitching, the N/E/S/W marks and the scale the rules ask for (1.b.iii) are left to the
    base station.
- **`site [NAME]`:**
  - Averages the GPS for 5 s, then saves latitude, longitude, elevation, horizontal and
    vertical accuracy and fix status (WGS 84) to `site.json`.
  - Also saves a close-up from the arm camera.
  - That covers the rules' "GNSS coordinates of each site, to include elevation and accuracy
    range".
- **`sample`, `analyse`, `cache`:** collect the sub-surface sample, run the assays, seal the
  cache. These depend on the science hardware.
- **`return start`:** drives the sealed cache back to the C2 station (1.b.vii) and ticks
  `cache_returned`. The C2 position defaults to the route start; set `c2_lat`/`c2_lon` on the day.

## Interfaces

| Topic | Type | Direction | Content |
|---|---|---|---|
| `/robot/command` | String | in | operator commands, below |
| `/astronaut/command` | String | in | `follow\|stay\|fetch\|come\|give [card\|voice\|gesture\|device]` |
| `/astronaut/pose` | PoseStamped | in | the astronaut's position (TF to odom); from the person tracker |
| `/search/found` | String | in | name of an object a detector has seen |
| `/robot/fault` | String | in | any fault text; the rover stops itself |
| `/mission/mode` | String | in | from `rover_link`; containing `link lost` means no radio link |
| `/robot/state` | String | out (latched) | e.g. `auto.search.searching` |
| `/robot/mission` | String | out (latched) | JSON: mission, phase, minutes, checklist, interventions |
| `/robot/led` | String | out (latched) | `off`, `blue`, `red`, `green_flash` |
| `/robot/status` | String | out | what is happening, for the operators |
| `/mission/mode_request` | String | out | `stop`, `teleop`, `auto`, for `rover_link` |

Operator commands:

```
mission autonomy|equipment|delivery|astrobiology|none     mission start [MINUTES]     mission end
check ITEM [done|attempted|todo|skipped]                    intervention [NOTE]
stop     teleop     continue     return retrace|start|astronaut
start route [reset]               start astro [reset] [LAT LON]     start typing KEY
start goto LAT LON                start search LAT LON RADIUS [OBJECT]
start pick OBJECT                 start place OBJECT                start arm POSE
start panorama [SITE]             start site [NAME]                 start sample [DEPTH_CM]
start analyse                     start cache                       start return retrace|start
```

Parameters:
- **Mission:** `mission` (selected at start-up), `mission_file`.
- **Timing:** `arrived_hold_s` (10), `astro_arrived_hold_s` (3).
- **Behaviour:** `stop_on_link_loss` (false), `route_retries` (1).
- **Positions:** `astronaut_lat`/`astronaut_lon`, `c2_lat`/`c2_lon` (defaults from
  `mission_2027.yaml`).
- **Behaviour tuning:**
  - `follow_distance_m` (2.0), `come_distance_m` (2.0), `astronaut_timeout_s` (2.0)
  - `watch_distance_m` (3.5): while waiting for a command the rover faces the astronaut and eases back to this, so gestures with raised arms stay in the camera; during Stay it only turns on the spot
  - `max_speed` (0.8), `search_lane_m` (8.0)
  - `data_dir` (`~/urc_data`), `panorama_image_topic`, `closeup_image_topic`
- The route mission's parameters (`route_file`, ...).

## What works and what doesn't yet

| Task | State |
|---|---|
| Mission layer: setup, clock with warning, finish, checklists, interventions | Works |
| Route-Finding with retries and arrival holds | Works (sim) |
| Return: retrace path, or to the start / C2 station | Works (sim) |
| Drive to a GNSS point | Works (sim) |
| Area search (stops on `/search/found`) | Works (sim) with a stand-in detector |
| Arm to a named MoveIt pose | Works (sim) |
| Astrobiology panorama frames with headings, site record with GNSS accuracy and close-up | Works (sim); panorama stitching not built |
| Follow, Stay, Come, search for the astronaut | Work (sim), given `/astronaut/pose` |
| Astronaut tracker (`/astronaut/pose`) | Works (sim): `astronaut_tracker`, see [PERCEPTION.md](PERCEPTION.md) |
| Command recognition (`/astronaut/command`) | Gestures work in the sim (`gesture_recognizer`, stand-in keypoints); voice, cards and the real pose model **not built** |
| Object detectors for search (`/search/found`) | **Not built** |
| Pick and place (hammer, delivery objects, cache) | **Not built**: stop with "not implemented yet" |
| Keyboard localisation and typing | **Not built**: stop with "not implemented yet" |
| Sampling, assays, cache sealing | **Not built**: depend on the science hardware |
| LED driver for the real light | **Not built** |
| With `rover_link` on the real rover | Mode requests published; not tested together |

## Tested 2026-12-30 (sim)

**Autonomy:**
- **Route-Finding:** both posts reached, rover front 0.50 m from each post centre, with
  green holds, ending in `auto.route.done`.
- **Operator `return retrace`** 30 m out: back to 0.9 m from the start. A restart resumed
  post 1.
- **Astronaut Assistance with a scripted stand-in astronaut:**
  - Follow: stopped 2.0 m from them.
  - Stay: held while they walked 20 m away. Its position wandered by up to 0.5 m on a slope.
  - Come: after a brief loss and a search, stopped 2.0 m away.
  - Fetch: stopped itself ("not implemented yet").

**Astrobiology:**
- **Panorama:** 8 frames with headings 94°, 47°, 1°, 315°, 268°, 221°, 175°, 127°.
- **Site record:** elevation 1394.8 m, ±0.014 m (RTK fix), close-up saved.
- **Return to C2:** the first try ended when Nav2 aborted the goal 19 m away, and the rover
  stopped itself. The driving tasks now retry once by themselves. The next try reached
  0.5 m from the point.

**Delivery:** area search, stopped as soon as the stand-in detector reported "toolbox".

**Equipment Servicing:** Route-Finding refused ("not part of the equipment mission"), arm
moved to "ready", checklist tick and intervention recorded.

**Gazebo glitch:** in one session the chassis camera went black partway (all-zero images),
so no tag could be seen and the rover stopped itself after a retry. It hasn't recurred on a
fresh start; if it does, restart the sim.
