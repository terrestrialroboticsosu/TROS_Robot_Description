# Recording guide: astronaut gesture videos

These videos test the real pose model and the gesture classifier before we have a suit
(see [PERCEPTION.md](PERCEPTION.md)). They need ordinary clothes and a phone. They measure
two things:
- **Hit rate:** each gesture triggers its command.
- **False-trigger rate:** ordinary motions trigger nothing.

The ordinary motions matter as much as the gestures.

Before recording, check that everyone filmed is OK with it, since the videos show faces.
Keep the videos on the team drive, **not in the GitHub repo**: they're large and the repo is
public.

## Equipment

- **A phone on a tripod**, or propped steady, with its lens **about 0.8 m above the ground**.
  That's where the rover's camera will be.
- **The phone's normal 1x camera**, not the ultra-wide or zoom. Its view is close to the
  rover's camera (about 70° across).
- **Landscape, 1080p, 30 fps.** Leave the sound on, because the spoken cues are used for
  labelling.
- **A tape measure** (or 1 m paces) and **markers** for the distances: cones, bags or chalk.
- **A helper** to read the script aloud and keep time with a phone timer.
- Optional, to get closer to the suit: a bulky jacket, gloves, and a bike or ski helmet. Wear
  something bright green if anyone owns it.

## Where

- **Outdoors on open ground**, ideally dirt, sand or gravel. A car park will do.
- **Some clips with other people walking** in the background, 2-5 m behind or beside the
  "astronaut". The real rover will see judges and spectators.
- **Mark the spots in front of the camera:** 3, 5, 8, 12 and 15 m, and 20 m if there's room.

## The script (one "round", about 90 seconds)

The helper calls out each item, then "stop" after its time. The person does it facing the
camera. Between items, stand relaxed with the arms down for about 3 s.

| # | Call | What to do | Time |
|---|---|---|---|
| 1 | "idle" | Stand relaxed, arms down | 5 s |
| 2 | **"beckon"** | Both arms straight up, pull both down to the chest (elbows bend), back up. Relaxed pace, about 1.5 s per cycle | 4 cycles |
| 3 | **"T"** | Both arms straight out sideways at shoulder height | hold 3 s |
| 4 | **"L"** | One arm straight up, the other straight out sideways | hold 3 s |
| 5 | **"Y"** | Both arms straight up, wide apart | hold 3 s |
| 6 | **"X"** | Forearms crossed above the head | hold 3 s |
| 7 | "wave" | Wave one hand at someone off to the side | 5 s |
| 8 | "hips" | Hands on hips | 5 s |
| 9 | "cross" | Arms crossed on the chest | 5 s |
| 10 | "head" | One hand on top of the head, like scratching the helmet | 5 s |
| 11 | "shade" | One hand shading the eyes, looking into the distance | 5 s |
| 12 | "point" | Point at something with one arm, at shoulder height | 5 s |
| 13 | "stretch" | Stretch both arms overhead, then out to the sides, like warming up | 5 s |
| 14 | "pick up" | Bend down, pick up an object (a hammer, a bottle), stand, hold it | 8 s |
| 15 | "straps" | Adjust backpack straps or a jacket zip | 5 s |
| 16 | "walk" | Walk 3-4 m sideways across the view and back | 8 s |
| 17 | "walk to" | Walk 2 m towards the camera and back | 8 s |
| 18 | "wave both" | Wave both arms above the head, like hailing someone far away | 5 s |

Items 13 and 18 are deliberately close to the real gestures, and are the most useful ones.

**Clip IDs:** say the clip ID aloud at the start, and show it on a card or the helper's
phone screen. If something goes wrong mid-round, say "redo", then repeat that item.

## What to record

**For each person, in each light:**
1. **One round facing the camera at each distance:** 3, 5, 8, 12, 15 m (and 20 m).
2. **At 8 m, three more rounds turned away from the camera:** 45°, 90° (side-on), and back
   to the camera. Side-on should be ignored, which is fine; we want to know where it stops
   working.
3. **One "sloppy" round at 8 m:** the gestures done lazily, with arms bent, half-height and
   too quick. This shows how strict the rules are.

That's 10 rounds, about 15-20 minutes per person per light.

- **People:** at least 3, ideally of different heights and builds. One round each in a bulky
  jacket and helmet if possible.
- **Light, at least two:**
  - midday sun
  - low sun, morning or evening, once with the sun behind the person (backlit)
  - overcast or shade, if the weather offers it
- **Background people:** a few rounds at 5 and 12 m with people walking behind.

## File names and notes

Name each clip `P<person>_D<distance m>_A<angle>_<light>_<take>.mp4`, for example:
- `P01_D08_A00_noon_1.mp4`
- `P02_D15_A00_lowsun-backlit_1.mp4`
- `P01_D08_A90_noon_1.mp4`
- `P03_D08_A00_noon_sloppy_1.mp4`

Fill in one line per clip in a sheet (`clips.csv` next to the videos):

```
clip,person,height_m,clothing,distance_m,angle_deg,light,camera_height_m,phone,background_people,notes
P01_D08_A00_noon_1,P01,1.80,t-shirt,8,0,noon,0.8,Pixel 8,no,
```

## Labelling

There's no need to label by hand while recording. The fixed order and the spoken cues are
enough to find each item's start and end later. A labelling script will find the cues and make
a label file per clip, for a quick check by eye; it isn't written yet.

To run the pose model and the gesture classifier on the clips now:

```
pip install ultralytics opencv-python
python3 tools/gesture_video.py clips/*.mp4 --out results/ --annotate
```

It prints every command it fires, with its time. Each round should give follow, stay, fetch,
come and give at the beckon, T, L, Y and X, and nothing else. Any other command is a false
trigger; note which item it came from.

## Quick checks before leaving the site

Watch one clip from 15 m on a laptop:
- The whole body, including raised hands, is in the frame.
- The video isn't shaky.
- The spoken cues are audible.
