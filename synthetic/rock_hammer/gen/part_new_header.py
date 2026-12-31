import blenderproc as bproc  # noqa: I001  (must be the first import for `blenderproc run`)

"""
Synthetic data generator for the URC 2027 rock pick hammer (BlenderProc), based on the FOD
pipeline's synth/generate.py (ground, HDRI lighting, clutter, labels and clean-up are reused as is).

Each "scene":
  * random Poly Haven HDRI  -> lighting + sky only
  * displaced ground patch with a random Poly Haven ground texture, flat ring to the horizon
  * the hammer (hammer_cad.py / hammer_mesh.py meshes) with randomised brushed-steel and TPR
    materials, lying on one side, settled onto the ground (no physics: a convex hull would rest
    the T-shaped hammer wrongly), sometimes partly sunk; no hammer in some scenes
  * clutter: procedural pebbles and twigs, Poly Haven rocks/branches, look-alike tools at real size
  * several near-horizontal views from the rover's chassis camera, or closer ones from the elbow
    camera (the rover's cameras rarely look down)
Outputs per frame: PNG image + YOLO label txt (class 0 = rock_hammer, box from the visible mask).

Run:  blenderproc run hammer_generate.py --config hammer_config.yaml --start-index 0 --num-scenes 10
"""

import argparse
import glob
import json
import math
import os
import random
import sys
import time
import traceback
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector, noise

try:
    import yaml
except ImportError:  # Blender's bundled Python may lack PyYAML
    from blenderproc.python.utility.SetupUtility import SetupUtility
    SetupUtility.setup_pip(["pyyaml"])
    import yaml

try:
    from PIL import Image
except ImportError:
    from blenderproc.python.utility.SetupUtility import SetupUtility
    SetupUtility.setup_pip(["pillow"])
    from PIL import Image


