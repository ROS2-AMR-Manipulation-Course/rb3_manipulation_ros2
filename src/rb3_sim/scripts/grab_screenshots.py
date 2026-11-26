#!/usr/bin/env python3
"""Saves one frame of each /shot_<name> camera (shots world) as PNG. Needs Pillow and gz CLI.
  python3 grab_screenshots.py OUT_DIR"""
import base64
import json
import subprocess
import sys

from PIL import Image

out = sys.argv[1]
for name in ("isometric", "top", "robot_conveyor", "stations"):
    r = subprocess.run(["gz", "topic", "-e", "-n", "1", "--json-output", "-t", f"/shot_{name}"],
                       capture_output=True, text=True, timeout=60)
    d = json.loads(r.stdout.strip().splitlines()[-1])
    img = Image.frombytes("RGB", (d["width"], d["height"]), base64.b64decode(d["data"]))
    img.save(f"{out}/{name}.png")
    print(name, img.size)
