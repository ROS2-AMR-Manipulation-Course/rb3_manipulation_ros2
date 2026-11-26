"""Generate ArUco marker PNGs (used as textures in the Gazebo world and for printing).

  ros2 run rb3_aruco make_markers --out <dir> --ids 0 1 2 --dict DICT_4X4_50
"""
import argparse
import os

import cv2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--ids", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--dict", default="DICT_4X4_50")
    ap.add_argument("--pixels", type=int, default=400, help="marker side in pixels (incl. black border)")
    ap.add_argument("--margin", type=int, default=20, help="white quiet-zone pixels added around each marker")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dict))
    for i in a.ids:
        # OpenCV >= 4.7 renamed drawMarker -> generateImageMarker
        gen = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
        img = gen(d, i, a.pixels)  # black border is part of the marker
        path = os.path.join(a.out, f"aruco_{i}.png")
        img = cv2.copyMakeBorder(img, a.margin, a.margin, a.margin, a.margin, cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(path, img)
        print("wrote", path)


if __name__ == "__main__":
    main()
