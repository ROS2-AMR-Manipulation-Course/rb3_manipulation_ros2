#!/usr/bin/env python3
"""Kinematic reach check of the warehouse targets for RB3-1200E and RB3-1200E_U (no ROS, no MoveIt).

Reads rb3_description/robots/<model>/joint.yaml, builds the chain with numpy and solves a numerical IK
(position + tool pointing straight down, joint limits from the yaml) for each target. This only says whether a
pose exists kinematically; it ignores collisions, so it is NOT a planning result.
  python3 check_reach.py [--tool-offset 0.071]
"""
import argparse
import os
import sys

import numpy as np
import yaml
from scipy.optimize import least_squares

DESC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "rb3_description", "robots")
ORDER = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]
PED_H = 0.20
TCP_OFFSET = 0.0967          # tcp joint origin in link6 (0, -0.0967, 0), from rb3_1200e.urdf.xacro


def load(model):
    path = os.path.join(DESC, model, "joint.yaml")
    if not os.path.exists(path):  # installed layout fallback
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("rb3_description"), "robots", model, "joint.yaml")
    return yaml.safe_load(open(path))


def rot(axis, q):
    a = np.array(axis, float)
    a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K


def fk(J, q, tip):
    """Returns tip position and tool direction (link6 -y) in the link0 frame."""
    R, p = np.eye(3), np.zeros(3)
    for name, qi in zip(ORDER, q):
        j = J[name]
        o = np.array([float(v) for v in str(j["origin"]["xyz"]).split()])
        assert all(float(v) == 0 for v in str(j["origin"]["rpy"]).split()), "non-zero joint rpy not handled"
        p = p + R @ o
        R = R @ rot([float(v) for v in str(j["axis"]["xyz"]).split()], qi)
    return p + R @ np.array([0, -tip, 0]), R @ np.array([0, -1.0, 0])


def solve(J, target, tip, rng, tries=60):
    lim = np.array([[J[n]["limit"]["lower"], J[n]["limit"]["upper"]] for n in ORDER])
    best = None
    for _ in range(tries):
        q0 = rng.uniform(lim[:, 0], lim[:, 1])

        def res(q):
            p, d = fk(J, q, tip)
            return np.concatenate([p - target, 0.3 * (d - np.array([0, 0, -1.0]))])
        s = least_squares(res, q0, bounds=(lim[:, 0], lim[:, 1]))
        perr = np.linalg.norm(fk(J, s.x, tip)[0] - target)
        if best is None or perr < best[0]:
            best = (perr, s.x)
        if s.cost < 1e-12:
            break
    return best


def targets():
    t = {}
    belt = 0.75
    for name, x, y, top in (("belt centre / pick zone, large pkg top", 0.0, 0.70, belt + 0.25),
                            ("belt centre, small pkg top", 0.0, 0.70, belt + 0.15),
                            ("belt infeed end (x=-0.55), small top", -0.55, 0.70, belt + 0.15),
                            ("belt far end (x=+0.55), small top", 0.55, 0.70, belt + 0.15),
                            ("belt far edge (y=0.90, x=0), medium top", 0.0, 0.90, belt + 0.20),
                            ("belt near edge (y=0.50, x=0), medium top", 0.0, 0.50, belt + 0.20)):
        t[name] = np.array([x, y, top])
    import math
    for z_name, ang in zip("ABCD", (195, 235, 305, 345)):   # stations on a 0.95 m arc (make_warehouse_world.py ST_POS)
        x, y = 0.95 * math.cos(math.radians(ang)), 0.95 * math.sin(math.radians(ang))
        t[f"zone {z_name} pre-place (large pkg, 0.13 m above drop)"] = np.array([x, y, 0.40 + 0.03 + 0.25 + 0.004 + 0.13])
        t[f"zone {z_name} drop pose (small pkg)"] = np.array([x, y, 0.40 + 0.03 + 0.15 + 0.004])
    return t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tool-offset", type=float, default=0.071, help="tool length beyond the tcp frame (m)")
    a = ap.parse_args()
    tip = TCP_OFFSET + a.tool_offset
    rng = np.random.default_rng(1)
    fails = 0
    for model in ("rb3_1200e", "rb3_1200e_u"):
        J = load(model)
        # max reach of the tool tip from the base axis, random sampling
        lim = np.array([[J[n]["limit"]["lower"], J[n]["limit"]["upper"]] for n in ORDER])
        pts = np.array([fk(J, rng.uniform(lim[:, 0], lim[:, 1]), tip)[0] for _ in range(60000)])
        print(f"\n== {model}  (tool tip {tip:.4f} m from link6; base on pedestal z={PED_H})")
        print(f"   sampled max tip reach from link0 origin: {np.linalg.norm(pts - np.array([0, 0, 0]), axis=1).max():.3f} m")
        for name, w in targets().items():
            tgt = w - np.array([0, 0, PED_H])      # world -> link0
            perr, q = solve(J, tgt, tip, rng)
            ok = perr < 1e-3
            fails += not ok
            print(f"   {'OK  ' if ok else 'FAIL'} {name:46s} world=({w[0]:+.2f},{w[1]:+.2f},{w[2]:.2f})  err={perr*1000:.2f} mm")
    print(f"\n{'ALL REACHABLE (tool down, kinematics only)' if not fails else str(fails) + ' target(s) not reachable'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
