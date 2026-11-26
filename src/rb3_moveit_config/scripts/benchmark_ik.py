#!/usr/bin/env python3
"""IK round-trip benchmark against a running move_group (fake hardware or Gazebo; never a real robot).

Samples joint states, computes FK of the tip, then asks /compute_ik for a solution to that pose starting from
(a) a random seed and (b) a seed near the truth. A solve counts as success when FK of the returned joints matches
the target within the position/orientation tolerances. Collision checking is off: this measures the solver only.
Usage: benchmark_ik.py --samples 300 --label kdl [--json out.json]
"""
import argparse
import json
import math
import random
import statistics
import sys
import time

import rclpy
from moveit_msgs.srv import GetPositionFK, GetPositionIK

JOINTS = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]
TIP = "gripper_tcp"


def quat_angle(a, b):
    d = abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)
    return 2.0 * math.acos(min(1.0, d))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", type=int, default=300)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--limit", type=float, default=3.0, help="sampling range per joint (rad), inside +-3.14")
    ap.add_argument("--timeout", type=float, default=0.1, help="IK timeout passed to /compute_ik (s)")
    ap.add_argument("--pos-tol", type=float, default=1e-3)
    ap.add_argument("--rot-tol", type=float, default=1e-3)
    ap.add_argument("--label", default="")
    ap.add_argument("--json", default="")
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("ik_benchmark")
    fk = node.create_client(GetPositionFK, "/compute_fk")
    ik = node.create_client(GetPositionIK, "/compute_ik")
    if not (fk.wait_for_service(30.0) and ik.wait_for_service(30.0)):
        sys.exit("/compute_fk or /compute_ik not available (is move_group running?)")

    def call(cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
        return fut.result()

    def fk_pose(q):
        r = GetPositionFK.Request()
        r.header.frame_id = "world"
        r.fk_link_names = [TIP]
        r.robot_state.joint_state.name = JOINTS
        r.robot_state.joint_state.position = [float(x) for x in q]
        return call(fk, r).pose_stamped[0]

    rng = random.Random(args.seed)
    results = {"random_seed": [], "near_seed": []}
    for _ in range(args.samples):
        q = [rng.uniform(-args.limit, args.limit) for _ in JOINTS]
        target = fk_pose(q)
        seeds = {
            "random_seed": [rng.uniform(-args.limit, args.limit) for _ in JOINTS],
            "near_seed": [x + rng.uniform(-0.3, 0.3) for x in q],
        }
        for kind, seed in seeds.items():
            r = GetPositionIK.Request()
            r.ik_request.group_name = "arm"
            r.ik_request.ik_link_name = TIP
            r.ik_request.pose_stamped = target
            r.ik_request.avoid_collisions = False
            r.ik_request.timeout.sec = 0
            r.ik_request.timeout.nanosec = int(args.timeout * 1e9)
            r.ik_request.robot_state.joint_state.name = JOINTS
            r.ik_request.robot_state.joint_state.position = [float(x) for x in seed]
            t0 = time.perf_counter()
            res = call(ik, r)
            dt = time.perf_counter() - t0
            ok, perr, rerr = False, float("nan"), float("nan")
            if res.error_code.val == 1:
                sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
                got = fk_pose([sol[j] for j in JOINTS])
                a, b = got.pose.position, target.pose.position
                perr = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
                rerr = quat_angle(got.pose.orientation, target.pose.orientation)
                ok = perr <= args.pos_tol and rerr <= args.rot_tol
            results[kind].append({"ok": ok, "code": res.error_code.val, "t": dt, "perr": perr, "rerr": rerr})

    summary = {}
    print(f"IK benchmark '{args.label}': {args.samples} poses, tip {TIP}, tol {args.pos_tol} m / {args.rot_tol} rad, "
          f"timeout {args.timeout}s, range +-{args.limit} rad, seed {args.seed}")
    print("| seed | success | median ms | p95 ms | max pos err (m) | max rot err (rad) |")
    print("|------|---------|-----------|--------|-----------------|-------------------|")
    for kind, rows in results.items():
        oks = [r for r in rows if r["ok"]]
        ts = sorted(r["t"] for r in rows)
        s = {
            "success_rate": len(oks) / len(rows),
            "median_ms": 1e3 * statistics.median(ts),
            "p95_ms": 1e3 * ts[int(0.95 * (len(ts) - 1))],
            "max_pos_err": max((r["perr"] for r in oks), default=float("nan")),
            "max_rot_err": max((r["rerr"] for r in oks), default=float("nan")),
        }
        summary[kind] = s
        print(f"| {kind} | {100 * s['success_rate']:.1f}% ({len(oks)}/{len(rows)}) | {s['median_ms']:.1f} | "
              f"{s['p95_ms']:.1f} | {s['max_pos_err']:.2e} | {s['max_rot_err']:.2e} |")
    if args.json:
        json.dump({"label": args.label, "args": vars(args), "summary": summary}, open(args.json, "w"), indent=1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
