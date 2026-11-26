#!/usr/bin/env python3
"""Scripted reproduction of the MoveIt Setup Assistant self-collision matrix. NOT the Setup Assistant GUI.

Method (same categories as the Setup Assistant): sample random joint states, ask a running move_group
(/check_state_validity, SRDF WITHOUT <disable_collisions>) which link pairs collide, then disable
  Adjacent : parent/child links in the kinematic chain
  Default  : colliding in the zero (default) state
  Always   : colliding in >= 95% of the samples
  Never    : never colliding in any sample
Pairs that collide in some samples stay enabled ("Sometimes").

Usage (with a move_group running):  compute_collision_matrix.py --samples 10000 [--write-srdf path]
"""
import argparse
import itertools
import random
import re
import sys

import rclpy
from moveit_msgs.srv import GetStateValidity

JOINTS = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]
ARM_LINKS = [f"link{i}" for i in range(7)]
# PLACEHOLDER gripper (rb3_gripper, default tool): palm is on link6 through the massless tcp frame; fingers hang on the palm.
GRIPPER_LINKS = ["gripper_base", "gripper_left_finger", "gripper_right_finger"]
FINGER_JOINTS = ["gripper_left_finger_joint", "gripper_right_finger_joint"]  # right mimics left
FINGER_MAX = 0.035
# Other PLACEHOLDER tools (rigid, no joints): links and parent/child pairs. link6 -> first link goes through the
# massless tcp frame, so it counts as Adjacent.
TOOLS = {
    "two_finger": (
        GRIPPER_LINKS,
        [("link6", "gripper_base"), ("gripper_base", "gripper_left_finger"), ("gripper_base", "gripper_right_finger")],
        FINGER_JOINTS,
    ),
    "vacuum": (
        ["vacuum_base", "vacuum_stem", "vacuum_cup"],
        [("link6", "vacuum_base"), ("vacuum_base", "vacuum_stem"), ("vacuum_stem", "vacuum_cup")],
        [],
    ),
    "marker": (
        ["marker_base", "marker_body"],
        [("link6", "marker_base"), ("marker_base", "marker_body")],
        [],
    ),
}
LINKS = ARM_LINKS + GRIPPER_LINKS
ADJACENT = {frozenset((ARM_LINKS[i], ARM_LINKS[i + 1])) for i in range(6)} | {
    frozenset(p) for p in TOOLS["two_finger"][1]
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", type=int, default=10000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--limit", type=float, default=3.14, help="symmetric joint range used for sampling (rad)")
    ap.add_argument("--write-srdf", default="", help="replace <disable_collisions> in this SRDF")
    ap.add_argument("--tool", default="two_finger", choices=sorted(TOOLS), help="PLACEHOLDER tool on the flange")
    args = ap.parse_args()
    global LINKS, ADJACENT, FINGER_JOINTS
    tool_links, tool_adjacent, FINGER_JOINTS = TOOLS[args.tool]
    LINKS = ARM_LINKS + tool_links
    ADJACENT = {frozenset((ARM_LINKS[i], ARM_LINKS[i + 1])) for i in range(6)} | {frozenset(p) for p in tool_adjacent}

    rclpy.init()
    node = rclpy.create_node("collision_matrix")
    cli = node.create_client(GetStateValidity, "/check_state_validity")
    if not cli.wait_for_service(timeout_sec=30.0):
        sys.exit("/check_state_validity not available (is move_group running?)")

    def colliding(q, finger=0.0):
        req = GetStateValidity.Request()
        req.robot_state.joint_state.name = JOINTS + FINGER_JOINTS
        req.robot_state.joint_state.position = [float(x) for x in q] + [finger] * len(FINGER_JOINTS)
        req.group_name = ""
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
        res = fut.result()
        pairs = set()
        for c in res.contacts:
            a, b = c.contact_body_1, c.contact_body_2
            if a in LINKS and b in LINKS:
                pairs.add(frozenset((a, b)))
        return pairs

    default_pairs = colliding([0.0] * 6)
    rng = random.Random(args.seed)
    count = {frozenset(p): 0 for p in itertools.combinations(LINKS, 2)}
    for i in range(args.samples):
        q = [rng.uniform(-args.limit, args.limit) for _ in JOINTS]
        for p in colliding(q, rng.uniform(0.0, FINGER_MAX)):
            count[p] += 1
        if (i + 1) % 1000 == 0:
            print(f"  {i + 1}/{args.samples} samples", file=sys.stderr)

    rows = []
    sometimes = []
    for p in sorted(count, key=lambda s: sorted(s)):
        a, b = sorted(p)
        n = count[p]
        if p in ADJACENT:
            reason = "Adjacent"
        elif p in default_pairs:
            reason = "Default"
        elif n >= 0.95 * args.samples:
            reason = "Always"
        elif n == 0:
            reason = "Never"
        else:
            sometimes.append((a, b, n))
            continue
        rows.append((a, b, reason, n))

    print(f"samples={args.samples} seed={args.seed} range=+-{args.limit} rad")
    print(f"colliding at zero pose: {sorted(tuple(sorted(p)) for p in default_pairs)}")
    print("pair, reason, colliding samples")
    for a, b, r, n in rows:
        print(f"  {a}-{b}: {r} ({n})")
    print("kept enabled (sometimes colliding):")
    for a, b, n in sometimes:
        print(f"  {a}-{b}: {n}/{args.samples} ({100 * n / args.samples:.1f}%)")

    if args.write_srdf:
        text = open(args.write_srdf).read()
        text = re.sub(r"\s*<disable_collisions[^>]*/>", "", text)
        block = "".join(
            f'    <disable_collisions link1="{a}" link2="{b}" reason="{r}"/>\n' for a, b, r, _ in rows
        )
        text = text.replace("</robot>", block + "</robot>")
        open(args.write_srdf, "w").write(text)
        print(f"wrote {len(rows)} <disable_collisions> to {args.write_srdf}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
