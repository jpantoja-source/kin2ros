#!/usr/bin/env python3
"""Offline check of the experiment goals for a car-like platform.

No ROS 2 needed. For every goal of goals.yaml it searches a path of turning
radius R_min from the start to the goal and back, in the generated room, with
the generated footprint and the motion model of the generated planner:
forward and reverse arcs (Reeds-Shepp, the default) or forward only (Dubins,
`reversing: false` in the configuration, or --forward-only here).

For forward-only plans it also reports which legs start in a dead end (no
forward path exists) and whether the dead-end back-up of the generated
behavior tree opens one.

It is a coarse Hybrid-A* with an exact footprint-against-box test. It tells
whether a leg is geometrically possible; it does not reproduce Nav2.

    python3 experiments/goal_feasibility.py configs/ackermann.yaml [--forward-only]
"""
import argparse
import heapq
import math
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from kin2ros_generator.config_loader import load_config                 # noqa: E402
from kin2ros_generator import nav2_generator as nav2                    # noqa: E402
from kin2ros_generator.world_generator import WorldSpec                 # noqa: E402

D_THETA = math.radians(10.0)      # heading change of one arc primitive
CELL = 0.08                       # [m] position resolution of the closed set


def perimeter(footprint, padding, spacing=0.04):
    """Points along the footprint polygon, pushed outwards by `padding`."""
    cx = sum(x for x, _ in footprint) / len(footprint)
    cy = sum(y for _, y in footprint) / len(footprint)
    grown = []
    for x, y in footprint:
        d = math.hypot(x - cx, y - cy)
        grown.append((x + padding * (x - cx) / d, y + padding * (y - cy) / d))
    pts = []
    for a, b in zip(grown, grown[1:] + grown[:1]):
        n = max(1, int(math.dist(a, b) / spacing))
        pts += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return pts


class Room:
    def __init__(self, spec, points):
        self.hx, self.hy = spec.room_x / 2.0, spec.room_y / 2.0
        self.boxes = [(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2)
                      for cx, cy, sx, sy in spec.obstacles]
        self.points = points

    def free(self, x, y, th):
        c, s = math.cos(th), math.sin(th)
        for px, py in self.points:
            wx, wy = x + px * c - py * s, y + px * s + py * c
            if abs(wx) > self.hx or abs(wy) > self.hy:
                return False
            for x0, x1, y0, y1 in self.boxes:
                if x0 <= wx <= x1 and y0 <= wy <= y1:
                    return False
        return True


REVERSE_COST = 2.0                # the reverse_penalty of the generated planner


def find_path(room, radius, start, goal, reversing, max_expansions=400000):
    """(length [m], reversed length [m]) of a path, or None with the reason."""
    if not room.free(*start):
        return None, "start in collision"
    step = radius * D_THETA
    bins = int(round(2 * math.pi / D_THETA))

    def key(x, y, th):
        return round(x / CELL), round(y / CELL), int(round((th % (2 * math.pi)) / D_THETA)) % bins

    queue = [(math.dist(start[:2], goal[:2]), 0.0, 0.0, 0.0, start)]
    closed = set()
    while queue and len(closed) < max_expansions:
        _, cost, length, back, (x, y, th) = heapq.heappop(queue)
        k = key(x, y, th)
        if k in closed:
            continue
        closed.add(k)
        dth = abs((th - goal[2] + math.pi) % (2 * math.pi) - math.pi)
        if math.hypot(x - goal[0], y - goal[1]) < 0.12 and dth < 0.18:
            return (length, back), "ok"
        for gear in ((1, -1) if reversing else (1,)):
            for turn in (0, 1, -1):
                nx, ny, nth, ok = x, y, th, True
                for _ in range(2):                  # collision test at half steps
                    if turn == 0:
                        nx += gear * step / 2 * math.cos(nth)
                        ny += gear * step / 2 * math.sin(nth)
                    else:
                        a = gear * turn * D_THETA / 2
                        nx += turn * radius * (math.sin(nth + a) - math.sin(nth))
                        ny -= turn * radius * (math.cos(nth + a) - math.cos(nth))
                        nth += a
                    if not room.free(nx, ny, nth):
                        ok = False
                        break
                if ok:
                    ncost = cost + step * (1.0 if gear > 0 else REVERSE_COST)
                    heapq.heappush(queue, (
                        ncost + math.hypot(goal[0] - nx, goal[1] - ny), ncost,
                        length + step, back + (step if gear < 0 else 0.0), (nx, ny, nth)))
    return None, ("no path" if not queue else "search limit reached")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config")
    ap.add_argument("--goals", default=os.path.join(ROOT, "experiments", "goals.yaml"))
    ap.add_argument("--padding", type=float, default=0.05, help="clearance kept around the footprint [m]")
    ap.add_argument("--forward-only", action="store_true", help="check forward-only (Dubins) plans")
    args = ap.parse_args()

    cfg = load_config(args.config)
    if args.forward_only:
        cfg.reversing = False
    if tuple(cfg.mobility()) != (1, 1):
        sys.exit(f"{cfg.name} is not a car-like platform; it can turn in place.")
    reversing = nav2.plans_reversing(cfg)
    backup = nav2.dead_end_backup_distance(cfg)
    radius = nav2.min_turning_radius(cfg)
    room = Room(WorldSpec(), perimeter(nav2._footprint(cfg), args.padding))
    data = yaml.safe_load(open(args.goals))
    start = (data["start"]["x"], data["start"]["y"], data["start"]["yaw"])

    print(f"{cfg.name}: R_min = {radius:.3f} m, padding = {args.padding:.2f} m, "
          + ("forward and reverse arcs" if reversing else
             f"forward only, dead-end back-up = {backup:.2f} m"))

    def fmt(r):
        if r[0] is None:
            return r[1]
        length, back = r[0]
        return f"{length:5.2f} m" + (f" ({back:.2f} m in reverse)" if back > 0 else "")

    failed = False
    for g in data["goals"]:
        pose = (g["x"], g["y"], g["yaw"])
        go = find_path(room, radius, start, pose, reversing)
        back = find_path(room, radius, pose, start, reversing)
        line = f"{g['id']:>3}  to goal: {fmt(go):<32} return: {fmt(back)}"
        failed |= go[0] is None
        if back[0] is None and not reversing:
            n = int(backup / 0.05)
            clear = all(room.free(pose[0] - d * math.cos(pose[2]), pose[1] - d * math.sin(pose[2]), pose[2])
                        for d in [i * 0.05 for i in range(n + 1)] + [backup])
            behind = (pose[0] - backup * math.cos(pose[2]), pose[1] - backup * math.sin(pose[2]), pose[2])
            again = find_path(room, radius, behind, start, False) if clear else (None, "blocked behind")
            line += f"  -> dead end; after backing up: {fmt(again)}"
            failed |= again[0] is None
        else:
            failed |= back[0] is None
        print(line)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
