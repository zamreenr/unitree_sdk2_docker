"""Plan the ADL round trip automatically from the simulation scene.

Run this on the computer with the simulation installed whenever the environment
(scene.xml / scene_adl.xml) or the checkpoints below change:
    python3 code/plan_route.py

It writes two files next to this script:
    adl_route.json  the planned path, read by adl_path.py (also on the real robot)
    adl_route.png   a top view of the room with the path, to check it by eye

How the path is found:
1. Every obstacle in the scene (walls, pillars, pool table, stairs, benches, ...)
   is drawn into a top-view map with 5 cm cells.
2. For every free cell the distance to the nearest obstacle is computed.
3. Cells closer than MIN_CLEARANCE to an obstacle are forbidden. Cells closer than
   PREFERRED_CLEARANCE are allowed but expensive, so the robot keeps to the middle
   of corridors and gaps wherever the room allows it.
4. The cheapest path is searched from checkpoint to checkpoint (A* search).
   The checkpoints only fix the order in which the room is visited (the loop in
   the floor plan). Each checkpoint is first moved to the middle of its corridor
   (the point with the most clearance within CHECKPOINT_SNAP), and the planner
   chooses the actual line between them.
5. The path is smoothed and thinned out to points every PATH_SPACING metres.
"""
import heapq
import json
import math
import os
import sys

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.join(HERE, "..", "unitree_mujoco", "simulate_python")
SCENE = os.path.join(SIM_DIR, "..", "unitree_robots", "go2", "scene.xml")

# ---------------------------------------------------------------------------
# Settings. Room coordinates in metres (same as the Inventor/USD model):
#   origin = middle of the door opening, x = into the room,
#   y = to the left when looking in through the door
# ---------------------------------------------------------------------------
START = (0.0, 0.0)          # where the robot stands at the start and where it returns to
START_HEADING = 0.0         # rad, 0 = looking into the room

# Checkpoints in visiting order, between START and START. They set the loop of the
# floor plan; move, add or remove them to get a different route.
CHECKPOINTS = [
    (3.6, 3.9),     # past the pool table, on its wide side
    (3.3, 11.0),    # along the long side of the stairs
    (4.6, 14.4),    # far end of the room, in front of the benches
    (7.5, 11.0),    # back along the other side of the stairs
    (6.7, 7.0),     # through the 1.2 m gap between stairs and seating block
    (5.4, 1.0),     # along the seating block towards the door
]

MIN_CLEARANCE = 0.45        # m, robot centre never closer than this to an obstacle
PREFERRED_CLEARANCE = 1.8   # m, closer than this is avoided: the path keeps to the middle of
                            # every passage narrower than 2 x this value
CLEARANCE_WEIGHT = 8.0      # how strongly the planner trades a longer path for more clearance
CHECKPOINT_SNAP = 0.7       # m, how far a checkpoint may be moved to the middle of its corridor
PATH_SPACING = 0.25         # m, distance between the points written to adl_route.json

CELL = 0.05                 # m, map resolution
OBSTACLE_HEIGHT = 0.03      # m, anything higher than this counts as an obstacle


def build_map():
    """Top view of the obstacles in room coordinates: True = obstacle."""
    sys.path.insert(0, SIM_DIR)
    import mujoco

    model = mujoco.MjModel.from_xml_path(SCENE)
    data = mujoco.MjData(model)
    data.qpos[:3] = [1000, 1000, 0]          # move the robot out of the way
    mujoco.mj_forward(model, data)
    offset = model.body("office").pos.copy()  # room origin in simulation coordinates
    floor = model.geom("floor").id

    groups = np.ones(6, np.uint8)
    groups[1] = 0                             # skip the visual-only meshes, use collision shapes
    xs = np.arange(-1.0, 10.5, CELL)
    ys = np.arange(-2.5, 18.5, CELL)
    obstacle = np.zeros((len(ys), len(xs)), bool)
    hit = np.zeros(1, np.int32)
    down = np.array([0.0, 0.0, -1.0])
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            start = np.array([x, y, 6.0]) + offset
            dist = mujoco.mj_ray(model, data, start, down, groups, 1, -1, hit)
            if dist >= 0 and hit[0] != floor and 6.0 - dist > OBSTACLE_HEIGHT:
                obstacle[j, i] = True
    return obstacle, xs, ys


def to_cell(point, xs, ys):
    return (int(round((point[1] - ys[0]) / CELL)), int(round((point[0] - xs[0]) / CELL)))


def to_room(cell, xs, ys):
    return (xs[0] + cell[1] * CELL, ys[0] + cell[0] * CELL)


def a_star(cost, start, goal):
    """Cheapest 8-connected path on the grid. cost = price per metre of each cell (inf = blocked)."""
    rows, cols = cost.shape
    steps = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1),
             (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    best = {start: 0.0}
    came_from = {}
    queue = [(0.0, start)]
    while queue:
        _, cell = heapq.heappop(queue)
        if cell == goal:
            path = [cell]
            while cell in came_from:
                cell = came_from[cell]
                path.append(cell)
            return path[::-1]
        for dr, dc, length in steps:
            nxt = (cell[0] + dr, cell[1] + dc)
            if not (0 <= nxt[0] < rows and 0 <= nxt[1] < cols) or not np.isfinite(cost[nxt]):
                continue
            new = best[cell] + length * CELL * 0.5 * (cost[cell] + cost[nxt])
            if new < best.get(nxt, math.inf):
                best[nxt] = new
                came_from[nxt] = cell
                guess = new + CELL * math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                heapq.heappush(queue, (guess, nxt))
    raise SystemExit("No path found: a checkpoint is blocked or a passage is narrower than "
                     f"2 x MIN_CLEARANCE = {2 * MIN_CLEARANCE:.2f} m.")


def smooth(points, clearance_at, iterations=150):
    """Pull the grid path into smooth curves, losing at most 3 cm of clearance anywhere."""
    p = np.array(points, float)
    floor = np.array([min(clearance_at(pt), PREFERRED_CLEARANCE) - 0.03 for pt in p])
    for _ in range(iterations):
        q = p.copy()
        q[1:-1] = 0.5 * p[1:-1] + 0.25 * (p[:-2] + p[2:])
        keep = np.array([clearance_at(pt) >= f for pt, f in zip(q, floor)])
        p[keep] = q[keep]
    return p


def snap_to_middle(point, clearance, xs, ys):
    """The point with the most clearance within CHECKPOINT_SNAP of `point`."""
    r0, c0 = to_cell(point, xs, ys)
    n = int(CHECKPOINT_SNAP / CELL)
    best, best_cell = -1.0, (r0, c0)
    for r in range(r0 - n, r0 + n + 1):
        for c in range(c0 - n, c0 + n + 1):
            if (r - r0) ** 2 + (c - c0) ** 2 <= n * n and clearance[r, c] > best:
                best, best_cell = clearance[r, c], (r, c)
    return to_room(best_cell, xs, ys)


def resample(points, spacing):
    """Points along the path every `spacing` metres, always including both ends."""
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    n = max(2, int(math.ceil(s[-1] / spacing)) + 1)
    targets = np.linspace(0, s[-1], n)
    return np.column_stack([np.interp(targets, s, points[:, 0]), np.interp(targets, s, points[:, 1])])


def draw(obstacle, clearance, xs, ys, route, stops, filename):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    extent = [xs[0] - CELL / 2, xs[-1] + CELL / 2, ys[0] - CELL / 2, ys[-1] + CELL / 2]
    fig, ax = plt.subplots(figsize=(6, 10))
    shade = np.where(obstacle, 0.25, np.where(clearance < MIN_CLEARANCE, 0.75, 1.0))
    ax.imshow(shade, origin="lower", extent=extent, cmap="gray", vmin=0, vmax=1)
    ax.plot(route[:, 0], route[:, 1], color="#0a8fc4", lw=2.5, label="planned path")
    ax.annotate("", xy=route[8], xytext=route[4], arrowprops=dict(arrowstyle="-|>", color="#0a8fc4", lw=2))
    for k, (x, y) in enumerate(stops):
        ax.plot(x, y, "o", color="#d1495b", ms=5)
        ax.text(x + 0.15, y + 0.15, str(k), color="#d1495b", fontsize=8)
    ax.plot(*START, "s", color="#2a9d3c", ms=9, label="start = finish")
    ax.set_xlabel("x [m] (into the room)")
    ax.set_ylabel("y [m] (along the room)")
    ax.set_title(f"Grey band: closer than {MIN_CLEARANCE} m to an obstacle")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(filename, dpi=110)


def main():
    print("Reading obstacles from", os.path.normpath(SCENE))
    obstacle, xs, ys = build_map()
    clearance = ndimage.distance_transform_edt(~obstacle) * CELL

    def clearance_at(point):
        r, c = to_cell(point, xs, ys)
        r = min(max(r, 0), clearance.shape[0] - 1)
        c = min(max(c, 0), clearance.shape[1] - 1)
        return clearance[r, c]

    # Price per metre: 1 in open space, rising steeply below PREFERRED_CLEARANCE.
    shortfall = np.clip((PREFERRED_CLEARANCE - clearance) / PREFERRED_CLEARANCE, 0, 1)
    cost = 1 + CLEARANCE_WEIGHT * shortfall ** 2
    cost[clearance < MIN_CLEARANCE] = np.inf

    stops = [START] + [snap_to_middle(p, clearance, xs, ys) for p in CHECKPOINTS] + [START]
    for k, point in enumerate(stops):
        if clearance_at(point) < MIN_CLEARANCE:
            raise SystemExit(f"Checkpoint {k} {point} is only {clearance_at(point):.2f} m from an obstacle "
                             f"(minimum {MIN_CLEARANCE} m). Move it.")

    cells = []
    for a, b in zip(stops, stops[1:]):
        part = a_star(cost, to_cell(a, xs, ys), to_cell(b, xs, ys))
        cells += part if not cells else part[1:]
    raw = np.array([to_room(c, xs, ys) for c in cells])
    route = resample(smooth(raw, clearance_at), PATH_SPACING)
    route[0], route[-1] = START, START

    gaps = np.array([clearance_at(p) for p in route])
    length = float(np.sum(np.linalg.norm(np.diff(route, axis=0), axis=1)))
    out = {
        "start": list(START),
        "start_heading": START_HEADING,
        "min_clearance": MIN_CLEARANCE,
        "path": [[round(float(x), 3), round(float(y), 3)] for x, y in route],
    }
    with open(os.path.join(HERE, "adl_route.json"), "w") as f:
        json.dump(out, f, indent=1)
    draw(obstacle, clearance, xs, ys, route, stops, os.path.join(HERE, "adl_route.png"))

    print(f"Path: {length:.1f} m, {len(route)} points")
    print(f"Distance robot centre to nearest obstacle: smallest {gaps.min():.2f} m, "
          f"average {gaps.mean():.2f} m")
    narrow = gaps < PREFERRED_CLEARANCE
    if narrow.any():
        print(f"{narrow.mean() * 100:.0f} % of the path is closer than {PREFERRED_CLEARANCE} m "
              "to an obstacle (narrow passages such as the door and the 1.2 m gap)")
    print("Wrote code/adl_route.json and code/adl_route.png")


if __name__ == "__main__":
    main()
