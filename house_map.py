"""Tiny house map, A* planner and a go-to-room navigator.

Grid legend:  '#' wall, '.' doorway, letters = rooms (free floor).
Each cell is CELL_M metres wide. x grows to the right, y grows DOWN.
"""
import heapq
import math

import numpy as np

CELL_M = 0.5
HOUSE = [
    "########################",
    "#LLLLLLLL#KKKKKKK#BBBBB#",
    "#LLLLLLLL#KKKKKKK#BBBBB#",
    "#LLLLLLLL#KKKKKKK#BBBBB#",
    "#LLLLLLLL.KKKKKKK.BBBBB#",
    "#LLLLLLLL#KKKKKKK#BBBBB#",
    "####.#######.######.####",
    "#HHHHHHHHHHHHHHHHHHHHHH#",
    "#HHHHHHHHHHHHHHHHHHHHHH#",
    "#HHHHHHHHHHHHHHHHHHHHHD#",
    "########################",
]
ROOM_LETTERS = {"living": "L", "kitchen": "K", "bedroom": "B", "hall": "H", "dock": "D"}

FREE = np.array([[ch != "#" for ch in row] for row in HOUSE])


def cell_of(x, y):
    return int(y / CELL_M), int(x / CELL_M)


def center_of(cell):
    return (cell[1] + 0.5) * CELL_M, (cell[0] + 0.5) * CELL_M


def room_cell(room):
    """Free cell of the room that is closest to the room's centroid."""
    letter = ROOM_LETTERS[room]
    cells = [(r, c) for r, row in enumerate(HOUSE) for c, ch in enumerate(row) if ch == letter]
    mr = sum(r for r, _ in cells) / len(cells)
    mc = sum(c for _, c in cells) / len(cells)
    return min(cells, key=lambda p: (p[0] - mr) ** 2 + (p[1] - mc) ** 2)


def astar(start, goal, free=FREE):
    h = lambda a: abs(a[0] - goal[0]) + abs(a[1] - goal[1])
    heap = [(h(start), 0, start, None)]
    came, best = {}, {start: 0}
    while heap:
        _, g, cur, parent = heapq.heappop(heap)
        if cur in came:
            continue
        came[cur] = parent
        if cur == goal:
            break
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (cur[0] + dr, cur[1] + dc)
            if (0 <= n[0] < free.shape[0] and 0 <= n[1] < free.shape[1]
                    and free[n] and g + 1 < best.get(n, 1e9)):
                best[n] = g + 1
                heapq.heappush(heap, (g + 1 + h(n), g + 1, n, cur))
    if goal not in came:
        return None
    path, cur = [], goal
    while cur is not None:
        path.append(cur)
        cur = came[cur]
    return path[::-1]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Navigator:
    """Shared autonomy: the user picks the GOAL, this class produces commands.

    It needs the robot pose (x, y, theta). A simulator provides it for free;
    a real robot needs a localisation source (LiDAR SLAM, ROS2 Nav2, ...).
    """

    def __init__(self, turn_tol_deg=20, reach_m=0.12):
        self.waypoints = []
        self.turn_tol = math.radians(turn_tol_deg)
        self.reach = reach_m

    def plan(self, xy, room):
        path = astar(cell_of(*xy), room_cell(room))
        self.waypoints = [center_of(c) for c in path] if path else []
        return bool(path)

    def command(self, pose):
        """Return a Cmd name ('FORWARD'/'LEFT'/'RIGHT') or None when arrived."""
        x, y, th = pose
        while self.waypoints and math.hypot(self.waypoints[0][0] - x, self.waypoints[0][1] - y) < self.reach:
            self.waypoints.pop(0)
        if not self.waypoints:
            return None
        wx, wy = self.waypoints[0]
        err = wrap(math.atan2(wy - y, wx - x) - th)
        if abs(err) > self.turn_tol:
            return "RIGHT" if err > 0 else "LEFT"   # y points down => +angle = clockwise
        return "FORWARD"
