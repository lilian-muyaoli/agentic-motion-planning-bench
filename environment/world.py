"""
World model given to the agent for the planning task: forward kinematics link
geometry, the obstacle/collision model, joint limits, and the exact success
criteria (`path_ok`). NO planner is provided -- finding the path is the task.
"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "environment"))
from lib.calculateFK import FK

LOWER = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
UPPER = np.array([ 2.8973,  1.7628,  2.8973, -0.0698,  2.8973,  3.7525,  2.8973])
LINK_RADIUS = 0.07
MAX_STEP = 0.4
EDGE_RES = 0.03
_fk = FK()


def link_points(q):
    """9 world points along the arm: base [0,0,0] + 8 FK joint/EE centers."""
    jp, _ = _fk.forward(q)
    return np.vstack([[0, 0, 0], jp])


class Box:
    """Axis-aligned box obstacle (center, half-extents)."""
    def __init__(self, center, half):
        self.c = np.asarray(center, float)
        self.h = np.asarray(half, float)

    def point_dist(self, p):
        return np.linalg.norm(np.maximum(np.abs(p - self.c) - self.h, 0.0))

    def seg_dist(self, a, b, n=12):
        return min(self.point_dist(a + t * (b - a)) for t in np.linspace(0, 1, n))


def boxes_from_raw(raw):
    return [Box(r[:3], r[3:]) for r in raw]


def collision_free(q, boxes, radius=LINK_RADIUS):
    """True iff every arm link clears every box by >= radius, within limits."""
    if np.any(q < LOWER - 1e-9) or np.any(q > UPPER + 1e-9):
        return False
    P = link_points(q)
    for box in boxes:
        for i in range(len(P) - 1):
            if box.seg_dist(P[i], P[i + 1]) < radius:
                return False
    return True


def edge_free(q1, q2, boxes, res=EDGE_RES):
    """Collision-check the straight C-space segment q1->q2 at resolution `res`."""
    d = np.linalg.norm(q2 - q1)
    n = max(2, int(np.ceil(d / res)))
    for t in np.linspace(0, 1, n):
        if not collision_free(q1 + t * (q2 - q1), boxes):
            return False
    return True


def path_ok(path, qA, qB, boxes, max_step=MAX_STEP):
    """Success criteria: endpoints exact, step <= max_step, collision-free edges."""
    if np.linalg.norm(path[0] - qA) > 1e-6 or np.linalg.norm(path[-1] - qB) > 1e-6:
        return False, "endpoints"
    for i in range(len(path) - 1):
        if np.linalg.norm(path[i + 1] - path[i]) > max_step:
            return False, f"step too large at {i}"
        if not edge_free(path[i], path[i + 1], boxes):
            return False, f"collision on segment {i}"
    return True, "ok"
