"""
Narrow-passage motion-planning prototype for the 7-DOF Franka Panda.

Capability tested: find a collision-free joint-space PATH from a start config to
a goal config through a cluttered scene whose only opening is a narrow window.
Verifying a path is trivial (replay + collision check); FINDING one requires a
non-greedy maneuver (move away from the goal, thread the window) -- the classic
narrow-passage problem that defeats greedy/straight-line strategies.

This prototype is for difficulty self-checking ONLY (no API): it confirms that a
straight-line connect COLLIDES while RRT-Connect SUCCEEDS, i.e. the scene is a
genuine generate>>verify asymmetry.
"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(__file__)), "environment"))
from lib.calculateFK import FK

LOWER = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
UPPER = np.array([ 2.8973,  1.7628,  2.8973, -0.0698,  2.8973,  3.7525,  2.8973])

LINK_RADIUS = 0.07   # arm thickness (m), capsule radius around each link segment
MAX_STEP = 0.4       # max L2 joint-space distance between consecutive waypoints
EDGE_RES = 0.03      # collision-check resolution along a C-space edge (radians)
_fk = FK()

# Canonical obstacle scene (cluttered): a tall/wide vertical divider in the y=0
# plane, plus side baffles that force a long, narrow winding detour rather than
# a simple swing-around. Serialized as [cx, cy, cz, hx, hy, hz].
SCENE_BOXES_RAW = [
    [0.46, 0.00, 0.55, 0.34, 0.035, 0.50],   # main divider:  x[.12,.80] z[.05,1.05]
    [0.30, 0.33, 0.62, 0.22, 0.035, 0.40],   # baffle on +y side, offset, forces weave
    [0.30, -0.33, 0.30, 0.22, 0.035, 0.30],  # baffle on -y side, low, staggered
]


# ----------------------------- geometry --------------------------------------
def link_points(q):
    """9 world points along the arm: base + 8 FK joint/EE centers."""
    jp, _ = _fk.forward(q)
    return np.vstack([[0, 0, 0], jp])  # (9,3)


def _seg_point_dist(a, b, p):
    """Distance from point p to segment ab."""
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / (np.dot(ab, ab) + 1e-12), 0.0, 1.0)
    return np.linalg.norm(a + t * ab - p)


def boxes_from_raw(raw=None):
    """Build Box list from serialized [cx,cy,cz,hx,hy,hz] rows."""
    raw = SCENE_BOXES_RAW if raw is None else raw
    return [Box(r[:3], r[3:]) for r in raw]


class Box:
    """Axis-aligned box obstacle, given by center and half-extents."""
    def __init__(self, center, half):
        self.c = np.asarray(center, float)
        self.h = np.asarray(half, float)

    def point_dist(self, p):
        return np.linalg.norm(np.maximum(np.abs(p - self.c) - self.h, 0.0))

    def seg_dist(self, a, b, n=12):
        ts = np.linspace(0, 1, n)
        return min(self.point_dist(a + t * (b - a)) for t in ts)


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


def edge_free(q1, q2, boxes, res=0.03):
    """Collision-check the straight C-space segment q1->q2 at fine resolution."""
    d = np.linalg.norm(q2 - q1)
    n = max(2, int(np.ceil(d / res)))
    for t in np.linspace(0, 1, n):
        if not collision_free(q1 + t * (q2 - q1), boxes):
            return False
    return True


# ----------------------------- planner (oracle) -------------------------------
def rrt_connect(qA, qB, boxes, max_iter=4000, step=0.2, seed=0):
    """Bidirectional RRT-Connect. Returns a collision-free waypoint list or None."""
    rng = np.random.default_rng(seed)
    Ta, Tb = [qA.copy()], [qB.copy()]
    Pa, Pb = [-1], [-1]

    def nearest(tree, q):
        return int(np.argmin([np.linalg.norm(n - q) for n in tree]))

    def steer(frm, to):
        v = to - frm
        d = np.linalg.norm(v)
        return to.copy() if d <= step else frm + step * v / d

    def extend(tree, parents, q):
        i = nearest(tree, q)
        qn = steer(tree[i], q)
        if edge_free(tree[i], qn, boxes):
            tree.append(qn); parents.append(i)
            return ("reached" if np.linalg.norm(qn - q) < 1e-6 else "advanced", len(tree) - 1)
        return ("trapped", i)

    for _ in range(max_iter):
        qrand = rng.uniform(LOWER, UPPER)
        status, ia = extend(Ta, Pa, qrand)
        if status != "trapped":
            qnew = Ta[ia]
            while True:
                st, ib = extend(Tb, Pb, qnew)
                if st == "reached":
                    pa = _trace(Ta, Pa, ia)
                    pb = _trace(Tb, Pb, ib)
                    return pa + pb[::-1]
                if st == "trapped":
                    break
                qnew_next = Tb[ib]
                if np.linalg.norm(qnew_next - Ta[ia]) < 1e-9:
                    break
        Ta, Tb, Pa, Pb = Tb, Ta, Pb, Pa  # swap trees
    return None


def _trace(tree, parents, i):
    path = []
    while i != -1:
        path.append(tree[i]); i = parents[i]
    return path[::-1]


def shortcut(path, boxes, iters=200, seed=0):
    """Random shortcutting to clean up the RRT path."""
    rng = np.random.default_rng(seed)
    path = [p.copy() for p in path]
    for _ in range(iters):
        if len(path) <= 2:
            break
        i, j = sorted(rng.integers(0, len(path), 2))
        if j - i >= 2 and edge_free(path[i], path[j], boxes):
            path = path[:i + 1] + path[j:]
    return path


def path_ok(path, qA, qB, boxes, max_step=0.5):
    """Verifier logic: endpoints, step size, and collision-free along the path."""
    if np.linalg.norm(path[0] - qA) > 1e-6 or np.linalg.norm(path[-1] - qB) > 1e-6:
        return False, "endpoints"
    for i in range(len(path) - 1):
        if np.linalg.norm(path[i + 1] - path[i]) > max_step:
            return False, f"step too large at {i}"
        if not edge_free(path[i], path[i + 1], boxes):
            return False, f"collision on segment {i}"
    return True, "ok"
