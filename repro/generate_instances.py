"""
Deterministically regenerate the task's instances and oracle paths.

Reproduces, byte-for-byte (fixed seed 7), the shipped:
  ../environment/instances.json     PUBLIC: scene boxes, params, start/goal per id
  ../solution/oracle_paths.json     PROOF : an RRT-Connect oracle path per id
and mirrors copies into ../tests/ (the verifier's baked-in source of truth).

An instance is kept only if the straight C-space line start->goal COLLIDES (a
detour is required) and RRT-Connect finds a valid path (feasible).

    python3 repro/generate_instances.py
"""
import os
import sys
import json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TASK = os.path.dirname(HERE)
sys.path.insert(0, HERE)  # for scene.py (which adds ../environment for lib)
from scene import (boxes_from_raw, SCENE_BOXES_RAW, MAX_STEP, EDGE_RES,
                   LINK_RADIUS, collision_free, edge_free, rrt_connect,
                   shortcut, path_ok, link_points, LOWER, UPPER)

BOXES = boxes_from_raw()
N_INSTANCES = 12


def ee_y(q):
    return link_points(q)[-1][1]


def sample_side(rng, right, n=4000):
    for _ in range(n):
        q = rng.uniform(LOWER, UPPER)
        if (ee_y(q) > 0.30 if right else ee_y(q) < -0.30) and collision_free(q, BOXES):
            return q
    return None


def densify(path, max_step):
    out = [path[0]]
    for i in range(len(path) - 1):
        seg = path[i + 1] - path[i]
        n = int(np.ceil(np.linalg.norm(seg) / max_step))
        for k in range(1, n + 1):
            out.append(path[i] + seg * k / n)
    return out


def main():
    rng = np.random.default_rng(7)
    instances, oracle = {}, {}
    found, tried = 0, 0
    while found < N_INSTANCES and tried < 600:
        tried += 1
        qA, qB = sample_side(rng, True), sample_side(rng, False)
        if qA is None or qB is None or edge_free(qA, qB, BOXES):
            continue  # straight line must collide -> a real detour
        path = rrt_connect(qA, qB, BOXES, max_iter=25000, step=0.2,
                           seed=int(rng.integers(1e6)))
        if path is None:
            continue
        path = densify(shortcut(path, BOXES, iters=400), MAX_STEP * 0.9)
        ok, _ = path_ok(path, qA, qB, BOXES, max_step=MAX_STEP)
        if not ok:
            continue
        tid = f"plan_{found:02d}"
        instances[tid] = {"start": qA.tolist(), "goal": qB.tolist()}
        oracle[tid] = [p.tolist() for p in path]
        found += 1
        print(f"{tid}: oracle waypoints={len(path)}")

    payload = {
        "scene_boxes": SCENE_BOXES_RAW,
        "link_radius": LINK_RADIUS,
        "max_step": MAX_STEP,
        "edge_res": EDGE_RES,
        "instances": instances,
    }
    # write to every location the task uses (env = agent, tests = verifier, solution = oracle)
    for path_ in [os.path.join(TASK, "environment", "instances.json"),
                  os.path.join(TASK, "tests", "instances.json")]:
        json.dump(payload, open(path_, "w"), indent=2)
    for path_ in [os.path.join(TASK, "solution", "oracle_paths.json"),
                  os.path.join(TASK, "tests", "oracle_paths.json")]:
        json.dump(oracle, open(path_, "w"), indent=2)
    print(f"\nwrote {found} instances to environment/ + tests/, oracle to solution/ + tests/")


if __name__ == "__main__":
    main()
