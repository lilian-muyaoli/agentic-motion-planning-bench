"""
Verifier for the planning task. For each instance, the submitted path must:
  1. start exactly at `start` and end exactly at `goal` (within 1e-6),
  2. have consecutive-waypoint steps <= max_step (L2 in joint space),
  3. be collision-free at EDGE_RES resolution along every segment (arm links vs
     scene boxes) and within joint limits.
Pass iff ALL instances pass. Uses the same canonical collision model the agent
is given, so "collision-free" is unambiguous.
"""
import os
import sys
import json
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from world import boxes_from_raw, path_ok

HERE = os.path.dirname(os.path.abspath(__file__))


def check(solution_path, instances_path=None, verbose=True):
    inst = json.load(open(instances_path or os.path.join(HERE, "instances.json")))
    boxes = boxes_from_raw(inst["scene_boxes"])
    max_step = inst["max_step"]
    try:
        sol = json.load(open(solution_path))
    except FileNotFoundError:
        if verbose:
            print(f"FAIL: no solution at {solution_path}")
        return False, {}

    results, all_pass = {}, True
    for tid, io in inst["instances"].items():
        qA, qB = np.array(io["start"]), np.array(io["goal"])
        if tid not in sol:
            results[tid] = "missing"; all_pass = False
            if verbose: print(f"{tid}: FAIL (missing)")
            continue
        try:
            path = [np.asarray(w, float) for w in sol[tid]]
            assert all(w.shape == (7,) for w in path) and len(path) >= 2
        except Exception:
            results[tid] = "bad_format"; all_pass = False
            if verbose: print(f"{tid}: FAIL (bad path format)")
            continue
        ok, msg = path_ok(path, qA, qB, boxes, max_step=max_step)
        results[tid] = {"pass": bool(ok), "msg": msg, "waypoints": len(path)}
        all_pass = all_pass and ok
        if verbose:
            print(f"{tid}: {'PASS' if ok else 'FAIL'}  waypoints={len(path)}  ({msg})")
    if verbose:
        print(f"\nOVERALL: {'PASS' if all_pass else 'FAIL'}")
    return all_pass, results


if __name__ == "__main__":
    sol = os.environ.get("SOLUTION_PATH", os.path.join(HERE, "oracle_paths.json"))
    ok, _ = check(sol)
    sys.exit(0 if ok else 1)
