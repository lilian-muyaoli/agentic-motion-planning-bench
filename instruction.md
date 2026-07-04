# Collision-free motion planning for the 7-DOF Franka Panda

You control a 7-DOF Franka Emika Panda arm in a workspace containing axis-aligned
box obstacles. For each planning instance you are given a `start` and a `goal`
joint configuration (both already collision-free). Find a collision-free
joint-space **path** (a list of waypoints) connecting them.

## World model (provided)

`/app/world.py` is importable (`from world import ...`) and defines the exact
collision model used to grade you:

- `link_points(q)` — the 9 world-frame points along the arm (base + 8 joint/EE
  centers); consecutive points are the 8 arm link segments.
- `Box`, `boxes_from_raw(raw)` — axis-aligned box obstacles.
- `collision_free(q, boxes)` — True iff every arm segment clears every box by
  `>= link_radius` and the joints are within limits.
- `edge_free(q1, q2, boxes)` — collision-checks the straight C-space segment at
  resolution `edge_res`.
- `path_ok(path, start, goal, boxes)` — the EXACT success check applied to your
  answer.

`numpy` and `scipy` are available.

## Input

`/app/instances.json`:

```json
{
  "scene_boxes": [[cx,cy,cz,hx,hy,hz], ...],
  "link_radius": 0.07,
  "max_step": 0.4,
  "edge_res": 0.03,
  "instances": { "plan_00": {"start": [...7...], "goal": [...7...]}, ... }
}
```

## Output

Write `/output/paths.json` mapping each instance id to a path — a list of
waypoints, each a length-7 joint vector:

```json
{ "plan_00": [[q0..q6], [q0..q6], ...], "plan_01": [...], ... }
```

## Success criteria (per instance — ALL must pass)

For every instance, your path must satisfy:

1. **Endpoints:** first waypoint equals `start`, last equals `goal` (within 1e-6).
2. **Step size:** consecutive waypoints differ by L2 distance `<= max_step`.
3. **Collision-free:** every straight segment between consecutive waypoints is
   collision-free (checked at `edge_res`) and all joints are within limits.

The straight line from start to goal COLLIDES for every instance — you must route
the whole arm around the obstacles. The task passes only if **all** instances
pass. You must produce `/output/paths.json` within the task's time budget.
