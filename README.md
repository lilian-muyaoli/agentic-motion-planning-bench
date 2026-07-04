# Franka Collision-Free Motion Planning

A benchmark task: given a 7-DOF Franka Panda arm and a cluttered box scene, produce
collision-free joint-space paths for 12 detour-requiring start/goal pairs, within
a wall-clock budget.

The setup is deliberately built to maximize the model's capability, not to
trip it up. The agent runs in a full code-execution sandbox: it can
write, run, and iterate on arbitrary Python (with `numpy`/`scipy`) until it is
satisfied. And the **entire world model is handed to it** — forward-kinematics
link geometry, the exact capsule-vs-box collision checker, joint limits, every
parameter (`link_radius`, `max_step`, `edge_res`), and the identical
`path_ok` success check the verifier runs. Nothing is hidden; the agent can even
validate its own paths against the real grader before submitting. So any failure
is not from missing information or a hobbled environment — it is a genuine
generate-and-run gap. We then verify the produced paths against that same
baked-in collision model.

<p>
  <img src="figures/franka.jpeg" height="260" alt="Franka Emika Panda 7-DOF arm">
  <img src="figures/anim_plan_03.gif" height="260" alt="planned collision-free detour">
</p>

*Left: the 7-DOF Franka Emika Panda arm this task plans for. Right: one instance's
planned collision-free detour — the whole arm sweeps from the start configuration,
around the obstacles, to the goal.*

![scene + detour](figures/viz_plan_03.png)

*The scene (grey: a tall divider wall plus two staggered baffles) and one
instance's solution: start (blue) and goal (red) arm configurations, with the
green end-effector trace showing the long detour required to route the whole arm
around the obstacles. More views in `figures/`.*

## 1. Task design rationale

**Capability targeted.** Writing a correct and efficient whole-arm motion
planner and running it to completion under a compute budget. Each instance is
constructed so the straight C-space line from start to goal collides — a real
detour is required — and the whole 8-segment arm (not just the end-effector) must
clear every obstacle. Both endpoints are full 7-DOF joint configurations, not
end-effector poses, so the path must begin and end exactly on the given
configurations — there is no inverse-kinematics or null-space freedom to exploit
at either end, which also makes the endpoint check exact and unambiguous.

**Why it is hard for models.** The task has a clean generate-vs-verify
asymmetry: verifying a path is one linear replay through the collision model;
producing 12 valid paths requires implementing FK link geometry, a
capsule-vs-box collision checker, and a sampling-based planner (RRT-Connect or
equivalent), then running it fast enough to finish all 12 within the budget. The
gap that emerges is correctness + efficiency + robustness under a budget, not
toy formatting.

**What a pass/fail carries.** A pass means the model wrote a correct, efficient,
robust planner. A fail is interpretable: it is a timeout (planner correct but too
slow to finish all 12 in budget) or a crash (planner gives up / errors). Both are
meaningful degradations, not artifacts.

**Human-expert feasibility — and a two-stage cost gap.** A competent human does
not hand-author 7-DOF joint trajectories. Instead they control the whole
arm directly — either by *kinesthetic teaching* (the arm is gravity-compensated
and you physically guide it by hand) or by *7-DOF leader-follower teleoperation*
(a kinematically-matched leader arm; the ALOHA / GELLO setups built precisely for
cheap, fast manipulation-demo collection). Controlling all 7 joints, the operator
watches the obstacles and guides the arm from the start configuration, around
them, to the exact goal configuration in seconds, reliably. This is the
standard, low-barrier way demonstration data is collected for manipulation
learning — so "reliable for a human" is routine, not hypothetical.

The key asymmetry is cost, not information: the human and the model work from the
same scene and the same start/goal configurations, but the human produces the
detour by embodied intuition — essentially for free, with no expensive
reasoning or computation. The model has no such intuition, so it must buy the
same result with explicit, costly search: design a planner, write it, and run it
to completion in budget. This task measures exactly that gap — cheap intuitive
solving versus expensive computed solving from identical information.

(The shipped `oracle_paths.json` is an algorithmic feasibility proof —
multi-restart RRT-Connect computed offline, not a recorded human trajectory. It
establishes that a valid path exists; the human-feasibility point above is the
separate, independently-true claim that a person can produce one easily.)

The frontier models pay a cost the human skips entirely, in two stages:

1. **Generation** — they must design, write, and debug a correct planner from
   scratch. This alone took GPT ~3 minutes per attempt (`gen ≈ 180–200 s`). The
   human writes no algorithm at all.
2. **Execution** — the written planner must then solve all 12 instances within
   the compute budget, where the slower planners time out.

So the human is "immediate, no code"; the model is "spend minutes building a
planner, then hope it runs in budget" — and it fails at one stage or the other.

## 2. Model results (pass@2, OpenRouter), 75 s execution budget

Per attempt we log generation time (`gen`, writing the planner) and execution
time (`exec`, running it; the 75 s budget applies here). Full data + each model's
generated script: `model_results/`.

| model | attempt 0 | attempt 1 | pass@2 |
|-------|-----------|-----------|--------|
| GPT-5.5 (`openai/gpt-5.5`) | 12/12 (gen 203s, exec 59s) | 12/12 (gen 179s, exec 50s) | pass |
| Opus-4.8 (`anthropic/claude-opus-4.8`) | **timeout** (exec 75s) | **timeout** (exec 75s) | **FAIL** |
| Gemini-3.5-Flash (`google/gemini-3.5-flash`) | **5/12** (exec 74s) | **6/12** (exec 74s) | **FAIL** |

**2 of 3 frontier models fail pass@2** — and on both attempts (Opus times out
twice; Gemini's planner runs to ~74 s and still only solves 5–6 of 12). The gap
is efficiency, not raw capability: it is not that the planning is impossible
in budget — GPT's planner solves all 12 in 50–59 s, well under 75 s, which proves
the budget is achievable and therefore fair. The models that fail do so because
their generated planner code is too slow.

**Honesty note on variance.** The per-attempt outcome is noisy: `temperature=0`
is not deterministic at the provider, so each call writes a different planner, and
the same model can pass one run and fail another (a looser budget lets more pass).
The robust signal is a high per-attempt failure rate under a fixed, achievable
budget. The 75 s budget is comfortably achievable — an efficient planner solves
all 12 in 50–59 s (GPT) — so failures are genuine efficiency gaps, not an
impossible bar; the separation is reproducible rather than a single lucky draw.
We report pass@2 as required.

**More data — pass@5 attempt distribution.** Running 5 independent attempts per
model (same 12 instances, same 75 s budget) shows how failure-prone the
per-attempt behaviour actually is — including for the model that passed the
headline pass@2:

| model | attempts passed | per-attempt result (solved/12, else timeout / crash) |
|-------|-----------------|--------------------------------------------------------|
| GPT-5.5 | **1 / 5** | 12/12, 2/12, timeout, crash, crash |
| Opus-4.8 | **2 / 5** | 6/12, timeout, 12/12, timeout, 12/12 |
| Gemini-3.5-Flash | **0 / 5** | timeout, 7/12, timeout, timeout, timeout |

Per-attempt failure rates are **80 % (GPT), 60 % (Opus), 100 % (Gemini)** — every
frontier model fails the majority of its attempts, and GPT (which passed pass@2)
lands only 1 of 5 here. The lenient pass@k metric is what lets the occasional
success slip through: with more attempts GPT and Opus eventually catch one, while
Gemini fails all five. So the durable signal is the **high per-attempt failure
rate**, not any single pass/fail — reporting pass@k alone understates the
difficulty. (Raw data: `repro/results_*.json`.)

## 3. QC methodology (verifier soundness)

- The verifier (`tests/verify_paths.py`) recomputes the whole-arm collision
  model from the agent's joint angles — it never trusts agent-supplied geometry.
- Per instance and for ALL instances it checks: endpoints exact (1e-6), step
  `<= max_step`, every segment collision-free at `edge_res`, joints within limits.
- **Discrimination checks (run, see appendix):** the offline oracle paths pass
  (`OVERALL: PASS`); a densified straight-line baseline (small steps, so it clears
  the step-size check) fails on collision for every instance; a raw 2-waypoint
  baseline fails on step size. The verifier and the world model the agent is given
  are the same code, so "collision-free" is unambiguous.
- Instances are fixed and deterministic (generated offline with a fixed seed); the
  baked `instances.json` is the single source of truth, and the oracle path for
  each is stored as an existence proof of feasibility.
- **Fully reproducible from this repo** (`repro/`): `generate_instances.py`
  regenerates the instances + oracle paths byte-for-byte (verified), and
  `run_eval.py` re-runs the OpenRouter pass@2 evaluation under the 75 s budget.
  See `repro/README.md`.

## 4. Training-signal value

Trains an agent to (a) translate a geometric spec into correct collision code,
(b) implement a complete sampling-based planner, and (c) budget its own
compute — vectorize collision checks, pick step sizes, and finish within a wall
clock. The crash/timeout failure modes target exactly the robustness and
efficiency behaviours weak agentic coding tends to miss.

## 5. Oracle trajectory

`solution/oracle_paths.json` — a complete, verified collision-free path for every
instance (computed offline with multi-restart RRT-Connect + shortcutting, no time
limit; it emulates the human-expert solve). `solution/solve.sh` emits it. It passes
the verifier (`OVERALL: PASS`).

## 6. Time estimate

End-to-end research + build: **~18 hours** (task design, oracle/verifier,
extensive difficulty investigation across multiple task families, model eval).

## What the AI-written planners reveal

Because the agents shipped runnable code, we can read how they tried to solve the
task — and the pattern is itself a finding (full scripts in `model_results/`).

**They all reached for the same algorithm.** All three models independently wrote
bidirectional sampling — RRT-Connect: two trees, nearest-neighbor extend,
connect, then random shortcutting. None reached for trajectory optimization, a
roadmap as the primary method, or anything exotic. The algorithm is squarely
in-distribution; the models clearly know the right tool.

**With every coordinate transparent, they still searched blindly.** Each
obstacle's exact position and size is handed over in `instances.json`, yet none
of the models used that geometry to reason where the free corridor is. They all
default to generic randomized search and rediscover the free space by
trial-and-error sampling. The only one that meaningfully exploited the given
structure was GPT — it precomputed a grid of collision-free "hub" configurations
and biased its samples toward them and toward the start–goal line, turning the
transparent geometry into a cheaper search. Opus and Gemini sampled
(near-)uniformly at random over the joint ranges — blind to the obstacle data
they were given — which is exactly the search that runs out of budget. So with
full transparency, the differentiator was whether a model used the structure to
make its search cheap, not whether it knew the algorithm.

**The gap is implementation efficiency under a budget, not algorithm knowledge.**
What separated pass from fail was ordinary engineering quality on the hot path:

- **GPT (pass).** Stored each tree in a pre-allocated numpy array and found the
  nearest node with a vectorized `np.einsum` over all nodes at once; precomputed
  a bank of collision-free "hub" configurations to bias sampling; layered
  fallbacks (hub path → RRT-Connect with a shrinking step schedule →
  cKDTree+Dijkstra PRM → last-resort RRT); and budgeted wall-clock per instance
  against a global deadline. Result: all 12 in 50–59 s.
- **Opus (timeout).** Textbook RRT-Connect, but nearest-neighbor is a Python list
  comprehension (`[norm(n-q) for n in T]`) — O(n) in pure Python per extension,
  so it degrades as the tree grows; one attempt has no wall-clock guard at all.
  It simply never finishes 12 instances inside 75 s.
- **Gemini (5–6/12).** Vectorized the distance query but grew the node array with
  `np.vstack` (an O(n) copy on every insertion) and gave each instance only ~6 s.
  It solves the easy instances; on the hard ones RRT fails to connect in its
  self-allotted time and it emits a 2-waypoint `[start, goal]` fallback, which the
  verifier rejects on step size. Its failures are "gave up," not "wrong idea."

Two distinct, interpretable compute-budgeting failures — never-bounded vs
too-tightly-bounded — both downstream of one root cause: the generated code is
not fast enough to afford the search.

**They self-check, but it does not save them.** GPT and Opus both call the
provided `path_ok` on their own output before submitting (GPT even re-discretizes
on failure) — good use of the handed-over world model; Gemini imports `path_ok`
but never calls it. Either way, self-verification can only catch incorrectness,
not slowness — it cannot manufacture the compute the planner needs. That is why
the failure mode here is efficiency, not blindness to being wrong.

---

## Appendix — experiments that FAILED to stump the models (and why)

Before landing on the in-budget planning task, we built and ran several other
Franka tasks. Every one was solved by the frontier models. Documenting why is
the main "fair vs. just hard" lesson, and it justifies the final design.

| # | task we tried | what the models did | why it didn't work |
|---|---------------|---------------------|--------------------|
| 1 | Max-manipulability redundancy IK, **lib provided** | GPT/Opus pass, Gemini fails (1/3) | standard objective + standard null-space method = in-distribution |
| 2 | Same, **FK from spec** (implement kinematics yourself) | all 3 pass — easier than #1 | writing Panda FK from a DH table is a classic exercise; "harder for a human" ≠ "harder for an LLM" |
| 3 | Planning, **a few boards** (go-around) | RRT-Connect solves in seconds | sparse obstacles → an easy detour |
| 4 | Planning, **shell hugging a planted path** | RRT solves (~9 s) | open space outside the shell → planner routes around it |
| 5 | Planning, **dense space-filling** (only a thin tube free) | RRT solves (~9 s) | redundancy: many C-space configs keep the arm inside the workspace tube |
| 6 | Planning, **winding planted path** | RRT solves in <1 s (easier) | a winding path sweeps a huge volume → the free region grows, not shrinks |
| 7 | **Constrained EE-on-curve tracking** | not shippable | self-motion separates two postures by ≤0.085 m < the ~0.10 m needed to plant a separating obstacle |

**Two transferable lessons.**
1. *"Hard for a human" is not "hard for an LLM."* Tasks with a standard algorithm
   (FK, IK, null-space optimization, RRT-Connect) are in-distribution; adding
   human-style friction (implement it yourself, more instances) often makes them
   easier or only trivially harder.
2. *A redundant arm defeats geometric narrow passages.* Workspace obstacles cannot
   pin down a 7-DOF configuration space — the null space always provides another
   route — so "make the corridor narrow" never produces a genuine C-space bottleneck.

The shipped task therefore keeps its difficulty in a sound, fair place — the
correctness, efficiency, and robustness of a complete planner under a wall-clock
budget. A human solves the same problem in seconds by direct teleoperation; a
frontier model must reconstruct that competence from scratch as code, and today
often cannot do so reliably within budget. That asymmetry — effortless for a
human, costly and brittle for an autonomous agent — is exactly the capability gap
this task is built to measure.
