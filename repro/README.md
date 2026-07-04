# Reproducibility

Everything needed to regenerate the task from scratch and re-run the model
evaluation — so the results in the top-level `README.md` can be reproduced from
this repository alone.

```
repro/
├── scene.py               # RRT-Connect planner + collision model + scene definition
│                          #   (the engine behind both the oracle and the generator)
├── generate_instances.py  # regenerates the 12 instances + oracle paths (deterministic)
└── run_eval.py            # OpenRouter pass@2 harness that produced §2's table
```

## Regenerate instances + oracle (no API, deterministic)

```bash
python3 repro/generate_instances.py
```

Fixed seed (7). It re-derives the 12 start/goal pairs and an RRT-Connect oracle
path for each, and overwrites `environment/instances.json`,
`solution/oracle_paths.json`, and the verifier's copies in `tests/`. The output is
**byte-for-byte identical** to what ships here (verified), so regenerating does
not change the task. An instance is kept only if the straight start→goal line
collides (a detour is required) and RRT-Connect finds a valid path.

## Re-run the model evaluation (needs an API key)

```bash
pip install openai
export OPENROUTER_API_KEY=...
python3 repro/run_eval.py --attempts 2
```

For each model it sends the same instruction + world model + instances, executes
the model's generated script in a sandbox under the **75 s budget**, verifies the
output with the task's own `tests/verify_paths.py`, and logs `gen_s` / `exec_s`
per attempt. Results are written to `repro/results.json` (+ a timestamped
archive), and each model's script to `repro/code_<model>_<k>.py.txt`.

Smoke-test the harness with the oracle (no API call):

```bash
python3 repro/run_eval.py --selftest      # -> SELFTEST verifier_pass=True
```

## Note on variance

Model outputs are not deterministic even at `temperature=0` (provider-side
floating-point / routing), so a re-run will not reproduce the exact per-attempt
numbers. The robust, reproducible claim is the **failure pattern under the 75 s
budget** (slower planners time out / give up); see the honesty note in §2.
