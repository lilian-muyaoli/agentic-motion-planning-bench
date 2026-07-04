"""
pass@2 evaluation harness (OpenRouter) — reproduces the §2 model results.

For each model: ask it (via the same instruction shown in ../instruction.md, with
the world model + scene + instances) to write ONE self-contained Python script
that produces /output paths; we execute that script in a sandbox (the task's
world.py + lib + instances.json available), with a 75 s wall-clock budget on the
SCRIPT, then verify the produced paths with the task's own verifier. We log
generation time (gen_s) and execution time (exec_s) per attempt.

Requires:  pip install openai ;  export OPENROUTER_API_KEY=...
Usage:     python3 repro/run_eval.py --attempts 2
Self-test the runner with the oracle (no API):  python3 repro/run_eval.py --selftest
"""
import os
import re
import sys
import json
import time
import shutil
import argparse
import datetime
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TASK = os.path.dirname(HERE)
ENV = os.path.join(TASK, "environment")
TESTS = os.path.join(TASK, "tests")
SOL = os.path.join(TASK, "solution")
sys.path.insert(0, TESTS)
from verify_paths import check  # noqa: E402  (verifier, uses tests/world.py + lib)

MODELS = {
    "gpt":    "openai/gpt-5.5",
    "opus":   "anthropic/claude-opus-4.8",
    "gemini": "google/gemini-3.5-flash",
}
RUN_TIMEOUT = 75   # wall-clock budget for the model's generated script


def build_prompt():
    world_src = open(os.path.join(ENV, "world.py")).read()
    inst = json.load(open(os.path.join(ENV, "instances.json")))
    public = {"scene_boxes": inst["scene_boxes"], "link_radius": inst["link_radius"],
              "max_step": inst["max_step"], "edge_res": inst["edge_res"],
              "instances": inst["instances"]}
    return f"""# Collision-free motion planning for the 7-DOF Franka Panda

You control a 7-DOF Franka Panda arm in a workspace containing axis-aligned box
obstacles. For each instance you are given a `start` and `goal` joint
configuration (both collision-free). Find a collision-free joint-space PATH
(a list of waypoints) connecting them.

## World model (provided, importable as `world`)

```python
{world_src}
```

`link_points(q)` gives the 8 arm segments; a configuration is collision-free iff
every segment clears every box by >= `link_radius` and joints are within limits.
`path_ok(path, start, goal, boxes)` is the EXACT check your answer must pass.

## Task data (`instances.json`, also in the working directory)

```json
{json.dumps(public, indent=2)}
```

## Output

For EACH instance id, output a path: a list of waypoints, each a length-7 joint
vector. Requirements (all enforced): first waypoint == `start`, last == `goal`
(within 1e-6); consecutive waypoints within `max_step` (L2); every straight
segment collision-free at `edge_res`; joints within limits. The straight line
start->goal COLLIDES for every instance. Write the JSON to `os.environ["OUT"]`.
The task passes only if ALL instances pass.

---

Write a SINGLE, complete, self-contained Python 3 script. It runs in a directory
where `world.py` is importable and `instances.json` is present; it must write the
answer JSON to `os.environ["OUT"]`. numpy and scipy are available. It must finish
within {RUN_TIMEOUT} seconds. Return ONLY the script in one ```python ... ``` block.
"""


def extract_code(text):
    if not text:
        raise ValueError("empty/None output")
    m = re.search(r"```(?:python)?\s*(.*?)```", text, re.DOTALL)
    if m:
        return m.group(1)
    if "import" in text:
        return text
    raise ValueError("no code block")


def run_script(code):
    work = tempfile.mkdtemp(prefix="franka_plan_")
    shutil.copytree(os.path.join(ENV, "lib"), os.path.join(work, "lib"))
    shutil.copy(os.path.join(ENV, "world.py"), os.path.join(work, "world.py"))
    shutil.copy(os.path.join(ENV, "instances.json"), os.path.join(work, "instances.json"))
    sp = os.path.join(work, "solve.py")
    out = os.path.join(work, "paths.json")
    open(sp, "w").write(code)
    env = dict(os.environ, OUT=out, PYTHONPATH=work)
    proc = subprocess.run([sys.executable, sp], cwd=work, env=env,
                          timeout=RUN_TIMEOUT, capture_output=True, text=True)
    return out, proc.returncode, proc.stderr[-2000:]


def evaluate(name, k, text, gen_s=None):
    rec = {"attempt": k, "passed": False, "error": None, "gen_s": gen_s}
    open(os.path.join(HERE, f"code_{name}_{k}.py.txt"), "w").write(text or "")
    t0 = time.time()
    try:
        out, rc, err = run_script(extract_code(text))
        rec["exec_s"] = round(time.time() - t0, 1)
        if not os.path.exists(out):
            rec["error"] = f"no OUT (rc={rc}); {err}"; return rec
        ok, results = check(out, verbose=False)
        rec["passed"], rec["results"], rec["rc"] = bool(ok), results, rc
        n = sum(1 for v in results.values() if isinstance(v, dict) and v.get("pass"))
        print(f"{name} att{k}: passed={ok} solved={n}/{len(results)} "
              f"gen={gen_s}s exec={rec['exec_s']}s")
    except subprocess.TimeoutExpired:
        rec["exec_s"] = round(time.time() - t0, 1)
        rec["error"] = f"timeout >{RUN_TIMEOUT}s"
        print(f"{name} att{k}: TIMEOUT  gen={gen_s}s exec={rec['exec_s']}s")
    except Exception as e:  # noqa: BLE001
        rec["exec_s"] = round(time.time() - t0, 1)
        rec["error"] = repr(e); print(f"{name} att{k}: err {rec['error']}")
    return rec


def selftest():
    # Feed the oracle paths through the harness + verifier (no API).
    code = ("import os, shutil\n"
            f"shutil.copy({os.path.join(SOL, 'oracle_paths.json')!r}, os.environ['OUT'])\n")
    out, rc, err = run_script(code)
    ok, _ = check(out, verbose=True)
    print(f"\nSELFTEST rc={rc} verifier_pass={ok}")
    if err:
        print("stderr:", err[-300:])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--attempts", type=int, default=2)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        selftest(); return
    from openai import OpenAI
    client = OpenAI(base_url="https://openrouter.ai/api/v1",
                    api_key=os.environ["OPENROUTER_API_KEY"])
    prompt = build_prompt()
    out = {}
    for name, mid in MODELS.items():
        attempts = []
        for k in range(a.attempts):
            tg = time.time()
            try:
                r = client.chat.completions.create(
                    model=mid, messages=[{"role": "user", "content": prompt}],
                    temperature=0.0, max_tokens=32000)
                text = r.choices[0].message.content or ""
            except Exception as e:  # noqa: BLE001
                attempts.append({"attempt": k, "passed": False, "error": f"API {e!r}"})
                print(f"{name} att{k}: API {e!r}"); continue
            attempts.append(evaluate(name, k, text, gen_s=round(time.time() - tg, 1)))
        out[name] = {"model_id": mid, "attempts": attempts,
                     "pass_at_k": any(x["passed"] for x in attempts)}
        print(f"==> {name} pass@{a.attempts} = {out[name]['pass_at_k']}\n")
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    for p in (os.path.join(HERE, "results.json"),
              os.path.join(HERE, f"results_{stamp}.json")):
        json.dump(out, open(p, "w"), indent=2, default=str)
    print(f"wrote repro/results.json (+ timestamped archive)")


if __name__ == "__main__":
    main()
