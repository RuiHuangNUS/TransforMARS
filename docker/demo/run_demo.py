"""Headless demo: the four released cases, checked against the bundled example and the paper.

A  main.py as released (3x2_2f) reproduces the files in output/
B  Fig. 3 of the paper: CM of the six drawn 3x2 configurations, number of moves
C  Fig. 5 of the paper, black dashed line: CM after each move of the heart case, moves, path length
D  all four cases end in the target configuration with every CM finite and positive

After the checks, the same plans with two other settings (the 0.53 m pitch of CM.py and the
reference CM of eq. 5b, see plan_case.py) are printed for comparison. They do not count for the result.
"""
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
CODE = ["CM.py", "algorithm.py", "config.py", "main.py", "primitive.py", "visualize.py"]
CASES = ["3x2_2f", "heart", "3x3_2f", "3x3_hollow_2f"]
TOL = 0.01  # relative, paper values
FIG3 = [5.4120, 2.4106, 1.3887, 2.7473, 1.3736, 2.7473]
FIG5 = [7.1739, 7.6923, 7.7046, 2.4450, 2.3625, 8.4150, 6.1608, 8.4364, 8.4364]
FIG5_PATH = 34
TOP = [[-1, 1], [0, 1], [1, 1]]
FIG3_CONFIGS = [
    {"cells": TOP + [[-1, 0], [0, 0], [1, 0]], "faulty": []},
    {"cells": TOP + [[-1, 0], [0, 0], [1, 0]], "faulty": [1, 5]},
    {"cells": TOP + [[-3, -1], [0, 0], [1, 0]], "faulty": [1, 5]},   # unit 4 detached
    {"cells": TOP + [[2, 0], [0, 0], [1, 0]], "faulty": [1, 5]},     # unit 4 on the other side
    {"cells": TOP + [[2, -2], [0, -2], [1, -2]], "faulty": [1, 5]},  # subassembly detached
    {"cells": TOP + [[1, 0], [-1, 0], [0, 0]], "faulty": [1, 5]},    # target
]


def run(cmd, log):
    with open(log, "w", encoding="utf-8") as handle:
        return subprocess.run([sys.executable, *map(str, cmd)], stdout=handle, stderr=subprocess.STDOUT, check=False).returncode


def run_main(case, work):
    """Run main.py in a copy; only the CASE line differs from the released file."""
    code = work / f"run_{case}"
    code.mkdir(parents=True)
    for name in CODE:
        shutil.copy(ROOT / name, code / name)
    text = (ROOT / "main.py").read_text(encoding="utf-8")
    line = 'CASE = "3x2_2f"'
    if line not in text:
        raise SystemExit("main.py: CASE line not found")
    (code / "main.py").write_text(text.replace(line, f'CASE = "{case}"'), encoding="utf-8")
    start = time.time()
    status = run([code / "main.py"], work / f"main_{case}.log")
    return code, status, time.time() - start


def moves_of(plan):
    """Index of the last frame of each move (one unit, or one subassembly, moving without a break)."""
    frames = plan["frames"]
    ends, last = [], None
    for i in range(1, len(frames)):
        who = tuple(k for k in frames[i] if frames[i][k] != frames[i - 1][k])
        if who == last:
            ends[-1] = i
        else:
            ends.append(i)
        last = who
    return ends


def close(ours, paper):
    return len(ours) == len(paper) and all(abs(a - b) <= TOL * abs(b) for a, b in zip(ours, paper))


def fmt(values):
    return " ".join(f"{v:.4f}" for v in values)


def read_cm(path):
    with open(path, newline="", encoding="utf-8") as handle:
        return [float(r["cm_value"]) for r in csv.DictReader(handle)]


def check_bundled(code):
    ref, new = ROOT / "output", code / "output"
    name = "cm_history_3x2_2f_OK.csv"
    a, b = read_cm(ref / name), read_cm(new / name)
    diff = max(abs(x - y) for x, y in zip(a, b)) if len(a) == len(b) else math.inf
    same = all((ref / n).read_text(encoding="utf-8").split() == (new / n).read_text(encoding="utf-8").split()
               for n in ("steps_with_cm_3x2_2f_OK.txt", "metrics.txt"))
    print(f"[A] bundled example: {len(b)} CM values, largest difference {diff:.2e}; steps and metrics identical: {same}")
    return diff <= 1e-6 and same


def check_goal(case, plan, status):
    frames, last = plan["frames"], plan["frames"][-1]
    target = sorted(map(tuple, plan["target"])) == sorted(map(tuple, last.values()))
    faults = all(last[k] == c for k, c in plan["centers"].items())
    collisions = sum(len({tuple(c) for c in f.values()}) != len(f) for f in frames)
    finite = all(math.isfinite(v) and v > 0 for v in plan["cm"])
    ok = status == 0 and target and faults and collisions == 0 and finite
    print(f"[D] {case}: exit {status}, target reached {target}, faulty units in place {faults}, "
          f"frames with a collision {collisions}, min CM {min(plan['cm']):.4f}, all CM > 0 {finite} -> {'ok' if ok else 'FAIL'}")
    return ok


def main():
    work = Path(os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="transformars_")) / "transformars"
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    checks = {}

    plans, codes, status = {}, {}, {}
    for case in CASES:
        codes[case], status[case], seconds = run_main(case, work)
        out = work / f"plan_{case}.json"
        if run([HERE / "plan_case.py", ROOT, case, out], work / f"plan_{case}.log") == 0:
            plans[case] = json.loads(out.read_text(encoding="utf-8"))
            print(f"[run] {case}: main.py exit {status[case]} in {seconds:.1f} s, {len(plans[case]['frames'])} frames, "
                  f"moves {len(moves_of(plans[case]))}, metrics {plans[case]['metrics']}")
        else:
            print(f"[run] {case}: planner failed, see {work}/plan_{case}.log")

    checks["A"] = status["3x2_2f"] == 0 and check_bundled(codes["3x2_2f"])

    src, out = work / "fig3.json", work / "fig3_cm.json"
    src.write_text(json.dumps(FIG3_CONFIGS), encoding="utf-8")
    if run([HERE / "cm_of.py", ROOT, src, out], work / "fig3.log") == 0 and "3x2_2f" in plans:
        ours = json.loads(out.read_text(encoding="utf-8"))
        n = len(moves_of(plans["3x2_2f"]))
        print(f"[B] Fig. 3 paper: {fmt(FIG3)}\n[B] Fig. 3 ours : {fmt(ours)}\n[B] moves {n} = {2 * n} disassembly and assembly steps (paper 4)")
        checks["B"] = close(ours, FIG3) and n == 2
    else:
        checks["B"] = False

    if "heart" in plans:
        plan = plans["heart"]
        ends = moves_of(plan)
        ours = [plan["cm"][i] for i in [0, *ends]]
        length = plan["metrics"]["cell_steps"]
        print(f"[C] Fig. 5 paper: {fmt(FIG5)}\n[C] Fig. 5 ours : {fmt(ours)}\n[C] moves {len(ends)} (paper 8), path length {length} (paper {FIG5_PATH})")
        checks["C"] = close(ours, FIG5) and len(ends) == 8 and length == FIG5_PATH
    else:
        checks["C"] = False

    checks["D"] = all([c in plans and check_goal(c, plans[c], status[c]) for c in CASES])

    for case in CASES:
        out = work / f"plan_{case}_paper_settings.json"
        if run([HERE / "plan_case.py", ROOT, case, out, "--paper-settings"], work / f"plan_{case}_paper_settings.log"):
            print(f"[info] {case}, paper settings: planner failed")
            continue
        plan = json.loads(out.read_text(encoding="utf-8"))
        ends = moves_of(plan)
        goal = sorted(map(tuple, plan["target"])) == sorted(map(tuple, plan["frames"][-1].values()))
        goal = goal and all(plan["frames"][-1][k] == c for k, c in plan["centers"].items())
        print(f"[info] {case}, pitch 0.53 m and reference CM of the target: goal reached {goal}, moves {len(ends)}, "
              f"path length {plan['metrics']['cell_steps']}, lowest CM {min(plan['cm']):.4f}\n"
              f"[info]   CM after each move: {fmt([plan['cm'][i] for i in [0, *ends]])}")
        if case == "heart":
            print(f"[info]   Fig. 5 paper      : {fmt(FIG5)}")

    print("[demo] " + ", ".join(f"{k} {'ok' if v else 'FAIL'}" for k, v in checks.items()))
    ok = all(checks.values())
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
