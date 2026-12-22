"""Plan one case with the authors' planner and write every frame as JSON.

usage: plan_case.py <code dir> <case name | JSON file with a case> <output.json> [--paper-settings]

--paper-settings changes two values, in memory only:
  * unit pitch 0.53 m (w in CM.py) for the CM, instead of the 1 m of the integer grid
  * reference CM of the unit choice (eq. 5b) = CM of the target configuration, instead of CM_TARGET = 3
"""
import functools
import json
import sys
from pathlib import Path


def load_case(config, name):
    if name in config.SCENARIOS:
        return config.SCENARIOS[name]
    raw = json.loads(Path(name).read_text(encoding="utf-8"))
    return {
        "INIT": {int(k): tuple(v) for k, v in raw["INIT"].items()},
        "FAULTY": set(raw["FAULTY"]),
        "TARGET_GEOMETRY": {tuple(c) for c in raw["TARGET_GEOMETRY"]},
        "TARGET_FAULT_CENTERS": {int(k): tuple(v) for k, v in raw["TARGET_FAULT_CENTERS"].items()},
    }


def use_paper_settings(algorithm, primitive, case):
    import CM

    def scaled(error_id, x, y):
        return CM.main(error_id, x * CM.w, y * CM.w)

    primitive.cm_main = scaled
    centers = {cell: unit for unit, cell in case["TARGET_FAULT_CENTERS"].items()}
    target = {centers.get(cell, 1000 + i): cell for i, cell in enumerate(sorted(case["TARGET_GEOMETRY"]))}
    reference = primitive.compute_cm(target)
    algorithm.choose_agent_weighted = functools.partial(primitive.choose_agent_weighted, c=reference)


def main():
    code_dir, name, out = sys.argv[1:4]
    sys.path.insert(0, code_dir)
    import config

    case = load_case(config, name)
    # The modules copy these names when they are imported, so set them first (as main.py does).
    for key, value in case.items():
        setattr(config, key, value)
    import algorithm
    import primitive

    if "--paper-settings" in sys.argv[4:]:
        use_paper_settings(algorithm, primitive, case)
    _, frames, cms = algorithm.plan_all(case["INIT"], case["FAULTY"], case["TARGET_FAULT_CENTERS"], case["TARGET_GEOMETRY"])
    result = {
        "frames": [{str(k): list(v) for k, v in f.items()} for f in frames],
        "cm": [float(v) for v in cms],
        "metrics": dict(primitive.METRICS),
        "faulty": sorted(case["FAULTY"]),
        "target": sorted(list(c) for c in case["TARGET_GEOMETRY"]),
        "centers": {str(k): list(v) for k, v in case["TARGET_FAULT_CENTERS"].items()},
    }
    Path(out).write_text(json.dumps(result), encoding="utf-8")


if __name__ == "__main__":
    main()
