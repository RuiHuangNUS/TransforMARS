"""CM of given configurations with the authors' CM code.

usage: cm_of.py <code dir> <configs.json> <output.json>
configs.json: list of {"cells": [[x, y], ...], "faulty": [index, ...]}; without a faulty unit the
whole assembly is evaluated, otherwise primitive.compute_cm (minimum over the parts with a fault).
"""
import json
import sys
from pathlib import Path


def main():
    code_dir, src, out = sys.argv[1:4]
    sys.path.insert(0, code_dir)
    import numpy as np
    import primitive
    from CM import main as cm_main

    values = []
    for item in json.loads(Path(src).read_text(encoding="utf-8")):
        cells = [tuple(c) for c in item["cells"]]
        if item["faulty"]:
            primitive.FAULTY = set(item["faulty"])
            values.append(float(primitive.compute_cm(dict(enumerate(cells)))))
        else:
            xy = np.array(cells, dtype=float)
            values.append(float(cm_main(np.ones(len(cells), dtype=int), xy[:, 0], xy[:, 1])))
    Path(out).write_text(json.dumps(values), encoding="utf-8")


if __name__ == "__main__":
    main()
