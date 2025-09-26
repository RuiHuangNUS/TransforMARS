import numpy as np
import config
from pathlib import Path

CASE = "3x2_2f"
cfg = config.SCENARIOS[CASE]
config.INIT = cfg["INIT"]
config.FAULTY = cfg["FAULTY"]
config.TARGET_GEOMETRY = cfg["TARGET_GEOMETRY"]
config.TARGET_FAULT_CENTERS = cfg["TARGET_FAULT_CENTERS"]

ROOT = Path(__file__).resolve().parent         # The directory where the current file is located
OUTDIR = ROOT / "output"                       # The output subdirectory in the project
OUTDIR.mkdir(parents=True, exist_ok=True)
def P(name: str) -> str:
    return str(OUTDIR / name)

from algorithm import plan_all
from visualize import export_gif, save_cm_csv, save_steps_with_cm, _print_metrics

INIT = config.INIT
FAULTY = config.FAULTY
TARGET_GEOMETRY = config.TARGET_GEOMETRY
TARGET_FAULT_CENTERS = config.TARGET_FAULT_CENTERS

steps, frames, cm_history = plan_all(INIT, FAULTY, TARGET_FAULT_CENTERS, TARGET_GEOMETRY)
vals = [v for v in cm_history if isinstance(v, (int, float)) and np.isfinite(v)]
min_cm = min(vals) if vals else float("nan")
ok = (min_cm >= 0)
suffix = f"_{CASE}_{'OK' if ok else 'FAULT'}"

save_steps_with_cm(steps, cm_history, path=P(f"steps_with_cm{suffix}.txt"))
save_cm_csv(cm_history,  path=P(f"cm_history{suffix}.csv"))
export_gif(frames, config.FAULTY, cm_history, path=P(f"out_with_cm{suffix}.gif"))



print(f"Exported ({'OK' if ok else 'FAULT'}): min CM={min_cm:.6g}")
if not ok:
    print("fault")
print("Done: out_with_cm.gif, steps_with_cm.txt, cm_history.csv")
_print_metrics(outdir=str(OUTDIR))
