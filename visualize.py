from typing import Dict, List, Tuple, Set
import csv
import matplotlib.pyplot as plt
from primitive import Coord, METRICS
from matplotlib import animation
import os

def _print_metrics(outdir: str | None = None):
    print(f"[METRICS] cell_steps = {METRICS['cell_steps']}", flush=True)
    print(f"[METRICS] move_ops  = {METRICS['move_ops']}  (disassemble={METRICS['disassemble']}, assemble={METRICS['assemble']})", flush=True)
    try:
        path = "metrics.txt" if outdir is None else os.path.join(outdir, "metrics.txt")
        with open(path, "w", encoding="utf-8") as f:
            f.write(f"cell_steps={METRICS['cell_steps']}\n")
            f.write(f"move_ops={METRICS['move_ops']}\n")
            f.write(f"disassemble={METRICS['disassemble']}\n")
            f.write(f"assemble={METRICS['assemble']}\n")
    except Exception as e:
        print("Failed to write metrics.txt:", e, flush=True)

    METRICS.update(cell_steps=0, move_ops=0, assemble=0, disassemble=0)


def save_steps_with_cm(steps: List[Tuple[int, Coord]], cm_history: List[float], path: str):
    with open(path, "w", encoding="utf-8") as f:
        for i, (agent, cell) in enumerate(steps):
            cmv = cm_history[i+1] if i+1 < len(cm_history) else float('nan')
            f.write(f"{i:04d}: agent={agent} -> {cell}, CM={cmv:.4f}\n")

def save_cm_csv(cm_history: List[float], path: str = "cm_history.csv"):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["frame_index", "cm_value"])
        for i, v in enumerate(cm_history):
            writer.writerow([i, v])


def export_gif(frames, faulty, cm_history, path: str, fps: int = 1):

    fig, ax = plt.subplots(figsize=(5,5), dpi=100)

    def changed_agents(prev: Dict[int, Tuple[int,int]], cur: Dict[int, Tuple[int,int]]):
        return [a for a in cur if a in prev and prev[a] != cur[a]]

    # Use the original cm_history as the baseline
    display_cm = [cm_history[i] if i < len(cm_history) else float('nan')
                  for i in range(len(frames))]

    # Scan the entire process, identify consecutive runs of a single healthy agent, and apply "endpoint update, intermediate freeze"
    t = 1
    while t < len(frames):
        ch = changed_agents(frames[t-1], frames[t])
        if len(ch) == 1 and ch[0] not in faulty:  # A single healthy agent is moving → the start of a run
            mover = ch[0]
            S = t
            j = t
            while j + 1 < len(frames):
                ch_next = changed_agents(frames[j], frames[j+1])
                if len(ch_next) == 1 and ch_next[0] == mover and mover not in faulty:
                    j += 1
                else:
                    break
            E = j  # run ends (the frame where the agent is in position)

            # Endpoint update, intermediate freeze
            if S < len(cm_history): display_cm[S] = cm_history[S]   # The frame when the agent leaves its original position
            for k in range(S+1, E):                                 # All intermediate frames are frozen to the CM value of the frame when the agent leaves its original position
                display_cm[k] = display_cm[S]
            if E < len(cm_history): display_cm[E] = cm_history[E]   # The frame where the agent is in position

            t = E + 1
        else:
            t += 1

    # Normal plotting (only the title uses display_cm)
    def draw(i):
        ax.clear()
        p = frames[i]
        xs = [c[0] for c in p.values()]
        ys = [c[1] for c in p.values()]
        for idx, (x, y) in p.items():
            color = 'red' if idx in faulty else 'green'
            ax.scatter([x], [y], s=60, c=color)
            ax.text(x+0.08, y+0.08, f"{idx}", fontsize=8, color=color)
        ax.set_xlim(min(xs)-2, max(xs)+2); ax.set_ylim(min(ys)-2, max(ys)+2)
        ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(f"Step {i} | CM(ACAI) = {display_cm[i]:.6f}", fontsize=9)

    ani = animation.FuncAnimation(fig, draw, frames=len(frames), interval=160, repeat=False)
    ani.save(path, writer="pillow", fps=fps)


