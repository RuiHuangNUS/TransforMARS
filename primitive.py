# -*- coding: utf-8 -*-
# General primitives: grid/path/triad/CM/one-step move/obstacle clearing
from typing import Dict, Tuple, List, Set, Iterable, Optional
import heapq
import numpy as np
from config import INIT, FAULTY, TARGET_GEOMETRY, TARGET_FAULT_CENTERS

Coord = Tuple[int, int]

# ===== 全局常量与度量 =====
FOUR_DIR: List[Tuple[int, int]] = [(1,0), (-1,0), (0,1), (0,-1)]
K1: float = 1
K2: float = -1
CM_TARGET = 3

CM_TOL: float = 1e-9
CM_ZERO_TOL: float = 1e-3

METRICS = {"cell_steps": 0, "move_ops": 0, "assemble": 0, "disassemble": 0}

try:
    from CM import main as cm_main
except Exception:
    cm_main = None

def _cm_key_from_pos(pos: Dict[int, Coord]):
    ids = tuple(sorted(pos.keys()))
    xs = tuple(pos[i][0] for i in ids)
    ys = tuple(pos[i][1] for i in ids)
    return (ids, xs, ys)

def _compute_cm_cached(key: Tuple[Tuple[int, ...],
                                  Tuple[float, ...],
                                  Tuple[float, ...]]) -> List[float]:
    if cm_main is None:
        return []

    ids, xs, ys = key
    n = len(ids)

    # 故障索引
    faulty_idx = {i for i, uid in enumerate(ids) if uid in FAULTY}

    remaining_idx: Set[int] = set(range(n))
    blocks_idx: List[Set[int]] = []

    # DFS 找 4-连通块
    def dfs(seed: int) -> Set[int]:
        stack = [seed]
        block = set()
        while stack:
            cur = stack.pop()
            if cur not in remaining_idx or cur in block:
                continue
            block.add(cur)
            cx, cy = xs[cur], ys[cur]
            for dx, dy in FOUR_DIR:
                nb = (cx + dx, cy + dy)
                for j in remaining_idx - block:
                    if (xs[j], ys[j]) == nb:
                        stack.append(j)
                        break
        return block

    while True:
        faulty_left = remaining_idx & faulty_idx
        if not faulty_left:
            break
        seed = next(iter(faulty_left))
        blk = dfs(seed)
        blocks_idx.append(blk)
        remaining_idx -= blk

    # 逐块计算 CM
    cms: List[float] = []
    for blk in blocks_idx:
        blk_ids = tuple(ids[i] for i in blk)
        blk_xs  = tuple(xs[i]  for i in blk)
        blk_ys  = tuple(ys[i]  for i in blk)
        blk_err = [0 if ids[i] in FAULTY else 1 for i in blk]
        try:
            cms.append(float(cm_main(np.array(blk_err, dtype=int),
                                     np.array(blk_xs,  dtype=float),
                                     np.array(blk_ys,  dtype=float))))
        except Exception:
            cms.append(float('nan'))
    return min(cms) if cms else float('nan')

def compute_cm(pos: Dict[int, Coord]) -> float:
    return _compute_cm_cached(_cm_key_from_pos(pos))

def occupied(pos: Dict[int, Coord]) -> Set[Coord]:
    return set(pos.values())

def is_free(pos: Dict[int, Coord], cell: Coord) -> bool:
    return cell not in occupied(pos)

def manhattan(a: Coord, b: Coord) -> int:
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

def is_horizontal_consecutive(cells: Set[Coord]) -> bool:
    if not cells:
        return False
    ys = {y for _, y in cells}
    xs = sorted([x for x, _ in cells])
    return len(ys) == 1 and len(xs) == len(cells) and all(xs[i]+1 == xs[i+1] for i in range(len(xs)-1))

def pick_row_triad_for_goals(pos: Dict[int, Coord], candidates: Set[int], goals: Set[Coord]):
    # 1) 扫描当前所有候选在同一行的横向三连格
    y_to_agents: Dict[int, List[int]] = {}
    for a in candidates:
        y_to_agents.setdefault(pos[a][1], []).append(a)
    for y, agents in y_to_agents.items():
        # 以坐标排序寻找三连
        agents_sorted = sorted(agents, key=lambda i: pos[i][0])
        xs = [pos[i][0] for i in agents_sorted]
        for i in range(len(agents_sorted)-2):
            trio = agents_sorted[i:i+3]
            xs3 = xs[i:i+3]
            if xs3[0]+1 == xs3[1] and xs3[1]+1 == xs3[2]:
                cur_cells = {(xs3[0], y), (xs3[1], y), (xs3[2], y)}
                # 2) 在 goals 里找同一行的横向连续三连格作为目标
                row_goals = sorted([g for g in goals if g[1] == y], key=lambda c: c[0])
                # 按滑动窗口找 3 连
                for j in range(len(row_goals)-2):
                    gx = [row_goals[j+k][0] for k in range(3)]
                    if gx[0]+1 == gx[1] and gx[1]+1 == gx[2]:
                        tgt = {(gx[0], y), (gx[1], y), (gx[2], y)}
                        # 取目标三连的中心（中间格）作 triad 的 goal_center
                        goal_center = (gx[1], y)
                        return trio, cur_cells, tgt, goal_center
    return None, None, None, None

def _score_cm_after_move(pos: Dict[int, Coord], agent: int, target: Coord) -> float:
    trial = dict(pos); trial[agent] = target
    cm = compute_cm(trial)
    if cm != cm:
        return float("-inf")
    return float(cm)
def choose_agent_weighted(pos: Dict[int, Coord], candidates: Iterable[int], target: Coord,
                          k1: float = K1, k2: float = K2, c: float = CM_TARGET) -> Optional[int]:
    """
    Weighted chooser:
      - If hypothetical CM >= cm_threshold, prefer SHORTEST valid path length L.
      - Else, minimize: k1 * (cm - c)^2 + k2 * L
    Tie-breakers (in order): higher CM, shorter L, smaller agent id.
    Returns None if no candidate has a valid path.
    """
    best = None  # (primary_metric, -cm, L, agent)
    for a in candidates:
        cm_val = _score_cm_after_move(pos, a, target)
        blocked = occupied(pos) - {pos[a]}
        path = astar_path_single(pos, pos[a], target, blocked)
        if not path:
            continue
        L = len(path)

        primary = k1 * abs(cm_val - c)**2  + k2 * L
        if cm_val < -CM_ZERO_TOL:
            continue
        if primary >= 0:
            key = ( primary,-cm_val, L, a)
        else:
            key = (L, primary, -cm_val, a)

        if best is None or key < best[0]:
            best = (key, a)
        print(primary)
    return best[1] if best else None


def astar_path_single(pos: Dict[int, Coord], start: Coord, goal: Coord,
                      blocked: Set[Coord], max_expansions: int = 6000) -> List[Coord]:
    if start == goal or goal in blocked:
        return []
    moves = [(1,0),(-1,0),(0,1),(0,-1)]
    g = {start: 0}
    f = {start: manhattan(start, goal)}
    prev: Dict[Coord, Coord] = {}
    pq = [(f[start], start)]
    expansions = 0
    while pq:
        _, u = heapq.heappop(pq)
        expansions += 1
        if expansions > max_expansions:
            return []
        if u == goal:
            path = []
            cur = u
            while cur != start:
                path.append(cur)
                cur = prev[cur]
            path.reverse()
            return path
        for dx,dy in moves:
            v = (u[0]+dx, u[1]+dy)
            if v in blocked:
                continue
            ng = g[u] + 1
            if v not in g or ng < g[v]:
                g[v] = ng
                f[v] = ng + manhattan(v, goal)
                prev[v] = u
                heapq.heappush(pq, (f[v], v))
    return []

def triad_neighbors(cells: Set[Coord]) -> List[Set[Coord]]:
    return [{(x+dx,y+dy) for (x,y) in cells} for dx,dy in [(1,0),(-1,0),(0,1),(0,-1)]]

def center_of_triad(cells: Iterable[Coord]) -> Coord:
    xs = sorted([c[0] for c in cells])
    ys = sorted([c[1] for c in cells])
    return (xs[1], ys[1])

def astar_path_triad(pos: Dict[int, Coord], triad_cells: Set[Coord], center_goal: Coord,
                     max_expansions: int = 8000) -> List[Set[Coord]]:
    occ = occupied(pos) - triad_cells
    start = frozenset(triad_cells)
    g = {start: 0}
    f = {start: manhattan(center_of_triad(start), center_goal)}
    prev: Dict[frozenset, frozenset] = {}
    import heapq as _hq
    pq = [(f[start], start)]
    expansions = 0
    while pq:
        _, u = _hq.heappop(pq)
        expansions += 1
        if expansions > max_expansions:
            return []
        if center_of_triad(u) == center_goal:
            path_sets: List[Set[Coord]] = []
            cur = u
            while cur != start:
                path_sets.append(set(cur))
                cur = prev[cur]
            path_sets.reverse()
            return path_sets
        for nxt in triad_neighbors(set(u)):
            if any(cell in occ for cell in nxt):
                continue
            ng = g[u] + 1
            c = center_of_triad(nxt)
            fn = ng + manhattan(c, center_goal)
            v = frozenset(nxt)
            if v not in g or ng < g[v]:
                g[v] = ng
                prev[v] = u
                _hq.heappush(pq, (fn, v))
    return []

# ===== 基元动作：一步移动 + 记录 =====
def move_one(pos: Dict[int, Coord], agent: int, to: Coord,
             steps: List[Tuple[int, Coord]], frames: List[Dict[int, Coord]],
             cm_history: List[float]):
    assert is_free(pos, to), f"Cell {to} occupied"
    new_pos = dict(pos)
    new_pos[agent] = to
    steps.append((agent, to))
    frames.append(dict(new_pos))
    # 记录 CM
    cm_history.append(compute_cm(new_pos))
    METRICS['cell_steps'] += 1
    return new_pos

def vacate_cell_safe(pos, cell, reserved, faulty_set, steps, frames, cm_history,forbidden_cells: Set[Coord] = frozenset()):
    if cell not in occupied(pos):
        return pos, True

    # 允许的 CM 容差（只在清障/摆门动作使用）
    CM_TOL_SWING = max(globals().get("CM_TOL", 0.0), 1e-3)


    CM_MIN = globals().get("CM_MIN", None)
    compute_cm = globals().get("compute_cm", None)

    def cm_ok(p):
        if compute_cm is None or CM_MIN is None:
            return True
        try:
            return compute_cm(p, faulty_set) >= (CM_MIN - CM_TOL_SWING)
        except Exception:
            return True

    # 找到阻挡者
    blocker = None
    for a, c in pos.items():
        if c == cell:
            blocker = a
            break
    if blocker is None:
        return pos, True

    # 故障机本体 & 强保留核心：绝不挪
    if blocker in reserved:
        return pos, False

    # 判断是否是某个故障机的“唯一支撑”
    def is_unique_support(p, agent):
        # agent 是否是某个故障机 f 的左右仅有支撑
        ax, ay = p[agent]
        for f in faulty_set:
            fx, fy = p[f]
            if ay != fy:  # 只看同一行左右支撑
                continue
            left = (fx - 1, fy)
            right = (fx + 1, fy)
            has_left = any((i != f and p[i] == left) for i in p)
            has_right = any((i != f and p[i] == right) for i in p)
            if has_left + has_right == 1:
                # 唯一支撑是谁？
                only = left if has_left else right
                if p[agent] == only:
                    return True
        return False

    # 机翼若是唯一支撑时，尝试“补位→再让”
    if is_unique_support(pos, blocker):
        # 尝试先为对应故障机补上另一侧支撑，再把该机翼侧摆
        # 找到对应 f
        bx, by = pos[blocker]
        targets = []
        for f in faulty_set:
            fx, fy = pos[f]
            if fy != by:
                continue
            left, right = (fx - 1, fy), (fx + 1, fy)
            # 唯一支撑在 left 或 right
            if (bx, by) == left and right not in occupied(pos):
                targets.append((f, right))
            if (bx, by) == right and left not in occupied(pos):
                targets.append((f, left))
        # 挑一个最近健康机去补
        for f, tcell in targets:
            # 选不在 reserved 的健康机
            candidates = [i for i in pos if i not in faulty_set and i not in reserved and i != blocker]
            candidates.sort(key=lambda i: abs(pos[i][0]-tcell[0]) + abs(pos[i][1]-tcell[1]))
            for h in candidates:
                trial = dict(pos); trial[h] = tcell
                if not cm_ok(trial):
                    continue
                path = astar_path_single(pos, pos[h], tcell, occupied(pos) - {pos[h]})
                if not path:
                    continue
                for step in path:
                    pos = move_one(pos, h, step, steps, frames, cm_history)
                if cm_ok(pos):
                    # 已补位，再尝试把原唯一支撑侧摆一格
                    break
            # 补位成功就跳出尝试侧摆
            if any(pos[i] == tcell for i in pos):
                break

        # 再次判断是否仍然唯一支撑
        if is_unique_support(pos, blocker):
            return pos, False  # 仍是唯一支撑，放弃清障

    # 尝试把 blocker 侧摆到相邻的空格（优先水平/斜对角），形成“开门”
    bx, by = pos[blocker]
    # === 更聪明的版本：评估所有候选目标，选择总代价最小的 ===
    bx, by = pos[blocker]
    candidates = [
        (bx + 1, by), (bx - 1, by),
        (bx, by + 1), (bx, by - 1),
        (bx + 1, by + 1), (bx - 1, by + 1), (bx + 1, by - 1), (bx - 1, by - 1)
    ]

    best = None
    for nb in candidates:
        if nb in occupied(pos) or nb in forbidden_cells:
            continue
        trial = dict(pos);
        trial[blocker] = nb
        if not cm_ok(trial):
            continue
        path = astar_path_single(pos, pos[blocker], nb, occupied(pos) - {pos[blocker]})
        if not path:
            continue

        move_cost = len(path)  # 阻挡者走的步数
        total_cost = move_cost  # 这里可以扩展为 move_cost + 主agent剩余路径代价
        if best is None or total_cost < best[0]:
            best = (total_cost, nb, path)

    if best:
        _, nb, path = best
        p2 = pos
        for step in path:
            p2 = move_one(p2, blocker, step, steps, frames, cm_history)
        return p2, True

    return pos, False