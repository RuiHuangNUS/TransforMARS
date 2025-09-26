from typing import Dict, Tuple, List, Set
from primitive import (
    Coord, occupied, is_free, manhattan, compute_cm,
    astar_path_single, triad_neighbors, center_of_triad, astar_path_triad,
    move_one, vacate_cell_safe, choose_agent_weighted,METRICS,pick_row_triad_for_goals
)
from config import INIT, FAULTY, TARGET_GEOMETRY, TARGET_FAULT_CENTERS

def reset_metrics():
    METRICS.update(cell_steps=0, move_ops=0, assemble=0, disassemble=0)

def faulty_has_support(pos: Dict[int, Coord], faulty_id: int) -> bool:
    fx, fy = pos[faulty_id]
    return ((fx-1,fy) in occupied(pos)) or ((fx+1,fy) in occupied(pos))


def ensure_faulty_supported(pos: Dict[int, Coord], faulty_id: int,
                            reserved: Set[int], steps, frames, cm_history) -> Dict[int, Coord]:
    fx, fy = pos[faulty_id]
    sides = [(fx-1, fy), (fx+1, fy)]
    occ = occupied(pos)

    if any(s in occ for s in sides):
        return pos

    targets = [t for t in sides if t not in occ]
    if not targets:
        return pos
    target = min(targets, key=lambda t: min(abs(pos[a][0]-t[0]) + abs(pos[a][1]-t[1])
                                            for a in pos if a != faulty_id and a not in reserved))

    forbidden_cells = set(sides)
    candidates = [a for a,c in pos.items() if a != faulty_id and a not in reserved and c not in forbidden_cells]
    if not candidates:
        return pos

    agent = choose_agent_weighted(pos, candidates, target)
    if agent is None:
        return pos

    blk = occupied(pos) - {pos[agent]}
    if target in blk:
        return pos
    path = astar_path_single(pos, pos[agent], target, blk)
    if not path:
        return pos

    # metrics: one move operation for this agent
    METRICS['move_ops'] += 1; METRICS['assemble'] += 1; METRICS['disassemble'] += 1

    for cell in path:
        pos = move_one(pos, agent, cell, steps, frames, cm_history)
    return pos
def locked_wings_now(pos: Dict[int, Tuple[int,int]], faulty_set: Set[int]) -> Set[int]:

    s = set()
    for f in faulty_set:
        fx, fy = pos[f]
        for a, c in pos.items():
            if a in faulty_set:
                continue
            if c == (fx-1, fy) or c == (fx+1, fy):
                s.add(a)
    return s

def pick_wings_for_fault(pos: Dict[int, Coord], faulty_id: int,ban: Set[int] = frozenset()) -> Tuple[int,int,Coord,Coord]:
    fx, fy = pos[faulty_id]
    Lt, Rt = (fx-1, fy), (fx+1, fy)

    # 找出当前就位在左右侧的占位者
    occL = next((i for i, p in pos.items() if p == Lt and i != faulty_id), None)
    occR = next((i for i, p in pos.items() if p == Rt and i != faulty_id), None)

    # 两边都有人 → 直接用现成的
    if occL is not None and occR is not None:
        return occL, occR, Lt, Rt

    healthy = [i for i in pos if i != faulty_id and i not in ban]

    def choose_for(target, banned: Set[int]):
        cands = [i for i in healthy if i not in banned and i not in ban]  # ★ 再次过滤
        cands.sort(key=lambda i: (abs(pos[i][1] - fy), abs(pos[i][0] - target[0]) + abs(pos[i][1] - target[1]), i))
        return cands[0] if cands else None

    if occL is not None:
        # 左侧已有 → 固定左侧，只为右侧招一个
        L = occL
        R = choose_for(Rt, banned={faulty_id, occL})
        if R is None:
            R = occL  # 极端退化：实在没人可用才允许挪
        return L, R, Lt, Rt

    if occR is not None:
        # 右侧已有 → 固定右侧，只为左侧招一个
        R = occR
        L = choose_for(Lt, banned={faulty_id, occR})
        if L is None:
            L = occR
        return L, R, Lt, Rt

    # 两侧都空 → 分别各自选最近，且不重复
    healthy.sort(key=lambda i: (abs(pos[i][1] - fy), abs(pos[i][0] - Lt[0]) + abs(pos[i][1] - Lt[1]), i))
    L = healthy[0]
    healthy2 = [i for i in healthy if i != L]
    healthy2.sort(key=lambda i: (abs(pos[i][1] - fy), abs(pos[i][0] - Rt[0]) + abs(pos[i][1] - Rt[1]), i))
    R = healthy2[0] if healthy2 else L
    return L, R, Lt, Rt



def ensure_triad_corridor(pos: Dict[int, Coord], trio: List[int], goal_center: Coord,
                          steps: List[Tuple[int, Coord]], frames: List[Dict[int, Coord]],
                          cm_history: List[float],
                          future_goals: Set[Coord],
                          reserved_triad_targets: Set[Coord]):

    fx, fy = pos[trio[1]]
    gx, gy = goal_center
    centers = []
    cx = fx
    while cx != gx:
        cx += 1 if gx > cx else -1
        centers.append((cx, fy))
    cy = fy
    while cy != gy:
        cy += 1 if gy > cy else -1
        centers.append((gx, cy))

    triad_members = set(trio)

    def clear_band(center_xy):
        ux, uy = center_xy
        band = {(ux - 1, uy), (ux, uy), (ux + 1, uy)}
        triad_core = set(trio)  # 当前三联体成员

        # ------- 1) 收集阻挡者，并按“就近可填目标距离”排序 -------
        occ_now = occupied(pos)
        # 过滤出可用的目标格（不能是走廊三格，不能是任一101最终三格）
        usable_goals = [
            g for g in list(future_goals)
            if g not in occ_now and g not in band and g not in reserved_triad_targets
        ]

        blockers = []
        for cell in band:
            if cell not in occ_now:
                continue
            owner = next((a for a, c in pos.items() if c == cell), None)
            if owner is None or owner in triad_core:
                continue
            # 该阻挡者到最近“可用目标格”的距离（若没有可用目标则置大）
            if usable_goals:
                dmin = min(manhattan(pos[owner], g) for g in usable_goals)
            else:
                dmin = 10 ** 9
            # 二级排序：同距时优先同一行的、再按 agent id
            same_row_bias = 0 if usable_goals and any(g[1] == uy for g in usable_goals) else 1
            blockers.append((dmin, same_row_bias, owner, cell))

        # 没有阻挡者则返回
        if not blockers:
            return

        blockers.sort(key=lambda t: (t[0], t[1], t[2]))  # 距离优先 → 同行优先 → id 小优先

        # ------- 2) 逐个按优先级清障（内部逻辑保持你原来的三步：派填 → 退让 → 螺旋外扩）-------
        for _, _, owner, cell in blockers:
            # 可能在清前面人时已被挪走
            if pos.get(owner, None) != cell:
                continue

            # （a）唯一支撑保护：若 owner 是该故障机的唯一左右支撑，先补另一侧再动
            fx0, fy0 = pos[trio[1]]
            occ_now = occupied(pos)
            if pos[owner] in {(fx0 - 1, fy0), (fx0 + 1, fy0)}:
                other_side = (fx0 - 1, fy0) if pos[owner] == (fx0 + 1, fy0) else (fx0 + 1, fy0)
                if other_side not in occ_now:
                    pos2 = ensure_faulty_supported(
                        pos, trio[1],
                        reserved={owner, *triad_core},
                        steps=steps, frames=frames, cm_history=cm_history
                    )
                    pos.clear();
                    pos.update(pos2)
                    # 若仍是唯一支撑，就先跳过该阻挡者，交由后续中心推进再处理
                    occ_now = occupied(pos)
                    if pos.get(owner, None) in {(fx0 - 1, fy0), (fx0 + 1, fy0)} and other_side not in occ_now:
                        continue  # 仍不可动

            # 每次都重新计算当前可用目标（避免被前面的人占用）
            occ_now = occupied(pos)
            usable_goals = [
                g for g in list(future_goals)
                if g not in occ_now and g not in band and g not in reserved_triad_targets
            ]
            # 优先：把阻挡者直接派去填充一个目标格（同一行优先，其次距离近）
            moved = False
            if usable_goals:
                usable_goals.sort(key=lambda g: (abs(g[1] - uy), manhattan(pos[owner], g)))
                for tgt in usable_goals:
                    blk = occupied(pos) - {pos[owner]}
                    path = astar_path_single(pos, pos[owner], tgt, blk)
                    if not path:
                        continue
                    p2 = pos
                    for step_cell in path:
                        p2 = move_one(p2, owner, step_cell, steps, frames, cm_history)
                    pos.clear();
                    pos.update(p2)
                    future_goals.discard(tgt)  # 目标被占用后从池中移除
                    moved = True
                    break
            if moved:
                continue

            # 退一步：就近疏散（仍避免占用任何 101 的最终三格）
            occ_now = occupied(pos)
            candidates = []
            for dx in [-2, -3, -4,-5, 2, 3, 4,5]:
                t = (ux + dx, uy)
                if t not in occ_now and t not in reserved_triad_targets:
                    candidates.append(t)
            for dy in [-1, 1, -2, 2, -3, 3,-4,4]:
                for dx in [-3,-2, -1, 1, 2,3]:
                    t = (ux + dx, uy + dy)
                    if t not in occ_now and t not in reserved_triad_targets:
                        candidates.append(t)

            for tgt in candidates:
                blk = occupied(pos) - {pos[owner]}
                if tgt in blk:
                    continue
                path = astar_path_single(pos, pos[owner], tgt, blk)
                if not path:
                    continue
                p2 = pos
                for step_cell in path:
                    p2 = move_one(p2, owner, step_cell, steps, frames, cm_history)
                pos.clear();
                pos.update(p2)
                moved = True
                break
            if moved:
                continue

            # 最后：螺旋外扩寻找可落位点（同样避开 101 最终三格）
            radius = 6
            found = False
            for r in range(2, radius + 1):
                ring = []
                for dx in range(-r, r + 1):
                    ring.append((ux + dx, uy - r));
                    ring.append((ux + dx, uy + r))
                for dy in range(-r + 1, r):
                    ring.append((ux - r, uy + dy));
                    ring.append((ux + r, uy + dy))
                for tgt in ring:
                    if tgt in occupied(pos) or tgt in reserved_triad_targets:
                        continue
                    blk = occupied(pos) - {pos[owner]}
                    if tgt in blk:
                        continue
                    path = astar_path_single(pos, pos[owner], tgt, blk)
                    if path:
                        p2 = pos
                        for step_cell in path:
                            p2 = move_one(p2, owner, step_cell, steps, frames, cm_history)
                        pos.clear();
                        pos.update(p2)
                        found = True
                        break
                if found:
                    break
            if not found:
                raise RuntimeError(
                    f"Corridor clearing failed for triad {trio} at center {center_xy}, blocker={owner} at {cell}"
                )

    for cen in centers:
        clear_band(cen)

# ===== 刚体应用/单机寻径（复用老接口，便于统计） =====
def route_and_move(pos, agent, goal, steps, frames, cm_history):
    blocked = occupied(pos) - {pos[agent]}
    path = astar_path_single(pos, pos[agent], goal, blocked)
    if not path:
        return pos
    METRICS['move_ops'] += 1;METRICS['assemble'] += 1;METRICS['disassemble'] += 1
    for cell in path:
        pos = move_one(pos, agent, cell, steps, frames, cm_history)
    return pos

def triad_apply_path(pos: Dict[int, Coord], trio: List[int], triad_path: List[Set[Coord]],
                     steps, frames, cm_history):
    for cells in triad_path:
        cells_sorted = sorted(list(cells), key=lambda c: c[0])  # 横向：按 x 排序
        mapping = {trio[0]: cells_sorted[0], trio[1]: cells_sorted[1], trio[2]: cells_sorted[2]}
        new_pos = dict(pos)
        for a, t in mapping.items():
            new_pos[a] = t
            steps.append((a, t))
        frames.append(dict(new_pos))
        cm_history.append(compute_cm(new_pos))
        pos = new_pos
    n = len(triad_path) if triad_path else 0
    METRICS['cell_steps'] += 3 * n
    return pos

def plan_all(init: Dict[int, Coord], faulty: Set[int],
             target_fault_centers: Dict[int, Coord], target_geometry: Set[Coord]):
    pos = dict(init)
    steps: List[Tuple[int, Coord]] = []
    frames: List[Dict[int, Coord]] = [dict(pos)]
    cm_history: List[float] = [compute_cm(pos)]  # 记录初始帧 CM

    # 预支撑：保证每个故障都有至少一侧邻居
    for f in faulty:
        pos = ensure_faulty_supported(pos, f, reserved=set(), steps=steps, frames=frames, cm_history=cm_history)

    triads: List[List[int]] = []
    # 1) 自动形成三联体（在形成过程中，保持支撑不中断）
    for f in faulty:
        L, R, Lt, Rt = pick_wings_for_fault(pos, f)
        seq = sorted([(L, Lt), (R, Rt)], key=lambda p: manhattan(pos[p[0]], p[1]))
        k = 0
        while k < len(seq):
            agent, goal = seq[k]
            # 若目标已被占
            if goal in occupied(pos) and pos[agent] != goal:
                # 如果占用者是“另一侧的翼”，先把另一侧先执行（调序）
                other = seq[1 - k][0] if len(seq) == 2 else None
                occ_id = None
                for a, c in pos.items():
                    if c == goal:
                        occ_id = a
                        break
                if other is not None and occ_id == other:
                    pos, ok = vacate_cell_safe(
                        pos, goal,
                        reserved=set(faulty),
                        faulty_set=faulty,
                        steps=steps, frames=frames, cm_history=cm_history
                    )
                    if not ok and goal in occupied(pos):
                        raise RuntimeError(f"Cannot vacate wing goal {goal} for wing {agent}")

                pos, ok = vacate_cell_safe(pos, goal, reserved=set(faulty), faulty_set=faulty, steps=steps,
                                           frames=frames, cm_history=cm_history)

                if not ok and goal in occupied(pos):

                    alt = Lt if goal == Rt else Rt
                    if alt not in occupied(pos):

                        seq[k] = (agent, alt)
                    else:
                        raise RuntimeError(f"Cannot vacate wing goal {goal} for wing {agent} around faulty {f}")
                    continue
            pos = route_and_move(pos, agent, goal, steps, frames, cm_history)
            pos = ensure_faulty_supported(pos, f, reserved={agent, f}, steps=steps, frames=frames, cm_history=cm_history)
            k += 1

        triads.append([L, f, R])

    # 2) 三联体刚体移动到目标中心（先开廊，后A*）
    for trio in triads:
        f = trio[1]
        fy = pos[f][1]
        xs = sorted([pos[trio[0]][0], pos[f][0], pos[trio[2]][0]])
        triad_cells = {(xs[0], fy), (xs[1], fy), (xs[2], fy)}
        goal_center = target_fault_centers[f]
        if center_of_triad(triad_cells) == goal_center:
            continue

        # 在 plan_all(...)，调用 ensure_triad_corridor 之前加入：

        def triad_target_triplet(center: Coord, row_y: int) -> Set[Coord]:
            cx, cy = center
            return {(cx - 1, row_y), (cx, row_y), (cx + 1, row_y)}

        reserved_triad_targets: Set[Coord] = set()
        for f_all, cen in target_fault_centers.items():
            row_y_goal = cen[1]
            reserved_triad_targets |= triad_target_triplet(cen, row_y_goal)

        future_goal_pool: Set[Coord] = set(target_geometry) - reserved_triad_targets
        ensure_triad_corridor(
            pos, trio, goal_center,
            steps, frames, cm_history,
            future_goals=future_goal_pool,
            reserved_triad_targets=reserved_triad_targets  # ★ 新增
        )

        triad_path = astar_path_triad(pos, triad_cells, goal_center)



        if triad_path is None:
            raise RuntimeError(f"No triad path for faulty {f} to {goal_center} after corridor clearing")
        if len(triad_path) > 0:
            pos = triad_apply_path(pos, trio, triad_path, steps, frames, cm_history)

    # 3) 形状复原（非三联体成员就近填充） —— 稳健版
    triad_cells_all: Set[Coord] = set()
    triad_members: Set[int] = set()
    for trio in triads:
        fy = pos[trio[1]][1]
        xs = sorted([pos[i][0] for i in trio])
        triad_cells_all |= {(xs[0], fy), (xs[1], fy), (xs[2], fy)}
        triad_members.update(trio)

    goals: Set[Coord] = set(target_geometry - triad_cells_all)
    candidates: Set[int] = set(i for i in pos if i not in triad_members)

    triad_group_tries = 0
    max_triad_group_tries = max(1, len(goals) // 3 + 2)

    while goals and candidates and triad_group_tries < max_triad_group_tries:
        trio, cur_cells, tgt_cells, goal_center = pick_row_triad_for_goals(pos, candidates, goals)
        if trio is None:
            break
        triad_group_tries += 1


        triad_path = astar_path_triad(pos, cur_cells, goal_center)
        if triad_path:
            pos2 = triad_apply_path(pos, trio, triad_path, steps, frames, cm_history)

            last_frame = frames[-1]
            final_cells = {last_frame[trio[0]], last_frame[trio[1]], last_frame[trio[2]]}
            pos = pos2
            if final_cells == tgt_cells:
                goals -= tgt_cells
                for a in trio:
                    if a in candidates:
                        candidates.remove(a)
                continue
            else:
                pass
        break

    while goals and candidates:
        best = None  # (score, i, g, mode)
        for i in list(candidates):
            if i not in pos:
                candidates.discard(i);
                continue
            for g in list(goals):
                blocked = occupied(pos) - {pos[i]}
                path = astar_path_single(pos, pos[i], g, blocked)
                if path:
                    tpl = (len(path), i, g, 'L')
                else:
                    tpl = (manhattan(pos[i], g), i, g, 'M')
                if best is None:
                    best = tpl
                else:
                    if tpl[0] < best[0] or (
                            tpl[0] == best[0] and (
                            abs(pos[i][1] - g[1]) < abs(pos[best[1]][1] - best[2][1]) or
                            (abs(pos[i][1] - g[1]) == abs(pos[best[1]][1] - best[2][1]) and
                             manhattan(pos[i], g) < manhattan(pos[best[1]], best[2]))
                    )
                    ):
                        best = tpl

        if best is None:
            break

        _, i, g, _ = best
        if i not in candidates or g not in goals:
            continue
        if pos[i] == g:
            candidates.discard(i);
            goals.discard(g);
            continue
        pos = route_and_move(pos, i, g, steps, frames, cm_history)
        candidates.discard(i);
        goals.discard(g)

    return steps, frames, cm_history
