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

    occL = next((i for i, p in pos.items() if p == Lt and i != faulty_id), None)
    occR = next((i for i, p in pos.items() if p == Rt and i != faulty_id), None)

    if occL is not None and occR is not None:
        return occL, occR, Lt, Rt

    healthy = [i for i in pos if i != faulty_id and i not in ban]

    def choose_for(target, banned: Set[int]):
        cands = [i for i in healthy if i not in banned and i not in ban]  # ★ 再次过滤
        cands.sort(key=lambda i: (abs(pos[i][1] - fy), abs(pos[i][0] - target[0]) + abs(pos[i][1] - target[1]), i))
        return cands[0] if cands else None

    if occL is not None:
        L = occL
        R = choose_for(Rt, banned={faulty_id, occL})
        if R is None:
            R = occL 
        return L, R, Lt, Rt

    if occR is not None:
        R = occR
        L = choose_for(Lt, banned={faulty_id, occR})
        if L is None:
            L = occR
        return L, R, Lt, Rt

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
        triad_core = set(trio)  

        # 1) Path clearance
        occ_now = occupied(pos)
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
            if usable_goals:
                dmin = min(manhattan(pos[owner], g) for g in usable_goals)
            else:
                dmin = 10 ** 9
            same_row_bias = 0 if usable_goals and any(g[1] == uy for g in usable_goals) else 1
            blockers.append((dmin, same_row_bias, owner, cell))

        if not blockers:
            return

        blockers.sort(key=lambda t: (t[0], t[1], t[2])) 

        for _, _, owner, cell in blockers:
            if pos.get(owner, None) != cell:
                continue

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

                    occ_now = occupied(pos)
                    if pos.get(owner, None) in {(fx0 - 1, fy0), (fx0 + 1, fy0)} and other_side not in occ_now:
                        continue  

            occ_now = occupied(pos)
            usable_goals = [
                g for g in list(future_goals)
                if g not in occ_now and g not in band and g not in reserved_triad_targets
            ]
            # Path clearance relocation rule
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
                    future_goals.discard(tgt)  
                    moved = True
                    break
            if moved:
                continue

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
        cells_sorted = sorted(list(cells), key=lambda c: c[0]) 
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
    cm_history: List[float] = [compute_cm(pos)] 

    for f in faulty:
        pos = ensure_faulty_supported(pos, f, reserved=set(), steps=steps, frames=frames, cm_history=cm_history)

    triads: List[List[int]] = []
    # 1) construct VMCS
    for f in faulty:
        L, R, Lt, Rt = pick_wings_for_fault(pos, f)
        seq = sorted([(L, Lt), (R, Rt)], key=lambda p: manhattan(pos[p[0]], p[1]))
        k = 0
        while k < len(seq):
            agent, goal = seq[k]
            if goal in occupied(pos) and pos[agent] != goal:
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

    # 2) Fauty units transfer: Move VMCS 
    for trio in triads:
        f = trio[1]
        fy = pos[f][1]
        xs = sorted([pos[trio[0]][0], pos[f][0], pos[trio[2]][0]])
        triad_cells = {(xs[0], fy), (xs[1], fy), (xs[2], fy)}
        goal_center = target_fault_centers[f]
        if center_of_triad(triad_cells) == goal_center:
            continue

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

    # 3) Normal units transfer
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
