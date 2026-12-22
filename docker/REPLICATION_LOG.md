---
venue: ICRA
year: 2026
repo: RuiHuangNUS__TransforMARS
url: https://github.com/RuiHuangNUS/TransforMARS
commit: 9f97fbe
paper: "TransforMARS: Fault-Tolerant Self-Reconfiguration for Arbitrarily Shaped Modular Aerial Robot Systems"
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.py, docker/demo/plan_case.py, docker/demo/cm_of.py
base_image: python:3.13-slim-bookworm
gpu_required: "no"
data: bundled (four cases in config.py, example output of one case)
demo: "main.py on the four released cases, checked against the bundled example, Fig. 3 (3x2) and Fig. 5 (heart) of the paper"
run_command: "docker build -t osrr/ruihuangnus__transformars:demo . && docker run --rm osrr/ruihuangnus__transformars:demo"
result: partial
result_detail: "3x2_2f: bundled example reproduced (CM within 9e-16, steps and metrics identical) and Fig. 3 within 0.5 % (lowest CM 1.3736 as in the paper). heart: the released code misses the target (12 moves, path 61, CM down to -9.07; paper 8 moves, path 34). With two other settings (0.53 m pitch as in CM.py, and the reference CM of eq. (5b) instead of the constant 3) it gives 8 moves, path 34 and 7 of the 9 CM values of Fig. 5 to 4 decimals. 3x3_2f and 3x3_hollow_2f reach the target, but the hollow case touches CM 0; neither has numbers in the paper. [demo] RESULT: FAIL (A ok, B ok, C FAIL, D FAIL)"
fixes: "bundled Windows .venv.zip not used, same package versions installed from PyPI; Matplotlib Agg; CASE line changed in a copy of main.py; no upstream file edited; these two settings are applied in memory and only reported, not counted"
image_size: 425 MB
build_minutes: 1
work_minutes: 40
date: "2026-12-22"
---

## Summary

Partial. The planner is plain Python and runs headless in 2 to 42 s per case. The bundled example (3x2, two failed
units) is reproduced exactly, and its CM values agree with Fig. 3 of the paper within 0.5 %.

The heart case, the paper's main example of an arbitrary shape (Fig. 5), does not work as released: the plan ends
outside the target shape with one failed unit in the wrong cell. The cause is the constant `CM_TARGET = 3` in
`primitive.py`. The paper's eq. (5b) uses the CM of the optimal configuration instead, which is 8.4364 for the
heart and 2.7473 for the 3x2 case, so 3 suits only the latter. With the paper's value, the same code reaches the
target in 8 moves with path length 34, both as in the paper.

The remaining differences of up to 1.4 % in the CM come from the pitch of the grid: the code uses 1 m
between units, while `CM.py` defines `w = 0.53` m. With 0.53 m, the labels of Fig. 3 are matched to 4 decimals, and
so are 7 of the 9 labels of Fig. 5.

The baselines [9] and [10], the optimal-target search, the variant without the relocation rule, the CoppeliaSim
simulation and the Crazyflie experiment are not in the repository.

## Repository

- Six Python files. `main.py` (CASE in line 5) calls `plan_all` in `algorithm.py`; `CM.py` computes the
  controllability margin; `visualize.py` writes a steps file, a CSV and a GIF.
- `config.py` has four cases, all with two failed units: `heart`, `3x2_2f`, `3x3_2f`, `3x3_hollow_2f`.
- No solver is used. The assignment problem of eq. (6) is replaced by a greedy choice of the shortest path.
- `.venv.zip` (Python 3.13, Windows, although the README also gives a Linux command) was only listed, never
  unpacked or run. Versions taken from it: numpy 2.3.3, scipy 1.15.3, matplotlib 3.9.3, pillow 11.3.0. It also
  lists `spicy` and `linalg`, which the code does not import; they were left out.
- No issues or pull requests, open or closed (22 December 2026).

## Steps

1. Read the paper (arXiv v2), text and page images. All numbers are labels in Figs. 3 to 7; Table I has no numbers.
2. Wrote the pass criterion before the first run (the bundled output and the figures had been read):
   - A: `main.py` as released gives the bundled CM history (within 1e-6), steps and metrics.
   - B: Fig. 3, CM of the six drawn configurations within 1 %, and 2 moves (4 disassembly and assembly steps).
   - C: Fig. 5 with the relocation rule: 8 moves, CM after each move within 1 %, path length 34.
   - D: all four cases end in the target, failed units in place, no collision, every CM finite and above 0.
   - PASS needs all four.
3. Built the image and ran the demo: A and B passed, C and D failed. The criterion was not changed.
4. Looked for the cause in the heart case. The first move takes unit 3, which has itself failed, as support
   for unit 11: `ensure_faulty_supported` is called with `reserved=set()` (`algorithm.py:301`), so other
   failed units are candidates, while eq. (5a) allows
   only healthy units. `pick_wings_for_fault` has a `ban` argument for this, but it is not used in the call
   (`algorithm.py:306`).
5. Ran the heart case with several weights, reference values and orders of the failed units. With the reference
   CM of eq. (5b), a healthy unit is chosen first and the plan has 8 moves and path length 34. Leaving failed
   units out of the candidates, with `CM_TARGET = 3` kept, also reaches the target, but with 9 moves and path 46.
6. Compared CM values for several pitches. 0.53 m gives the paper's 2.4106, 1.3887, 3.4264, 5.7864 and 7.1739
   exactly; 1 m gives 2.4207, 1.3920, 3.4740, 5.8139 and 7.1862.
7. Added both settings to the demo as information. They do not count for the result.
8. Checked by enumeration that the four targets in `config.py` have the highest CM of their shape (each is one of
   several ties: 9 of 55 placements for the heart, 8 of 36, 3 of 15, 12 of 28).
9. Tried the paper's one-fault cases, which are not in `config.py`, with the same planner (table below).

## Result

Released code, three runs of the demo with the same numbers:

```
[A] bundled example: 7 CM values, largest difference 8.88e-16; steps and metrics identical: True
[B] Fig. 3 paper: 5.4120 2.4106 1.3887 2.7473 1.3736 2.7473
[B] Fig. 3 ours : 5.4120 2.4207 1.3920 2.7473 1.3736 2.7473
[B] moves 2 = 4 disassembly and assembly steps (paper 4)
[C] Fig. 5 paper: 7.1739 7.6923 7.7046 2.4450 2.3625 8.4150 6.1608 8.4364 8.4364
[C] Fig. 5 ours : 7.1862 5.8370 6.6973 6.5500 6.1273 -6.6950 7.5275 8.2319 7.2986 5.0229 7.0699 7.1389 6.1608
[C] moves 12 (paper 8), path length 61 (paper 34)
[D] 3x2_2f: exit 0, target reached True, faulty units in place True, frames with a collision 0, min CM 1.3920, all CM > 0 True -> ok
[D] heart: exit 0, target reached False, faulty units in place False, frames with a collision 0, min CM -9.0650, all CM > 0 False -> FAIL
[D] 3x3_2f: exit 0, target reached True, faulty units in place True, frames with a collision 0, min CM 1.3736, all CM > 0 True -> ok
[D] 3x3_hollow_2f: exit 0, target reached True, faulty units in place True, frames with a collision 0, min CM 0.0000, all CM > 0 False -> FAIL
[demo] A ok, B ok, C FAIL, D FAIL
[demo] RESULT: FAIL
```

Heart case (Fig. 5, black dashed line). The released plan has 12 moves, of which the first 8 are listed. "Paper settings" = 0.53 m pitch (from `CM.py`; the paper does not state it) and the CM of the target as reference (eq. (5b)):

| | Paper | Released code | Paper settings |
| --- | --- | --- | --- |
| Target reached | yes | no | yes |
| Moves | 8 | 12 | 8 |
| Path length | 34 | 61 | 34 |
| CM at step 0 | 7.1739 | 7.1862 | 7.1739 |
| Step 1 | 7.6923 | 5.8370 | 7.6923 |
| Step 2 | 7.7046 | 6.6973 | 7.7046 |
| Step 3 | 2.4450 | 6.5500 | 2.4500 |
| Step 4 | 2.3625 | 6.1273 | 1.3736 |
| Step 5 | 8.4150 | -6.6950 | 8.4150 |
| Step 6 | 6.1608 | 7.5275 | 6.1608 |
| Step 7 | 8.4364 | 8.2319 | 8.4364 |
| Step 8 | 8.4364 | 7.2986 | 8.4364 |

Step 4 differs because unit 9 goes to another waiting cell: (-2,-1) in our run, (-2,-2) in the figure. CM.py gives
2.3625 for the figure's cell, so the CM code agrees with the paper there too. The figure then moves four units
together where our plan moves three. Counted per unit, as `METRICS` does, the drawn plan would have length 36, so
the equal 34 may be partly a coincidence.

One-fault cases of the paper, set up by us from the figures (not part of the criterion, 0.53 m pitch):

| Figure | Paper | Ours |
| --- | --- | --- |
| Fig. 6, 3x2, unit 3 failed | 3.4264, 2.4895, 4.2776, (1.3736), 4.2776 | 3.4264, 2.4895, 4.2776, 4.2776; same moves |
| Fig. 4, hollow, unit 1 failed, black dashed line | 5.7864, 4.7585, 6.2656, (1.3736), 6.6256 | 5.7864, 4.7585, 6.2656, 6.2656; same moves |
| Fig. 7, 3x3, unit 8 failed | 8 steps | planner stops: "Corridor clearing failed for triad [7, 8, 9] at center (0, 0), blocker=5" |

The value in brackets is the detached subassembly, a state the code does not record. The last label of Fig. 4 is
6.6256, while the code gives 6.2656 for that configuration (possibly two digits swapped in the figure). The green line of
Fig. 4 was not obtained with the paper's weights (c1 = 2 or 4): both give the black dashed plan.

## Suggested patch (not applied)

`docker/cm_target.patch` replaces the constant by the CM of the target configuration, computed once from `config.py`
(10 lines added, 1 removed in `primitive.py`). It gives 8.4364 (heart), 2.7473 (3x2), 6.1608 (3x3) and 5.0229 (hollow).
Checked by running the same demo with the patched file:

- 3x2_2f: bundled example still identical. 3x3_2f and 3x3_hollow_2f: same moves and path lengths as before.
- heart: target reached, 8 moves, path length 34. CM after each move, with the 1 m pitch of the code:
  7.1862 7.6676 7.6753 2.4065 1.3736 8.4364 6.1608 8.4364 8.4364.
- The demo still ends with FAIL: C, because steps 3 and 4 differ from Fig. 5 by more than 1 %; D, because the CM is 0
  while unit 5 (heart) or unit 3 (hollow) is in transit.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/RuiHuangNUS__TransforMARS.git
cd RuiHuangNUS__TransforMARS
docker build -t osrr/ruihuangnus__transformars:demo .
docker run --rm osrr/ruihuangnus__transformars:demo
```

It takes about 2 to 3 minutes and exits with status 1, because the released code does not meet the criterion. To keep the
plans and GIFs, add `--user "$(id -u):$(id -g)" -v "$PWD/results:/results" -e OUT_DIR=/results` with an existing folder `results`.

## Limitations / notes

- CM while a unit is in transit: Fig. 5 shows the CM after each move only. With the paper settings, the heart plan still has
  CM 0 while unit 5 is detached (step 3): unit 3 is then left with units 4 and 1 only. In `3x3_hollow_2f` the CM is 0
  while unit 3 is detached (-0.027 with the 0.53 m pitch). The paper asks for CM > 0; `main.py` accepts CM >= 0 and
  names the hollow output "OK".
- The steps file does not line up with the CM after a subassembly moves: such a move writes three step lines but one CM
  value. This is why the bundled steps file ends in two `nan`; the CSV is correct.
- Sign of the path term: eq. (5a) with c2 = -0.1 penalises long paths, while `K2 = -1` in the code lowers the cost of
  long paths (when the total is negative, the shortest path is taken instead). For the heart with the reference 8.4364,
  `K2 = -1` and `K2 = 1` give the same plan.
- With the weights of Fig. 4 (`K1` = 2 or 4, `K2 = 0.1`) and the reference 8.4364, the heart also reaches the target in
  8 moves, with path length 38 and every CM above 0 (lowest 1.3736). The paper does not give the weights of Fig. 5.
- The averages quoted for the comparison with [9] and [10] (11.52 %, 20.50 %, 78.03 %) were not checked with code: the
  baselines are not included. The authors' code for [10] is in another repository (MARS-Reconfig) and was not run.
- Not covered: optimal-target search, CoppeliaSim dynamics, real flights.
- The runs were limited to 3 CPU cores on a shared machine, so times are only indicative. The build has nothing to compile.

## Reviewer note (2026-12-22)

- Repeated in a fresh copy of the repository: with `CM_TARGET = 3` as released the heart case has path length 61 and 5 disassembly steps; changing only this constant to 8.4364, the CM of the target, gives path length 34 (the paper's value) and 4. The outputs of the three runs agree with the tables, and the criterion file is older than the first run.
- `partial`: the bundled 3x2 example is reproduced exactly, and the numbers of Fig. 3 within 0.5 %. The paper's main example, the heart, fails with the released constants and is reproduced in most values with two other settings: the reference CM of eq. (5b), and the 0.53 m pitch defined in `CM.py`. Those runs were made after the FAIL and do not count for the verdict.
- The averages of the comparison with other methods, the simulation and the flights are not covered.
