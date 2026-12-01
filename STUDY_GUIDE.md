# STUDY GUIDE — CO1007 Discrete Structure Assignment (A* Algorithms)

This guide summarizes the shared A* architecture, each task's algorithm and invariants (fully synced with the LMS-verified implementation), and likely oral-exam questions with clear answers.

---

## 0. Shared Engine (`PathNode.*` and top of `Algo.cpp`)

- **Data structure:**
  `PathNode { std::string name; double f; double g; double h; double pSafe; PathNode* next; }`
  (`pSafe` defaults to `1.0` and stores cumulative survival probability in Task 3, matching LMS's `printPath(PathNode*, bool)`).
- **Why a custom binary min-heap?** LMS CodeRunner only allows `<iostream>`, `<fstream>`, `<string>`, `<cmath>`, `<vector>`, `<algorithm>` — `<queue>` is forbidden. `BinaryMinHeap` stores `HeapEntry {f, g, h, state}` in a `std::vector` with `siftUp` / `siftDown` in $O(\log N)$ time.
- **Why lazy deletion?** Binary heaps don't support $O(\log N)$ `decrease-key` without an index map. Whenever a strictly cheaper `g` (`tentativeG < bestG[nextState] - EPS`) is found, we push a fresh entry and skip any popped entry whose `cur.g > bestG[cur.state] + EPS`.
- **Tie-breaking comparator (`isHigherPriority`):** Smaller `f` (beyond `EPS = 1e-9`), then smaller `h`, then smaller `state` index.

---

## 1. Task 1 — Mesh Network Packet Routing (`findMeshPath`)

- **Algorithm:**
  1. Precompute `degrees[v] = degreeOf(weightMatrix, v)` (out-degree: count of `j != v` with `weightMatrix[v][j] > 0`).
  2. Run **reverse BFS** from `goalNode` (using `std::vector<int>` with a `qHead` index as a FIFO queue, since `<queue>` is forbidden) to compute the minimum hop distance `d_BFS(u, goalNode)` for every node `u`. If `d_BFS[startNode] == -1`, return `nullptr`.
  3. Precompute `w_min` = minimum positive base edge weight `weightMatrix[u][v]` over all edges `u -> v` (`u != v`).
  4. Run `runAStar` with step cost `weightMatrix[u][v] + 0.1 * degrees[v]` and heuristic `h(u) = d_BFS(u, goalNode) * w_min` (`0.0` at goal).
  5. Node names: vertex index (`"0"`, `"4"`, ...).
- **Key invariants:**
  - Congestion penalty applies to the **target** node `v`, never the start node (`g(start) = 0`).
  - `h(u) = d_BFS(u, goal) * w_min` is both **admissible** and **consistent**: every edge costs `weightMatrix[u][v] + 0.1 * degree(v) >= w_min`, and `d_BFS(u, goal) <= d_BFS(v, goal) + 1`, so `h(u) - h(v) <= w_min <= c(u, v)`.
- **Likely oral-exam questions:**
  1. *Q: Why is `h(u) = d_BFS(u, goal) * w_min` admissible and consistent?*
     **A:** Any path from `u` to `goal` has at least `d_BFS(u, goal)` edges, and every edge has effective cost `weightMatrix[a][b] + 0.1 * deg(b) >= w_min`, so `h(u) <= h*(u)`. For any edge `(u, v)`, `d_BFS(u, goal) <= d_BFS(v, goal) + 1`, giving `h(u) <= w_min + h(v) <= c(u, v) + h(v)`.
  2. *Q: How did you implement reverse BFS without `<queue>`?*
     **A:** Using a `std::vector<int> bfsQueue` and an integer read cursor `qHead` that increments from `0` to `bfsQueue.size()`. We traverse edges backwards: from popped node `curr`, we check all `u` with `weightMatrix[u][curr] > 0`.
  3. *Q: Why is reverse BFS better than a constant 1-hop lower bound?*
     **A:** It multiplies `w_min` by the exact minimum hop count remaining, giving a much tighter admissible lower bound that prunes far more nodes.

---

## 2. Task 2 — AUV Submarine Navigation in 3D (`findAUVPath`)

- **Algorithm:**
  - Step cost `u -> v`: `weightMatrix[u][v] * (1.0 + fabs(z_v - z_u) / 100.0)` using floating-point division.
  - Heuristic `h(n)` to `goalPoint`: Mode 1 = 3D Manhattan, Mode 2 = 3D Euclidean, Mode 3 = 3D Chebyshev (invalid mode falls back to Mode 1).
  - Node names: `"(x,y,z)"` (no spaces).
- **Key invariants:**
  - Always $h_{\text{Chebyshev}} \le h_{\text{Euclidean}} \le h_{\text{Manhattan}}$.
  - **Not unconditionally admissible:** Edge weights `w(u,v)` are arbitrary energy costs, not guaranteed to lower-bound 3D spatial distance.
- **Likely oral-exam questions:**
  1. *Q: Why must we cast `coords[v][2] - coords[u][2]` to `double` before dividing by `100.0`?*
     **A:** `coords` is `int[100][3]`. Dividing an `int` by `100` truncates fractional depth penalties (e.g., `99 / 100 == 0`). Floating-point division preserves exact penalties.
  2. *Q: Are the 3D heuristics admissible here?*
     **A:** Not in general. If an edge has low energy cost `w(u,v) = 1` across a 50-unit coordinate jump, $h(u) = 50 > c(u,v)$, overestimating true cost. They ARE admissible whenever $w(u,v) \ge d_k(u,v)$ for all edges, because $(1 + |\Delta z|/100) \ge 1$.
  3. *Q: When all three heuristics are admissible, which expands the fewest nodes and why?*
     **A:** 3D Manhattan expands the fewest nodes because it dominates Euclidean and Chebyshev ($h_1 \ge h_2 \ge h_3$), pruning more off-path vertices.

---

## 3. Task 3 — Probabilistic Pathfinding under Hazard Risk (`findProbabilisticPath`)

- **Algorithm:**
  - Reset `g_lastPsafe = 0.0` at function entry.
  - Step cost `u -> v`: `distMatrix[u][v] + lambda * riskMatrix[u][v]`.
  - Heuristic `h(n)`: Mode 1 = 2D Manhattan, Mode 2 = 2D Euclidean, Mode 3 = 2D Chebyshev on `coords[i][0..1]`.
  - Node names: `"(x,y)"` (no spaces).
  - Walk the returned `PathNode` list along `pathStates`, setting each node's cumulative `pSafe` (`1.0` at start, multiplied by `1.0 - riskMatrix[u][v]` on each edge) and saving the final value to `g_lastPsafe`.
- **Key invariants:**
  - `g` is additive (expected cost), while `pSafe` is multiplicative (independent edge survival).
  - Increasing $\lambda$ shifts route selection from short/risky to longer/safer paths.
- **Likely oral-exam questions:**
  1. *Q: Why is `pSafe` stored on every `PathNode` as well as `g_lastPsafe`?*
     **A:** Storing cumulative `pSafe` on each `PathNode` lets callers (and LMS's `printPath`) inspect the running survival probability at every waypoint along the path, starting from `1.0` at the source.
  2. *Q: How does $\lambda$ affect the optimal route?*
     **A:** At $\lambda = 0$, hazard risk is ignored and A* minimizes physical distance. As $\lambda$ increases past the crossover threshold $\lambda^* = \Delta d / (-\Delta \sum P_{\text{risk}})$, the safer route becomes cheaper in expected cost.
  3. *Q: What if `startPoint == goalPoint`?*
     **A:** Zero edges are traversed, so the single-node path has `g = h = f = 0` and `pSafe = 1.0`.

---

## 4. Task 4 — Game Character Navigation (`findGamePath`)

- **Algorithm:**
  - Grid of size `m x n` (`x` = row, `y` = col), 8 directions.
  - Terrain cost of **target** cell: `0` (flat) = `1.0`, `2` (swamp) = `2.0`, `1` (obstacle) = impassable.
  - Diagonal move multiplies base cost by `1.5`, and is allowed ONLY if both cardinal neighbors `(x + dx, y)` and `(x, y + dy)` are in bounds and NOT `1` (corner-cutting rule).
  - Heuristic: Mode 1 = Manhattan, Mode 2 = Chebyshev.
  - Output list: omits the initial `"Start"` node when moves are taken, returning the sequence of movement direction actions (`Down`, `Right`, `Down-Right`, ...).
- **Key invariants:**
  - Mode 2 (Chebyshev) is **admissible and consistent** (every step costs $\ge 1.0$ and reduces $\max(|\Delta x|, |\Delta y|)$ by at most 1).
  - Mode 1 (Manhattan) is **not admissible** because a flat diagonal move costs `1.5` while Manhattan estimates `2.0`.
- **Likely oral-exam questions:**
  1. *Q: Why is Manhattan non-admissible here while Chebyshev is admissible?*
     **A:** A single diagonal move from `(0,0)` to `(1,1)` on flat terrain costs `1.5`, but Manhattan says `2.0 > 1.5`. Chebyshev says `max(1, 1) = 1.0 <= 1.5`, and no step can reduce Chebyshev distance by more than 1 while costing less than `1.0`.
  2. *Q: Do swamp cells (`2`) block diagonal corner-cutting?*
     **A:** No — only obstacles (`1`) block diagonal corner-cutting. We check `mapGrid[x + dx][y] == 1 || mapGrid[x][y + dy] == 1`.
  3. *Q: Why do you delete the head `"Start"` node before returning?*
     **A:** Internally `runAStar` builds the full `start -> goal` state sequence; freeing the dummy `"Start"` head node prevents a memory leak while matching the action-only output format.

---

## 5. Task 5 — VLSI PCB Wire Routing with Bending Penalty (`findPCBPath`)

- **Algorithm:**
  1. Validate `m > 0`, `n > 0`, `m * n <= 100`. Zero the `(m*n) x (m*n)` block of `weightMatrix`.
  2. Populate `weightMatrix[u][v]` symmetrically for all 8-adjacent free cell pairs (`pcbGrid == 0`): `1.0` for cardinal neighbors, `1.5` for diagonal neighbors (no corner-cutting restriction).
  3. Run `runAStar` on the direction-augmented state space `state = cellId * 9 + prevDir` (`prevDir` in `0..7` = 8 directions, `8` = None for start).
  4. Step cost = `weightMatrix[cell][nextCell] + (prevDir != 8 && prevDir != d ? 0.5 : 0.0)`. Goal test = `(state / 9) == exitCell`.
  5. Heuristic: Mode 1 = Manhattan, Mode 2 = Chebyshev. Node names: `"(x, y)"`.
- **Key invariants:**
  - Augmenting the state with `prevDir` (`9` directions) is **required for correctness**: two paths reaching the same cell from different directions incur different future bending penalties.
  - Because diagonal edges cost `1.5`, **Mode 2 (Chebyshev)** is admissible and consistent, whereas **Mode 1 (Manhattan)** is not unconditionally admissible (just like Task 4).
- **Likely oral-exam questions:**
  1. *Q: Why do we need `m * n * 9` states instead of `m * n`?*
     **A:** Without `prevDir` in the state, arriving at cell `C` with cost `g` going `Down` could discard an arrival going `Down-Right` at the same `g` — even if continuing `Down-Right` avoids a `0.5` bend on the next step! Separating `(C, prevDir)` preserves the Markov property of shortest paths.
  2. *Q: Why is `prevDir = 8` (`None`) used for the start state?*
     **A:** The first segment leaving the start pin has no prior direction, so it must not incur a `0.5` bending penalty regardless of which of the 8 directions it takes.
  3. *Q: Why is `m * n <= 100` required?*
     **A:** Because `weightMatrix` has fixed size `100 x 100` and each cell `(x, y)` maps to vertex ID `x * n + y`; if `m * n > 100`, indexing `weightMatrix[u][v]` would overflow the array bounds.
