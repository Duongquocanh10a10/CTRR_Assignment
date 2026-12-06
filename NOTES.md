# NOTES — CO1007 Discrete Structure Assignment (A* Algorithms)

This document records all hard constraints, design assumptions, and LMS CodeRunner clarifications confirmed during testing.

---

## 1. Hard Constraints & LMS-Verified Details

- **Language & Headers (R1):** C++11 or later. Submitted files (`submission/PathNode.*`, `submission/Algo.*`, `submission/main.cpp`) may ONLY include:
  `<iostream>`, `<fstream>`, `<string>`, `<cmath>`, `<vector>`, `<algorithm>`.
  Custom binary min-heap backed by `std::vector`; `INF = 1e18`, `EPS = 1e-9`.
- **Exact Signatures (R2):**
  - `PathNode* findMeshPath(double weightMatrix[100][100], int startNode, int goalNode);`
  - `PathNode* findAUVPath(double weightMatrix[100][100], int coords[100][3], int startPoint, int goalPoint, int mode);`
  - `PathNode* findProbabilisticPath(double distMatrix[100][100], double riskMatrix[100][100], int coords[100][2], int startPoint, int goalPoint, double lambda, int mode);`
  - `PathNode* findGamePath(int mapGrid[100][100], int m, int n, int startX, int startY, int goalX, int goalY, int mode);`
  - `PathNode* findPCBPath(int pcbGrid[100][100], int m, int n, int startX, int startY, int exitX, int exitY, double weightMatrix[100][100], int mode);`
- **Common Struct (LMS-Verified):**
  LMS's hidden `printPath(PathNode*, bool)` accesses `head->pSafe`, so `PathNode` includes `double pSafe;` (initialized to `1.0` by default):
  ```cpp
  struct PathNode {
      std::string name;
      double f;
      double g;
      double h;
      double pSafe;
      PathNode* next;
  };
  ```
- **No `printPath` in submitted library files (R4):** LMS provides `printPath`. Only `submission/main.cpp` defines a local demo copy.
- **Namespace hygiene (R5):** No `using namespace std;` in headers; explicit `std::` everywhere.
- **Single Shared Tie-Breaking Comparator (R8):** Smaller `f` (beyond `EPS`), then smaller `h` (beyond `EPS`), then smaller integer state index.
- **Memory Management (R13):** `freePath(PathNode* head)` provided in `PathNode.h`/`PathNode.cpp`; verified 0 leaks under AddressSanitizer/LeakSanitizer.

---

## 2. Task-Specific LMS Clarifications & Assumptions

| Scope | Verified Rule / Assumption | Isolation Strategy |
|-------|----------------------------|--------------------|
| Tasks 1–3 (A1, A2) | Fixed `MAX_NODES = 100`, zero-initialized matrices; directed edge `u -> v` exists iff `matrix[u][v] > 0.0` and `u != v`. Out-of-bounds start/goal returns `nullptr`. | `MAX_NODES = 100`, `hasEdge(w)` |
| Task 1 (Mesh) | `degree(v)` = out-degree (row count of `weightMatrix[v][j] > 0`, `j != v`). Step cost = `weightMatrix[u][v] + 0.1 * degree(v)`. **LMS heuristic:** `h(u) = d_BFS(u, goalNode) * w_min`, where `d_BFS` is computed via reverse BFS from `goalNode` (using `std::vector` as a queue) and `w_min = min_{(u,v) \in E} weightMatrix[u][v]`. Node name = vertex index (`"0"`, `"4"`, ...). | `degreeOf(...)`, `formatNameMesh(...)` |
| Task 2 (AUV) | Step cost = `w(u,v) * (1.0 + |z_v - z_u| / 100.0)`. Modes: `1` = 3D Manhattan, `2` = 3D Euclidean, `3` = 3D Chebyshev (invalid mode returns `nullptr`). **LMS node name:** `"(x,y,z)"` (no spaces). | `heuristicAUV(...)`, `formatNameAUV(...)` |
| Task 3 (Probabilistic) | Step cost = `distMatrix[u][v] + lambda * riskMatrix[u][v]`. Requires `lambda >= 0.0`, `mode` in `{1, 2, 3}` (otherwise returns `nullptr`), and skips edges with `riskMatrix[u][v] < 0.0` or `>= 1.0` (fatal/invalid). **LMS modes:** `1` = 2D Manhattan, `2` = 2D Euclidean, `3` = 2D Chebyshev. **LMS node name:** `"(x,y)"` (no spaces). Cumulative `pSafe` is stored on every `PathNode` (`1.0` at start, multiplied by `1 - riskMatrix[u][v]` per edge) and final value in `g_lastPsafe`. | `heuristicProbabilistic(...)`, `formatNameProbabilistic(...)` |
| Task 4 (Game Grid) | `x` = row, `y` = col; 8 directions (`Up`..`Down-Right`); `0` = flat (`1.0`), `2` = swamp (`2.0`), `1` = obstacle; diagonal `1.5x` with strict corner-cutting check on both cardinal neighbors. Modes: `1` = Manhattan, `2` = Chebyshev. **LMS output:** starts directly at the first movement action (omits `"Start"` when moves are taken; returns `"Start"` only if `start == goal`). | `DIR_DX/DY/NAMES`, `formatNameGame(...)` |
| Task 5 (VLSI PCB) | `0` = free, `1` = obstacle; `m * n <= 100`. **LMS graph & movement:** 8-directional (`1.0` cardinal, `1.5` diagonal, no corner-cutting restriction) populated symmetrically in `weightMatrix`. Search state = `(cell, prevDir)` with `9` directions (`0..7` = 8 moves, `8` = None for start); bend penalty `B = 0.5` on direction change. Modes: `1` = Manhattan, `2` = Chebyshev. **LMS node name:** `"(x, y)"` (with space after comma). | `PCB_NUM_DIRS = 9`, `formatNamePCB(...)` |
| All Tasks (A7) | Re-opening allowed via lazy deletion in `BinaryMinHeap`; stop when a goal state is popped. | Shared `runAStar<Adapter>` |

---

## 3. Packaging

- **Student ID:** `2410053`
- Final submission archive: `2410053.rar` containing folder `2410053/` with `PathNode.h`, `PathNode.cpp`, `Algo.h`, `Algo.cpp`, `main.cpp`, and `2410053.pdf` (compiled from `report/main.tex`).
