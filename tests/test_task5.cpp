#include "../submission/Algo.h"
#include "../submission/PathNode.h"
#include "reference/ref_dijkstra.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace {

const double EPS = 1e-7;
int g_testsPassed = 0;
int g_testsFailed = 0;

void check(bool cond, const std::string& msg) {
    if (cond) {
        ++g_testsPassed;
    } else {
        ++g_testsFailed;
        std::cerr << "[FAIL] " << msg << "\n";
    }
}

void zeroGrid(int g[100][100]) {
    std::memset(g, 0, sizeof(int) * 100 * 100);
}

void dirtyMatrix(double m[100][100]) {
    for (int i = 0; i < 100; ++i) {
        for (int j = 0; j < 100; ++j) {
            m[i][j] = 999.0;
        }
    }
}

bool parseCoord(const std::string& name, int& x, int& y) {
    return std::sscanf(name.c_str(), "(%d, %d)", &x, &y) == 2;
}

double expectedH(int x, int y, int ex, int ey, int mode) {
    double dx = std::fabs(static_cast<double>(x - ex));
    double dy = std::fabs(static_cast<double>(y - ey));
    return (mode == 2) ? std::max(dx, dy) : (dx + dy);
}

bool verifyWeightMatrix(int pcbGrid[100][100], int m, int n, double w[100][100]) {
    int numCells = m * n;
    for (int u = 0; u < numCells; ++u) {
        int ux = u / n, uy = u % n;
        for (int v = 0; v < numCells; ++v) {
            int vx = v / n, vy = v % n;
            int adx = std::abs(ux - vx);
            int ady = std::abs(uy - vy);
            bool cardinal = (adx + ady == 1);
            bool diagonal = (adx == 1 && ady == 1);
            bool bothFree = (pcbGrid[ux][uy] == 0) && (pcbGrid[vx][vy] == 0);
            double expW = 0.0;
            if (bothFree && cardinal) expW = 1.0;
            else if (bothFree && diagonal) expW = 1.5;
            if (std::fabs(w[u][v] - expW) > EPS) {
                return false;
            }
        }
    }
    return true;
}

bool verifyPCBPath(PathNode* head,
                   int pcbGrid[100][100], int m, int n,
                   int startX, int startY, int exitX, int exitY, int mode,
                   double& outTotalG) {
    if (head == nullptr) return false;
    int effMode = (mode == 1 || mode == 2) ? mode : 1;

    const int DX[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int DY[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    std::vector<PathNode*> nodes;
    for (PathNode* cur = head; cur != nullptr; cur = cur->next) {
        nodes.push_back(cur);
    }

    int px = -1, py = -1;
    int prevDir = -1; // -1 = none
    double accumG = 0.0;

    for (std::size_t i = 0; i < nodes.size(); ++i) {
        int x = -1, y = -1;
        if (!parseCoord(nodes[i]->name, x, y)) return false;
        if (x < 0 || x >= m || y < 0 || y >= n) return false;
        if (pcbGrid[x][y] != 0) return false;

        if (i == 0) {
            if (x != startX || y != startY) return false;
        } else {
            int dx = x - px;
            int dy = y - py;
            int dir = -1;
            for (int d = 0; d < 8; ++d) {
                if (DX[d] == dx && DY[d] == dy) { dir = d; break; }
            }
            if (dir == -1) return false;
            double base = (dx != 0 && dy != 0) ? 1.5 : 1.0;
            double bend = (prevDir != -1 && prevDir != dir) ? 0.5 : 0.0;
            accumG += base + bend;
            prevDir = dir;
        }

        double hExp = expectedH(x, y, exitX, exitY, effMode);
        if (std::fabs(nodes[i]->g - accumG) > EPS) return false;
        if (std::fabs(nodes[i]->h - hExp) > EPS) return false;
        if (std::fabs(nodes[i]->f - (nodes[i]->g + nodes[i]->h)) > EPS) return false;

        px = x;
        py = y;
    }

    if (px != exitX || py != exitY) return false;
    outTotalG = accumG;
    return true;
}

void testEdgeCasesAndBendingTradeoff() {
    int grid[100][100];
    double w[100][100];

    // 1. start == exit -> single node "(x,y)" with f=g=h=0, weightMatrix populated
    {
        zeroGrid(grid);
        dirtyMatrix(w);
        PathNode* p = findPCBPath(grid, 4, 4, 1, 2, 1, 2, w, 1);
        check(verifyWeightMatrix(grid, 4, 4, w), "weightMatrix populated on start==exit");
        check(p != nullptr, "start == exit returns non-null");
        if (p != nullptr) {
            check(p->name == "(1, 2)" && std::fabs(p->g) < EPS &&
                      std::fabs(p->h) < EPS && std::fabs(p->f) < EPS && p->next == nullptr,
                  "start == exit single node (1, 2) with f=g=h=0");
            freePath(p);
        }
    }

    // 2. m * n > 100 -> nullptr (A6)
    {
        zeroGrid(grid);
        dirtyMatrix(w);
        check(findPCBPath(grid, 11, 10, 0, 0, 5, 5, w, 1) == nullptr, "m*n=110 > 100 -> nullptr");
        check(findPCBPath(grid, 0, 5, 0, 0, 0, 1, w, 1) == nullptr, "m=0 -> nullptr");
    }

    // 3. Start or exit on obstacle -> nullptr (weightMatrix still populated)
    {
        zeroGrid(grid);
        dirtyMatrix(w);
        grid[0][0] = 1;
        check(findPCBPath(grid, 4, 4, 0, 0, 3, 3, w, 1) == nullptr, "start on obstacle -> nullptr");
        check(verifyWeightMatrix(grid, 4, 4, w), "weightMatrix still populated when start blocked");
    }

    // 4. Disconnected / walled off -> nullptr
    {
        zeroGrid(grid);
        dirtyMatrix(w);
        for (int j = 0; j < 5; ++j) grid[2][j] = 1;
        check(findPCBPath(grid, 5, 5, 0, 0, 4, 4, w, 1) == nullptr, "walled off -> nullptr");
    }

    // 5. Bending + 8-dir diagonal test:
    // Verify diagonal straight trace (0,0)->(1,1)->(2,2) costs 1.5 + 1.5 = 3.0 (0 bends),
    // beating cardinal L-shape (0,0)->(1,0)->(2,0)->(2,1)->(2,2) = 4.0 + 0.5 = 4.5.
    {
        zeroGrid(grid);
        dirtyMatrix(w);
        for (int mode = 1; mode <= 2; ++mode) {
            PathNode* p = findPCBPath(grid, 3, 3, 0, 0, 2, 2, w, mode);
            double totalG = -1.0;
            check(verifyWeightMatrix(grid, 3, 3, w), "3x3 8-dir weightMatrix valid");
            check(verifyPCBPath(p, grid, 3, 3, 0, 0, 2, 2, mode, totalG),
                  "3x3 diagonal straight trace valid mode " + std::to_string(mode));
            check(std::fabs(totalG - 3.0) < EPS,
                  "3x3 straight diagonal costs 3.0 (0 bends)");
            if (p != nullptr && p->next != nullptr) {
                check(p->next->name == "(1, 1)", "3x3 diagonal goes through (1, 1)");
            }
            freePath(p);
        }
    }

    // 6. Max 10x10 (100 cells) grid
    {
        zeroGrid(grid);
        dirtyMatrix(w);
        for (int r = 0; r < 8; ++r) grid[r][4] = 1;
        RefResult ref = refPCBDijkstra(grid, 10, 10, 0, 0, 0, 9);
        // Mode 2 (Chebyshev) is admissible -> must match reference Dijkstra exactly.
        {
            PathNode* p = findPCBPath(grid, 10, 10, 0, 0, 0, 9, w, 2);
            double totalG = -1.0;
            check(verifyWeightMatrix(grid, 10, 10, w), "10x10 weightMatrix valid");
            check(verifyPCBPath(p, grid, 10, 10, 0, 0, 0, 9, 2, totalG), "10x10 PCB path valid mode 2");
            check(ref.found && std::fabs(totalG - ref.cost) < EPS, "10x10 PCB optimal mode 2");
            freePath(p);
        }
        // Mode 1 (Manhattan) is valid (non-admissible with diagonal 1.5).
        {
            PathNode* p = findPCBPath(grid, 10, 10, 0, 0, 0, 9, w, 1);
            double totalG = -1.0;
            check(verifyPCBPath(p, grid, 10, 10, 0, 0, 0, 9, 1, totalG), "10x10 PCB path valid mode 1");
            check(ref.found && totalG >= ref.cost - EPS, "10x10 PCB mode 1 >= Dijkstra");
            freePath(p);
        }
    }
}

void testRandomAgainstReference() {
    std::mt19937 rng(9001);
    std::uniform_real_distribution<double> uDist(0.0, 1.0);

    int grid[100][100];
    double w[100][100];
    int totalInstances = 100;
    int mode2Matched = 0;
    int mode1Subopt = 0;
    double mode1MaxGap = 0.0;

    for (int tc = 0; tc < totalInstances; ++tc) {
        zeroGrid(grid);
        int m = 4 + (tc % 7); // 4..10
        int n = 4 + ((tc * 3) % 7); // 4..10 => m*n <= 100
        for (int i = 0; i < m; ++i) {
            for (int j = 0; j < n; ++j) {
                grid[i][j] = (uDist(rng) < 0.25) ? 1 : 0;
            }
        }
        int sx = static_cast<int>(rng() % m);
        int sy = static_cast<int>(rng() % n);
        int ex = static_cast<int>(rng() % m);
        int ey = static_cast<int>(rng() % n);
        grid[sx][sy] = 0;
        grid[ex][ey] = 0;

        RefResult ref = refPCBDijkstra(grid, m, n, sx, sy, ex, ey);

        // Mode 2 (Chebyshev): admissible -> must match reference Dijkstra exactly
        {
            dirtyMatrix(w);
            PathNode* p = findPCBPath(grid, m, n, sx, sy, ex, ey, w, 2);
            check(verifyWeightMatrix(grid, m, n, w), "random PCB weightMatrix valid");
            if (!ref.found) {
                check(p == nullptr, "random PCB unreachable mode 2");
                if (p == nullptr) ++mode2Matched;
            } else {
                double totalG = -1.0;
                bool ok = verifyPCBPath(p, grid, m, n, sx, sy, ex, ey, 2, totalG) &&
                          (std::fabs(totalG - ref.cost) < EPS);
                check(ok, "random PCB optimal tc=" + std::to_string(tc) + " mode 2");
                if (ok) ++mode2Matched;
            }
            freePath(p);
        }

        // Mode 1 (Manhattan): non-admissible with 8-dir diagonal 1.5 -> verify validity & record gap
        {
            dirtyMatrix(w);
            PathNode* p = findPCBPath(grid, m, n, sx, sy, ex, ey, w, 1);
            if (!ref.found) {
                check(p == nullptr, "random PCB unreachable mode 1");
            } else {
                double totalG = -1.0;
                bool valid = verifyPCBPath(p, grid, m, n, sx, sy, ex, ey, 1, totalG);
                check(valid, "random PCB valid tc=" + std::to_string(tc) + " mode 1");
                double gap = totalG - ref.cost;
                check(gap >= -EPS, "random PCB mode 1 cannot beat Dijkstra");
                if (gap > EPS) {
                    ++mode1Subopt;
                    if (gap > mode1MaxGap) mode1MaxGap = gap;
                }
            }
            freePath(p);
        }
    }

    std::cout << "Random Task 5 Mode 2 (Chebyshev, admissible) matched reference Dijkstra: "
              << mode2Matched << "/" << totalInstances << "\n";
    std::cout << "Random Task 5 Mode 1 (Manhattan, non-admissible) gaps: "
              << mode1Subopt << "/" << totalInstances << " suboptimal, maxGap=" << mode1MaxGap << "\n";
}

} // namespace

int main() {
    testEdgeCasesAndBendingTradeoff();
    testRandomAgainstReference();

    std::cout << "Task 5 Tests Summary: " << g_testsPassed << " passed, "
              << g_testsFailed << " failed.\n";
    return (g_testsFailed == 0) ? 0 : 1;
}
