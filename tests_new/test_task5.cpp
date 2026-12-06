#include "common.h"

int main() {
    int m, n, startX, startY, exitX, exitY, mode;
    if (!(std::cin >> m >> n >> startX >> startY >> exitX >> exitY >> mode)) {
        return 1;
    }

    int pcbGrid[100][100] = {{0}};
    for (int r = 0; r < m && r < 100; r++) {
        for (int c = 0; c < n && c < 100; c++) {
            std::cin >> pcbGrid[r][c];
        }
    }

    double weightMatrix[100][100] = {{0}};
    PathNode* result = findPCBPath(pcbGrid, m, n, startX, startY, exitX, exitY, weightMatrix, mode);
    outputPathResult(result);

    // Also verify populated graph weight matrix by reporting active edge count
    int totalVertices = (m > 0 && n > 0) ? std::min(m * n, 100) : 0;
    int edgeCount = 0;
    for (int i = 0; i < totalVertices; i++) {
        for (int j = 0; j < totalVertices; j++) {
            if (weightMatrix[i][j] > 0.0) {
                edgeCount++;
            }
        }
    }
    std::cout << "Graph Edges: " << edgeCount << "\n";
    return 0;
}
