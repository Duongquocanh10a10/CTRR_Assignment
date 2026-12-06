#include "common.h"

int main() {
    int m, n, startX, startY, goalX, goalY, mode;
    if (!(std::cin >> m >> n >> startX >> startY >> goalX >> goalY >> mode)) {
        return 1;
    }

    int mapGrid[100][100] = {{0}};
    for (int r = 0; r < m && r < 100; r++) {
        for (int c = 0; c < n && c < 100; c++) {
            std::cin >> mapGrid[r][c];
        }
    }

    PathNode* result = findGamePath(mapGrid, m, n, startX, startY, goalX, goalY, mode);
    outputPathResult(result);
    return 0;
}
