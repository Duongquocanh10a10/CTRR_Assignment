#include "common.h"

int main() {
    int n, startPoint, goalPoint, mode;
    if (!(std::cin >> n >> startPoint >> goalPoint >> mode)) {
        return 1;
    }

    int coords[100][3] = {{0}};
    for (int i = 0; i < n && i < 100; i++) {
        std::cin >> coords[i][0] >> coords[i][1] >> coords[i][2];
    }

    double weightMatrix[100][100] = {{0}};
    for (int i = 0; i < n && i < 100; i++) {
        for (int j = 0; j < n && j < 100; j++) {
            std::cin >> weightMatrix[i][j];
        }
    }

    PathNode* result = findAUVPath(weightMatrix, coords, startPoint, goalPoint, mode);
    outputPathResult(result);
    return 0;
}
