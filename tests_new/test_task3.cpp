#include "common.h"

int main() {
    int n, startPoint, goalPoint, mode;
    double lambda;
    if (!(std::cin >> n >> startPoint >> goalPoint >> lambda >> mode)) {
        return 1;
    }

    int coords[100][2] = {{0}};
    for (int i = 0; i < n && i < 100; i++) {
        std::cin >> coords[i][0] >> coords[i][1];
    }

    double distMatrix[100][100] = {{0}};
    for (int i = 0; i < n && i < 100; i++) {
        for (int j = 0; j < n && j < 100; j++) {
            std::cin >> distMatrix[i][j];
        }
    }

    double riskMatrix[100][100] = {{0}};
    for (int i = 0; i < n && i < 100; i++) {
        for (int j = 0; j < n && j < 100; j++) {
            std::cin >> riskMatrix[i][j];
        }
    }

    PathNode* result = findProbabilisticPath(distMatrix, riskMatrix, coords,
                                             startPoint, goalPoint, lambda, mode);
    outputPathResult(result, true);
    return 0;
}
