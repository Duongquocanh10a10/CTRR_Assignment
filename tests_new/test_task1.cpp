#include "common.h"

int main() {
    int n, startNode, goalNode;
    if (!(std::cin >> n >> startNode >> goalNode)) {
        return 1;
    }

    double weightMatrix[100][100] = {{0}};
    for (int i = 0; i < n && i < 100; i++) {
        for (int j = 0; j < n && j < 100; j++) {
            std::cin >> weightMatrix[i][j];
        }
    }

    PathNode* result = findMeshPath(weightMatrix, startNode, goalNode);
    outputPathResult(result);
    return 0;
}
