#include "../src/Algo.h"
using namespace std;

int main(){
    double mapGrid[100][100] = {
        {0, 1, 2, 0},
        {1, 0, 1, 5},
        {2, 1, 0, 1},
        {0, 5, 1, 0}
    };
    int degree[100] = {0};
    double costMatrix[100][100] = {0};
    calculate_degree(mapGrid, degree);
    calculate_cost(mapGrid, costMatrix, degree);
    cout << "Cost Matrix:\n";
    for (int i = 0; i < 4; i++){
        for (int j = 0; j < 4; j++){
            cout << costMatrix[i][j] << " ";
        }
        cout << endl;
    }
    return 0;
}