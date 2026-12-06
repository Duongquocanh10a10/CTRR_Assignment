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
    calculate_degree(mapGrid, degree);
    for (int i = 0; i < 4; i++){
        cout << "Degree of node " << i << ": " << degree[i] << endl;
    }
    return 0;
}