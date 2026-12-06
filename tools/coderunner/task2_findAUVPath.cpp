#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

struct PathNode {
    std::string name;
    double f;
    double g;
    double h;
    double pSafe;
    PathNode* next;
};

PathNode* createPathNode(const std::string& name, double f, double g, double h,
                         PathNode* next = nullptr, double pSafe = 1.0) {
    PathNode* node = new PathNode;
    node->name = name;
    node->f = f;
    node->g = g;
    node->h = h;
    node->pSafe = pSafe;
    node->next = next;
    return node;
}

void freePath(PathNode* head) {
    while (head != nullptr) {
        PathNode* nextNode = head->next;
        delete head;
        head = nextNode;
    }
}


// SHARED ENGINE (Constants, Min-Heap, Tie-Breaking Comparator, Generic A*)
// ============================================================================
namespace {

const double INF = 1e18;
const double EPS = 1e-9;
const int MAX_NODES = 100; // A1: Tasks 1-3 use fixed 100x100 matrices.

// A2: An edge u -> v exists iff its weight is strictly positive.
inline bool hasEdge(double weight) {
    return weight > 0.0;
}

struct HeapEntry {
    double f;
    double g;
    double h;
    int state;
};

// R8: Single shared tie-breaking comparator for all tasks.
// Returns true if entry 'a' has higher priority (should be popped before 'b').
// Order: smaller f, then smaller h, then smaller state index.
bool isHigherPriority(const HeapEntry& a, const HeapEntry& b) {
    if (std::fabs(a.f - b.f) > EPS) {
        return a.f < b.f;
    }
    if (std::fabs(a.h - b.h) > EPS) {
        return a.h < b.h;
    }
    return a.state < b.state;
}

// Custom binary min-heap backed by std::vector (R1: <queue> is forbidden).
class BinaryMinHeap {
public:
    bool empty() const {
        return data_.empty();
    }

    void push(const HeapEntry& entry) {
        data_.push_back(entry);
        siftUp(data_.size() - 1);
    }

    HeapEntry pop() {
        HeapEntry top = data_[0];
        data_[0] = data_.back();
        data_.pop_back();
        if (!data_.empty()) {
            siftDown(0);
        }
        return top;
    }

private:
    std::vector<HeapEntry> data_;

    void siftUp(std::size_t idx) {
        while (idx > 0) {
            std::size_t parent = (idx - 1) / 2;
            if (isHigherPriority(data_[idx], data_[parent])) {
                std::swap(data_[idx], data_[parent]);
                idx = parent;
            } else {
                break;
            }
        }
    }

    void siftDown(std::size_t idx) {
        std::size_t n = data_.size();
        while (true) {
            std::size_t left = 2 * idx + 1;
            std::size_t right = 2 * idx + 2;
            std::size_t best = idx;

            if (left < n && isHigherPriority(data_[left], data_[best])) {
                best = left;
            }
            if (right < n && isHigherPriority(data_[right], data_[best])) {
                best = right;
            }
            if (best != idx) {
                std::swap(data_[idx], data_[best]);
                idx = best;
            } else {
                break;
            }
        }
    }
};

// Generic A* search engine shared across all tasks.
// Supports re-opening via lazy deletion (A7) and stops when a goal state is popped.
template <typename Adapter>
PathNode* runAStar(int numStates,
                   int startState,
                   const Adapter& adapter,
                   std::vector<int>* outStates = nullptr) {
    if (numStates <= 0 || startState < 0 || startState >= numStates) {
        return nullptr;
    }

    std::vector<double> bestG(numStates, INF);
    std::vector<double> bestH(numStates, 0.0);
    std::vector<int> parent(numStates, -1);

    double startH = adapter.heuristic(startState);
    bestG[startState] = 0.0;
    bestH[startState] = startH;

    BinaryMinHeap openSet;
    openSet.push({startH, 0.0, startH, startState});

    int goalState = -1;

    while (!openSet.empty()) {
        HeapEntry cur = openSet.pop();

        // Lazy deletion: ignore stale heap entries that have a worse g than bestG.
        if (cur.g > bestG[cur.state] + EPS) {
            continue;
        }

        // First time a goal state is popped, we have our path (A7).
        if (adapter.isGoal(cur.state)) {
            goalState = cur.state;
            break;
        }

        // Expand outgoing transitions from cur.state.
        adapter.forEachNeighbor(cur.state, [&](int nextState, double stepCost) {
            double tentativeG = cur.g + stepCost;
            // Relax if strictly cheaper (by EPS) than any previously known path.
            if (tentativeG < bestG[nextState] - EPS) {
                double nextH = adapter.heuristic(nextState);
                bestG[nextState] = tentativeG;
                bestH[nextState] = nextH;
                parent[nextState] = cur.state;
                openSet.push({tentativeG + nextH, tentativeG, nextH, nextState});
            }
        });
    }

    if (goalState == -1) {
        return nullptr;
    }

    // Reconstruct state sequence from goal back to start, then reverse to start -> goal.
    std::vector<int> pathStates;
    for (int s = goalState; s != -1; s = parent[s]) {
        pathStates.push_back(s);
    }
    std::reverse(pathStates.begin(), pathStates.end());

    if (outStates != nullptr) {
        *outStates = pathStates;
    }

    // Materialize the PathNode singly linked list in start -> goal order (R6).
    PathNode* head = nullptr;
    PathNode* tail = nullptr;
    for (std::size_t i = 0; i < pathStates.size(); ++i) {
        int curState = pathStates[i];
        int prevState = (i == 0) ? -1 : pathStates[i - 1];
        double gVal = bestG[curState];
        double hVal = bestH[curState];
        double fVal = gVal + hVal;

        PathNode* node = createPathNode(adapter.formatName(curState, prevState), fVal, gVal, hVal, nullptr);
        if (head == nullptr) {
            head = node;
            tail = node;
        } else {
            tail->next = node;
            tail = node;
        }
    }

    return head;
}


// TASK 2 HELPERS: AUV Submarine Navigation in 3D Space
// ============================================================================

// R9: Isolated naming helper for Task 2 — LMS format "(x,y,z)".
std::string formatNameAUV(int coords[100][3], int node) {
    return "(" + std::to_string(coords[node][0]) + "," +
           std::to_string(coords[node][1]) + "," +
           std::to_string(coords[node][2]) + ")";
}

// 3D spatial heuristic for Task 2.
// Mode 1: Manhattan, Mode 2: Euclidean, Mode 3: Chebyshev. Invalid falls back to Mode 1.
double heuristicAUV(int coords[100][3], int node, int goal, int mode) {
    double dx = std::fabs(static_cast<double>(coords[node][0] - coords[goal][0]));
    double dy = std::fabs(static_cast<double>(coords[node][1] - coords[goal][1]));
    double dz = std::fabs(static_cast<double>(coords[node][2] - coords[goal][2]));

    if (mode == 2) {
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    if (mode == 3) {
        return std::max(dx, std::max(dy, dz));
    }
    // Mode 1 (and fallback for any invalid mode): 3D Manhattan.
    return dx + dy + dz;
}

struct AUVAdapter {
    double (*weightMatrix)[100];
    int (*coords)[3];
    int goalPoint;
    int mode;

    bool isGoal(int state) const {
        return state == goalPoint;
    }

    double heuristic(int state) const {
        return heuristicAUV(coords, state, goalPoint, mode);
    }

    template <typename Callback>
    void forEachNeighbor(int u, Callback&& visit) const {
        for (int v = 0; v < MAX_NODES; ++v) {
            if (v != u && hasEdge(weightMatrix[u][v])) {
                // Vertical water-pressure depth penalty using floating-point division.
                double depthDiff = std::fabs(static_cast<double>(coords[v][2] - coords[u][2]));
                double cost = weightMatrix[u][v] * (1.0 + depthDiff / 100.0);
                visit(v, cost);
            }
        }
    }

    std::string formatName(int state, int /*prevState*/) const {
        return formatNameAUV(coords, state);
    }
};

} // namespace


// TASK 2: AUV Submarine Navigation in 3D Space
// ============================================================================
PathNode* findAUVPath(double weightMatrix[100][100], int coords[100][3],
                      int startPoint, int goalPoint, int mode) {
    if (startPoint < 0 || startPoint >= MAX_NODES || goalPoint < 0 || goalPoint >= MAX_NODES) {
        return nullptr;
    }
    if (mode != 1 && mode != 2 && mode != 3) {
        return nullptr;
    }

    AUVAdapter adapter;
    adapter.weightMatrix = weightMatrix;
    adapter.coords = coords;
    adapter.goalPoint = goalPoint;
    adapter.mode = mode;

    return runAStar(MAX_NODES, startPoint, adapter);
}

