#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <iostream>
#include "../submission/Algo.h"

inline void printPath(PathNode* head, bool showProb = false) {
    std::cout << "Solution Path:\n";
    while (head != nullptr) {
        std::cout << "Node: " << head->name
                  << " | f: " << head->f
                  << " | g: " << head->g
                  << " | h: " << head->h;
        if (showProb) {
            std::cout << " | pSafe: " << head->pSafe;
        }
        std::cout << "\n";
        head = head->next;
    }
}

inline void outputPathResult(PathNode* head, bool showProb = false) {
    if (head == nullptr) {
        std::cout << "No path found\n";
    } else {
        printPath(head, showProb);
        freePath(head);
    }
}

#endif
