#pragma once
#include "Common.h"
#include "Grid.h"
#include <vector>

class AStar {
public:
    // Returns a path [start … goal] inclusive, or empty if unreachable.
    // blockedCells: treated as temporary obstacles (other drones' positions).
    static std::vector<Vec2i> findPath(
        const Grid&              grid,
        Vec2i                    start,
        Vec2i                    goal,
        const std::vector<Vec2i>& blockedCells = {}
    );
};
