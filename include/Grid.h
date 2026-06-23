#pragma once
#include "Common.h"
#include <vector>
#include <mutex>

class Grid {
public:
    Grid();

    bool     isInBounds(Vec2i pos) const;
    bool     isWalkable(Vec2i pos) const;
    CellType getCell(Vec2i pos) const;
    void     setCell(Vec2i pos, CellType type);
    void     generateObstacles(int count, const std::vector<Vec2i>& reserved);

    int getWidth()  const { return GRID_W; }
    int getHeight() const { return GRID_H; }

    mutable std::mutex mtx;

private:
    std::vector<std::vector<CellType>> cells;
};
