#include "Grid.h"
#include <random>
#include <algorithm>

Grid::Grid() {
    cells.assign(GRID_H, std::vector<CellType>(GRID_W, CellType::EMPTY));
}

bool Grid::isInBounds(Vec2i pos) const {
    return pos.x >= 0 && pos.x < GRID_W && pos.y >= 0 && pos.y < GRID_H;
}

bool Grid::isWalkable(Vec2i pos) const {
    if (!isInBounds(pos)) return false;
    std::lock_guard<std::mutex> lock(mtx);
    return cells[pos.y][pos.x] != CellType::OBSTACLE;
}

CellType Grid::getCell(Vec2i pos) const {
    if (!isInBounds(pos)) return CellType::OBSTACLE;
    std::lock_guard<std::mutex> lock(mtx);
    return cells[pos.y][pos.x];
}

void Grid::setCell(Vec2i pos, CellType type) {
    if (!isInBounds(pos)) return;
    std::lock_guard<std::mutex> lock(mtx);
    cells[pos.y][pos.x] = type;
}

void Grid::generateObstacles(int count, const std::vector<Vec2i>& reserved) {
    std::mt19937 rng{std::random_device{}()};
    std::uniform_int_distribution<int> dx(0, GRID_W - 1);
    std::uniform_int_distribution<int> dy(0, GRID_H - 1);

    auto isReserved = [&](Vec2i p) {
        return std::any_of(reserved.begin(), reserved.end(),
                           [&](const Vec2i& r) { return r == p; });
    };

    int placed = 0, attempts = 0;
    while (placed < count && attempts < count * 20) {
        Vec2i p{dx(rng), dy(rng)};
        if (!isReserved(p)) {
            setCell(p, CellType::OBSTACLE);
            ++placed;
        }
        ++attempts;
    }
}
