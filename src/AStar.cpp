#include "AStar.h"
#include <queue>
#include <map>
#include <set>
#include <algorithm>
#include <cmath>

using Key = std::pair<int, int>;

struct Node {
    Vec2i pos;
    int   g, f;
    bool operator>(const Node& o) const { return f > o.f; }
};

static Key  makeKey(Vec2i v)         { return {v.x, v.y}; }
static int  heuristic(Vec2i a, Vec2i b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }

std::vector<Vec2i> AStar::findPath(
    const Grid& grid,
    Vec2i start,
    Vec2i goal,
    const std::vector<Vec2i>& blockedCells)
{
    if (!grid.isInBounds(start) || !grid.isInBounds(goal)) return {};
    if (start == goal) return {start};

    // treat other drone positions as walls, but never block the goal itself
    std::set<Key> blocked;
    for (auto& c : blockedCells)
        if (c != goal) blocked.insert(makeKey(c));

    auto walkable = [&](Vec2i pos) -> bool {
        if (pos == goal)
            return grid.isInBounds(pos) && grid.getCell(pos) != CellType::OBSTACLE;
        return grid.isWalkable(pos) && !blocked.count(makeKey(pos));
    };

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    std::map<Key, Key> parent;
    std::map<Key, int> gCost;

    Key sk = makeKey(start);
    parent[sk] = {-1, -1};
    gCost[sk]  = 0;
    open.push({start, 0, heuristic(start, goal)});

    const Vec2i dirs[4] = {{0,1},{0,-1},{1,0},{-1,0}};
    bool found = false;

    while (!open.empty()) {
        Node cur = open.top(); open.pop();
        Key  ck  = makeKey(cur.pos);

        if (cur.pos == goal) { found = true; break; }
        if (gCost.count(ck) && cur.g > gCost[ck]) continue;

        for (auto& d : dirs) {
            Vec2i next{cur.pos.x + d.x, cur.pos.y + d.y};
            if (!walkable(next)) continue;

            Key nk = makeKey(next);
            int ng = cur.g + 1;
            if (!gCost.count(nk) || ng < gCost[nk]) {
                gCost[nk]  = ng;
                parent[nk] = ck;
                open.push({next, ng, ng + heuristic(next, goal)});
            }
        }
    }

    if (!found) return {};

    // reconstruct by walking back through parent map
    std::vector<Vec2i> path;
    Key cur = makeKey(goal);
    while (cur.first != -1) {
        path.push_back({cur.first, cur.second});
        auto it = parent.find(cur);
        if (it == parent.end()) break;
        cur = it->second;
    }
    std::reverse(path.begin(), path.end());
    return path;
}
