#include "schwire/PathFinder.hpp"

#include <algorithm>
#include <climits>
#include <queue>

namespace schwire {

namespace {

// One frontier entry. `state` indexes the (node, arrival-dir) lattice.
struct QEntry {
    int f;       // g + heuristic
    int g;       // cost so far
    int state;
};

struct QOrder {
    bool operator()(const QEntry& a, const QEntry& b) const {
        // Min-heap on f; on ties prefer the deeper node (larger g) so the
        // search commits to promising corridors instead of fanning out.
        if (a.f != b.f) return a.f > b.f;
        return a.g < b.g;
    }
};

} // namespace

std::vector<Point> findPath(const RoutingGrid& grid,
                            const Point& start,
                            const Point& goal,
                            const PathCosts& costs) {
    if (!grid.inBounds(start) || !grid.inBounds(goal)) return {};
    if (grid.isBlocked(start) || grid.isBlocked(goal)) return {};
    if (start == goal) return {start};

    const int W = grid.width();
    const int H = grid.height();

    // State = node * 4 + arrival direction (East..South). The start has no
    // arrival direction; it is handled by seeding all four first moves
    // bend-free below.
    const std::size_t nStates = static_cast<std::size_t>(W) * H * 4;
    std::vector<int> gCost(nStates, INT_MAX);
    std::vector<int> parent(nStates, -1);   // previous state; -1 = start

    const auto stateOf = [W](const Point& p, Dir d) {
        return (p.y * W + p.x) * 4 + static_cast<int>(d);
    };
    const auto heuristic = [&](const Point& p) {
        return manhattan(p, goal) * costs.step;
    };

    std::priority_queue<QEntry, std::vector<QEntry>, QOrder> open;

    for (int d = 0; d < 4; ++d) {
        const Dir dir = static_cast<Dir>(d);
        if (!grid.canMove(start, dir)) continue;
        const Point np = start + step(dir);
        const int s = stateOf(np, dir);
        gCost[s] = costs.step;
        open.push({costs.step + heuristic(np), costs.step, s});
    }

    while (!open.empty()) {
        const QEntry top = open.top();
        open.pop();
        if (top.g != gCost[top.state]) continue;   // stale entry

        const Point node{(top.state / 4) % W, (top.state / 4) / W};
        const Dir in = static_cast<Dir>(top.state % 4);

        if (node == goal) {
            // First goal pop is optimal (heuristic is consistent).
            std::vector<Point> path;
            for (int s = top.state; s != -1; s = parent[s])
                path.push_back({(s / 4) % W, (s / 4) / W});
            path.push_back(start);
            std::reverse(path.begin(), path.end());
            return path;
        }

        for (int d = 0; d < 4; ++d) {
            const Dir out = static_cast<Dir>(d);
            if (out == opposite(in)) continue;     // a U-turn never helps
            if (!grid.canMove(node, out)) continue;

            const int ng = top.g + costs.step + (out != in ? costs.bend : 0);
            const Point np = node + step(out);
            const int ns = stateOf(np, out);
            if (ng >= gCost[ns]) continue;
            gCost[ns] = ng;
            parent[ns] = top.state;
            open.push({ng + heuristic(np), ng, ns});
        }
    }

    return {};   // goal unreachable
}

std::vector<Point> simplifyPath(const std::vector<Point>& nodes) {
    if (nodes.size() <= 2) return nodes;
    std::vector<Point> corners;
    corners.push_back(nodes.front());
    for (std::size_t k = 1; k + 1 < nodes.size(); ++k)
        if (dirBetween(nodes[k - 1], nodes[k]) != dirBetween(nodes[k], nodes[k + 1]))
            corners.push_back(nodes[k]);
    corners.push_back(nodes.back());
    return corners;
}

} // namespace schwire
