#ifndef SCHWIRE_PATHFINDER_HPP
#define SCHWIRE_PATHFINDER_HPP

#include "schwire/Geometry.hpp"
#include "schwire/Grid.hpp"

#include <vector>

namespace schwire {

// Cost model for a single route. Integer costs keep the search exact.
struct PathCosts {
    int step = 1;   // cost of moving one grid pitch
    int bend = 4;   // extra cost of a 90-degree turn; raise for straighter,
                    // "schematic-looking" wires, 0 for pure shortest path
};

// Route one wire from `start` to `goal` over the grid with A*.
//
// The search state is (node, arrival direction), not just the node - that is
// what lets a turn be charged `costs.bend` on top of the per-step cost. The
// Manhattan-distance heuristic stays admissible because bends only ever add
// cost, so the first path found is optimal for this cost model.
//
// Returns the chain of grid nodes start..goal (every consecutive pair
// 4-adjacent), or an empty vector if no route exists. The path is NOT
// reserved on the grid - call grid.occupyPath() with the result to make
// later nets keep their distance.
std::vector<Point> findPath(const RoutingGrid& grid,
                            const Point& start,
                            const Point& goal,
                            const PathCosts& costs = {});

// Collapse collinear runs of a node chain down to its corner vertices:
// first node, every 90-degree turn, last node. A straight wire becomes two
// points, an L-shape three. The input chain is what findPath() returns;
// keep the full chain around if you still need grid.occupyPath().
std::vector<Point> simplifyPath(const std::vector<Point>& nodes);

} // namespace schwire

#endif // SCHWIRE_PATHFINDER_HPP
