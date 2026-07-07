#ifndef SCHWIRE_GRID_HPP
#define SCHWIRE_GRID_HPP

#include "schwire/Geometry.hpp"

#include <vector>

namespace schwire {

// RoutingGrid - the obstacle / occupancy model the router searches over.
//
// The grid is a lattice of NODES at world positions origin + (i,j)*pitch;
// auto-routed wires travel along the EDGES between adjacent nodes, so every
// emitted vertex is snapped to the grid by construction.
//
// Occupancy rules (per the schematic conventions):
//   * Crossing is allowed: two wires may pass through the same node as long
//     as they use perpendicular edges there.
//   * Parallel segments keep a minimal distance: an edge can carry at most
//     one wire, so collinear/parallel runs are forced onto distinct grid
//     lines - i.e. at least one pitch apart.
//   * Component bodies block their strictly-interior nodes; their outline
//     edges are marked occupied. Pins therefore sit on free edge nodes and
//     escape perpendicular to the outline.
//   * Manual (hand-drawn, possibly any-angle) lines occupy the grid edges
//     of their dominant axis along their length: an auto wire cannot run
//     alongside them closer than one pitch, but may cross them.
class RoutingGrid {
public:
    // Grid covering `bounds`, one node every `pitch` world units.
    RoutingGrid(const Rect& bounds, double pitch);

    int width()  const { return width_;  }   // nodes per row
    int height() const { return height_; }   // nodes per column
    double pitch() const { return pitch_; }

    bool inBounds(const Point& p) const {
        return p.x >= 0 && p.x < width_ && p.y >= 0 && p.y < height_;
    }

    // World <-> grid. snap() rounds to the nearest node and clamps to bounds.
    Point  snap(const Point2& w) const;
    Point2 toWorld(const Point& n) const;

    // --- Obstacle population -------------------------------------------
    // Component body: interior nodes become impassable, outline edges are
    // occupied so wires cannot run along the border (pins escape outward).
    void addComponent(const Rect& body);

    // Hand-drawn line (any angle). Occupies dominant-axis edges along its
    // length; when it runs between two grid lines both neighbours are
    // marked, preserving the minimal parallel distance.
    void addSegment(const Segment& s);

    // Reserve the edges under an auto-routed wire so later nets keep their
    // distance. `nodes` must be a chain of 4-adjacent grid nodes.
    void occupyPath(const std::vector<Point>& nodes);

    // --- Queries used by the pathfinder --------------------------------
    bool isBlocked(const Point& n) const;
    // Is the edge leaving `from` in direction `d` unoccupied? (No bounds
    // check on the far node - use canMove() for the full test.)
    bool edgeFree(const Point& from, Dir d) const;
    // Full step test: target in bounds, target node passable, edge free.
    bool canMove(const Point& from, Dir d) const;

private:
    std::size_t idx(int i, int j) const { return static_cast<std::size_t>(j) * width_ + i; }
    void setHEdge(int i, int j);   // edge (i,j)-(i+1,j), range-checked
    void setVEdge(int i, int j);   // edge (i,j)-(i,j+1), range-checked

    int width_  = 0;
    int height_ = 0;
    Point2 origin_;
    double pitch_ = 1.0;

    std::vector<std::uint8_t> blocked_;   // per node
    std::vector<std::uint8_t> hEdge_;     // per node: edge to its East
    std::vector<std::uint8_t> vEdge_;     // per node: edge to its North
};

} // namespace schwire

#endif // SCHWIRE_GRID_HPP
