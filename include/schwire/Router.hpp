#ifndef SCHWIRE_ROUTER_HPP
#define SCHWIRE_ROUTER_HPP

#include "schwire/Geometry.hpp"
#include "schwire/Grid.hpp"
#include "schwire/PathFinder.hpp"

#include <vector>

namespace schwire {

// One connection request, in world coordinates. Endpoints are snapped to
// the nearest grid node; put pins on component edges (see RoutingGrid).
struct Net {
    Point2 from;
    Point2 to;
};

// Result of routing one net.
struct RoutedWire {
    bool ok = false;                // false: no route found (net untouched)
    std::vector<Point>  nodes;      // full grid-node chain (grid coords)
    std::vector<Point2> polyline;   // simplified corner vertices, world
                                    // coords, snapped to the grid - ready
                                    // to draw as an orthogonal polyline
};

// Router - the public facade.
//
//   Router r{diagramBounds, pitch};
//   r.addComponent(pumpBody);          // obstacles first
//   r.addSegment(handDrawnLine);
//   auto wire = r.route({pinA, pinB}); // routes AND reserves the wire
//
// Nets are routed sequentially; each successful route immediately reserves
// its edges on the grid, so later nets cross it freely but keep one pitch
// of parallel distance. Order matters - route the important nets first.
class Router {
public:
    Router(const Rect& bounds, double pitch) : grid_(bounds, pitch) {}

    // Obstacle population (before routing - see RoutingGrid for the rules).
    void addComponent(const Rect& body) { grid_.addComponent(body); }
    void addSegment(const Segment& s)   { grid_.addSegment(s); }

    // Route one net and, on success, reserve it on the grid.
    RoutedWire route(const Net& net, const PathCosts& costs = {});

    // Route several nets in the given order. One failed net does not stop
    // the others; check each result's `ok`.
    std::vector<RoutedWire> routeAll(const std::vector<Net>& nets,
                                     const PathCosts& costs = {});

    const RoutingGrid& grid() const { return grid_; }

private:
    RoutingGrid grid_;
};

} // namespace schwire

#endif // SCHWIRE_ROUTER_HPP
