#include "schwire/Router.hpp"

namespace schwire {

RoutedWire Router::route(const Net& net, const PathCosts& costs) {
    RoutedWire wire;
    const Point start = grid_.snap(net.from);
    const Point goal  = grid_.snap(net.to);

    wire.nodes = findPath(grid_, start, goal, costs);
    if (wire.nodes.empty()) return wire;   // ok stays false

    grid_.occupyPath(wire.nodes);          // later nets keep their distance

    for (const Point& n : simplifyPath(wire.nodes))
        wire.polyline.push_back(grid_.toWorld(n));
    wire.ok = true;
    return wire;
}

std::vector<RoutedWire> Router::routeAll(const std::vector<Net>& nets,
                                         const PathCosts& costs) {
    std::vector<RoutedWire> wires;
    wires.reserve(nets.size());
    for (const Net& net : nets)
        wires.push_back(route(net, costs));
    return wires;
}

} // namespace schwire
