#include "schwire/PathFinder.hpp"

#include <cassert>
#include <vector>

using namespace schwire;

// Every consecutive pair 4-adjacent and actually traversable on the grid.
static void assertValid(const RoutingGrid& g, const std::vector<Point>& path) {
    assert(!path.empty());
    for (std::size_t k = 1; k < path.size(); ++k) {
        const Dir d = dirBetween(path[k - 1], path[k]);
        assert(d != Dir::None);
        assert(g.canMove(path[k - 1], d));
    }
}

static int countBends(const std::vector<Point>& path) {
    int bends = 0;
    for (std::size_t k = 2; k < path.size(); ++k)
        if (dirBetween(path[k - 2], path[k - 1]) != dirBetween(path[k - 1], path[k]))
            ++bends;
    return bends;
}

int main() {
    const Rect bounds{{0, 0}, {20, 20}};

    // --- trivial cases -----------------------------------------------------
    {
        RoutingGrid g{bounds, 1.0};
        auto p = findPath(g, {4, 4}, {4, 4});
        assert(p.size() == 1 && (p[0] == Point{4, 4}));
    }

    // --- straight run stays straight ----------------------------------------
    {
        RoutingGrid g{bounds, 1.0};
        auto p = findPath(g, {0, 5}, {10, 5});
        assertValid(g, p);
        assert(p.size() == 11);
        assert(countBends(p) == 0);
    }

    // --- L-shaped run uses exactly one corner --------------------------------
    {
        RoutingGrid g{bounds, 1.0};
        auto p = findPath(g, {0, 0}, {5, 5});
        assertValid(g, p);
        assert(p.size() == 11);          // Manhattan-optimal length
        assert(countBends(p) == 1);      // bend penalty kills staircases
    }

    // --- routes around a component body --------------------------------------
    {
        RoutingGrid g{bounds, 1.0};
        g.addComponent(Rect{{6, 4}, {14, 12}});
        auto p = findPath(g, {2, 8}, {18, 8});   // body sits in the way
        assertValid(g, p);
        for (const Point& n : p) assert(!g.isBlocked(n));
        assert(p.size() > 17);           // forced detour, longer than direct
    }

    // --- pin on a component edge escapes and gets routed ----------------------
    {
        RoutingGrid g{bounds, 1.0};
        g.addComponent(Rect{{6, 4}, {14, 12}});
        auto p = findPath(g, {6, 8}, {2, 2});    // start = pin on left edge
        assertValid(g, p);
        assert((p.front() == Point{6, 8}) && (p.back() == Point{2, 2}));
        assert((p[1] == Point{5, 8}));           // only way out is West
    }

    // --- crossing an existing wire is allowed ---------------------------------
    {
        RoutingGrid g{bounds, 1.0};
        std::vector<Point> wire;
        for (int x = 0; x <= 20; ++x) wire.push_back({x, 10});
        g.occupyPath(wire);                       // full-width horizontal wire
        auto p = findPath(g, {5, 2}, {5, 18});    // must cross it
        assertValid(g, p);
        assert(p.size() == 17);
        assert(countBends(p) == 0);               // straight through, no detour
    }

    // --- parallel wire keeps one pitch distance --------------------------------
    {
        RoutingGrid g{bounds, 1.0};
        std::vector<Point> wire;
        for (int x = 4; x <= 16; ++x) wire.push_back({x, 10});
        g.occupyPath(wire);
        auto p = findPath(g, {0, 10}, {20, 10});  // same row as existing wire
        assertValid(g, p);
        for (std::size_t k = 1; k < p.size(); ++k) {
            // Any horizontal move through the occupied span must be off-row.
            if (p[k - 1].y == 10 && p[k].y == 10)
                assert(p[k].x <= 4 || p[k - 1].x >= 16);
        }
    }

    // --- unreachable goal reports failure --------------------------------------
    {
        RoutingGrid g{bounds, 1.0};
        g.addComponent(Rect{{6, 4}, {14, 12}});
        auto p = findPath(g, {2, 2}, {10, 8});    // goal inside the body
        assert(p.empty());
    }

    return 0;
}
