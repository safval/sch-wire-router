#include "schwire/Router.hpp"

#include <cassert>

using namespace schwire;

int main() {
    // --- simplifyPath -------------------------------------------------------
    {
        // Straight run -> 2 points.
        std::vector<Point> straight{{0, 5}, {1, 5}, {2, 5}, {3, 5}};
        auto s = simplifyPath(straight);
        assert(s.size() == 2 && (s[0] == Point{0, 5}) && (s[1] == Point{3, 5}));

        // L-shape -> 3 points, corner preserved.
        std::vector<Point> ell{{0, 0}, {1, 0}, {2, 0}, {2, 1}, {2, 2}};
        auto e = simplifyPath(ell);
        assert(e.size() == 3 && (e[1] == Point{2, 0}));

        // Degenerate chains pass through untouched.
        assert(simplifyPath({}).empty());
        assert(simplifyPath({{3, 3}}).size() == 1);
        assert(simplifyPath({{3, 3}, {3, 4}}).size() == 2);
    }

    // --- facade: a small hydraulic-ish diagram --------------------------------
    // World 100x100 mm, 2.5 mm routing pitch; two component bodies with
    // pins on their facing edges plus one hand-drawn diagonal line.
    Router r{Rect{{0, 0}, {100, 100}}, 2.5};
    r.addComponent(Rect{{10, 40}, {30, 60}});    // "pump", right-edge pin
    r.addComponent(Rect{{70, 40}, {90, 60}});    // "valve", left-edge pin
    r.addSegment({{40, 10}, {60, 35}});          // manual any-angle line

    // Net 1: pump out -> valve in (straight shot along y = 50).
    auto w1 = r.route({{30, 50}, {70, 50}});
    assert(w1.ok);
    assert(w1.polyline.size() == 2);             // dead straight
    assert(w1.polyline.front().x == 30.0 && w1.polyline.front().y == 50.0);
    assert(w1.polyline.back().x  == 70.0 && w1.polyline.back().y  == 50.0);

    // Net 2: bottom to top, crossing wire 1 - allowed, and stays snapped.
    auto w2 = r.route({{50, 20}, {50, 80}});
    assert(w2.ok);
    for (const Point2& v : w2.polyline) {        // every vertex on the grid
        assert(v.x == 2.5 * static_cast<int>(v.x / 2.5 + 0.5));
        assert(v.y == 2.5 * static_cast<int>(v.y / 2.5 + 0.5));
    }

    // Net 3: same row as wire 1 - must detour, not overlap (>= 1 pitch away).
    auto w3 = r.route({{5, 50}, {95, 50}});
    assert(w3.ok);
    bool detoured = false;
    for (std::size_t k = 1; k < w3.nodes.size(); ++k)
        if (w3.nodes[k].y != w3.nodes[k - 1].y) detoured = true;
    assert(detoured);

    // Net 4: endpoint buried inside a component body - fails cleanly.
    auto w4 = r.route({{20, 50}, {95, 80}});
    assert(!w4.ok && w4.polyline.empty());

    // routeAll keeps order and reports per-net status.
    Router r2{Rect{{0, 0}, {100, 100}}, 2.5};
    r2.addComponent(Rect{{10, 40}, {30, 60}});
    auto wires = r2.routeAll({
        {{30, 50}, {70, 50}},
        {{20, 50}, {70, 80}},                    // inside body -> fails
        {{50, 20}, {50, 80}},
    });
    assert(wires.size() == 3);
    assert(wires[0].ok && !wires[1].ok && wires[2].ok);

    return 0;
}
