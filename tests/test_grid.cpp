#include "schwire/Grid.hpp"

#include <cassert>

using namespace schwire;

int main() {
    // 21x21 nodes: world (0,0)..(20,20), pitch 1.
    RoutingGrid g{Rect{{0, 0}, {20, 20}}, 1.0};
    assert(g.width() == 21 && g.height() == 21);

    // --- snapping ---------------------------------------------------------
    assert((g.snap({3.4, 5.6}) == Point{3, 6}));
    assert((g.snap({-2.0, 99.0}) == Point{0, 20}));   // clamped
    assert(g.toWorld({3, 6}).x == 3.0 && g.toWorld({3, 6}).y == 6.0);

    // --- component body: pins on the edge ---------------------------------
    g.addComponent(Rect{{5, 5}, {10, 10}});
    assert(g.isBlocked({7, 7}));                       // interior impassable
    assert(!g.isBlocked({5, 7}));                      // edge node (pin) free
    assert(g.canMove({5, 7}, Dir::West));              // pin escapes outward
    assert(!g.canMove({5, 7}, Dir::East));             // ...but not inward
    assert(!g.canMove({5, 6}, Dir::North));            // no running along outline
    assert(!g.canMove({6, 5}, Dir::East));             // (any side)

    // --- manual horizontal line on a grid row ------------------------------
    g.addSegment({{2, 15}, {8, 15}});
    assert(!g.canMove({3, 15}, Dir::East));            // no parallel overlap
    assert(g.canMove({3, 14}, Dir::North));            // crossing is allowed

    // --- manual horizontal line BETWEEN grid rows --------------------------
    // Occupies both neighbouring rows: nothing runs closer than one pitch.
    g.addSegment({{2, 17.5}, {8, 17.5}});
    assert(!g.canMove({3, 17}, Dir::East));
    assert(!g.canMove({3, 18}, Dir::East));
    assert(g.canMove({3, 16}, Dir::North));            // still crossable

    // --- manual diagonal line ----------------------------------------------
    // Marks dominant-axis edges along its staircase, stays crossable.
    g.addSegment({{12, 12}, {18, 15}});                // shallow diagonal
    assert(!g.canMove({14, 13}, Dir::East));           // can't ride along it
    assert(g.canMove({14, 12}, Dir::North));           // can cross it

    // --- routed wires reserve their edges ----------------------------------
    g.occupyPath({{0, 0}, {1, 0}, {2, 0}, {2, 1}});
    assert(!g.canMove({0, 0}, Dir::East));             // edge taken
    assert(!g.canMove({2, 0}, Dir::North));
    assert(g.canMove({0, 1}, Dir::East));              // parallel, 1 pitch away
    assert(g.canMove({1, 0}, Dir::North));             // perpendicular crossing

    return 0;
}
