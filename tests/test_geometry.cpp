#include "schwire/Geometry.hpp"

#include <cassert>
#include <unordered_set>

using namespace schwire;

int main() {
    // Manhattan metric
    assert(manhattan({0, 0}, {3, 4}) == 7);
    assert(manhattan({2, 2}, {2, 2}) == 0);

    // Direction round-trips through step()
    assert(dirBetween({0, 0}, {1, 0}) == Dir::East);
    assert(dirBetween({0, 0}, {0, 1}) == Dir::North);
    assert(dirBetween({5, 5}, {5, 4}) == Dir::South);
    assert(dirBetween({0, 0}, {2, 0}) == Dir::None);  // not adjacent
    for (Dir d : {Dir::East, Dir::North, Dir::West, Dir::South}) {
        Point p{10, 10};
        assert(dirBetween(p, p + step(d)) == d);
    }

    // Point is hashable and usable as a set key
    std::unordered_set<Point> seen;
    seen.insert({1, 2});
    seen.insert({1, 2});
    seen.insert({2, 1});
    assert(seen.size() == 2);

    // Rect normalises its corners and does containment
    Rect r{{4, 4}, {1, 1}};
    assert(r.min.x == 1.0 && r.max.x == 4.0);
    assert(r.contains({2, 3}));
    assert(!r.contains({5, 5}));
    assert(r.width() == 3.0 && r.height() == 3.0);

    return 0;
}
