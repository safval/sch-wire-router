#include "schwire/Geometry.hpp"

namespace schwire {

Dir dirBetween(const Point& from, const Point& to) {
    const int dx = to.x - from.x;
    const int dy = to.y - from.y;
    if (dx ==  1 && dy ==  0) return Dir::East;
    if (dx == -1 && dy ==  0) return Dir::West;
    if (dx ==  0 && dy ==  1) return Dir::North;
    if (dx ==  0 && dy == -1) return Dir::South;
    return Dir::None;
}

} // namespace schwire
