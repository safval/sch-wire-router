#include "schwire/Grid.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace schwire {

namespace {
// Tolerance (in grid units) for "lies exactly on a grid line" tests, so
// float noise from world->grid division doesn't double-mark neighbours.
constexpr double kGridEps = 1e-6;
} // namespace

RoutingGrid::RoutingGrid(const Rect& bounds, double pitch)
    : origin_(bounds.min), pitch_(pitch) {
    assert(pitch > 0.0);
    width_  = static_cast<int>(std::floor(bounds.width()  / pitch + kGridEps)) + 1;
    height_ = static_cast<int>(std::floor(bounds.height() / pitch + kGridEps)) + 1;
    blocked_.assign(static_cast<std::size_t>(width_) * height_, 0);
    hEdge_.assign(blocked_.size(), 0);
    vEdge_.assign(blocked_.size(), 0);
}

Point RoutingGrid::snap(const Point2& w) const {
    int i = static_cast<int>(std::lround((w.x - origin_.x) / pitch_));
    int j = static_cast<int>(std::lround((w.y - origin_.y) / pitch_));
    i = std::clamp(i, 0, width_ - 1);
    j = std::clamp(j, 0, height_ - 1);
    return {i, j};
}

Point2 RoutingGrid::toWorld(const Point& n) const {
    return {origin_.x + n.x * pitch_, origin_.y + n.y * pitch_};
}

void RoutingGrid::setHEdge(int i, int j) {
    if (i >= 0 && i < width_ - 1 && j >= 0 && j < height_) hEdge_[idx(i, j)] = 1;
}

void RoutingGrid::setVEdge(int i, int j) {
    if (i >= 0 && i < width_ && j >= 0 && j < height_ - 1) vEdge_[idx(i, j)] = 1;
}

void RoutingGrid::addComponent(const Rect& body) {
    // Block nodes strictly inside the body; nodes ON the outline stay free
    // so edge-placed pins remain reachable.
    const double gx0 = (body.min.x - origin_.x) / pitch_;
    const double gx1 = (body.max.x - origin_.x) / pitch_;
    const double gy0 = (body.min.y - origin_.y) / pitch_;
    const double gy1 = (body.max.y - origin_.y) / pitch_;
    const int i0 = std::max(0, static_cast<int>(std::floor(gx0 + kGridEps)) + 1);
    const int i1 = std::min(width_ - 1,  static_cast<int>(std::ceil(gx1 - kGridEps)) - 1);
    const int j0 = std::max(0, static_cast<int>(std::floor(gy0 + kGridEps)) + 1);
    const int j1 = std::min(height_ - 1, static_cast<int>(std::ceil(gy1 - kGridEps)) - 1);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i)
            blocked_[idx(i, j)] = 1;

    // Occupy the outline so wires cannot run along the component border.
    // Pins on the border still escape perpendicular to it.
    addSegment({{body.min.x, body.min.y}, {body.max.x, body.min.y}});   // bottom
    addSegment({{body.min.x, body.max.y}, {body.max.x, body.max.y}});   // top
    addSegment({{body.min.x, body.min.y}, {body.min.x, body.max.y}});   // left
    addSegment({{body.max.x, body.min.y}, {body.max.x, body.max.y}});   // right
}

void RoutingGrid::addSegment(const Segment& s) {
    const double dx = s.b.x - s.a.x;
    const double dy = s.b.y - s.a.y;
    const double len = std::hypot(dx, dy);
    if (len == 0.0) return;

    // Walk the segment in sub-pitch steps and mark the dominant-axis edges
    // underneath each sample. When the line runs strictly between two grid
    // lines, both neighbours are marked so no wire can get closer than one
    // pitch. Perpendicular edges are left free - crossing stays allowed.
    const bool horizontalish = std::abs(dx) >= std::abs(dy);
    const int steps = std::max(1, static_cast<int>(std::ceil(len / (pitch_ * 0.25))));
    for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / steps;
        const double gx = (s.a.x + dx * t - origin_.x) / pitch_;
        const double gy = (s.a.y + dy * t - origin_.y) / pitch_;
        if (horizontalish) {
            const int i = static_cast<int>(std::floor(gx + kGridEps));
            int jLo = static_cast<int>(std::floor(gy));
            int jHi = static_cast<int>(std::ceil(gy));
            if (gy - jLo < kGridEps) jHi = jLo;          // exactly on a row
            else if (jHi - gy < kGridEps) jLo = jHi;
            setHEdge(i, jLo);
            if (jHi != jLo) setHEdge(i, jHi);
        } else {
            const int j = static_cast<int>(std::floor(gy + kGridEps));
            int iLo = static_cast<int>(std::floor(gx));
            int iHi = static_cast<int>(std::ceil(gx));
            if (gx - iLo < kGridEps) iHi = iLo;          // exactly on a column
            else if (iHi - gx < kGridEps) iLo = iHi;
            setVEdge(iLo, j);
            if (iHi != iLo) setVEdge(iHi, j);
        }
    }
}

void RoutingGrid::occupyPath(const std::vector<Point>& nodes) {
    for (std::size_t k = 1; k < nodes.size(); ++k) {
        const Point& a = nodes[k - 1];
        switch (dirBetween(a, nodes[k])) {
            case Dir::East:  setHEdge(a.x,     a.y);     break;
            case Dir::West:  setHEdge(a.x - 1, a.y);     break;
            case Dir::North: setVEdge(a.x,     a.y);     break;
            case Dir::South: setVEdge(a.x,     a.y - 1); break;
            case Dir::None:  assert(false && "occupyPath: nodes not 4-adjacent"); break;
        }
    }
}

bool RoutingGrid::isBlocked(const Point& n) const {
    return blocked_[idx(n.x, n.y)] != 0;
}

bool RoutingGrid::edgeFree(const Point& from, Dir d) const {
    switch (d) {
        case Dir::East:  return hEdge_[idx(from.x,     from.y)]     == 0;
        case Dir::West:  return hEdge_[idx(from.x - 1, from.y)]     == 0;
        case Dir::North: return vEdge_[idx(from.x,     from.y)]     == 0;
        case Dir::South: return vEdge_[idx(from.x,     from.y - 1)] == 0;
        default:         return false;
    }
}

bool RoutingGrid::canMove(const Point& from, Dir d) const {
    const Point to = from + step(d);
    return inBounds(from) && inBounds(to) && !isBlocked(to) && edgeFree(from, d);
}

} // namespace schwire
