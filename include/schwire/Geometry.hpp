#ifndef SCHWIRE_GEOMETRY_HPP
#define SCHWIRE_GEOMETRY_HPP

#include <cstdint>
#include <cmath>
#include <functional>

// schwire - orthogonal auto-router for schematic / P&ID wire routing.
//
// Two coordinate spaces live here on purpose:
//   * Point  - INTEGER grid-cell coordinates. The router thinks in cells.
//   * Point2 - DOUBLE world coordinates (millimetres, pixels, whatever the
//              diagram uses). Components and hand-drawn any-angle lines are
//              given in world space and rasterised onto the grid later.
namespace schwire {

// ---------------------------------------------------------------------------
// Integer grid coordinate
// ---------------------------------------------------------------------------
struct Point {
    int x = 0;
    int y = 0;

    constexpr Point() = default;
    constexpr Point(int x_, int y_) : x(x_), y(y_) {}

    constexpr bool operator==(const Point& o) const { return x == o.x && y == o.y; }
    constexpr bool operator!=(const Point& o) const { return !(*this == o); }

    constexpr Point operator+(const Point& o) const { return {x + o.x, y + o.y}; }
    constexpr Point operator-(const Point& o) const { return {x - o.x, y - o.y}; }
};

// Manhattan (L1) distance - the natural metric for orthogonal routing.
inline int manhattan(const Point& a, const Point& b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

// The four orthogonal moves. Ordering is stable so search results are
// deterministic. Kept as an enum + table so bend detection is trivial later.
enum class Dir : std::uint8_t { East = 0, North = 1, West = 2, South = 3, None = 4 };

inline Point step(Dir d) {
    switch (d) {
        case Dir::East:  return { 1,  0};
        case Dir::North: return { 0,  1};
        case Dir::West:  return {-1,  0};
        case Dir::South: return { 0, -1};
        default:         return { 0,  0};
    }
}

inline Dir opposite(Dir d) {
    return d == Dir::None ? Dir::None
                          : static_cast<Dir>((static_cast<int>(d) + 2) % 4);
}

// Direction of the unit step from `from` to an orthogonally-adjacent `to`.
// Returns Dir::None if the two points are not 4-neighbours.
Dir dirBetween(const Point& from, const Point& to);

// ---------------------------------------------------------------------------
// World coordinate (floating point)
// ---------------------------------------------------------------------------
struct Point2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Point2() = default;
    constexpr Point2(double x_, double y_) : x(x_), y(y_) {}
};

// Axis-aligned rectangle in world space. Used for component / symbol bodies
// that wires must route around. Stored as min/max corners (min <= max).
struct Rect {
    Point2 min;
    Point2 max;

    constexpr Rect() = default;
    Rect(Point2 a, Point2 b)
        : min{std::fmin(a.x, b.x), std::fmin(a.y, b.y)},
          max{std::fmax(a.x, b.x), std::fmax(a.y, b.y)} {}

    double width()  const { return max.x - min.x; }
    double height() const { return max.y - min.y; }

    bool contains(const Point2& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
};

// A hand-drawn line of arbitrary angle. The router never emits these; it only
// treats existing ones as obstacles (rasterised onto the grid in step 2).
struct Segment {
    Point2 a;
    Point2 b;

    constexpr Segment() = default;
    constexpr Segment(Point2 a_, Point2 b_) : a(a_), b(b_) {}
};

} // namespace schwire

// Hash so Point can key unordered_map/set (needed by the A* frontier).
template <>
struct std::hash<schwire::Point> {
    std::size_t operator()(const schwire::Point& p) const noexcept {
        // Pack two 32-bit ints into one 64-bit key, then mix.
        std::uint64_t k = (static_cast<std::uint32_t>(p.x) * 0x100000000ULL)
                        |  static_cast<std::uint32_t>(p.y);
        k ^= k >> 33; k *= 0xff51afd7ed558ccdULL; k ^= k >> 33;
        return static_cast<std::size_t>(k);
    }
};

#endif // SCHWIRE_GEOMETRY_HPP
