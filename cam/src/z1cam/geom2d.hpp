// 2D geometry for 2D CNC operations: regions (polygons with holes), offsets, and fast region
// queries. Built on Boost.Geometry (header-only, Boost Software License, from the local deps
// build). Units mm, X right, Y up (back), same as G-code work coordinates.
#pragma once
#include <string>
#include <vector>

#if defined(_MSC_VER)
#pragma warning(push, 0)
#endif
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/linestring.hpp>
#include <boost/geometry/geometries/multi_linestring.hpp>
#include <boost/geometry/geometries/multi_polygon.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace z1 {

namespace bg = boost::geometry;
using P2 = bg::model::d2::point_xy<double>;
using Poly = bg::model::polygon<P2>;  // clockwise outer ring, counter-clockwise holes, closed rings
using MPoly = bg::model::multi_polygon<Poly>;
using Line = bg::model::linestring<P2>;
using MLine = bg::model::multi_linestring<Line>;
using Path2 = std::vector<P2>;  // polyline; a closed ring repeats its first point at the end

// Max distance between an offset's true arcs and their chords (mm).
constexpr double kArcTol = 0.002;

// Region from closed rings with the even-odd rule (nested rings become holes).
MPoly region_from_rings(const std::vector<Path2>& rings);
// Offset a region outward (d > 0) or inward (d < 0), round joins.
MPoly offset(const MPoly& m, double d);
// Everything within r of the lines (round ends).
MPoly buffer_lines(const MLine& lines, double r);
MPoly unite(const MPoly& a, const MPoly& b);
MPoly subtract(const MPoly& a, const MPoly& b);
// Boundary rings of a region: outer rings clockwise, holes counter-clockwise, each closed.
std::vector<Path2> boundary_rings(const MPoly& m);
double path_length(const Path2& p);
double area(const MPoly& m);

// Where a 2D operation may remove material, and to what depth (the guard's 2D target).
struct Allowed2D {
    MPoly region;
    double depth = 0;  // mm below the stock top
    std::string op;
};

// Inside test and distance-to-boundary queries on a fixed region (uniform grid of its edges).
class RegionIndex {
public:
    RegionIndex() = default;
    explicit RegionIndex(const MPoly& m, double cell = 2.0);
    bool empty() const { return m_segs.empty(); }
    bool inside(double x, double y) const;
    // distance from (x, y) to the region boundary, capped at max_d
    double boundary_dist(double x, double y, double max_d) const;

private:
    struct Seg { double ax, ay, bx, by; };
    std::vector<Seg> m_segs;
    double m_x0 = 0, m_y0 = 0, m_cell = 2;
    int m_nx = 0, m_ny = 0;
    std::vector<std::vector<int>> m_cells;  // segments touching each cell
    std::vector<std::vector<int>> m_rows;   // segments spanning each row (for the crossing test)
};

}  // namespace z1
