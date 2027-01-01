// 2D design input (SVG) for 2D CNC jobs: shapes as closed rings (regions) and open lines, in mm,
// Y up, placed on the stock.
#pragma once
#include <string>
#include <vector>

#include "z1cam/geom2d.hpp"

namespace z1 {

struct Shape2 {
    int id = 0;               // 1-based, in file order
    std::string name;         // SVG id if present, else "shape N"
    std::vector<Path2> rings; // closed subpaths
    std::vector<Path2> lines; // open subpaths
    MPoly region;             // even-odd region of the rings (empty for line art)
    bool circle = false;      // a closed ring that is a circle (within 0.5 % / 0.02 mm)
    double cx = 0, cy = 0, r = 0;
    double x0 = 0, y0 = 0, x1 = 0, y1 = 0;  // bounding box
};

struct Design {
    std::string path;
    double width = 0, height = 0;  // SVG document size (mm)
    double dx = 0, dy = 0;         // translation applied by place_design
    std::vector<Shape2> shapes;
    std::vector<std::string> notes;
    double x0 = 0, y0 = 0, x1 = 0, y1 = 0;  // bounding box of all shapes
};

// Load an SVG; curves are flattened to within `tol` mm. Throws on unreadable files.
Design load_svg(const std::string& path, double tol = 0.01);
// Load an ASCII DXF (LINE, ARC, CIRCLE, LWPOLYLINE, POLYLINE, SPLINE, ELLIPSE); segments are chained
// into closed loops (each loop one shape) and open lines. $INSUNITS is honoured.
Design load_dxf(const std::string& path, double tol = 0.01);
// By file extension (.dxf -> DXF, else SVG).
Design load_design(const std::string& path);
// Regions, bounding boxes and circle detection after loading (shared by the readers).
Design finish_design(Design d);

// placement: "centre" (shapes' bounding box centred on the stock) or "origin" (the SVG document's
// bottom-left corner at the stock's front-left corner).
void place_design(Design& d, double L, double W, const std::string& placement);

const Shape2* find_shape(const Design& d, int id);

}  // namespace z1
