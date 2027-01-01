// measuring in the 3D view: exact points under a ray (mesh, carved stock, design), and the numbers between two of them.
#pragma once
#include <string>

#include "z1cam/design.hpp"
#include "z1cam/stl.hpp"
#include "z1cam/stocksim.hpp"

namespace z1 {

struct Measure {
    double dx = 0, dy = 0, dz = 0;  // absolute differences (mm)
    double dist = 0;                // straight through space
    double flat = 0;                // seen from above (X and Y only)
};
Measure measure(const V3& a, const V3& b);

// Nearest hit of the ray o + t*d (t > 0) with the mesh. `face` = the triangle hit.
bool ray_mesh(const Mesh& m, const V3& o, const V3& d, V3& hit, int* face = nullptr);
// A point on triangle `face` pulled to that triangle's nearest corner, else its nearest edge, when closer than `tol` mm.
V3 snap_to_triangle(const Mesh& m, int face, const V3& p, double tol);
// First hit with a simulated stock (top surface and the walls of its cells). Cells of air are passed.
bool ray_stock(const SimResult& s, const V3& o, const V3& d, V3& hit);
// The design point nearest to (x, y) within `tol` mm: circle centres and corners first, then the nearest place on a line. `what` names it.
bool snap_to_design(const Design& ds, double x, double y, double tol, V3& hit, std::string* what = nullptr);

}  // namespace z1
