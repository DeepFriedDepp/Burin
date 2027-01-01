// 3D convex hull (quickhull) of a point set, for "lay flat" / "place on face" on models that stand on
// separate feet: the hull's faces are the planes the model can rest on.
#pragma once
#include <array>
#include <vector>

#include "z1cam/geom.hpp"

namespace z1 {

struct Hull {
    std::vector<V3> pts;                      // hull vertices (subset of the input)
    std::vector<std::array<int, 3>> tris;     // outward-facing triangles into pts
    bool ok = false;                          // false for fewer than 4 non-coplanar points
};

// Convex hull of `points`; eps 0 = automatic (1e-9 of the extent).
Hull convex_hull(const std::vector<V3>& points, double eps = 0);

}  // namespace z1
