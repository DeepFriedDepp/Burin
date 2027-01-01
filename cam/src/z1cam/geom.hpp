// Small geometry helpers.
#pragma once
#include <cmath>
#include <limits>

namespace z1 {

constexpr double kInf = std::numeric_limits<double>::infinity();

struct V3 {
    double x = 0, y = 0, z = 0;
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }

// Distance in XY from point (px,py) to segment a-b (XY).
inline double dist_xy_point_segment(double px, double py, const V3& a, const V3& b) {
    double dx = b.x - a.x, dy = b.y - a.y;
    double L2 = dx * dx + dy * dy;
    double t = 0;
    if (L2 > 0) {
        t = ((px - a.x) * dx + (py - a.y) * dy) / L2;
        t = t < 0 ? 0 : (t > 1 ? 1 : t);
    }
    double qx = a.x + t * dx - px, qy = a.y + t * dy - py;
    return std::sqrt(qx * qx + qy * qy);
}

}  // namespace z1
