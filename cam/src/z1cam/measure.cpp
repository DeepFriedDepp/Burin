#include "z1cam/measure.hpp"

#include <algorithm>
#include <cmath>

namespace z1 {

Measure measure(const V3& a, const V3& b) {
    Measure m;
    m.dx = std::fabs(b.x - a.x);
    m.dy = std::fabs(b.y - a.y);
    m.dz = std::fabs(b.z - a.z);
    m.flat = std::hypot(m.dx, m.dy);
    m.dist = std::hypot(m.flat, m.dz);
    return m;
}

bool ray_mesh(const Mesh& m, const V3& o, const V3& d, V3& hit, int* face) {
    double best = 1e300;
    int bf = -1;
    for (size_t i = 0; i < m.f.size(); ++i) {
        const V3 &A = m.v[m.f[i][0]], &B = m.v[m.f[i][1]], &C = m.v[m.f[i][2]];
        const double e1x = B.x - A.x, e1y = B.y - A.y, e1z = B.z - A.z, e2x = C.x - A.x, e2y = C.y - A.y, e2z = C.z - A.z;
        const double px = d.y * e2z - d.z * e2y, py = d.z * e2x - d.x * e2z, pz = d.x * e2y - d.y * e2x;
        const double det = e1x * px + e1y * py + e1z * pz;
        if (std::fabs(det) < 1e-14) continue;
        const double inv = 1 / det, tx = o.x - A.x, ty = o.y - A.y, tz = o.z - A.z;
        const double u = (tx * px + ty * py + tz * pz) * inv;
        if (u < 0 || u > 1) continue;
        const double qx = ty * e1z - tz * e1y, qy = tz * e1x - tx * e1z, qz = tx * e1y - ty * e1x;
        const double w = (d.x * qx + d.y * qy + d.z * qz) * inv;
        if (w < 0 || u + w > 1) continue;
        const double t = (e2x * qx + e2y * qy + e2z * qz) * inv;
        if (t > 1e-6 && t < best) { best = t; bf = (int)i; }
    }
    if (bf < 0) return false;
    hit = {o.x + d.x * best, o.y + d.y * best, o.z + d.z * best};
    if (face) *face = bf;
    return true;
}

V3 snap_to_triangle(const Mesh& m, int face, const V3& p, double tol) {
    if (face < 0 || face >= (int)m.f.size()) return p;
    V3 best = p;
    double bd = tol;
    for (int k = 0; k < 3; ++k) {
        const V3& c = m.v[m.f[face][k]];
        const double q = measure(c, p).dist;
        if (q < bd) { bd = q; best = c; }
    }
    if (bd < tol) return best;
    for (int k = 0; k < 3; ++k) {
        const V3 &a = m.v[m.f[face][k]], &b = m.v[m.f[face][(k + 1) % 3]];
        const V3 e{b.x - a.x, b.y - a.y, b.z - a.z};
        const double l2 = e.x * e.x + e.y * e.y + e.z * e.z;
        const double t = std::clamp(((p.x - a.x) * e.x + (p.y - a.y) * e.y + (p.z - a.z) * e.z) / std::max(1e-18, l2), 0.0, 1.0);
        const V3 c{a.x + e.x * t, a.y + e.y * t, a.z + e.z * t};
        const double q = measure(c, p).dist;
        if (q < bd) { bd = q; best = c; }
    }
    return best;
}

bool ray_stock(const SimResult& s, const V3& o, const V3& d, V3& hit) {
    if (s.nx < 1 || s.ny < 1 || s.stock.size() != (size_t)s.nx * s.ny) return false;
    // where the ray is over the grid
    double t0 = 0, t1 = 1e30;
    const double lo[2] = {s.x0, s.y0}, hi[2] = {s.x0 + s.nx * s.res, s.y0 + s.ny * s.res}, O[2] = {o.x, o.y}, D[2] = {d.x, d.y};
    for (int k = 0; k < 2; ++k) {
        if (std::fabs(D[k]) < 1e-12) { if (O[k] < lo[k] || O[k] > hi[k]) return false; continue; }
        double a = (lo[k] - O[k]) / D[k], b = (hi[k] - O[k]) / D[k];
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a);
        t1 = std::min(t1, b);
    }
    if (t0 > t1) return false;
    int i = std::clamp((int)std::floor((o.x + d.x * (t0 + 1e-9) - s.x0) / s.res), 0, s.nx - 1);
    int j = std::clamp((int)std::floor((o.y + d.y * (t0 + 1e-9) - s.y0) / s.res), 0, s.ny - 1);
    double t = t0;
    // cell by cell along the ray: it hits a cell's side wall when it enters below the cell's top, else the top on the way through
    for (;;) {
        double tx = 1e30, ty = 1e30;
        if (d.x > 1e-12) tx = (s.x0 + (i + 1) * s.res - o.x) / d.x; else if (d.x < -1e-12) tx = (s.x0 + i * s.res - o.x) / d.x;
        if (d.y > 1e-12) ty = (s.y0 + (j + 1) * s.res - o.y) / d.y; else if (d.y < -1e-12) ty = (s.y0 + j * s.res - o.y) / d.y;
        const double te = std::min({tx, ty, t1});
        const double top = s.stock[(size_t)j * s.nx + i];
        if (top > -1e8) {
            if (o.z + d.z * t <= top) { hit = {o.x + d.x * t, o.y + d.y * t, o.z + d.z * t}; return true; }
            if (d.z < 0) {
                const double tt = (top - o.z) / d.z;
                if (tt >= t && (tt <= te || te >= 1e29)) { hit = {o.x + d.x * tt, o.y + d.y * tt, top}; return true; }
            }
        }
        if (te >= t1 || te >= 1e29) return false;
        t = te;
        if (tx <= ty) i += d.x > 0 ? 1 : -1; else j += d.y > 0 ? 1 : -1;
        if (i < 0 || j < 0 || i >= s.nx || j >= s.ny) return false;
    }
}

bool snap_to_design(const Design& ds, double x, double y, double tol, V3& hit, std::string* what) {
    double bd = tol;
    const char* w = nullptr;
    auto point = [&](double px, double py, const char* name) {
        const double q = std::hypot(px - x, py - y);
        if (q < bd) { bd = q; hit = {px, py, 0}; w = name; }
    };
    auto corners = [&](const Path2& p) {  // a flattened curve has many points: only real corners (over 20 degrees) and the ends of open lines
        const size_t n = p.size();
        if (n < 2) return;
        const bool closed = n > 2 && std::hypot(p.front().x() - p.back().x(), p.front().y() - p.back().y()) < 1e-6;
        for (size_t i = 0; i < n; ++i) {
            if (!closed && (i == 0 || i + 1 == n)) { point(p[i].x(), p[i].y(), "end"); continue; }
            if (closed && i + 1 == n) break;
            const P2 &a = p[i == 0 ? n - 2 : i - 1], &b = p[i], &c = p[i + 1];
            const double ux = b.x() - a.x(), uy = b.y() - a.y(), vx = c.x() - b.x(), vy = c.y() - b.y();
            const double l = std::hypot(ux, uy) * std::hypot(vx, vy);
            if (l > 1e-12 && (ux * vx + uy * vy) / l < 0.94) point(b.x(), b.y(), "corner");
        }
    };
    for (auto& s : ds.shapes) {
        if (s.circle) point(s.cx, s.cy, "centre");
        else for (auto& r : s.rings) corners(r);
        for (auto& l : s.lines) corners(l);
    }
    if (!w) {
        auto edge = [&](const Path2& p) {
            for (size_t i = 1; i < p.size(); ++i) {
                const double ax = p[i - 1].x(), ay = p[i - 1].y(), ex = p[i].x() - ax, ey = p[i].y() - ay;
                const double t = std::clamp(((x - ax) * ex + (y - ay) * ey) / std::max(1e-18, ex * ex + ey * ey), 0.0, 1.0);
                point(ax + t * ex, ay + t * ey, "line");
            }
        };
        for (auto& s : ds.shapes) {
            for (auto& r : s.rings) edge(r);
            for (auto& l : s.lines) edge(l);
        }
    }
    if (w && what) *what = w;
    return w != nullptr;
}

}  // namespace z1
