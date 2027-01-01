#include "z1cam/geom2d.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace z1 {

namespace {
int points_per_circle(double r) {
    r = std::fabs(r);
    if (r < 1e-9) return 36;
    double c = 1.0 - kArcTol / r;
    if (c <= -1) return 36;
    double step = std::acos(std::max(-1.0, c));  // half-angle per chord
    int n = (int)std::ceil(M_PI / std::max(step, 1e-6));
    return std::clamp(n, 36, 4096);
}
}  // namespace

MPoly region_from_rings(const std::vector<Path2>& rings) {
    MPoly out;
    for (auto& r : rings) {
        if (r.size() < 4) continue;
        Poly p;
        for (auto& q : r) bg::append(p.outer(), q);
        bg::correct(p);
        if (std::fabs(bg::area(p)) < 1e-9) continue;
        MPoly mp{p};
        MPoly x;
        bg::sym_difference(out, mp, x);  // even-odd: xor of the ring interiors
        out = std::move(x);
    }
    return out;
}

MPoly offset(const MPoly& m, double d) {
    // shrinking a piece by more than half its width leaves nothing; the library's buffer can return far-off triangles instead
    if (d < 0) {
        MPoly wide;
        for (auto& p : m) {
            bg::model::box<P2> b;
            bg::envelope(p, b);
            if (std::min(b.max_corner().x() - b.min_corner().x(), b.max_corner().y() - b.min_corner().y()) > -2 * d) wide.push_back(p);
        }
        if (wide.size() != m.size()) return wide.empty() ? wide : offset(wide, d);
    }
    if (m.empty()) return {};
    if (std::fabs(d) < 1e-12) return m;
    const int n = points_per_circle(d);
    bg::strategy::buffer::distance_symmetric<double> dist(d);
    bg::strategy::buffer::join_round join(n);
    bg::strategy::buffer::end_round end(n);
    bg::strategy::buffer::point_circle circle(n);
    bg::strategy::buffer::side_straight side;
    MPoly out;
    bg::buffer(m, out, dist, side, join, end, circle);
    return out;
}

MPoly buffer_lines(const MLine& lines, double r) {
    if (lines.empty() || r <= 0) return {};
    const int n = points_per_circle(r);
    bg::strategy::buffer::distance_symmetric<double> dist(r);
    bg::strategy::buffer::join_round join(n);
    bg::strategy::buffer::end_round end(n);
    bg::strategy::buffer::point_circle circle(n);
    bg::strategy::buffer::side_straight side;
    MPoly out;
    bg::buffer(lines, out, dist, side, join, end, circle);
    return out;
}

MPoly unite(const MPoly& a, const MPoly& b) {
    if (a.empty()) return b;
    if (b.empty()) return a;
    MPoly o;
    bg::union_(a, b, o);
    return o;
}

MPoly subtract(const MPoly& a, const MPoly& b) {
    if (a.empty() || b.empty()) return a;
    MPoly o;
    bg::difference(a, b, o);
    return o;
}

std::vector<Path2> boundary_rings(const MPoly& m) {
    std::vector<Path2> out;
    for (auto& p : m) {
        out.emplace_back(p.outer().begin(), p.outer().end());
        for (auto& h : p.inners()) out.emplace_back(h.begin(), h.end());
    }
    for (auto& r : out)
        if (!r.empty() && !bg::equals(r.front(), r.back())) r.push_back(r.front());
    return out;
}

double path_length(const Path2& p) {
    double L = 0;
    for (size_t i = 1; i < p.size(); ++i) L += std::hypot(p[i].x() - p[i - 1].x(), p[i].y() - p[i - 1].y());
    return L;
}

double area(const MPoly& m) { return std::fabs(bg::area(m)); }

// ---- RegionIndex ---------------------------------------------------------------------------

RegionIndex::RegionIndex(const MPoly& m, double cell) : m_cell(cell) {
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (auto& r : boundary_rings(m))
        for (size_t i = 1; i < r.size(); ++i) {
            Seg s{r[i - 1].x(), r[i - 1].y(), r[i].x(), r[i].y()};
            if (s.ax == s.bx && s.ay == s.by) continue;
            m_segs.push_back(s);
            x0 = std::min({x0, s.ax, s.bx}); x1 = std::max({x1, s.ax, s.bx});
            y0 = std::min({y0, s.ay, s.by}); y1 = std::max({y1, s.ay, s.by});
        }
    if (m_segs.empty()) return;
    m_x0 = x0 - cell; m_y0 = y0 - cell;
    m_nx = (int)std::ceil((x1 - m_x0) / cell) + 2;
    m_ny = (int)std::ceil((y1 - m_y0) / cell) + 2;
    m_cells.assign((size_t)m_nx * m_ny, {});
    m_rows.assign(m_ny, {});
    for (int k = 0; k < (int)m_segs.size(); ++k) {
        const Seg& s = m_segs[k];
        int i0 = (int)std::floor((std::min(s.ax, s.bx) - m_x0) / cell), i1 = (int)std::floor((std::max(s.ax, s.bx) - m_x0) / cell);
        int j0 = (int)std::floor((std::min(s.ay, s.by) - m_y0) / cell), j1 = (int)std::floor((std::max(s.ay, s.by) - m_y0) / cell);
        for (int j = j0; j <= j1; ++j) {
            m_rows[j].push_back(k);
            for (int i = i0; i <= i1; ++i) m_cells[(size_t)j * m_nx + i].push_back(k);
        }
    }
}

bool RegionIndex::inside(double x, double y) const {
    if (m_segs.empty()) return false;
    int j = (int)std::floor((y - m_y0) / m_cell);
    if (j < 0 || j >= m_ny) return false;
    bool in = false;
    for (int k : m_rows[j]) {
        const Seg& s = m_segs[k];
        if ((s.ay > y) != (s.by > y)) {
            double xc = s.ax + (y - s.ay) * (s.bx - s.ax) / (s.by - s.ay);
            if (xc > x) in = !in;
        }
    }
    return in;
}

double RegionIndex::boundary_dist(double x, double y, double max_d) const {
    if (m_segs.empty()) return max_d;
    double best = max_d * max_d;
    int i0 = (int)std::floor((x - max_d - m_x0) / m_cell), i1 = (int)std::floor((x + max_d - m_x0) / m_cell);
    int j0 = (int)std::floor((y - max_d - m_y0) / m_cell), j1 = (int)std::floor((y + max_d - m_y0) / m_cell);
    i0 = std::max(i0, 0); j0 = std::max(j0, 0);
    i1 = std::min(i1, m_nx - 1); j1 = std::min(j1, m_ny - 1);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i)
            for (int k : m_cells[(size_t)j * m_nx + i]) {
                const Seg& s = m_segs[k];
                double dx = s.bx - s.ax, dy = s.by - s.ay;
                double t = ((x - s.ax) * dx + (y - s.ay) * dy) / (dx * dx + dy * dy);
                t = std::clamp(t, 0.0, 1.0);
                double px = s.ax + t * dx - x, py = s.ay + t * dy - y;
                best = std::min(best, px * px + py * py);
            }
    return std::sqrt(best);
}

}  // namespace z1
