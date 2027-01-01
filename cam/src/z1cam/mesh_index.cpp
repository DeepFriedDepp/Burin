#include "z1cam/mesh_index.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace z1 {

MeshIndex::MeshIndex(const Mesh& m, double cell) : m_(m), cell_(cell) {
    const auto& V = m.v;
    tris_.resize(m.f.size());
    std::unordered_map<uint64_t, int> emap;
    emap.reserve(m.f.size() * 2);
    for (size_t i = 0; i < m.f.size(); ++i) {
        const V3& A = V[m.f[i][0]];
        const V3& B = V[m.f[i][1]];
        const V3& C = V[m.f[i][2]];
        Tri& t = tris_[i];
        // plane through A,B,C solved for z = a x + b y + c
        double det = (B.x - A.x) * (C.y - A.y) - (C.x - A.x) * (B.y - A.y);
        if (std::fabs(det) > 1e-14) {
            t.a = ((B.z - A.z) * (C.y - A.y) - (C.z - A.z) * (B.y - A.y)) / det;
            t.b = ((C.z - A.z) * (B.x - A.x) - (B.z - A.z) * (C.x - A.x)) / det;
            t.c = A.z - t.a * A.x - t.b * A.y;
            t.flat_ok = true;
        }
        t.maxz = std::max({A.z, B.z, C.z});
        t.x0 = std::min({A.x, B.x, C.x}); t.x1 = std::max({A.x, B.x, C.x});
        t.y0 = std::min({A.y, B.y, C.y}); t.y1 = std::max({A.y, B.y, C.y});
        for (int k = 0; k < 3; ++k) {
            int p = m.f[i][k], q = m.f[i][(k + 1) % 3];
            if (p > q) std::swap(p, q);
            uint64_t key = ((uint64_t)(uint32_t)p << 32) | (uint32_t)q;
            if (emap.emplace(key, (int)edges_.size()).second)
                edges_.push_back({p, q, std::max(V[p].z, V[q].z)});
        }
    }
    gx0_ = m.bmin.x - cell_;
    gy0_ = m.bmin.y - cell_;
    nx_ = std::max(1, (int)std::ceil((m.bmax.x - gx0_) / cell_) + 2);
    ny_ = std::max(1, (int)std::ceil((m.bmax.y - gy0_) / cell_) + 2);
    auto build = [&](auto&& bbox_of, size_t n, std::vector<int>& start, std::vector<int>& items) {
        std::vector<int> cnt((size_t)nx_ * ny_ + 1, 0);
        for (size_t i = 0; i < n; ++i) {
            double x0, y0, x1, y1;
            bbox_of(i, x0, y0, x1, y1);
            int i0, j0, i1, j1;
            cell_range(x0, y0, x1, y1, i0, j0, i1, j1);
            for (int j = j0; j <= j1; ++j)
                for (int ii = i0; ii <= i1; ++ii) cnt[(size_t)j * nx_ + ii + 1]++;
        }
        for (size_t k = 1; k < cnt.size(); ++k) cnt[k] += cnt[k - 1];
        start = cnt;
        items.assign(cnt.back(), 0);
        std::vector<int> fill(cnt.begin(), cnt.end() - 1);
        for (size_t i = 0; i < n; ++i) {
            double x0, y0, x1, y1;
            bbox_of(i, x0, y0, x1, y1);
            int i0, j0, i1, j1;
            cell_range(x0, y0, x1, y1, i0, j0, i1, j1);
            for (int j = j0; j <= j1; ++j)
                for (int ii = i0; ii <= i1; ++ii) items[fill[(size_t)j * nx_ + ii]++] = (int)i;
        }
    };
    build([&](size_t i, double& x0, double& y0, double& x1, double& y1) {
        x0 = tris_[i].x0; y0 = tris_[i].y0; x1 = tris_[i].x1; y1 = tris_[i].y1;
    }, tris_.size(), tstart_, titems_);
    build([&](size_t i, double& x0, double& y0, double& x1, double& y1) {
        const V3& P = V[edges_[i].p];
        const V3& Q = V[edges_[i].q];
        x0 = std::min(P.x, Q.x); x1 = std::max(P.x, Q.x);
        y0 = std::min(P.y, Q.y); y1 = std::max(P.y, Q.y);
    }, edges_.size(), estart_, eitems_);
}

void MeshIndex::cell_range(double x0, double y0, double x1, double y1, int& i0, int& j0, int& i1, int& j1) const {
    i0 = std::clamp((int)std::floor((x0 - gx0_) / cell_), 0, nx_ - 1);
    j0 = std::clamp((int)std::floor((y0 - gy0_) / cell_), 0, ny_ - 1);
    i1 = std::clamp((int)std::floor((x1 - gx0_) / cell_), 0, nx_ - 1);
    j1 = std::clamp((int)std::floor((y1 - gy0_) / cell_), 0, ny_ - 1);
}

MeshIndex::Ctx MeshIndex::make_ctx() const {
    Ctx c;
    c.tstamp.assign(tris_.size(), 0);
    c.estamp.assign(edges_.size(), 0);
    return c;
}

bool MeshIndex::in_tri(int ti, double x, double y) const {
    const auto& F = m_.f[ti];
    const V3& A = m_.v[F[0]];
    const V3& B = m_.v[F[1]];
    const V3& C = m_.v[F[2]];
    double d1 = (B.x - A.x) * (y - A.y) - (B.y - A.y) * (x - A.x);
    double d2 = (C.x - B.x) * (y - B.y) - (C.y - B.y) * (x - B.x);
    double d3 = (A.x - C.x) * (y - C.y) - (A.y - C.y) * (x - C.x);
    const double eps = -1e-12;
    bool neg = (d1 < eps) || (d2 < eps) || (d3 < eps);
    bool pos = (d1 > -eps) || (d2 > -eps) || (d3 > -eps);
    return !(neg && pos);
}

double MeshIndex::edge_max(const Edge& e, double x, double y, const Tool& t) const {
    const V3& P = m_.v[e.p];
    const V3& Q = m_.v[e.q];
    const double R = t.r_cut;
    double dx = Q.x - P.x, dy = Q.y - P.y, dz = Q.z - P.z;
    double L2 = dx * dx + dy * dy;
    double px = P.x - x, py = P.y - y;
    if (L2 < 1e-24) {  // vertical edge: constant r, take the top point
        double r = std::sqrt(px * px + py * py);
        if (r > R) return -kInf;
        return std::max(P.z, Q.z) - t.cut_h(r);
    }
    // t-interval where the edge is within R of the axis
    double B = 2 * (dx * px + dy * py);
    double C = px * px + py * py - R * R;
    double disc = B * B - 4 * L2 * C;
    if (disc < 0) return -kInf;
    double sq = std::sqrt(disc);
    double t0 = std::max(0.0, (-B - sq) / (2 * L2));
    double t1 = std::min(1.0, (-B + sq) / (2 * L2));
    if (t0 > t1) return -kInf;
    auto f = [&](double u) {
        double qx = px + u * dx, qy = py + u * dy;
        double r = std::min(R, std::sqrt(qx * qx + qy * qy));
        return P.z + u * dz - t.cut_h(r);
    };
    // golden-section search for the max of a concave function on [t0, t1]
    const double g = 0.6180339887498949;
    double a = t0, b = t1;
    double c1 = b - g * (b - a), c2 = a + g * (b - a);
    double f1 = f(c1), f2 = f(c2);
    for (int it = 0; it < 80 && (b - a) > 1e-10; ++it) {
        if (f1 < f2) { a = c1; c1 = c2; f1 = f2; c2 = a + g * (b - a); f2 = f(c2); }
        else { b = c2; c2 = c1; f2 = f1; c1 = b - g * (b - a); f1 = f(c1); }
    }
    return std::max({f1, f2, f(t0), f(t1)});
}

double MeshIndex::drop(double x, double y, const Tool& t, Ctx& c) const {
    const double R = t.r_cut;
    int i0, j0, i1, j1;
    cell_range(x - R, y - R, x + R, y + R, i0, j0, i1, j1);
    if (++c.cur == 0) {  // stamp wrap
        std::fill(c.tstamp.begin(), c.tstamp.end(), 0);
        std::fill(c.estamp.begin(), c.estamp.end(), 0);
        c.cur = 1;
    }
    c.elist.clear();
    c.tlist.clear();
    double best = -kInf;
    // pass 1: collect elements, vertex tests give a lower bound cheaply
    for (int j = j0; j <= j1; ++j) {
        for (int i = i0; i <= i1; ++i) {
            size_t cell = (size_t)j * nx_ + i;
            for (int k = estart_[cell]; k < estart_[cell + 1]; ++k) {
                int ei = eitems_[k];
                if (c.estamp[ei] == c.cur) continue;
                c.estamp[ei] = c.cur;
                const Edge& e = edges_[ei];
                if (e.maxz <= best) { c.elist.push_back(ei); continue; }
                for (int vtx : {e.p, e.q}) {
                    const V3& P = m_.v[vtx];
                    double r = std::hypot(P.x - x, P.y - y);
                    if (r <= R) best = std::max(best, P.z - t.cut_h(r));
                }
                c.elist.push_back(ei);
            }
            for (int k = tstart_[cell]; k < tstart_[cell + 1]; ++k) {
                int ti = titems_[k];
                if (c.tstamp[ti] == c.cur) continue;
                c.tstamp[ti] = c.cur;
                c.tlist.push_back(ti);
            }
        }
    }
    // pass 2: facets (analytic contact point)
    for (int ti : c.tlist) {
        const Tri& T = tris_[ti];
        if (!T.flat_ok || T.maxz <= best) continue;
        double s = std::hypot(T.a, T.b);
        double rc = t.contact_radius(s);
        double cx = x, cy = y;
        if (s > 1e-12) { cx += rc * T.a / s; cy += rc * T.b / s; }
        if (cx < T.x0 - 1e-9 || cx > T.x1 + 1e-9 || cy < T.y0 - 1e-9 || cy > T.y1 + 1e-9) continue;
        if (!in_tri(ti, cx, cy)) continue;
        double v = T.a * cx + T.b * cy + T.c - t.cut_h(rc);
        if (v > best) best = v;
    }
    // pass 3: edges (exact 1-D maximisation), pruned by an upper bound
    for (int ei : c.elist) {
        const Edge& e = edges_[ei];
        if (e.maxz <= best) continue;
        double rmin = dist_xy_point_segment(x, y, m_.v[e.p], m_.v[e.q]);
        if (rmin > R) continue;
        if (e.maxz - t.cut_h(rmin) <= best) continue;
        double v = edge_max(e, x, y, t);
        if (v > best) best = v;
    }
    return best;
}

bool MeshIndex::covered(double x, double y, Ctx& c) const {
    (void)c;
    int i0, j0, i1, j1;
    cell_range(x, y, x, y, i0, j0, i1, j1);
    size_t cell = (size_t)j0 * nx_ + i0;
    for (int k = tstart_[cell]; k < tstart_[cell + 1]; ++k) {
        int ti = titems_[k];
        const Tri& T = tris_[ti];
        if (!T.flat_ok) continue;
        if (x < T.x0 || x > T.x1 || y < T.y0 || y > T.y1) continue;
        if (in_tri(ti, x, y)) return true;
    }
    return false;
}

}  // namespace z1
