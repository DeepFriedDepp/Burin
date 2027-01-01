#include "z1cam/cutout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <unordered_map>

#include "z1cam/cancel.hpp"
#include "z1cam/job.hpp"

namespace z1 {

namespace {
constexpr double kCell = 0.25;

double cross(const P2& a, const P2& b, const P2& c) { return (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x()); }

// the outside points between p and q (outside = right of p -> q), farthest first, so the chain only grows outward
void grow(const P2& p, const P2& q, const std::vector<P2>& pts, Path2& out, int depth) {
    double best = 1e-6;
    const P2* bp = nullptr;
    const double l = std::hypot(q.x() - p.x(), q.y() - p.y());
    if (l < 1e-9 || depth > 12) return;
    for (auto& v : pts) {
        const double d = -cross(p, q, v) / l;
        if (d > best) { best = d; bp = &v; }
    }
    if (!bp) return;
    const P2 m = *bp;
    grow(p, m, pts, out, depth + 1);
    out.push_back(m);
    grow(m, q, pts, out, depth + 1);
}
}  // namespace

MPoly model_outline(const Mesh& m, const MeshIndex& idx, int* holes) {
    if (holes) *holes = 0;
    const double x0 = m.bmin.x - 1.37 * kCell, y0 = m.bmin.y - 1.37 * kCell;  // off the usual round coordinates
    const int nx = (int)std::ceil((m.bmax.x - x0) / kCell) + 2, ny = (int)std::ceil((m.bmax.y - y0) / kCell) + 2;
    auto ctx = idx.make_ctx();
    std::vector<char> cov((size_t)nx * ny, 0);
    auto X = [&](int i) { return x0 + i * kCell; };
    auto Y = [&](int j) { return y0 + j * kCell; };
    for (int j = 0; j < ny; ++j) {
        if ((j & 63) == 0) throw_if_cancelled();
        for (int i = 0; i < nx; ++i) cov[(size_t)j * nx + i] = idx.covered(X(i), Y(j), ctx) ? 1 : 0;
    }
    auto C = [&](int i, int j) { return cov[(size_t)j * nx + i] != 0; };
    // mesh vertices by cell, only for cells the outline passes through or that no node covers
    std::unordered_map<long long, std::vector<P2>> verts;
    auto full = [&](int i, int j) { return C(i, j) && C(i + 1, j) && C(i, j + 1) && C(i + 1, j + 1); };
    for (auto& v : m.v) {
        const int i = std::clamp((int)std::floor((v.x - x0) / kCell), 0, nx - 2), j = std::clamp((int)std::floor((v.y - y0) / kCell), 0, ny - 2);
        if (!full(i, j)) verts[(long long)j * nx + i].push_back(P2(v.x, v.y));
    }
    // crossing point on a grid edge between a covered and an uncovered node (the uncovered end of the last bracket: never inside the model)
    auto bis = [&](double ax, double ay, double bx, double by) {  // a covered, b not
        for (int k = 0; k < 9; ++k) {
            const double mx = (ax + bx) / 2, my = (ay + by) / 2;
            if (idx.covered(mx, my, ctx)) { ax = mx; ay = my; } else { bx = mx; by = my; }
        }
        return P2(bx, by);
    };
    // edge ids: horizontal (i,j)-(i+1,j) = 2*(j*nx+i), vertical (i,j)-(i,j+1) = +1. Directed segments with the covered side on the left.
    std::map<long long, std::pair<long long, Path2>> next;  // from edge -> (to edge, points between)
    std::unordered_map<long long, P2> xp;
    auto point = [&](long long e) {
        auto it = xp.find(e);
        if (it != xp.end()) return it->second;
        const long long n = e / 2;
        const int i = (int)(n % nx), j = (int)(n / nx);
        const int i2 = (e & 1) ? i : i + 1, j2 = (e & 1) ? j + 1 : j;
        const P2 p = C(i, j) ? bis(X(i), Y(j), X(i2), Y(j2)) : bis(X(i2), Y(j2), X(i), Y(j));
        xp.emplace(e, p);
        return p;
    };
    for (int j = 0; j + 1 < ny; ++j)
        for (int i = 0; i + 1 < nx; ++i) {
            const bool a = C(i, j), b = C(i + 1, j), c = C(i + 1, j + 1), d = C(i, j + 1);
            const int k = (a ? 1 : 0) | (b ? 2 : 0) | (c ? 4 : 0) | (d ? 8 : 0);
            if (k == 0 || k == 15) continue;
            const long long S = 2LL * ((long long)j * nx + i), N = 2LL * ((long long)(j + 1) * nx + i), WW = S + 1, E = 2LL * ((long long)j * nx + i + 1) + 1;
            auto seg = [&](long long from, long long to) {
                Path2 mid;
                auto it = verts.find((long long)j * nx + i);
                const P2 p = point(from), q = point(to);
                if (it != verts.end()) grow(p, q, it->second, mid, 0);
                next[from] = {to, std::move(mid)};
            };
            // covered on the left of the direction of travel
            switch (k) {
                case 1: seg(S, WW); break;
                case 2: seg(E, S); break;
                case 3: seg(E, WW); break;
                case 4: seg(N, E); break;
                case 5: seg(S, E); seg(N, WW); break;   // both corners joined: never less than the model
                case 6: seg(N, S); break;
                case 7: seg(N, WW); break;
                case 8: seg(WW, N); break;
                case 9: seg(S, N); break;
                case 10: seg(WW, S); seg(E, N); break;
                case 11: seg(E, N); break;
                case 12: seg(WW, E); break;
                case 13: seg(S, E); break;
                case 14: seg(WW, S); break;
                default: break;
            }
        }
    std::vector<Path2> rings;
    while (!next.empty()) {
        Path2 r;
        const long long start = next.begin()->first;
        long long e = start;
        for (;;) {
            auto it = next.find(e);
            if (it == next.end()) break;
            r.push_back(point(e));
            for (auto& p : it->second.second) r.push_back(p);
            const long long to = it->second.first;
            next.erase(it);
            e = to;
            if (e == start) break;
        }
        if (r.size() < 3) continue;
        r.push_back(r.front());
        Line in(r.begin(), r.end()), s;
        bg::simplify(in, s, 0.005);
        if (s.size() >= 4) rings.emplace_back(s.begin(), s.end());
    }
    // outer rings only (the outside is cut; what is inside stays)
    MPoly region = region_from_rings(rings);
    // tips and slivers thinner than the grid: mesh vertices still outside, joined by the edges that lead to them
    if (!region.empty()) {
        RegionIndex ri(region, 2.0);
        std::vector<char> out(m.v.size(), 0);
        bool any = false;
        for (size_t v = 0; v < m.v.size(); ++v) {
            const double x = m.v[v].x, y = m.v[v].y;
            const int i = std::clamp((int)std::floor((x - x0) / kCell), 0, nx - 2), j = std::clamp((int)std::floor((y - y0) / kCell), 0, ny - 2);
            if (full(i, j) || ri.inside(x, y) || ri.boundary_dist(x, y, 0.02) < 0.012) continue;
            out[v] = 1;
            any = true;
        }
        if (any) {
            MLine lines;
            for (auto& f : m.f)
                for (int k = 0; k < 3; ++k) {
                    const int a = f[k], b = f[(k + 1) % 3];
                    if (!out[a] && !out[b]) continue;
                    const V3 &p = m.v[a], &q = m.v[b];
                    if (std::hypot(p.x - q.x, p.y - q.y) < 1e-6) continue;
                    lines.push_back(Line{P2(p.x, p.y), P2(q.x, q.y)});
                }
            if (!lines.empty()) region = unite(region, buffer_lines(lines, 0.02));
        }
    }
    MPoly outer;
    for (auto& p : region) {
        for (auto& h : p.inners())
            if (holes && std::fabs(bg::area(h)) > 1.0) ++*holes;
        Poly q;
        q.outer() = p.outer();
        MPoly one;
        one.push_back(q);
        outer = outer.empty() ? one : unite(outer, one);
    }
    return outer;
}

TabSizes auto_tabs(const TabSizes& want, double depth, double length, double bit_d) {
    TabSizes t = want;
    if (!(t.height > 0)) t.height = std::min(depth / 2, std::round(std::clamp(0.15 * depth, 2.0, 3.0) * 10) / 10);
    if (!(t.width > 0)) t.width = 5;
    if (t.count <= 0) {
        t.count = std::clamp((int)std::ceil(length / 80.0), 3, 12);
        // small parts: tabs may take up to 60 % of the path; fewer, then narrower ones
        while (t.count > 2 && t.count * (t.width + bit_d) > 0.6 * length) --t.count;
        if (!(want.width > 0) && t.count * (t.width + bit_d) > 0.6 * length) t.width = std::max(2.0, 0.6 * length / t.count - bit_d);
    }
    return t;
}

std::vector<TabSpot> place_tabs(const Path2& ring, int n, double w, double h, double bit_d) {
    std::vector<TabSpot> out;
    if (ring.size() < 4 || n <= 0) return out;
    std::vector<double> cum{0};
    for (size_t i = 1; i < ring.size(); ++i) cum.push_back(cum.back() + std::hypot(ring[i].x() - ring[i - 1].x(), ring[i].y() - ring[i - 1].y()));
    const double L = cum.back(), half = (w + bit_d) / 2;
    auto at = [&](double s) {
        s = std::fmod(s, L);
        if (s < 0) s += L;
        const size_t i = std::clamp<size_t>(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin(), 1, ring.size() - 1);
        const double g = cum[i] - cum[i - 1], t = g > 0 ? (s - cum[i - 1]) / g : 0;
        return P2(ring[i - 1].x() + (ring[i].x() - ring[i - 1].x()) * t, ring[i - 1].y() + (ring[i].y() - ring[i - 1].y()) * t);
    };
    // bend over the tab and 2 mm to either side: the farthest the path gets from its chord
    auto bend = [&](double s) {
        const double e = half + 2;
        const P2 a = at(s - e), b = at(s + e);
        const double l = std::hypot(b.x() - a.x(), b.y() - a.y());
        double m = 0;
        for (int k = 1; k < 12; ++k) {
            const P2 p = at(s - e + 2 * e * k / 12);
            m = std::max(m, l > 1e-6 ? std::fabs(cross(a, b, p)) / l : std::hypot(p.x() - a.x(), p.y() - a.y()));
        }
        return m;
    };
    const int M = std::max(n * 8, (int)std::ceil(L));
    std::vector<double> B(M);
    for (int k = 0; k < M; ++k) B[k] = bend(L * k / M);
    const double pitch = L / n;
    const double win = std::clamp((pitch - 2 * half - 2) / 2, 0.0, 0.3 * pitch);
    double best = 1e300;
    std::vector<double> bs;
    for (double ph = 0; ph < pitch; ph += std::max(1.0, pitch / 40)) {
        std::vector<double> c;
        double sum = 0, worst = 0;
        for (int t = 0; t < n; ++t) {
            const double s0 = ph + t * pitch;
            double bc = 1e300, bsx = s0;
            for (int q = (int)std::ceil((s0 - win) / L * M); q <= (int)std::floor((s0 + win) / L * M) || q == (int)std::ceil((s0 - win) / L * M); ++q) {
                const double s = L * q / M, v = B[((q % M) + M) % M] + 0.02 * std::fabs(s - s0);
                if (v < bc) { bc = v; bsx = s; }
            }
            c.push_back(bsx);
            sum += bc;
            worst = std::max(worst, bc);
        }
        const double v = sum + 3 * worst;
        if (v < best - 1e-9) { best = v; bs = c; }
    }
    for (double s : bs) {
        TabSpot t;
        s = std::fmod(s, L);
        if (s < 0) s += L;
        const P2 p = at(s), a = at(s - 1), b = at(s + 1);
        const double l = std::hypot(b.x() - a.x(), b.y() - a.y());
        t.x = p.x(); t.y = p.y();
        if (l > 1e-9) { t.tx = (b.x() - a.x()) / l; t.ty = (b.y() - a.y()) / l; }
        t.width = w; t.height = h; t.kerf = bit_d;
        t.bend = bend(s);
        t.s = s;
        out.push_back(t);
    }
    std::sort(out.begin(), out.end(), [](const TabSpot& a, const TabSpot& b) { return a.s < b.s; });
    return out;
}

void handcut_loss(const Job& job, double out[4]) {
    const double tx = job.handcut_x ? job.handcut_tol : 0, ty = job.handcut_y ? job.handcut_tol : 0;
    const int cx = corner_sx(job.origin.corner), cy = corner_sy(job.origin.corner);
    out[0] = cx < 0 ? tx : cx > 0 ? 0 : tx / 2;  // the origin's own side is exact: a shorter board ends early on the other one
    out[2] = cx > 0 ? tx : cx < 0 ? 0 : tx / 2;
    out[1] = cy < 0 ? ty : cy > 0 ? 0 : ty / 2;
    out[3] = cy > 0 ? ty : cy < 0 ? 0 : ty / 2;
}

double cutout_border(double bit_d, double frame, double tol) {
    return std::ceil((bit_d + kOutlineGap + frame + std::max(0.0, tol)) * 2 - 1e-9) / 2;
}

HoldReport check_hold(const StockGrid& g, const Mesh& model, const MeshIndex& idx, double L, double W, double H, const StockGrid* under) {
    HoldReport R;
    if (!g.ok()) return R;
    R.ran = true;
    // 0.2 mm cells (2 x 2 of the simulation's): solid where any of them still has material above the bottom
    const double c = 0.2;
    const int nx = (int)std::floor(L / c), ny = (int)std::floor(W / c);
    std::vector<float> z((size_t)nx * ny);
    std::vector<char> cov((size_t)nx * ny, 0);
    auto ctx = idx.make_ctx();
    const float floor_z = (float)(-H + 0.1);
    std::vector<float> u;  // the underside per cell: the lowest of the simulation's
    if (under) {
        u.resize((size_t)nx * ny);
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                float v = 1e9f;
                for (int k = 0; k < 4; ++k) v = std::min(v, under->at((i + 0.5) * c + (k & 1 ? 0.05 : -0.05), (j + 0.5) * c + (k & 2 ? 0.05 : -0.05), (float)-H));
                u[(size_t)j * nx + i] = v;
            }
    }
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            const double x = (i + 0.5) * c, y = (j + 0.5) * c;
            float v = -1e9f;
            for (int k = 0; k < 4; ++k) v = std::max(v, g.at(x + (k & 1 ? 0.05 : -0.05), y + (k & 2 ? 0.05 : -0.05), -1e9f));
            z[(size_t)j * nx + i] = v;
            if (x >= model.bmin.x && x <= model.bmax.x && y >= model.bmin.y && y <= model.bmax.y) cov[(size_t)j * nx + i] = idx.covered(x, y, ctx);
        }
    auto solid = [&](int k) { return under ? z[k] > u[k] + 0.1f : z[k] > floor_z; };
    // how much of two neighbouring columns of stock is joined (without an underside every solid pair is)
    auto joint = [&](int k, int q) { return under ? std::min(z[k], z[q]) - std::max(u[k], u[q]) : 1.f; };
    auto flood = [&](std::vector<int>& lab, int seed, int id, auto&& in) {
        std::vector<int> st{seed};
        lab[seed] = id;
        size_t n = 0;
        while (!st.empty()) {
            const int k = st.back();
            st.pop_back();
            ++n;
            const int i = k % nx, j = k / nx;
            const int nb[4] = {i > 0 ? k - 1 : -1, i + 1 < nx ? k + 1 : -1, j > 0 ? k - nx : -1, j + 1 < ny ? k + nx : -1};
            for (int q : nb)
                if (q >= 0 && !lab[q] && in(q) && joint(k, q) > 0.1f) { lab[q] = id; st.push_back(q); }
        }
        return n;
    };
    // the frame: solid cells off the model, reached from the stock's edge
    std::vector<int> fr((size_t)nx * ny, 0);
    auto off = [&](int k) { return solid(k) && !cov[k]; };
    int seed = -1;
    for (int i = 0; i < nx && seed < 0; ++i)
        if (off(i)) seed = i;
    if (seed >= 0) flood(fr, seed, 1, off);
    bool side[4] = {false, false, false, false};
    for (int j = 0; j < ny; ++j) { side[0] |= fr[(size_t)j * nx] == 1; side[2] |= fr[(size_t)j * nx + nx - 1] == 1; }
    for (int i = 0; i < nx; ++i) { side[1] |= fr[i] == 1; side[3] |= fr[(size_t)(ny - 1) * nx + i] == 1; }
    R.frame_ok = side[0] && side[1] && side[2] && side[3];
    // every piece of the model joined to the frame through solid stock?
    std::vector<int> all((size_t)nx * ny, 0);
    if (seed >= 0) flood(all, seed, 1, solid);
    size_t loose = 0;
    {
        std::vector<int> lab((size_t)nx * ny, 0);
        int id = 0;
        for (int k = 0; k < nx * ny; ++k)
            if (cov[k] && solid(k) && all[k] != 1 && !lab[k]) {
                const size_t n = flood(lab, k, ++id, solid);
                if (n * c * c > 1.0) ++loose;
            }
    }
    R.held = seed >= 0 && loose == 0;
    // bridges: frame cells within 0.5 mm of the model
    std::vector<char> near((size_t)nx * ny, 0);
    const int r = 3;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            if (!cov[(size_t)j * nx + i]) continue;
            const bool edge = i == 0 || j == 0 || i + 1 == nx || j + 1 == ny || !cov[(size_t)j * nx + i - 1] || !cov[(size_t)j * nx + i + 1] ||
                              !cov[(size_t)(j - 1) * nx + i] || !cov[(size_t)(j + 1) * nx + i];
            if (!edge) continue;
            for (int b = std::max(0, j - r); b <= std::min(ny - 1, j + r); ++b)
                for (int a = std::max(0, i - r); a <= std::min(nx - 1, i + r); ++a)
                    if (!cov[(size_t)b * nx + a] && fr[(size_t)b * nx + a] == 1 && joint((int)((size_t)j * nx + i), (int)((size_t)b * nx + a)) > 0.5f) near[(size_t)b * nx + a] = 1;
        }
    std::vector<int> lab((size_t)nx * ny, 0);
    int id = 0;
    R.min_width = R.min_height = std::numeric_limits<double>::infinity();
    for (int k = 0; k < nx * ny; ++k) {
        if (!near[k] || lab[k]) continue;
        flood(lab, k, ++id, [&](int q) { return near[q] != 0; });
        double ax = 1e9, ay = 1e9, bx = -1e9, by = -1e9, sx = 0, sy = 0;
        std::vector<float> hs;
        for (int q = 0; q < nx * ny; ++q)
            if (lab[q] == id) {
                const double x = (q % nx + 0.5) * c, y = (q / nx + 0.5) * c;
                ax = std::min(ax, x); bx = std::max(bx, x); ay = std::min(ay, y); by = std::max(by, y);
                sx += x; sy += y;
                hs.push_back(under ? (float)(z[q] - u[q] - H) : z[q]);  // height above the underside, written as if that were at -H
            }
        const double wid = hs.size() * c * c / (r * c);  // area over the band's depth
        if (wid < 0.8) continue;                          // a crumb at the cut's edge, not a tab
        std::nth_element(hs.begin(), hs.begin() + (long)hs.size() / 2, hs.end());
        ++R.tabs;
        R.min_width = std::min(R.min_width, wid);
        R.min_height = std::min(R.min_height, (double)hs[hs.size() / 2] + H);
        R.spots.push_back({sx / hs.size(), sy / hs.size(), hs[hs.size() / 2]});
        if (id > 4000) break;
    }
    if (!R.tabs) R.min_width = R.min_height = 0;
    char b[300];
    if (!R.held)
        std::snprintf(b, sizeof b, "the part comes loose: %zu piece(s) of it are no longer joined to the stock at the end of the job", std::max<size_t>(loose, 1));
    else if (!R.frame_ok)
        std::snprintf(b, sizeof b, "the frame of stock around the part is cut through");
    else
        std::snprintf(b, sizeof b, "the part is held by %d tab%s to the stock around it (narrowest %.1f mm, thinnest %.1f mm)", R.tabs, R.tabs == 1 ? "" : "s",
                      R.min_width, R.min_height);
    R.line = b;
    return R;
}

EdgeLeft edge_leftover(const StockGrid& g, const MeshIndex& idx, const MPoly& outline) {
    EdgeLeft E;
    if (!g.ok() || outline.empty()) return E;
    RegionIndex ri(outline, 2.0);
    bg::model::box<P2> bb;
    bg::envelope(outline, bb);
    Tool pin;
    pin.kind = ToolKind::Flat;
    pin.R = 0.01;
    pin.flute = 1;
    pin.finalize();
    auto c = idx.make_ctx();
    const double st = 0.2;
    long long n = 0, over = 0;
    for (double y = bb.min_corner().y() + st / 2; y < bb.max_corner().y(); y += st)
        for (double x = bb.min_corner().x() + st / 2; x < bb.max_corner().x(); x += st) {
            if (!ri.inside(x, y) || ri.boundary_dist(x, y, 3.0) >= 3.0) continue;
            const double t = idx.drop(x, y, pin, c);
            const float s = g.at(x, y, -1e9f);
            if (!std::isfinite(t) || s < -1e8f) continue;
            ++n;
            const double d = s - t;
            if (d > 0.2) ++over;
            E.max = std::max(E.max, d);
        }
    double per = 0;
    for (auto& r : boundary_rings(outline)) per += path_length(r);
    E.ran = n > 0;
    E.frac = n ? (double)over / n : 0;
    E.width = per > 0 ? over * st * st / per : 0;
    return E;
}

}  // namespace z1
