#include "z1cam/toolpath.hpp"
#include "z1cam/cancel.hpp"
#include "z1cam/ridge.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <exception>
#include <functional>
#include <map>
#include <mutex>
#include <thread>

namespace z1 {

namespace {

// hundredths of a millimetre <-> mm
inline double H(long long i) { return (double)i / 100.0; }
inline double ceil2(double v) { return std::ceil(v * 100.0 - 1e-6) / 100.0; }

struct Frame {  // row coordinates: u along the row, v across rows (in hundredths)
    bool along_x;
    double x(long long u, long long v) const { return along_x ? H(u) : H(v); }
    double y(long long u, long long v) const { return along_x ? H(v) : H(u); }
};

struct Region {
    long long u0, u1, v0, v1;  // inclusive, hundredths
};

Region centre_region(const Scene& sc, double inset, bool along_x) {  // inset < 0: past the model's edge (a job that cuts the part out)
    double x0 = std::max(0.0, sc.fx0 + inset), x1 = std::min(sc.L, sc.fx1 - inset);
    double y0 = std::max(0.0, sc.fy0 + inset), y1 = std::min(sc.W, sc.fy1 - inset);
    if (x1 < x0 || y1 < y0) throw std::runtime_error("boundary offset leaves no region to machine");
    long long ix0 = (long long)std::ceil(x0 * 100 - 1e-6), ix1 = (long long)std::floor(x1 * 100 + 1e-6);
    long long iy0 = (long long)std::ceil(y0 * 100 - 1e-6), iy1 = (long long)std::floor(y1 * 100 + 1e-6);
    return along_x ? Region{ix0, ix1, iy0, iy1} : Region{iy0, iy1, ix0, ix1};
}

std::vector<long long> positions(long long a, long long b, long long step) {
    std::vector<long long> p;
    for (long long q = a; q <= b; q += step) p.push_back(q);
    if (p.empty() || p.back() != b) p.push_back(b);
    return p;
}

// run f(i) for i in [0,n) on a small thread pool, each thread with its own drop context
template <class F>
void parallel_rows(int n, int threads, const MeshIndex& idx, F f) {
    int nth = threads > 0 ? threads : (int)std::max(1u, std::thread::hardware_concurrency());
    std::atomic<int> next{0};
    std::vector<std::thread> th;
    std::exception_ptr err;  // the first exception in any worker, rethrown here (never escapes a thread)
    std::mutex err_mx;
    std::atomic<bool> failed{false};
    for (int t = 0; t < nth; ++t)
        th.emplace_back([&]() {
            try {
                auto ctx = idx.make_ctx();
                for (int i; !failed && (i = next.fetch_add(1)) < n && !cancel_requested();) f(i, ctx);
            } catch (...) {
                std::lock_guard<std::mutex> lk(err_mx);
                if (!err) err = std::current_exception();
                failed = true;
            }
        });
    for (auto& t : th) t.join();
    if (err) std::rethrow_exception(err);
    throw_if_cancelled();
}

// Keep a subset of samples such that the straight line between consecutive kept points is
// never below the exact drop surface d[] and never more than `tol` above it.
std::vector<int> simplify_range(const std::vector<long long>& u, const std::vector<double>& d, const std::vector<double>& z,
                                int first, int last, double tol) {
    std::vector<int> keep{first};
    auto ok = [&](int a, int b) {
        double du = (double)(u[b] - u[a]);
        if (du <= 0) return false;
        for (int k = a + 1; k < b; ++k) {
            double zl = z[a] + (z[b] - z[a]) * (double)(u[k] - u[a]) / du;
            if (zl < d[k] - 1e-9 || zl > d[k] + tol) return false;
        }
        return true;
    };
    int a = first;
    while (a < last) {
        int b = a + 1;
        while (b + 1 <= last && ok(a, b + 1)) ++b;
        keep.push_back(b);
        a = b;
    }
    return keep;
}

struct LinePt {
    long long u;
    double z;
};
struct ReachHit {
    long long u;
    double short_by;
};

// Plan one straight line of the raster (u ascending from ua to ub, hundredths).
// DB(u): drop of the whole tool body (cone + shank), so no part of the tool goes below the
//        target surface. DC(u): drop of the cutting part only, for the reach check.
// - base samples every `ss`; where the chord to the midpoint is off by > 2 um or the drop jumps,
//   every 0.01 mm grid point in between is evaluated;
// - a jump between adjacent 0.01 mm points (steeper than any cutter flank) becomes a staircase
//   (across at the high Z, then straight down / straight up, then across), never a diagonal;
// - Z is rounded UP to 0.01 mm; points are dropped only if the chord stays above every
//   evaluated drop and within `tol` of it.
template <class FB, class FC>
std::vector<LinePt> plan_line(long long ua, long long ub, long long ss, double tol, FB DB, FC DC, double reach_tol,
                              std::vector<ReachHit>& reach) {
    auto base = positions(ua, ub, ss);
    std::vector<double> db(base.size());
    for (size_t k = 0; k < base.size(); ++k) {
        db[k] = DB(base[k]);
        double dc = DC(base[k]);
        if (db[k] - dc > reach_tol) reach.push_back({base[k], db[k] - dc});
    }
    std::vector<long long> U;
    std::vector<double> D;
    for (size_t k = 0; k + 1 < base.size(); ++k) {
        U.push_back(base[k]);
        D.push_back(db[k]);
        long long p = base[k], q = base[k + 1];
        if (q - p > 1) {
            long long m = (p + q) / 2;
            double dm = DB(m);
            double chord = db[k] + (db[k + 1] - db[k]) * (double)(m - p) / (double)(q - p);
            if (dm > chord + 0.002 || std::fabs(db[k + 1] - db[k]) > 0.1) {
                for (long long i = p + 1; i < q; ++i) { U.push_back(i); D.push_back(i == m ? dm : DB(i)); }
            } else {
                U.push_back(m);
                D.push_back(dm);
            }
        }
    }
    U.push_back(base.back());
    D.push_back(db.back());
    // staircase at discontinuities
    std::vector<long long> u2;
    std::vector<double> d2, z2;
    std::vector<char> f2;
    auto push = [&](long long u, double d, double z, char f) { u2.push_back(u); d2.push_back(d); z2.push_back(z); f2.push_back(f); };
    for (size_t i = 0; i < U.size(); ++i) {
        if (i > 0 && U[i] - U[i - 1] == 1 && std::fabs(D[i] - D[i - 1]) > 0.05) {
            double zh = ceil2(std::max(D[i], D[i - 1]));
            f2.back() = 1;
            if (D[i] < D[i - 1]) push(U[i], D[i - 1], zh, 1);  // across high, then down
            else push(U[i - 1], D[i], zh, 1);                  // up first, then across
            push(U[i], D[i], ceil2(D[i]), 1);
            continue;
        }
        push(U[i], D[i], ceil2(D[i]), 0);
    }
    f2.front() = 1;
    f2.back() = 1;
    std::vector<LinePt> out;
    int s = 0;
    for (int i = 1; i < (int)u2.size(); ++i) {
        if (!f2[i]) continue;
        std::vector<int> keep = (u2[i] == u2[s]) ? std::vector<int>{s, i} : simplify_range(u2, d2, z2, s, i, tol);
        for (size_t j = out.empty() ? 0 : 1; j < keep.size(); ++j) out.push_back({u2[keep[j]], z2[keep[j]]});
        s = i;
    }
    return out;
}

// where the tool centre may go when finishing is clipped to the model: the model's XY silhouette
// (its triangles rasterised at `res`, cell centres) grown by `grow` mm.
struct SilMask {
    double x0 = 0, y0 = 0, res = 0.1;
    int nx = 0, ny = 0;
    std::vector<char> m;
    bool at(double x, double y) const {
        const int i = (int)std::floor((x - x0) / res), j = (int)std::floor((y - y0) / res);
        if (i < 0 || j < 0 || i >= nx || j >= ny) return false;
        return m[(size_t)j * nx + i] != 0;
    }
};
// Speed Mode: the in-process stock while roughing is planned (a conservative height map): a cut lowers only the
// cells that lie wholly inside the flat bit's disc; a query sees every cell that touches the corridor. Starts at the stock top.
struct ZMap {
    double x0 = 0, y0 = 0, res = 0.25;
    int nx = 0, ny = 0;
    std::vector<float> h;
    ZMap(double L, double W, double r) : res(r) {
        x0 = -5; y0 = -5;
        nx = (int)std::ceil((L + 10) / res);
        ny = (int)std::ceil((W + 10) / res);
        h.assign((size_t)nx * ny, 0.f);
    }
    template <class F>
    void disc(double cx, double cy, double rad, bool inner, F f) {
        const double c = 0.7072 * res;  // half the cell diagonal
        const double lim = inner ? rad - c : rad + c;
        if (lim <= 0) return;
        const int i0 = std::max(0, (int)std::floor((cx - lim - x0) / res)), i1 = std::min(nx - 1, (int)std::floor((cx + lim - x0) / res));
        const int j0 = std::max(0, (int)std::floor((cy - lim - y0) / res)), j1 = std::min(ny - 1, (int)std::floor((cy + lim - y0) / res));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                const double px = x0 + (i + 0.5) * res - cx, py = y0 + (j + 0.5) * res - cy;
                if (px * px + py * py <= lim * lim) f(h[(size_t)j * nx + i]);
            }
    }
    void cut(double ax, double ay, double bx, double by, double z, double rad) {
        const double L = std::hypot(bx - ax, by - ay);
        const int n = std::max(1, (int)std::ceil(L / (res * 0.5)));
        for (int k = 0; k <= n; ++k) {
            const double t = (double)k / n;
            disc(ax + (bx - ax) * t, ay + (by - ay) * t, rad, true, [&](float& v) { v = std::min(v, (float)z); });
        }
    }
    double highest(double ax, double ay, double bx, double by, double rad) {
        const double L = std::hypot(bx - ax, by - ay);
        const int n = std::max(1, (int)std::ceil(L / (res * 0.5)));
        float m = -1e9f;
        for (int k = 0; k <= n; ++k) {
            const double t = (double)k / n;
            disc(ax + (bx - ax) * t, ay + (by - ay) * t, rad, false, [&](float& v) { m = std::max(m, v); });
        }
        return m < -1e8f ? 0.0 : (double)m;
    }
};

SilMask silhouette_mask(const Mesh& model, double grow, double res) {
    SilMask M;
    M.res = res;
    M.x0 = model.bmin.x - grow - 2 * res;
    M.y0 = model.bmin.y - grow - 2 * res;
    M.nx = (int)std::ceil((model.bmax.x + grow + 2 * res - M.x0) / res) + 1;
    M.ny = (int)std::ceil((model.bmax.y + grow + 2 * res - M.y0) / res) + 1;
    std::vector<char> cov((size_t)M.nx * M.ny, 0);
    for (auto& f : model.f) {
        const V3 &a = model.v[f[0]], &b = model.v[f[1]], &c = model.v[f[2]];
        const double den = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
        if (std::fabs(den) < 1e-14) continue;  // edge-on (vertical) triangle: covers no area
        const int i0 = std::max(0, (int)std::floor((std::min({a.x, b.x, c.x}) - M.x0) / res - 0.5));
        const int i1 = std::min(M.nx - 1, (int)std::ceil((std::max({a.x, b.x, c.x}) - M.x0) / res - 0.5));
        const int j0 = std::max(0, (int)std::floor((std::min({a.y, b.y, c.y}) - M.y0) / res - 0.5));
        const int j1 = std::min(M.ny - 1, (int)std::ceil((std::max({a.y, b.y, c.y}) - M.y0) / res - 0.5));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                const double px = M.x0 + (i + 0.5) * res, py = M.y0 + (j + 0.5) * res;
                const double l1 = ((b.y - c.y) * (px - c.x) + (c.x - b.x) * (py - c.y)) / den;
                const double l2 = ((c.y - a.y) * (px - c.x) + (a.x - c.x) * (py - c.y)) / den;
                const double e = -1e-9;
                if (l1 >= e && l2 >= e && 1 - l1 - l2 >= e) cov[(size_t)j * M.nx + i] = 1;
            }
    }
    // grow by `grow` (+ half a cell, so a centre within `grow` of the outline counts): stamp a disc on every edge cell
    M.m = cov;
    const int g = (int)std::ceil(grow / res + 0.5);
    std::vector<std::pair<int, int>> disc;
    for (int dj = -g; dj <= g; ++dj)
        for (int di = -g; di <= g; ++di)
            if (std::hypot(di, dj) * res <= grow + 0.5 * res + 1e-9) disc.push_back({di, dj});
    for (int j = 0; j < M.ny; ++j)
        for (int i = 0; i < M.nx; ++i) {
            if (!cov[(size_t)j * M.nx + i]) continue;
            const bool edge = (i == 0 || !cov[(size_t)j * M.nx + i - 1]) || (i == M.nx - 1 || !cov[(size_t)j * M.nx + i + 1]) ||
                              (j == 0 || !cov[(size_t)(j - 1) * M.nx + i]) || (j == M.ny - 1 || !cov[(size_t)(j + 1) * M.nx + i]);
            if (!edge) continue;
            for (auto& d : disc) {
                const int ii = i + d.first, jj = j + d.second;
                if (ii >= 0 && jj >= 0 && ii < M.nx && jj < M.ny) M.m[(size_t)jj * M.nx + ii] = 1;
            }
        }
    return M;
}


// the order of a pass's runs. Open tour from (x0, y0) over runs given by their two ends; each run may be cut in
// either direction. Nearest neighbour (by `cost`), then 2-opt: reversing a stretch of the tour reverses each run in it, so a
// move only changes the two links at its ends. `cost` must be symmetric. Deterministic (no time limit, a sweep cap).
struct RunEnds {
    double sx, sy, ex, ey;
};
template <class C>
std::vector<std::pair<int, bool>> order_tour(const std::vector<RunEnds>& R, double x0, double y0, C cost, int max_sweeps = 12) {
    const int n = (int)R.size();
    std::vector<std::pair<int, bool>> T;
    if (n == 0) return T;
    std::vector<char> used((size_t)n, 0);
    double cx = x0, cy = y0;
    for (int done = 0; done < n; ++done) {
        int best = -1;
        bool rev = false;
        double bc = 1e300;
        for (int i = 0; i < n; ++i) {
            if (used[(size_t)i]) continue;
            const double c0 = cost(cx, cy, R[(size_t)i].sx, R[(size_t)i].sy), c1 = cost(cx, cy, R[(size_t)i].ex, R[(size_t)i].ey);
            if (c0 < bc) { bc = c0; best = i; rev = false; }
            if (c1 < bc) { bc = c1; best = i; rev = true; }
        }
        used[(size_t)best] = 1;
        T.push_back({best, rev});
        cx = rev ? R[(size_t)best].sx : R[(size_t)best].ex;
        cy = rev ? R[(size_t)best].sy : R[(size_t)best].ey;
    }
    if (n > 6000) return T;  // 2-opt is O(n^2) per sweep
    auto A = [&](int k, double& x, double& y) {  // start of the k-th run as cut
        const auto& r = R[(size_t)T[(size_t)k].first];
        if (T[(size_t)k].second) { x = r.ex; y = r.ey; } else { x = r.sx; y = r.sy; }
    };
    auto B = [&](int k, double& x, double& y) {  // its end; k = -1 is the start point
        if (k < 0) { x = x0; y = y0; return; }
        const auto& r = R[(size_t)T[(size_t)k].first];
        if (T[(size_t)k].second) { x = r.sx; y = r.sy; } else { x = r.ex; y = r.ey; }
    };
    for (int sweep = 0; sweep < max_sweeps; ++sweep) {
        bool improved = false;
        for (int a = 0; a < n - 1; ++a) {
            double pbx, pby, sax, say;
            B(a - 1, pbx, pby);
            A(a, sax, say);
            const double c_in = cost(pbx, pby, sax, say);
            for (int b = a + 1; b < n; ++b) {
                double ebx, eby;
                B(b, ebx, eby);
                double old_c = c_in, new_c = cost(pbx, pby, ebx, eby);
                if (b + 1 < n) {
                    double nax, nay;
                    A(b + 1, nax, nay);
                    old_c += cost(ebx, eby, nax, nay);
                    new_c += cost(sax, say, nax, nay);
                }
                if (new_c < old_c - 1e-9) {
                    std::reverse(T.begin() + a, T.begin() + b + 1);
                    for (int k = a; k <= b; ++k) T[(size_t)k].second = !T[(size_t)k].second;
                    improved = true;
                    break;  // position a changed: go on with the next a
                }
            }
        }
        if (!improved) break;
    }
    return T;
}

}  // namespace

void check_inside_stock(const Job& job, const OpPath& P) {
    if (!P.op.inside_stock) return;
    for (auto& p : P.pts)
        if (p.x < -1e-6 || p.y < -1e-6 || p.x > job.L + 1e-6 || p.y > job.W + 1e-6) {
            char b[200];
            std::snprintf(b, sizeof b, "%s REFUSED: the tool centre would leave the stock outline at X%.2f Y%.2f (\"Stay inside the stock\" is on)",
                          P.op.name.c_str(), p.x, p.y);
            throw RefusedError(b);
        }
}

const char* restart_kind_name(int kind) {
    switch (kind) {
        case 0: return "row";
        case 1: return "level";
        case 2: return "rest";
        default: return "start";
    }
}

int add_rest_passes(const Job& job, OpPath& fin, const StockGrid& before, double margin) {
    const Tool& t = fin.tool;
    const double reach = t.flute - margin;  // deepest bite allowed per pass
    if (reach <= 0.2) throw std::runtime_error(fin.op.name + ": cutting length too short for rest passes");
    // square max filter of the stock heights over the tool's body radius (conservative: square >= disc)
    const int nx = before.nx, ny = before.ny;
    const double res = before.res;
    const int h = (int)std::ceil((t.shank_lim + res) / res);
    std::vector<float> tmp(before.z.size()), mx(before.z.size());
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            float m = -1e9f;
            for (int k = std::max(0, i - h); k <= std::min(nx - 1, i + h); ++k) m = std::max(m, before.z[(size_t)j * nx + k]);
            tmp[(size_t)j * nx + i] = m;
        }
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            float m = -1e9f;
            for (int k = std::max(0, j - h); k <= std::min(ny - 1, j + h); ++k) m = std::max(m, tmp[(size_t)k * nx + i]);
            mx[(size_t)j * nx + i] = m;
        }
    auto S = [&](double x, double y) {
        int i = std::clamp((int)std::floor((x - before.x0) / res), 0, nx - 1);
        int j = std::clamp((int)std::floor((y - before.y0) / res), 0, ny - 1);
        return (double)mx[(size_t)j * nx + i];
    };
    // sample every row line every 0.05 mm (interpolated; the line itself is gouge-free)
    const double ds = 0.05;
    const auto& rows = fin.row_lines;
    if (rows.empty()) return 0;
    struct Smp { double x, y, z; };
    std::vector<std::vector<Smp>> smp(rows.size());
    for (size_t r = 0; r < rows.size(); ++r) {
        const auto& L = rows[r];
        for (size_t i = 0; i < L.size(); ++i) {
            smp[r].push_back({L[i].x, L[i].y, L[i].z});
            if (i + 1 < L.size()) {
                double len = std::hypot(L[i + 1].x - L[i].x, L[i + 1].y - L[i].y);
                int n = (int)std::floor(len / ds);
                for (int k = 1; k < n; ++k) {
                    double u = k * ds / len;
                    smp[r].push_back({L[i].x + (L[i + 1].x - L[i].x) * u, L[i].y + (L[i + 1].y - L[i].y) * u,
                                      L[i].z + (L[i + 1].z - L[i].z) * u});
                }
            }
        }
    }
    // need: stock around the tool deeper than one bite; then dilate by the body radius + 0.5 mm
    double smax = -kInf, zlow = kInf;
    struct Hit { double x, y; };
    std::vector<Hit> need;
    // stage 1: square max filter (cheap, conservative); stage 2: exact disc test with the tool's
    // non-cutting envelope at each radius: would the full pass put the shank/collar within
    // `coll_margin` of the stock left by the previous ops?
    const double coll_margin = 0.5;
    const int hk = (int)std::ceil(t.max_r() / res) + 1;
    for (size_t r = 0; r < smp.size(); ++r)
        for (auto& q : smp[r]) {
            double sv = S(q.x, q.y);
            if (sv - q.z <= reach) continue;
            int ci = (int)std::floor((q.x - before.x0) / res), cj = (int)std::floor((q.y - before.y0) / res);
            bool hit = false;
            for (int dj = -hk; dj <= hk && !hit; ++dj)
                for (int di = -hk; di <= hk && !hit; ++di) {
                    int ii = ci + di, jj = cj + dj;
                    if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                    double px = before.x0 + (ii + 0.5) * res - q.x, py = before.y0 + (jj + 0.5) * res - q.y;
                    double rr = std::sqrt(px * px + py * py);
                    double nh = t.noncut_h(rr);
                    if (nh == kInf) continue;
                    if (before.z[(size_t)jj * nx + ii] > q.z + nh - coll_margin) hit = true;
                }
            if (hit) { need.push_back({q.x, q.y}); smax = std::max(smax, sv); zlow = std::min(zlow, q.z); }
        }
    if (need.empty()) return 0;
    const double grow = t.shank_lim + 0.5;
    // coarse grid of needed points for the dilation test
    const double cs = 1.0;
    double gx0 = 0, gy0 = 0;
    int gnx = (int)std::ceil(job.L / cs) + 2, gny = (int)std::ceil(job.W / cs) + 2;
    std::vector<std::vector<int>> bucket((size_t)gnx * gny);
    for (size_t k = 0; k < need.size(); ++k) {
        int i = std::clamp((int)((need[k].x - gx0) / cs), 0, gnx - 1), j = std::clamp((int)((need[k].y - gy0) / cs), 0, gny - 1);
        bucket[(size_t)j * gnx + i].push_back((int)k);
    }
    auto near_need = [&](double x, double y) {
        int i0 = std::max(0, (int)((x - grow - gx0) / cs)), i1 = std::min(gnx - 1, (int)((x + grow - gx0) / cs));
        int j0 = std::max(0, (int)((y - grow - gy0) / cs)), j1 = std::min(gny - 1, (int)((y + grow - gy0) / cs));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i)
                for (int k : bucket[(size_t)j * gnx + i])
                    if (std::hypot(need[k].x - x, need[k].y - y) <= grow) return true;
        return false;
    };
    std::vector<std::vector<char>> mask(smp.size());
    for (size_t r = 0; r < smp.size(); ++r) {
        mask[r].resize(smp[r].size());
        for (size_t k = 0; k < smp[r].size(); ++k) mask[r][k] = near_need(smp[r][k].x, smp[r][k].y);
    }
    // levels
    std::vector<double> levels;
    for (double c = ceil2(smax - reach); c > zlow + 0.01; c = ceil2(c - reach)) levels.push_back(c);
    if (levels.empty()) return 0;
    std::vector<PathPt> pre;
    std::vector<size_t> lv_start;  // index in `pre` of each level's first plunge (restart marks)
    const auto& op = fin.op;
    // at each level only where the earlier stock stands above it within the cutter's square (no air), and the
    // lifts between runs go 1 mm over that stock (within the tool's widest radius) instead of to start Z
    const StockGrid Mc = max_filter(before, t.r_cut + 0.05);
    const StockGrid Mb = max_filter(before, t.max_r() + 0.05);
    auto lift_over = [&](const PathPt& a, const PathPt& b) {
        double m = std::max(a.z, b.z);
        const double len = std::hypot(b.x - a.x, b.y - a.y);
        const int n = std::max(1, (int)std::ceil(len / 0.2));
        for (int k = 0; k <= n; ++k) {
            const double u = (double)k / n;
            m = std::max(m, (double)Mb.at(a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u, -1e9f));
        }
        return std::min(job.start_z, ceil2(m + 1.0));
    };
    for (double c : levels) {
        throw_if_cancelled();
        bool fwd = true;
        bool level_first = true;
        for (size_t r = 0; r < smp.size(); ++r) {
            std::vector<std::vector<PathPt>> runs;
            size_t k = 0;
            auto keep = [&](size_t kk) {
                if (!mask[r][kk]) return false;
                const auto& q = smp[r][kk];
                return (double)Mc.at(q.x, q.y, -1e9f) > std::max(q.z, c) + 0.02;
            };
            while (k < smp[r].size()) {
                if (!keep(k)) { ++k; continue; }
                std::vector<PathPt> run;
                while (k < smp[r].size() && keep(k)) {
                    auto& q = smp[r][k];
                    run.push_back({q.x, q.y, ceil2(std::max(q.z, c)), 1, op.feed});
                    ++k;
                }
                runs.push_back(std::move(run));
            }
            if (runs.empty()) continue;
            if (!fwd) {
                std::reverse(runs.begin(), runs.end());
                for (auto& rn : runs) std::reverse(rn.begin(), rn.end());
            }
            fwd = !fwd;
            for (auto& rn : runs) {
                // enter from above the stock: retract, travel, plunge (the first entry from start Z: the post's start sequence)
                if (!pre.empty()) {
                    const PathPt e = pre.back();
                    const double zl = lift_over(e, rn[0]);
                    pre.push_back({e.x, e.y, zl, 0, 0});
                    pre.push_back({rn[0].x, rn[0].y, zl, 0, 0});
                    const double zd = std::max({rn[0].z, ceil2((double)Mc.at(rn[0].x, rn[0].y, -1e9f) + 0.5),
                                                ceil2((double)Mb.at(rn[0].x, rn[0].y, -1e9f) - t.flute + 0.5)});
                    if (zd < zl - 0.05) pre.push_back({rn[0].x, rn[0].y, zd, 0, 0});
                } else {
                    pre.push_back({rn[0].x, rn[0].y, job.start_z, 0, 0});
                }
                PathPt first = rn[0];
                first.feed = op.plunge_feed;
                if (level_first) { lv_start.push_back(pre.size()); level_first = false; }
                pre.push_back(first);
                for (size_t i = 1; i < rn.size(); ++i) pre.push_back(rn[i]);
            }
        }
    }
    if (pre.empty()) return 0;
    pre.push_back({pre.back().x, pre.back().y, job.start_z, 0, 0});
    // the original finishing pass starts with its plunge at (start_x, start_y): travel there first
    pre.push_back({fin.start_x, fin.start_y, job.start_z, 0, 0});
    double sx = pre[1].x, sy = pre[1].y;
    pre.erase(pre.begin());  // the first entry G0 is implied by the post's start sequence
    fin.pts.insert(fin.pts.begin(), pre.begin(), pre.end());
    {  // restart marks: one per rest level, then the finishing pass's own (shifted)
        std::vector<RestartMark> mk;
        int n = 0;
        for (size_t k : lv_start) mk.push_back({k - 1, 2, ++n});
        for (auto m : fin.marks) { m.pt += pre.size(); mk.push_back(m); }
        fin.marks = std::move(mk);
    }
    fin.start_x = sx;
    fin.start_y = sy;
    check_inside_stock(job, fin);
    char b[240];
    std::snprintf(b, sizeof b, "rest pre-passes: %zu levels (%.2f .. %.2f) over %zu deep spots, max %.2f mm per bite", levels.size(),
                  levels.front(), levels.back(), need.size(), reach);
    fin.notes.push_back(b);
    return (int)levels.size();
}

double stepover_from_scallop(const Tool& t, double h) {
    switch (t.kind) {
        case ToolKind::Ball: return 2 * std::sqrt(std::max(0.0, 2 * t.R * h - h * h));
        case ToolKind::VBit: return 2 * t.rt + 2 * h * t.tan_ha;
        case ToolKind::Flat: return NAN;
    }
    return NAN;
}

OpPath make_finishing(const Job& job, const Operation& op, const Tool& tool, const Scene& sc, const MeshIndex& idx,
                      int threads, const StockGrid* before) {
    OpPath P;
    P.op = op;
    P.tool = tool;
    const bool along_x = op.angle == 0;
    Frame F{along_x};
    double so = op.stepover;
    if (!std::isnan(op.scallop)) {
        so = stepover_from_scallop(tool, op.scallop);
        if (std::isnan(so)) throw std::runtime_error(op.name + ": scallop needs a ball or V-bit; give 'stepover' for a flat tool");
        char b[160];
        std::snprintf(b, sizeof b, "stepover %.3f mm from scallop %.4f mm", so, op.scallop);
        P.notes.push_back(b);
    }
    long long so_i = std::max(1LL, (long long)std::floor(so * 100 + 1e-6));
    long long ss_i = std::max(1LL, (long long)std::llround(op.sample_step * 100));
    // Speed Mode: the candidate rows are exactly the Normal job's rows; every k-th of them (k Normal
    // stepovers <= the spacing the scallop budget allows on a flat surface) is always cut, the rows in between only where the
    // surface is steep enough across the rows to need them (the cusp between rows d apart on a plane with slopes gu, gv:
    // d_eff = d * sqrt((1+gu^2+gv^2)/(1+gu^2))). On steep areas Speed Mode cuts the very rows Normal cuts.
    bool adaptive = false;
    int levels = 0;
    double s_budget = NAN;
    std::vector<int> chain = {1};  // row multiples per level (each divides the next): {1, 2, 4}, {1, 3}, ...
    // slope-aware rows. The plane ridge model (ridge.hpp) gives the widest spacing that keeps the ridge under
    // the target at each slope and direction. Base rows: the flat-ground spacing (the scallop rule, or the given stepover; Speed
    // Mode: its flat-ground budget), never wider than the plane model allows on flat ground nor than the bit's preset stepover.
    // Fill-in rows: each base gap halved up to `levels` times (positions on the 0.01 mm grid), cut only where the slope
    // around the gap needs a narrower spacing.
    const bool slope = op.slope_aware && is_finish(op.type);
    double ridge_t = NAN, s_flat = NAN, s_cap = NAN, s_fine_need = NAN;
    long long base_i = 0;
    std::shared_ptr<const RidgeTable> rtab;
    if (slope) {
        ridge_t = op_ridge(op);
        s_flat = so;
        if (!std::isnan(op.speed_scallop)) {
            const double sb = stepover_from_scallop(tool, op.speed_scallop);
            if (std::isfinite(sb)) s_flat = std::max(s_flat, sb);
            ridge_t = std::max(ridge_t, op.speed_scallop);
        }
        if (op.preset_cap != 2 && std::isfinite(op.preset_stepover) && op.preset_stepover > 0) {
            s_cap = op.preset_stepover;
            // auto: Makera's V-bit preset is half the flat tip (an engraving overlap); a raster narrower than the tip leaves no
            // less ridge on flat ground (zero either way), so a flat-tip V-bit is capped at its tip width
            if (op.preset_cap == 0 && tool.kind == ToolKind::VBit && tool.rt > 0) s_cap = std::max(s_cap, 2 * tool.rt);
        }
        const double s_hi = std::isfinite(s_cap) ? std::min(s_flat, s_cap) : s_flat;
        rtab = ridge_table(tool, ridge_t, std::max(0.01, s_hi));
        base_i = std::max(1LL, (long long)std::floor(rtab->allowed_at(0, 0) * 100 + 1e-6));
        s_fine_need = rtab->allowed[(size_t)((RidgeTable::kTheta - 1) * RidgeTable::kPhi + RidgeTable::kPhi - 1)];
        // fill-in: each base gap gets the number of rows its slope needs (up to 16, never closer than 0.01 mm), so a 45 deg wall
        // that needs 0.14 mm rows gets 0.15 / 0.10 mm, not a halving cascade down to 0.075
        adaptive = s_fine_need < H(base_i) - 1e-9 && base_i >= 2;
        levels = adaptive ? 1 : 0;
        if (adaptive) chain.push_back(2);
        so_i = base_i;
    }
    if (!slope && !std::isnan(op.speed_scallop)) {
        s_budget = stepover_from_scallop(tool, op.speed_scallop);
        const int k = std::isfinite(s_budget) ? (int)std::floor(s_budget / H(so_i) + 1e-9) : 1;
        if (k >= 2) {
            if (k == 3) chain = {1, 3};
            else
                for (int m = 2; m <= std::min(k, 16); m *= 2) chain.push_back(m);
            levels = (int)chain.size() - 1;
            adaptive = true;
        }
    }
    const long long sf_i = so_i;
    const long long row_i = so_i;
    P.stepover_used = slope ? H(base_i) : H(so_i * chain.back());
    // a part that is cut out: the bit goes just past the outline, into the trench beside it (a detail pass only its tip)
    const double band_reach = !(sc.band > 0) ? 0.0 : op.type == OpType::Detail ? 0.3 : tool.r_cut + 0.05;
    Region R = centre_region(sc, sc.band > 0 ? -band_reach : op.boundary_offset, along_x);
    auto rows_v = positions(R.v0, R.v1, row_i);
    std::vector<char> dup_row;  // (unused since the per-gap fill-in; kept empty)
    const double floor_z = sc.model.bmin.z;
    Tool body = tool;  // the whole tool body: cone/ball continues up to the shank radius, then the shank
    body.flute = 1e9;
    body.finalize();
    auto drop_with = [&](const Tool& t, double x, double y, MeshIndex::Ctx& c) {
        double d = idx.drop(x, y, t, c);
        // nothing under the tool: outside the model's silhouette (inside its bounding box). Keep the
        // stock top there, as everywhere outside the model (or cut to floor in that mode).
        if (d == -kInf) d = sc.frame ? 0.0 : floor_z;
        return d;
    };
    const double reach_tol = 0.02;
    // per base gap and per 0.25 mm along the rows, how many rows the gap needs (1 = the base rows alone): the
    // slope of the surface the tool follows (its body's drop surface) on a 0.25 mm grid, the widest spacing the plane model
    // allows at each node, the narrowest over the nodes between the two base rows and one node either side along the row
    std::vector<int> fill_gap;                         // per row: -1 a base row, else the base gap it fills
    std::vector<std::vector<int>> fill_qs;             // per fill-in row: the denominators of its fraction of the gap
    std::vector<std::vector<unsigned char>> gap_need;  // [gap][sample]
    const long long cu7 = 25;
    const auto ucs7 = positions(R.u0, R.u1, cu7);
    if (slope && adaptive) {
        const auto base = positions(R.v0, R.v1, base_i);
        const auto vs = positions(R.v0, R.v1, 25);
        const int nv = (int)vs.size(), nu = (int)ucs7.size(), ngap = (int)base.size() - 1;
        std::vector<std::vector<float>> Dg((size_t)nv, std::vector<float>((size_t)nu));
        parallel_rows(nv, threads, idx, [&](int j, MeshIndex::Ctx& c) {
            for (int k = 0; k < nu; ++k) Dg[(size_t)j][(size_t)k] = (float)drop_with(body, F.x(ucs7[k], vs[j]), F.y(ucs7[k], vs[j]), c);
        });
        std::vector<std::vector<float>> A((size_t)nv, std::vector<float>((size_t)nu));
        for (int j = 0; j < nv; ++j)
            for (int k = 0; k < nu; ++k) {
                const int k0 = std::max(0, k - 1), k1 = std::min(nu - 1, k + 1), j0 = std::max(0, j - 1), j1 = std::min(nv - 1, j + 1);
                const double gu = k1 > k0 ? (Dg[(size_t)j][(size_t)k1] - Dg[(size_t)j][(size_t)k0]) / H(ucs7[k1] - ucs7[k0]) : 0;
                const double gv = j1 > j0 ? (Dg[(size_t)j1][(size_t)k] - Dg[(size_t)j0][(size_t)k]) / H(vs[j1] - vs[j0]) : 0;
                double th, ph;
                RidgeTable::angles(gu, gv, th, ph);
                A[(size_t)j][(size_t)k] = (float)rtab->allowed_at(th, ph);
            }
        const double v0mm = H(R.v0);
        gap_need.assign((size_t)std::max(0, ngap), std::vector<unsigned char>((size_t)nu, 1));
        parallel_rows(ngap, threads, idx, [&](int g, MeshIndex::Ctx&) {
            const long long wi = base[(size_t)g + 1] - base[(size_t)g];
            const double w = H(wi);
            const int nmax = (int)std::min<long long>(16, wi);
            const int ja = std::clamp((int)std::floor((H(base[(size_t)g]) - v0mm) / 0.25), 0, nv - 1);
            const int jb = std::clamp((int)std::ceil((H(base[(size_t)g + 1]) - v0mm) / 0.25), 0, nv - 1);
            for (int k = 0; k < nu; ++k) {
                float a = 1e9f;
                for (int j = ja; j <= jb; ++j)
                    for (int kk = std::max(0, k - 1); kk <= std::min(nu - 1, k + 1); ++kk) a = std::min(a, A[(size_t)j][(size_t)kk]);
                if (w <= a + 1e-6) continue;
                // rows on the 0.01 mm grid may sit up to 0.005 mm off the exact fraction: plan for 0.01 mm less
                const int n = (int)std::ceil(w / std::max(0.005, (double)a - 0.01) - 1e-9);
                gap_need[(size_t)g][(size_t)k] = (unsigned char)std::clamp(n, 2, std::max(2, nmax));
            }
        });
        // the rows: every base row, and in each gap the fractions p/q (lowest terms) of every row count the gap needs somewhere
        rows_v.clear();
        double finest = H(base_i);
        for (int g = 0; g < ngap; ++g) {
            rows_v.push_back(base[(size_t)g]);
            fill_gap.push_back(-1);
            fill_qs.push_back({});
            std::vector<char> seen(17, 0);
            for (unsigned char n : gap_need[(size_t)g]) seen[n] = 1;
            const long long wi = base[(size_t)g + 1] - base[(size_t)g];
            std::map<long long, std::vector<int>> at;  // position -> denominators
            for (int n = 2; n <= 16; ++n) {
                if (!seen[(size_t)n]) continue;
                finest = std::min(finest, H(wi) / n);
                for (int i = 1; i < n; ++i) {
                    int a = i, b = n;
                    while (b) { const int t = a % b; a = b; b = t; }
                    const int q = n / a, p = i / a;
                    const long long v = base[(size_t)g] + std::llround((double)p * (double)wi / q);
                    if (v <= base[(size_t)g] || v >= base[(size_t)g + 1]) continue;
                    auto& qs = at[v];
                    if (std::find(qs.begin(), qs.end(), q) == qs.end()) qs.push_back(q);
                }
            }
            for (auto& kv : at) {
                rows_v.push_back(kv.first);
                fill_gap.push_back(g);
                fill_qs.push_back(kv.second);
            }
        }
        rows_v.push_back(base.back());
        fill_gap.push_back(-1);
        fill_qs.push_back({});
        s_fine_need = finest;
    }
    std::vector<std::vector<PathPt>> rowpts(rows_v.size());
    P.row_lines.assign(rows_v.size(), {});
    std::vector<std::vector<std::pair<V3, double>>> reach_rows(rows_v.size());
    // in stock-top mode the rows are clipped to the model's footprint (tool centre within 0.5 mm of the
    // silhouette, so the bit covers the model + its radius + 0.5 mm) instead of rastering over the uncut border
    const bool clip = job.finish_clip && sc.frame;
    // planned on the stock the earlier passes leave: only where this pass removes more than rest_tol
    const bool chained = before && before->ok() && op.chain;
    const double rest_tol = op_rest_tol(op);
    if (op.type == OpType::Detail && !chained)
        throw RefusedError(op.name + ": a detail pass cleans up after a finishing pass: put a finishing pass before it");
    const bool run_mode = clip || adaptive || chained;
    std::vector<std::vector<PathPt>> links(rows_v.size() > 0 ? rows_v.size() - 1 : 0);
    std::vector<std::vector<std::vector<PathPt>>> asc(rows_v.size());  // run mode: ascending runs per row
    std::vector<int> lvl(rows_v.size(), levels);                         // run mode: row level (coarse = levels)
    SilMask mask;                                                        // run mode, clipped: where the tool centre may go
    // the tool centre may pass the model's edge by the bit's cutting radius at the stock top (0.15 mm for a
    // 0.3 mm V-bit tip, 0 for a ball, the radius for a flat), not a fixed 0.5 mm: a full-bed board stays inside the travel
    double slack = std::max(0.0, tool.radius_at_height(0));
    if (sc.band > 0) slack = std::max(slack, band_reach);  // past the edge, into the trench
    if (clip) mask = silhouette_mask(sc.model, slack, 0.1);
    if (!run_mode) {
        parallel_rows((int)rows_v.size(), threads, idx, [&](int r, MeshIndex::Ctx& c) {
            long long v = rows_v[r];
            std::vector<ReachHit> hits;
            auto line = plan_line(
                R.u0, R.u1, ss_i, op.leave_tol, [&](long long u) { return drop_with(body, F.x(u, v), F.y(u, v), c); },
                [&](long long u) { return drop_with(tool, F.x(u, v), F.y(u, v), c); }, reach_tol, hits);
            auto& out = rowpts[r];
            for (auto& p : line) out.push_back({F.x(p.u, v), F.y(p.u, v), p.z, 1, op.feed});
            P.row_lines[r] = out;  // ascending along the row
            if (r % 2 == 1) std::reverse(out.begin(), out.end());
            for (auto& h : hits) reach_rows[r].push_back({V3{F.x(h.u, v), F.y(h.u, v), 0}, h.short_by});
        });
        // links between rows (along v at the row end), planned the same way
        parallel_rows((int)links.size(), threads, idx, [&](int r, MeshIndex::Ctx& c) {
            long long u = (r % 2 == 0) ? R.u1 : R.u0;  // row r ends at u1 if even
            std::vector<ReachHit> hits;
            auto line = plan_line(
                rows_v[r], rows_v[r + 1], ss_i, op.leave_tol, [&](long long w) { return drop_with(body, F.x(u, w), F.y(u, w), c); },
                [&](long long w) { return drop_with(tool, F.x(u, w), F.y(u, w), c); }, reach_tol, hits);
            for (size_t i = 1; i + 1 < line.size(); ++i)  // interior points only; ends are row points
                links[r].push_back({F.x(u, line[i].u), F.y(u, line[i].u), line[i].z, 1, op.feed});
        });
    } else {
        // row levels: row j's level = trailing zero bits of j (capped); the first and the last row are coarse
        const int nrow = (int)rows_v.size();
        if (adaptive && slope)
            for (int j = 0; j < nrow; ++j) lvl[(size_t)j] = fill_gap[(size_t)j] < 0 ? levels : 0;
        else if (adaptive)
            for (int j = 0; j < nrow; ++j) {
                int t = 0;
                if (j == 0 || j == nrow - 1) t = levels;
                else
                    while (t < levels && j % chain[t + 1] == 0) ++t;
                lvl[j] = t;
            }
        // the coarsest level allowed around each point (min-filtered), on a 0.25 mm grid along the rows
        const long long cu = 25;
        auto ucs = positions(R.u0, R.u1, cu);
        std::vector<std::vector<signed char>> ms;
        if (adaptive && slope) {
            // per-gap fill-in (gap_need above); nothing per level here
        } else if (adaptive) {
            std::vector<std::vector<double>> Dc(nrow, std::vector<double>(ucs.size()));
            parallel_rows(nrow, threads, idx, [&](int r, MeshIndex::Ctx& c) {
                for (size_t k = 0; k < ucs.size(); ++k) Dc[r][k] = drop_with(body, F.x(ucs[k], rows_v[r]), F.y(ucs[k], rows_v[r]), c);
            });
            // per 0.25 mm sample along the rows: which rows a gap needs. Leaving out a gap's inner rows is fine when, everywhere those
            // rows reach (the gap +- the tool radius), the surface left without them lies within 80 % of the scallop budget of the surface
            // all Normal rows leave, the extra material measured in the cross-section as the distance from the surface without them to
            // the Normal surface (as the accuracy map measures it). Otherwise the next finer rows in it are cut and their own gaps are
            // checked the same way. Both surfaces come from the exact drops at this sample; balls are taken at this sample only.
            const double target = 0.8 * op.speed_scallop;
            const double sf = H(sf_i);
            const double reach = std::max(tool.r_cut, tool.R) + 0.05;
            auto prof = [&](double d) { return body.body_h(std::fabs(d)); };  // body height above the tip at distance d
            auto vpos = [&](int j) { return H(rows_v[j]); };
            std::vector<std::vector<signed char>> need(nrow, std::vector<signed char>(ucs.size(), (signed char)levels));
            parallel_rows((int)ucs.size(), threads, idx, [&](int k, MeshIndex::Ctx&) {
                const int span = (int)std::ceil(reach / sf) + 1;
                auto gap_ok = [&](int ga, int gb, int /*m*/) {
                    const double va = vpos(ga) - reach, vb = vpos(gb) + reach, h = 0.05;
                    const int n = std::max(2, (int)std::ceil((vb - va) / h) + 1);
                    std::vector<double> with(n), without(n);
                    const int q0 = std::max(0, ga - span), q1 = std::min(nrow - 1, gb + span);
                    for (int t = 0; t < n; ++t) {
                        const double v = va + t * h;
                        double zw = kInf, zo = kInf;
                        for (int q = q0; q <= q1; ++q) {
                            const double z = Dc[q][k] + prof(v - vpos(q));
                            zw = std::min(zw, z);
                            if (q <= ga || q >= gb) zo = std::min(zo, z);  // the gap's inner rows left out
                        }
                        with[t] = zw;
                        without[t] = zo;
                    }
                    const int w = (int)std::ceil(1.5 / h);
                    for (int t = 0; t < n; ++t) {
                        if (!std::isfinite(without[t]) || without[t] - with[t] <= target) continue;
                        double best = without[t] - with[t];  // never more than the vertical difference
                        for (int d = 1; d <= w && d * h < best; ++d)
                            for (int t2 : {t - d, t + d}) {
                                if (t2 < 0 || t2 >= n || !std::isfinite(with[t2])) continue;
                                const double up = std::max(0.0, without[t] - with[t2]);
                                best = std::min(best, std::sqrt(d * h * d * h + up * up));
                            }
                        if (best > target) return false;
                    }
                    return true;
                };
                std::function<void(int, int, int)> check = [&](int ga, int gb, int m) {
                    if (m <= 0 || gb - ga <= 1 || gap_ok(ga, gb, m)) return;
                    for (int j = ga + 1; j < gb; ++j) need[j][k] = (signed char)std::min<int>(need[j][k], m - 1);
                    for (int sa = ga; sa < gb; sa += chain[m - 1]) check(sa, std::min(sa + chain[m - 1], gb), m - 1);
                };
                for (int ga = 0; ga < nrow - 1; ga += chain[levels]) check(ga, std::min(ga + chain[levels], nrow - 1), levels);
            });
            // the ball at one sample also cuts the tool radius along the row: spread each need by that much
            const int wk = (int)std::ceil(tool.r_cut * 100 / cu) + 1;
            ms.assign(nrow, std::vector<signed char>(ucs.size()));
            for (int r = 0; r < nrow; ++r)
                for (int k = 0; k < (int)ucs.size(); ++k) {
                    signed char m = (signed char)levels;
                    for (int q = std::max(0, k - wk); q <= std::min((int)ucs.size() - 1, k + wk); ++q) m = std::min(m, need[r][q]);
                    ms[r][k] = m;
                }
        }
        // no air cutting. Per row, every 0.25 mm: does the tool, sitting on the target there, remove more than
        // rest_tol of the stock the earlier passes left (exact disc of its cutting profile on that stock)? Spread by one sample.
        std::vector<std::vector<char>> needm;
        long long n_need = 0, n_all = 0;
        if (chained) {
            needm.assign(nrow, std::vector<char>(ucs.size(), 0));
            const StockGrid& B = *before;
            const int kk = (int)std::ceil(tool.r_cut / B.res) + 1;
            std::vector<long long> cnt_need(nrow, 0), cnt_all(nrow, 0);
            parallel_rows(nrow, threads, idx, [&](int r, MeshIndex::Ctx& c) {
                std::vector<char> raw(ucs.size(), 0);
                for (size_t k = 0; k < ucs.size(); ++k) {
                    const double x = F.x(ucs[k], rows_v[r]), y = F.y(ucs[k], rows_v[r]);
                    if (clip && !mask.at(x, y)) continue;
                    ++cnt_all[r];
                    const double z = drop_with(body, x, y, c);
                    const int ci = (int)std::floor((x - B.x0) / B.res), cj = (int)std::floor((y - B.y0) / B.res);
                    bool need = false;
                    for (int dj = -kk; dj <= kk && !need; ++dj)
                        for (int di = -kk; di <= kk; ++di) {
                            const int ii = ci + di, jj = cj + dj;
                            if (ii < 0 || jj < 0 || ii >= B.nx || jj >= B.ny) continue;
                            const float sv = B.z[(size_t)jj * B.nx + ii];
                            if (sv < -1e8f) continue;
                            const double px = B.x0 + (ii + 0.5) * B.res - x, py = B.y0 + (jj + 0.5) * B.res - y;
                            const double rr = std::sqrt(px * px + py * py);
                            if (rr > tool.r_cut) continue;
                            if (sv - (z + tool.cut_h(rr)) > rest_tol) { need = true; break; }
                        }
                    raw[k] = need;
                    cnt_need[r] += need;
                }
                for (size_t k = 0; k < ucs.size(); ++k)
                    needm[r][k] = raw[k] || (k > 0 && raw[k - 1]) || (k + 1 < ucs.size() && raw[k + 1]);
            });
            for (int r = 0; r < nrow; ++r) { n_need += cnt_need[r]; n_all += cnt_all[r]; }
            P.air_skipped = n_all ? 1.0 - (double)n_need / n_all : 0;
        }
        auto want = [&](int r, long long u) {
            if (!dup_row.empty() && dup_row[(size_t)r]) return false;
            const long long v = rows_v[r];
            if (clip && !mask.at(F.x(u, v), F.y(u, v))) return false;
            if (chained) {
                const int k = (int)std::clamp((u - R.u0 + cu / 2) / cu, 0LL, (long long)ucs.size() - 1);
                if (!needm[r][k]) return false;
            }
            if (!adaptive || lvl[r] >= levels) return true;
            if (slope) {  // a fill-in row: where its gap needs a row count it belongs to (one 0.25 mm sample either way joins the runs)
                const int g = fill_gap[(size_t)r];
                const int k = (int)std::clamp((u - R.u0 + cu7 / 2) / cu7, 0LL, (long long)ucs7.size() - 1);
                for (int kk = std::max(0, k - 1); kk <= std::min((int)ucs7.size() - 1, k + 1); ++kk) {
                    const int n = gap_need[(size_t)g][(size_t)kk];
                    for (int q : fill_qs[(size_t)r])
                        if (n >= q && n % q == 0) return true;
                }
                return false;
            }
            const int k = (int)std::clamp((u - R.u0 + cu / 2) / cu, 0LL, (long long)ucs.size() - 1);
            return lvl[r] >= ms[r][k];
        };
        P.row_lines.clear();
        parallel_rows(nrow, threads, idx, [&](int r, MeshIndex::Ctx& c) {
            const long long v = rows_v[r];
            // spans of the row to cut, sampled every 0.05 mm
            std::vector<std::pair<long long, long long>> spans;
            long long a = -1, last_in = -1;
            for (long long u = R.u0;; u = std::min(u + 5, R.u1)) {
                const bool in = want(r, u);
                if (in) {
                    if (a < 0) a = u;
                    last_in = u;
                } else if (a >= 0) {
                    spans.push_back({a, last_in});
                    a = -1;
                }
                if (u >= R.u1) break;
            }
            if (a >= 0) spans.push_back({a, last_in});
            for (auto& sp : spans) {
                if (sp.second <= sp.first) continue;  // a single sample: covered by the neighbouring rows
                std::vector<ReachHit> hits;
                auto line = plan_line(
                    sp.first, sp.second, ss_i, op.leave_tol, [&](long long u) { return drop_with(body, F.x(u, v), F.y(u, v), c); },
                    [&](long long u) { return drop_with(tool, F.x(u, v), F.y(u, v), c); }, reach_tol, hits);
                std::vector<PathPt> run;
                for (auto& p : line) run.push_back({F.x(p.u, v), F.y(p.u, v), p.z, 1, op.feed});
                if (run.size() < 2) continue;
                asc[r].push_back(run);
                for (auto& h : hits) reach_rows[r].push_back({V3{F.x(h.u, v), F.y(h.u, v), 0}, h.short_by});
            }
        });
        // the rest pre-passes run along these: with slope-aware fill-in only the base rows (0.30 mm apart they already sweep every
        // spot at the rest levels; running them along the fill-in rows too tripled their runs and lifts)
        for (size_t r = 0; r < asc.size(); ++r)
            if (!(slope && adaptive) || lvl[r] >= levels)
                for (auto& rn : asc[r]) P.row_lines.push_back(rn);
        char b[240];
        size_t nr = 0, nfine = 0;
        for (int r = 0; r < nrow; ++r) {
            nr += asc[r].size();
            if (lvl[r] < levels) nfine += asc[r].size();
        }
        if (clip) {
            std::snprintf(b, sizeof b, "clipped to the model: %zu runs over %zu rows (tool centre within %.2f mm of the silhouette: the "
                          "bit's cutting radius at the stock top)", nr, rows_v.size(), slack);
            P.notes.push_back(b);
        }
        if (chained) {
            std::snprintf(b, sizeof b, "planned on the earlier passes' stock: %.1f %% of the area left alone (this pass would remove %.2f mm or less there)",
                          100 * P.air_skipped, rest_tol);
            P.notes.push_back(b);
        }
        if (adaptive && slope) {
            P.fill_runs = (int)nfine;
        } else if (adaptive) {
            std::snprintf(b, sizeof b, "Speed Mode: every %d%s Normal row (%.3f mm apart) for a %.2f mm scallop on flat areas (budget spacing %.3f mm), "
                          "%zu fill-in runs on the Normal rows (%.3f mm) on steep areas", chain.back(), chain.back() == 2 ? "nd" : chain.back() == 3 ? "rd" : "th",
                          H(sf_i * chain.back()), op.speed_scallop, s_budget, nfine, H(sf_i));
            P.notes.push_back(b);
        }
    }
    if (slope) {
        P.ridge_target = ridge_t;
        P.row_base = H(base_i);
        P.row_finest = adaptive ? s_fine_need : H(base_i);
        char b[320], capb[48] = "";
        if (std::isfinite(s_cap)) std::snprintf(capb, sizeof capb, ", preset cap %.2f", s_cap);
        std::snprintf(b, sizeof b, "slope-aware rows: %.2f mm on flat ground (flat-ground rule %.3f%s), down to %.3f mm where the slope "
                      "across the rows needs it, for ridges <= %.2f mm (plane model); %d fill-in runs",
                      H(base_i), s_flat, capb, P.row_finest, ridge_t, P.fill_runs);
        P.notes.push_back(b);
    }
    // reach: where the tool body sits higher than its cutting part could cut
    {
        std::vector<std::pair<V3, double>> all;
        for (auto& rr : reach_rows) all.insert(all.end(), rr.begin(), rr.end());
        if (!all.empty()) {
            std::sort(all.begin(), all.end(), [](const std::pair<V3, double>& a, const std::pair<V3, double>& b) { return a.second > b.second; });
            char b[256];
            std::snprintf(b, sizeof b, "REACH: at %zu sample points the shank/body would touch the surface before the cutting "
                          "part reaches it (up to %.3f mm short)", all.size(), all[0].second);
            std::string msg = b;
            if (op.on_reach_refuse) {
                msg = op.name + " REFUSED (" + msg + "). Worst locations:";
                for (size_t i = 0; i < all.size() && i < 20; ++i) {
                    std::snprintf(b, sizeof b, "\n  X%.2f Y%.2f  short by %.3f mm", all[i].first.x, all[i].first.y, all[i].second);
                    msg += b;
                }
                msg += "\n  (the tool cannot finish these spots: use a longer-reach tool, or set \"on_reach\": \"limit\" to leave material there)";
                throw RefusedError(msg);
            }
            P.notes.push_back(msg + "; material is LEFT there (on_reach = limit)");
        }
    }
    // assemble
    if (!run_mode) {
        int nrow_mark = 0;
        for (size_t r = 0; r < rowpts.size(); ++r) {
            if (!rowpts[r].empty()) P.marks.push_back({P.pts.size(), 0, ++nrow_mark});
            for (auto& p : rowpts[r]) P.pts.push_back(p);
            if (r < links.size())
                for (auto& p : links[r]) P.pts.push_back(p);
        }
    } else {
        // the coarse rows zig-zag first; then (Speed Mode) the fill-in runs, nearest first. A near neighbour is reached along
        // the surface (exact drop-cutter on a 0.01 mm grid, never below the target), anything further away by a lift, a rapid
        // and a plunge. Lifts go to start Z, or (Speed Mode) 1 mm above the stock top: the in-process stock is never higher.
        auto ctx = idx.make_ctx();
        const double near = std::max(1.0, 3 * P.stepover_used);
        const double lift_z = op.low_lifts ? std::min(job.start_z, 1.0) : job.start_z;
        auto grid = [](double v) { return std::round(v * 100) / 100; };
        int surface_links = 0, lifts = 0, frame_lifts = 0, nrun = 0;
        // with a chained stock a lift goes 1 mm (Speed Mode 0.5 mm) over the highest stock the earlier
        // passes left within the tool's widest radius along the way: the stock while this pass runs is never higher
        StockGrid Mb;
        StockGrid Mcut;  // the highest earlier stock within the cutting radius (the rapid descent before a plunge)
        if (chained) {
            Mb = max_filter(*before, tool.max_r() + 0.05);
            Mcut = max_filter(*before, tool.r_cut + 0.05);
        }
        double lift_lo = kInf, lift_hi = -kInf;
        // with order_runs on a chained pass, a lift goes 0.5 mm over the lowest height the tool BODY clears the
        // earlier stock (cutting part over the stock within its radius, shank over the stock within its radius less the flute,
        // collar / nut less their heights), not over the highest stock within the widest radius
        const bool smart = op.order_runs && chained;
        const bool detail_order = smart && op.type == OpType::Detail;
        StockGrid Msh, Mcol, Mnut;
        const bool col_k = !std::isnan(tool.stickout) && !std::isnan(tool.collar_eff_r);
        const bool nut_k = !std::isnan(tool.nut_bottom) && !std::isnan(tool.nut_r);
        if (smart) {
            Msh = max_filter(*before, tool.shank_lim + 0.05);
            if (col_k) Mcol = max_filter(*before, tool.collar_eff_r + 0.05);
            if (nut_k) Mnut = max_filter(*before, tool.nut_r + 0.05);
        }
        auto need_z = [&](double x, double y) {  // the lowest tip height that clears the earlier stock
            double z = (double)Mcut.at(x, y, -1e9f);
            z = std::max(z, (double)Msh.at(x, y, -1e9f) - tool.flute);
            if (col_k) z = std::max(z, (double)Mcol.at(x, y, -1e9f) - tool.stickout);
            if (nut_k) z = std::max(z, (double)Mnut.at(x, y, -1e9f) - tool.nut_bottom);
            return z;
        };
        auto lift_for = [&](const PathPt& a, const PathPt& b) {
            if (!chained) return std::max(lift_z, a.z);
            if (smart) {
                double m = std::max(a.z, b.z);
                const double len = std::hypot(b.x - a.x, b.y - a.y);
                const int n = std::max(1, (int)std::ceil(len / 0.05));
                for (int k = 0; k <= n; ++k) {
                    const double t = (double)k / n;
                    m = std::max(m, need_z(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t) + 0.5);
                }
                const double zt = std::min(job.start_z, ceil2(m));
                lift_lo = std::min(lift_lo, zt);
                lift_hi = std::max(lift_hi, zt);
                return zt;
            }
            double m = std::max(a.z, b.z);
            const double len = std::hypot(b.x - a.x, b.y - a.y);
            const int n = std::max(1, (int)std::ceil(len / 0.2));
            for (int k = 0; k <= n; ++k) {
                const double t = (double)k / n;
                m = std::max(m, (double)Mb.at(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, -1e9f));
            }
            const double zt = std::min(job.start_z, ceil2(m + (op.low_lifts ? 0.5 : 1.0)));
            lift_lo = std::min(lift_lo, zt);
            lift_hi = std::max(lift_hi, zt);
            return zt;
        };
        // a link that would run over the uncut frame between clipped runs lifts over it instead
        auto leaves_mask = [&](const PathPt& a, const PathPt& b) {
            if (!clip || !job.frame_lift) return false;
            const double len = std::hypot(b.x - a.x, b.y - a.y);
            const int n = std::max(1, (int)std::ceil(len / 0.1));
            for (int k = 1; k < n; ++k) {
                const double t = (double)k / n;
                if (!mask.at(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)) return true;
            }
            return false;
        };
        // a detail pass rides to the next run instead of lifting where that is quicker: the tip stays 0.05 mm over
        // the lowest height that clears the earlier stock (and never below the target), so the ride removes nothing; it leaves the
        // run end straight up and enters the next run straight down at the plunge feed, as a lift would. Times by the guard's
        // model (G1 length / feed, rapids at the firmware's limits).
        int rides = 0;
        const double kRideMax = 8.0;
        // the earlier stock is a 0.1 mm z-map: a ride keeps 0.05 mm over it as a margin for what lies between its cells (checked:
        // a large detail pass with rides and with every link lifted simulate to the identical surface at 0.05 mm)
        const double kRideClear = 0.05;
        // dev only (a check): BURIN_DEV_LINKS=lift makes every link of a detail pass a lift (no rides, no surface links)
        const bool dev_lift_all = op.type == OpType::Detail && [] { const char* e = std::getenv("BURIN_DEV_LINKS"); return e && std::string(e) == "lift"; }();
        auto rapid_s = [](double ax, double ay, double az, double bx, double by, double bz) {
            return rapid_seconds(V3{ax, ay, az}, V3{bx, by, bz});
        };
        auto ride_link = [&](const PathPt& e, const PathPt& b0, std::vector<PathPt>& out) {
            const double len = std::hypot(b0.x - e.x, b0.y - e.y);
            const int n = std::max(1, (int)std::ceil(len / 0.05));
            std::vector<long long> uu;
            std::vector<double> lo, zz;
            std::vector<V3> xy;
            for (int k = 0; k <= n; ++k) {
                const double t = (double)k / n;
                const double x = k == 0 ? e.x : k == n ? b0.x : grid(e.x + (b0.x - e.x) * t);
                const double y = k == 0 ? e.y : k == n ? b0.y : grid(e.y + (b0.y - e.y) * t);
                const double l = std::max(drop_with(body, x, y, ctx), need_z(x, y) + kRideClear);
                uu.push_back(k);
                lo.push_back(l);
                zz.push_back(ceil2(l));
                xy.push_back({x, y, ceil2(l)});
            }
            auto keep = simplify_range(uu, lo, zz, 0, n, 0.05);
            out.clear();
            double secs = 0;
            double px = e.x, py = e.y, pz = e.z;
            auto go = [&](double x, double y, double z, double f) {
                const double d = std::sqrt((x - px) * (x - px) + (y - py) * (y - py) + (z - pz) * (z - pz));
                if (d < 1e-9) return;
                secs += d / f * 60;
                out.push_back({x, y, z, 1, f});
                px = x; py = y; pz = z;
            };
            if (zz[0] > e.z) go(e.x, e.y, zz[0], op.feed);  // straight up out of the run end
            for (size_t j = 1; j < keep.size(); ++j) go(xy[keep[j]].x, xy[keep[j]].y, xy[keep[j]].z, op.feed);
            return secs;  // ends at (b0.x, b0.y, z over b0); the run's first point follows at the plunge feed
        };
        auto lift_secs = [&](const PathPt& e, const PathPt& b0, double zt) {
            const double zd = std::max({b0.z, smart ? ceil2(need_z(b0.x, b0.y) + 0.5) : b0.z});
            return rapid_s(e.x, e.y, e.z, e.x, e.y, zt) + rapid_s(e.x, e.y, zt, b0.x, b0.y, zt) + rapid_s(b0.x, b0.y, zt, b0.x, b0.y, zd) +
                   (zd - b0.z) / std::max(1.0, op.plunge_feed) * 60;
        };
        auto append = [&](const std::vector<PathPt>& rn) {
            if (!P.pts.empty() && detail_order && !dev_lift_all) {
                const PathPt e = P.pts.back(), b0 = rn.front();
                const double len = std::hypot(b0.x - e.x, b0.y - e.y);
                std::vector<PathPt> rl;
                double t_ride = 1e300;
                if (len <= kRideMax && !leaves_mask(e, b0)) {
                    t_ride = ride_link(e, b0, rl);
                    const double zl = rl.empty() ? e.z : rl.back().z;
                    t_ride += (zl - b0.z) / std::max(1.0, op.plunge_feed) * 60;
                }
                const double zt = lift_for(e, b0);
                if (t_ride <= lift_secs(e, b0, zt)) {
                    for (auto& q : rl) P.pts.push_back(q);
                    PathPt pl = b0;
                    pl.feed = op.plunge_feed;
                    P.marks.push_back({P.pts.size(), 0, ++nrun});
                    P.pts.push_back(pl);
                    for (size_t i = 1; i < rn.size(); ++i) P.pts.push_back(rn[i]);
                    ++rides;
                    return;
                }
            }
            if (!P.pts.empty()) {
                const PathPt e = P.pts.back(), b0 = rn.front();
                const double len = std::hypot(b0.x - e.x, b0.y - e.y);
                const bool over_frame = len <= near && leaves_mask(e, b0);
                frame_lifts += over_frame;
                if (len <= near && !over_frame && !detail_order && !dev_lift_all) {
                    const int n = std::max(1, (int)std::ceil(len / 0.01));
                    std::vector<long long> uu;
                    std::vector<double> dd, zz;
                    std::vector<V3> xy;
                    for (int k = 0; k <= n; ++k) {
                        const double t = (double)k / n;
                        const double x = k == 0 ? e.x : k == n ? b0.x : grid(e.x + (b0.x - e.x) * t);
                        const double y = k == 0 ? e.y : k == n ? b0.y : grid(e.y + (b0.y - e.y) * t);
                        const double d = drop_with(body, x, y, ctx);
                        const double z = k == 0 ? e.z : k == n ? b0.z : ceil2(d);
                        uu.push_back(k);
                        dd.push_back(std::min(d, z));
                        zz.push_back(z);
                        xy.push_back({x, y, z});
                    }
                    auto keep = simplify_range(uu, dd, zz, 0, n, op.leave_tol);
                    for (size_t j = 1; j + 1 < keep.size(); ++j) P.pts.push_back({xy[keep[j]].x, xy[keep[j]].y, xy[keep[j]].z, 1, op.feed});
                    ++surface_links;
                } else {
                    const double zt = lift_for(e, b0);
                    P.pts.push_back({e.x, e.y, zt, 0, 0});
                    P.pts.push_back({b0.x, b0.y, zt, 0, 0});
                    if (chained) {  // rapid down to 0.5 mm over what the bit can meet there (the cutting disc's stock, and the
                                    // stock under the shank less its flute length), then plunge at the plunge feed
                        const double zd = smart ? std::max(b0.z, ceil2(need_z(b0.x, b0.y) + 0.5))
                                                : std::max({b0.z, ceil2((double)Mcut.at(b0.x, b0.y, -1e9f) + 0.5),
                                                            ceil2((double)Mb.at(b0.x, b0.y, -1e9f) - tool.flute + 0.5)});
                        if (zd < zt - 0.05) P.pts.push_back({b0.x, b0.y, zd, 0, 0});
                    }
                    PathPt pl = b0;
                    pl.feed = op.plunge_feed;
                    P.marks.push_back({P.pts.size(), 0, ++nrun});
                    P.pts.push_back(pl);
                    for (size_t i = 1; i < rn.size(); ++i) P.pts.push_back(rn[i]);
                    ++lifts;
                    return;
                }
            }
            P.marks.push_back({P.pts.size(), 0, ++nrun});
            for (auto& p : rn) P.pts.push_back(p);
        };
        // the tour cost of a link (seconds): ride / along the surface at the feed where that is allowed, else a lift
        auto link_cost = [&](double ax, double ay, double bx, double by) {
            const double d = std::hypot(bx - ax, by - ay);
            const double lift = rapid_s(ax, ay, 0, ax, ay, 1.0) * 2 + rapid_s(ax, ay, 1, bx, by, 1) + 0.5 / std::max(1.0, op.plunge_feed) * 60;
            if (detail_order && d <= kRideMax) return std::min(lift, d / std::max(1.0, op.feed) * 60);
            if (!detail_order && d <= near) return d / std::max(1.0, op.feed) * 60;
            return lift;
        };
        auto run_tour = [&](std::vector<const std::vector<PathPt>*>& pool, double x0, double y0) {
            std::vector<RunEnds> ends;
            for (auto* r : pool) ends.push_back({r->front().x, r->front().y, r->back().x, r->back().y});
            for (auto& tr : order_tour(ends, x0, y0, link_cost)) {
                if (tr.second) {
                    std::vector<PathPt> rn(pool[(size_t)tr.first]->rbegin(), pool[(size_t)tr.first]->rend());
                    append(rn);
                } else {
                    append(*pool[(size_t)tr.first]);
                }
            }
        };
        if (detail_order) {  // every run of the detail pass in one optimised tour
            std::vector<const std::vector<PathPt>*> pool;
            for (auto& rr : asc)
                for (auto& rn : rr) pool.push_back(&rn);
            run_tour(pool, 0, 0);
        }
        bool fwd = true;
        for (size_t r = 0; r < asc.size() && !detail_order; ++r) {
            if (lvl[r] < levels || asc[r].empty()) continue;
            if (fwd)
                for (auto& rn : asc[r]) append(rn);
            else
                for (auto it = asc[r].rbegin(); it != asc[r].rend(); ++it) {
                    std::vector<PathPt> rn(it->rbegin(), it->rend());
                    append(rn);
                }
            fwd = !fwd;
        }
        if (adaptive && !detail_order && op.order_runs) {  // the fill-in runs in an optimised tour
            std::vector<const std::vector<PathPt>*> pool;
            for (size_t r = 0; r < asc.size(); ++r)
                if (lvl[r] < levels)
                    for (auto& rn : asc[r]) pool.push_back(&rn);
            run_tour(pool, P.pts.empty() ? 0 : P.pts.back().x, P.pts.empty() ? 0 : P.pts.back().y);
        } else if (adaptive && !detail_order) {
            std::vector<const std::vector<PathPt>*> pool;
            for (size_t r = 0; r < asc.size(); ++r)
                if (lvl[r] < levels)
                    for (auto& rn : asc[r]) pool.push_back(&rn);
            std::vector<char> used(pool.size(), 0);
            for (size_t done = 0; done < pool.size(); ++done) {
                const double cx = P.pts.empty() ? 0 : P.pts.back().x, cy = P.pts.empty() ? 0 : P.pts.back().y;
                size_t best = 0;
                double bd = 1e300;
                bool rev = false;
                for (size_t i = 0; i < pool.size(); ++i) {
                    if (used[i]) continue;
                    const double d0 = std::hypot(pool[i]->front().x - cx, pool[i]->front().y - cy);
                    const double d1 = std::hypot(pool[i]->back().x - cx, pool[i]->back().y - cy);
                    if (d0 < bd) { bd = d0; best = i; rev = false; }
                    if (d1 < bd) { bd = d1; best = i; rev = true; }
                }
                used[best] = 1;
                if (rev) {
                    std::vector<PathPt> rn(pool[best]->rbegin(), pool[best]->rend());
                    append(rn);
                } else {
                    append(*pool[best]);
                }
            }
        }
        P.lifts = lifts;
        P.surface_links = surface_links;
        P.rides = rides;
        char b[300];
        if (chained && lifts && smart)
            std::snprintf(b, sizeof b, "links: %d along the surface, %d rides over the stock, %d lifts (%d over the frame) to 0.5 mm over the lowest height "
                          "the tool body clears the earlier passes' stock (Z %.2f .. %.2f); runs in an optimised order",
                          surface_links, rides, lifts, frame_lifts, lift_lo, lift_hi);
        else if (chained && lifts)
            std::snprintf(b, sizeof b, "links: %d along the surface, %d lifts (%d over the frame) to %s mm over the earlier passes' stock (Z %.2f .. %.2f)",
                          surface_links, lifts, frame_lifts, op.low_lifts ? "0.5" : "1", lift_lo, lift_hi);
        else
            std::snprintf(b, sizeof b, "links: %d along the surface, %d lifts (%d over the frame) to %s", surface_links, lifts, frame_lifts,
                          op.low_lifts ? "1 mm above the stock top" : "start Z");
        P.notes.push_back(b);
    }
    if (P.pts.empty() && chained) {  // the earlier passes left nothing for this one
        P.empty = true;
        char b2[200];
        std::snprintf(b2, sizeof b2, "nothing left to cut: the earlier passes leave at most %.2f mm everywhere it reaches", rest_tol);
        P.notes.push_back(b2);
        P.rows = (int)rows_v.size();
        return P;
    }
    if (P.pts.empty()) throw std::runtime_error(op.name + ": empty toolpath");
    check_inside_stock(job, P);
    P.start_x = P.pts[0].x;
    P.start_y = P.pts[0].y;
    P.pts[0].feed = op.plunge_feed;  // the plunge from start_z to the first point
    P.pts.push_back({P.pts.back().x, P.pts.back().y, job.start_z, 0, 0});
    P.rows = (int)rows_v.size();
    P.zmin = 0;
    for (auto& p : P.pts) P.zmin = std::min(P.zmin, p.z);
    return P;
}

OpPath make_roughing(const Job& job, const Operation& op, const Tool& tool, const Scene& sc, const MeshIndex& idx,
                     int threads, const StockGrid* before) {
    if (tool.kind != ToolKind::Flat) throw std::runtime_error(op.name + ": roughing supports flat end mills only");
    OpPath P;
    P.op = op;
    P.tool = tool;
    const bool along_x = op.angle == 0;
    Frame F{along_x};
    const double leave = std::max(0.0, op.stock_to_leave);
    // offset surface for stock-to-leave: cutter inflated by `leave` sideways and lifted by `leave`
    Tool infl = tool;
    infl.R += leave;
    infl.shank_r += leave;
    infl.finalize();
    long long so_i = std::max(1LL, (long long)std::floor(op.stepover * 100 + 1e-6));
    long long ss_i = 5;  // 0.05 mm mask resolution along rows
    P.stepover_used = H(so_i);
    Region R = centre_region(sc, sc.band > 0 ? -sc.band : op.boundary_offset, along_x);  // into the trench around the part
    auto rows_v = positions(R.v0, R.v1, so_i);
    auto us = positions(R.u0, R.u1, ss_i);
    const double floor_z = sc.model.bmin.z;
    std::vector<std::vector<double>> allowed(rows_v.size(), std::vector<double>(us.size()));
    parallel_rows((int)rows_v.size(), threads, idx, [&](int r, MeshIndex::Ctx& c) {
        for (size_t k = 0; k < us.size(); ++k) {
            double d = idx.drop(F.x(us[k], rows_v[r]), F.y(us[k], rows_v[r]), infl, c);
            if (d == -kInf) d = sc.frame ? 0.0 : floor_z;
            allowed[r][k] = d + leave;
        }
    });
    double amin = kInf;
    for (auto& row : allowed) for (double a : row) amin = std::min(amin, a);
    // on the earlier passes' stock a sample is cut at a level only where that stock stands more than rest_tol
    // above the level within the cutter's disc (shrunk by 0.06 mm: the simulator samples moves every 0.1 mm, so the rim of a
    // disc it did not quite reach is not "material left")
    const bool chained = before && before->ok() && op.chain;
    const double rest_tol = op_rest_tol(op);
    std::vector<std::vector<float>> stand;  // chained: highest earlier stock within the disc around each sample
    if (chained) {
        const StockGrid& B = *before;
        const double rd = std::max(0.05, tool.R - 0.06);
        const int kk = (int)std::ceil(rd / B.res) + 1;
        stand.assign(rows_v.size(), std::vector<float>(us.size(), -1e9f));
        parallel_rows((int)rows_v.size(), threads, idx, [&](int r, MeshIndex::Ctx&) {
            for (size_t k = 0; k < us.size(); ++k) {
                const double x = F.x(us[k], rows_v[r]), y = F.y(us[k], rows_v[r]);
                const int ci = (int)std::floor((x - B.x0) / B.res), cj = (int)std::floor((y - B.y0) / B.res);
                float m = -1e9f;
                for (int dj = -kk; dj <= kk; ++dj)
                    for (int di = -kk; di <= kk; ++di) {
                        const int ii = ci + di, jj = cj + dj;
                        if (ii < 0 || jj < 0 || ii >= B.nx || jj >= B.ny) continue;
                        const double px = B.x0 + (ii + 0.5) * B.res - x, py = B.y0 + (jj + 0.5) * B.res - y;
                        if (px * px + py * py > rd * rd) continue;
                        m = std::max(m, B.z[(size_t)jj * B.nx + ii]);
                    }
                stand[r][k] = m;
            }
        });
    }
    long long n_cut = 0, n_allowed = 0;
    auto cut_here = [&](size_t r, size_t k, double z) {
        if (allowed[r][k] > z + 1e-9) return false;
        ++n_allowed;
        if (chained && stand[r][k] <= z + rest_tol) return false;
        ++n_cut;
        return true;
    };
    // levels: every stepdown below the stock top, then one at the deepest allowed point
    std::vector<double> levels;
    for (int k = 1;; ++k) {
        double z = ceil2(-op.stepdown * k);
        if (z < amin - 1e-9) break;
        levels.push_back(z);
    }
    if (amin < 0 && (levels.empty() || levels.back() - ceil2(amin) > 0.05)) levels.push_back(ceil2(amin));
    if (levels.empty()) throw std::runtime_error(op.name + ": nothing to rough (stock-to-leave covers everything)");
    P.levels = (int)levels.size();
    P.rows = (int)rows_v.size();

    auto inside_mask = [&](double x, double y, double z, MeshIndex::Ctx& c) {
        double d = idx.drop(x, y, infl, c);
        if (d == -kInf) d = sc.frame ? 0.0 : floor_z;
        return d + leave <= z + 1e-9;
    };
    auto ctx = idx.make_ctx();
    double z_prev = 0;  // stock top before the first level
    bool first = true;
    // Speed Mode: lifts stay low. The in-process stock is tracked as the cuts are planned (ZMap); a rapid goes
    // 0.5 mm above the highest stock along its corridor (the bit's radius + 0.5 mm), never above start Z. The guard checks every rapid.
    const bool low = op.low_lifts;
    ZMap zm(job.L, job.W, 0.25);
    if (chained && low)  // Speed Mode's low lifts start from the earlier passes' stock
        for (int j = 0; j < zm.ny; ++j)
            for (int i = 0; i < zm.nx; ++i) {
                const float v = before->at(zm.x0 + (i + 0.5) * zm.res, zm.y0 + (j + 0.5) * zm.res, 0.f);
                zm.h[(size_t)j * zm.nx + i] = v < -1e8f ? 0.f : std::min(0.f, v);
            }
    const double corridor = tool.shank_lim + 0.5;
    PathPt pos{};  // where the previous level ended (low lifts)
    int low_inside = 0, low_top = 0;
    for (size_t li = 0; li < levels.size(); ++li) {
        const double z = levels[li];
        throw_if_cancelled();
        struct Seg { int r; long long ua, ub; };
        std::vector<Seg> segs;
        for (size_t r = 0; r < rows_v.size(); ++r) {
            std::vector<Seg> rs;
            size_t k = 0;
            while (k < us.size()) {
                if (!cut_here(r, k, z)) { ++k; continue; }
                size_t k0 = k;
                while (k + 1 < us.size() && cut_here(r, k + 1, z)) ++k;
                rs.push_back({(int)r, us[k0], us[k]});
                ++k;
            }
            if (r % 2 == 1) {
                std::reverse(rs.begin(), rs.end());
                for (auto& s : rs) std::swap(s.ua, s.ub);
            }
            for (auto& s : rs) segs.push_back(s);
        }
        bool have_last = false;
        PathPt last{};
        if (!segs.empty()) P.marks.push_back({P.pts.size(), 1, (int)li + 1});
        for (auto& s : segs) {
            double sx = F.x(s.ua, rows_v[s.r]), sy = F.y(s.ua, rows_v[s.r]);
            double ex = F.x(s.ub, rows_v[s.r]), ey = F.y(s.ub, rows_v[s.r]);
            bool linked = false;
            if (have_last) {
                // link at depth only if the straight connection stays inside this level's region
                double L = std::hypot(sx - last.x, sy - last.y);
                if (L <= 2 * P.stepover_used + 1e-6) {
                    int n = std::max(1, (int)std::ceil(L / 0.05));
                    linked = true;
                    for (int i = 1; i < n && linked; ++i) {
                        double t = (double)i / n;
                        linked = inside_mask(last.x + (sx - last.x) * t, last.y + (sy - last.y) * t, z, ctx);
                    }
                }
            }
            if (linked) {
                P.pts.push_back({sx, sy, z, 1, op.feed});
            } else if (first) {
                P.start_x = sx; P.start_y = sy;
                first = false;
                P.pts.push_back({sx, sy, z, 1, op.plunge_feed});
            } else if (low) {
                const PathPt from = have_last ? last : pos;
                const double top = zm.highest(from.x, from.y, sx, sy, corridor);
                const double zt = std::min(job.start_z, ceil2(std::max(top, from.z) + 0.5));
                ++(top < -1e-9 ? low_inside : low_top);
                P.pts.push_back({from.x, from.y, zt, 0, 0});
                P.pts.push_back({sx, sy, zt, 0, 0});
                P.pts.push_back({sx, sy, z, 1, op.plunge_feed});
            } else {
                if (have_last) P.pts.push_back({last.x, last.y, job.start_z, 0, 0});  // retract above the stock
                P.pts.push_back({sx, sy, job.start_z, 0, 0});
                // every sample of this level was also cut at the previous level (regions are nested),
                // so the column above it is clear down to z_prev
                P.pts.push_back({sx, sy, std::min(job.start_z, z_prev + 0.5), 0, 0});
                P.pts.push_back({sx, sy, z, 1, op.plunge_feed});
            }
            if (s.ub != s.ua) P.pts.push_back({ex, ey, z, 1, op.feed});
            if (low) {
                if (linked) zm.cut(last.x, last.y, sx, sy, z, tool.R);
                zm.cut(sx, sy, ex, ey, z, tool.R);
            }
            last = {ex, ey, z, 1, op.feed};
            have_last = true;
        }
        if (have_last) {
            pos = last;
            if (!low || li + 1 == levels.size()) P.pts.push_back({last.x, last.y, job.start_z, 0, 0});
        }
        z_prev = z;
    }
    if (low) {
        char b2[160];
        std::snprintf(b2, sizeof b2, "low lifts: %d inside the stock already cut, %d just over the stock top (0.5 mm above the highest stock on the way)", low_inside, low_top);
        P.notes.push_back(b2);
    }
    if (P.pts.empty() && chained) {
        P.empty = true;
        P.notes.push_back("nothing left to rough: the earlier passes already cleared every level");
        return P;
    }
    if (chained) {
        P.air_skipped = n_allowed ? 1.0 - (double)n_cut / n_allowed : 0;
        char b3[200];
        std::snprintf(b3, sizeof b3, "planned on the earlier passes' stock: %.1f %% of the level area already clear (within %.2f mm)", 100 * P.air_skipped, rest_tol);
        P.notes.push_back(b3);
    }
    P.zmin = levels.back();
    char b[200];
    std::snprintf(b, sizeof b, "%d levels from %.2f to %.2f, stock-to-leave %.2f, stepover %.2f", P.levels, levels.front(),
                  levels.back(), leave, P.stepover_used);
    P.notes.push_back(b);
    return P;
}

}  // namespace z1
