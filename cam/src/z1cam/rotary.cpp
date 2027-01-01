#include "z1cam/rotary.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <sstream>
#include <thread>

#include "z1cam/cancel.hpp"
#include "z1cam/guard.hpp"
#include "z1cam/job.hpp"
#include "z1cam/mesh_index.hpp"
#include "z1cam/pipeline.hpp"
#include "z1cam/post.hpp"
#include "z1cam/scene.hpp"
#include "z1cam/toolpath.hpp"

namespace z1 {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEndClear = 2.0;     // kept between any part of the tool and the chuck / tailstock
constexpr double kTurnMax = 3600;     // deg/min (this machine's config.txt)
constexpr double kTurnExtra = 30;     // mm the firmware adds to the circumference when it works out a turning feed

double ceil01(double v) { return std::ceil(v * 100 - 1e-6) / 100; }

void parallel(int n, int threads, const std::function<void(int)>& fn) {
    if (threads <= 0) threads = (int)std::max(1u, std::thread::hardware_concurrency());
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    std::atomic<bool> cancelled{false};
    for (int t = 0; t < std::min(threads, n); ++t)
        pool.emplace_back([&] {
            for (int i; (i = next++) < n && !cancelled;) {
                if (cancel_flag()) { cancelled = true; break; }
                fn(i);
            }
        });
    for (auto& t : pool) t.join();
    throw_if_cancelled();
}

// the part turned so that what lies at polar angle `th` comes to the top, and of it only what a tool over the axis can touch: the upper half, at most `half` mm to either side
Mesh turned_top(const Mesh& m, double th, double half) {
    Mesh q;
    q.v.resize(m.v.size());
    const double c = std::cos(th), s = std::sin(th);
    for (size_t i = 0; i < m.v.size(); ++i) q.v[i] = {m.v[i].x, m.v[i].y * c - m.v[i].z * s, m.v[i].y * s + m.v[i].z * c};
    for (auto& f : m.f) {
        const V3 &a = q.v[f[0]], &b = q.v[f[1]], &d = q.v[f[2]];
        if (std::max({a.z, b.z, d.z}) < -0.01 || std::min({a.y, b.y, d.y}) > half || std::max({a.y, b.y, d.y}) < -half) continue;
        q.f.push_back(f);
    }
    q.compute_bounds();
    return q;
}

void add_cylinder(Mesh& m, double x0, double x1, double r, int n = 180) {
    const double R = r / std::cos(kPi / n);  // never smaller than the circle
    const int b = (int)m.v.size();
    for (int i = 0; i < n; ++i) {
        const double t = 2 * kPi * i / n;
        m.v.push_back({x0, R * std::sin(t), R * std::cos(t)});
        m.v.push_back({x1, R * std::sin(t), R * std::cos(t)});
    }
    const int c0 = (int)m.v.size();
    m.v.push_back({x0, 0, 0});
    m.v.push_back({x1, 0, 0});
    for (int i = 0; i < n; ++i) {
        const int a = b + 2 * i, d = b + 2 * ((i + 1) % n);
        m.f.push_back({a, a + 1, d + 1});
        m.f.push_back({a, d + 1, d});
        m.f.push_back({c0, a, d});
        m.f.push_back({c0 + 1, d + 1, a + 1});
    }
}

// the radius along the ray at `phi` (from the vertical) and `dx` at which it first meets the cutting part of a tool standing at y0 with its tip
// at height `tip`; +inf = never
double ray_tool(const Tool& t, double dx, double phi, double y0, double tip) {
    const double c = std::cos(phi), s = std::sin(phi);
    if (c < 1e-6) return 1e300;
    const double w2 = t.r_cut * t.r_cut - dx * dx;
    if (w2 <= 0) return 1e300;
    const double w = std::sqrt(w2);
    double r = tip / c;
    // the ray must be over the tool's width at that height or come in from the side above it
    if (s > 1e-9) r = std::max(r, (y0 - w) / s);
    else if (s < -1e-9) r = std::max(r, (y0 + w) / s);
    else if (std::fabs(y0) > w) return 1e300;
    for (int k = 0; k < 60; ++k) {
        const double y = r * s - y0, rho = std::sqrt(dx * dx + y * y);
        if (rho > t.r_cut + 1e-9) return 1e300;
        const double n = (tip + t.cut_h(std::min(rho, t.r_cut))) / c;
        if (n <= r + 1e-5) return r;
        r = n;
    }
    return r;
}

struct Cells {  // the grid cells a tool of radius rr at (x, y0), tip height z, can reach on stock no larger than rmax
    int i0, i1, a0, a1;
};
Cells cells(const RotaryGrid& g, double x, double th, double y0, double z, double rr) {
    Cells c;
    c.i0 = std::max(0, (int)std::floor((x - rr) / g.res));
    c.i1 = std::min(g.nx - 1, (int)std::floor((x + rr) / g.res));
    // a tool standing wholly to one side: its near wall is seen at the smallest angle up at the stock's surface, not at the tip
    const double low = std::max(z, 0.05), high = std::max(low, g.r_top);
    const double lo = std::atan2(y0 - rr, y0 > rr ? high : low), hi = std::atan2(y0 + rr, y0 < -rr ? high : low);
    const double k = g.na / (2 * kPi);
    c.a0 = (int)std::floor((th + lo) * k);
    c.a1 = (int)std::ceil((th + hi) * k);
    return c;
}
inline int wrap(int a, int n) { a %= n; return a < 0 ? a + n : a; }

// the highest tip height at which the tool still touches the stock (its cutting part)
double stock_drop(const RotaryGrid& g, const Tool& t, double x, double th, double y0, double zlow) {
    const Cells c = cells(g, x, th, y0, zlow, t.r_cut);
    double best = -1e300;
    for (int i = c.i0; i <= c.i1; ++i) {
        const double dx = (i + 0.5) * g.res - x;
        for (int a = c.a0; a <= c.a1; ++a) {
            const double phi = g.angle(a) - th, r = g.at(i, wrap(a, g.na));
            const double y = r * std::sin(phi) - y0, rho = std::sqrt(dx * dx + y * y);
            if (rho > t.r_cut - 0.01) continue;  // a wall the bit's side has just cut is not under it
            best = std::max(best, r * std::cos(phi) - t.cut_h(rho));
        }
    }
    return best;
}

double cut_at(RotaryGrid& g, const Tool& t, double x, double th, double y0, double tip) {
    const Cells c = cells(g, x, th, y0, tip, t.r_cut);
    double deep = 0;
    for (int i = c.i0; i <= c.i1; ++i) {
        const double dx = (i + 0.5) * g.res - x;
        for (int a = c.a0; a <= c.a1; ++a) {
            float& r = g.r[(size_t)i * g.na + wrap(a, g.na)];
            const double phi = g.angle(a) - th;
            if (r * std::cos(phi) < tip) continue;
            const double n = std::max(0.0, ray_tool(t, dx, phi, y0, tip));
            if (n < r) { deep = std::max(deep, r - n); r = (float)n; }
        }
    }
    return deep;
}

double body_radius(const Tool& t) {  // the widest known part; an unmeasured collar and nut count as 11 mm (ASSUMED)
    return t.holder_known() ? t.max_r() : std::max(11.0, t.max_r());
}

// one level or finishing pass: the lowest allowed tip height per angle step and x step
struct Heights {
    int na = 0, nx = 0;
    double x0 = 0, dx = 0.2;
    std::vector<float> z;
    float at(int a, int i) const { return z[(size_t)wrap(a, na) * nx + i]; }
};
Heights heights(const Mesh& target, const Tool& t, int na, double x0, double x1, double dx, int threads) {
    Heights h;
    h.na = na;
    h.x0 = x0;
    h.dx = dx;
    h.nx = std::max(2, (int)std::floor((x1 - x0) / dx + 1e-6) + 1);
    h.z.assign((size_t)na * h.nx, 0.f);
    Tool w = t;  // 0.01 mm wider: a wall the bit only touches stays clear when the file rounds to 0.01 mm
    w.R += 0.01;
    w.finalize();
    parallel(na, threads, [&](int a) {
        const Mesh m = turned_top(target, 2 * kPi * a / na, w.r_cut + 0.1);
        const MeshIndex idx(m, 1.0);
        auto ctx = idx.make_ctx();
        for (int i = 0; i < h.nx; ++i) h.z[(size_t)a * h.nx + i] = (float)std::max(0.0, idx.drop(x0 + i * dx, 0, w, ctx));  // never below the axis
    });
    return h;
}

struct RPt { double x, a, z; int motion; double feed; };  // a in degrees (the part's own angle), y = 0
struct RPath {
    Operation op;
    Tool tool;
    std::vector<RPt> pts;
    int rows = 0, levels = 0;
    double zmin = 1e300;
    std::vector<std::string> notes;
};

// The rows of one pass over one set of floors. `floor_z(a, i)` = tip height at angle step a, x step i.
template <class F>
void rows_pass(RPath& P, RotaryGrid& g, const Heights& h, int nrows, bool forward, F&& floor_z, double tol, double clear_z, bool& xdir) {
    const Tool& t = P.tool;
    const double f = P.op.feed, fp = P.op.plunge_feed;
    auto deg = [&](int a) { return 360.0 * a / h.na; };
    auto xs = [&](int i) { return h.x0 + i * h.dx; };
    int last_a = -1, last_i = -1;
    double last_z = 0;
    const int per_mm = std::max(1, (int)std::lround(1 / h.dx));
    for (int k = 0; k < nrows; ++k) {
        throw_if_cancelled();
        const int a = (int)std::lround((double)(forward ? k : nrows - 1 - k) * h.na / nrows) % h.na;
        const double th = 2 * kPi * a / h.na;
        std::vector<double> z(h.nx);
        std::vector<char> need(h.nx, 0);
        for (int i = 0; i < h.nx; ++i) {
            z[i] = ceil01(floor_z(a, i));
            if (z[i] >= clear_z - 0.5) continue;
            need[i] = stock_drop(g, t, xs(i), th, 0, z[i]) > z[i] + tol;
        }
        // runs: gaps under 3 mm are cut through, 0.4 mm added at both ends
        std::vector<std::pair<int, int>> runs;
        for (int i = 0; i < h.nx; ++i) {
            if (!need[i]) continue;
            if (!runs.empty() && i - runs.back().second <= 3 * per_mm) runs.back().second = i;
            else runs.push_back({i, i});
        }
        if (runs.empty()) continue;
        const int pad = std::max(1, (int)std::lround(0.4 / h.dx));
        for (auto& r : runs) { r.first = std::max(0, r.first - pad); r.second = std::min(h.nx - 1, r.second + pad); }
        xdir = !xdir;
        if (!xdir) std::reverse(runs.begin(), runs.end());
        ++P.rows;
        for (auto& r : runs) {
            const int s = xdir ? r.first : r.second, e = xdir ? r.second : r.first, st = xdir ? 1 : -1;
            // in: a link along the surface from the end of the row before when it is near, else over the top
            bool linked = false;
            if (last_a >= 0 && std::abs(last_i - s) <= 4 * per_mm) {
                int da = a - last_a;
                if (da > h.na / 2) da -= h.na;
                if (da < -h.na / 2) da += h.na;
                if (std::abs(da) * 360.0 / h.na <= 20 && std::abs(a - last_a) <= h.na / 2) {
                    double zl = std::max(last_z, z[s]);
                    for (int q = 0; q <= std::abs(da); ++q)
                        for (int i = std::min(last_i, s); i <= std::max(last_i, s); ++i) zl = std::max(zl, (double)floor_z(last_a + (da < 0 ? -q : q), i));
                    zl = ceil01(zl + 0.1);
                    if (zl < clear_z - 0.5) {
                        P.pts.push_back({xs(last_i), deg(last_a), zl, 1, f});
                        P.pts.push_back({xs(s), deg(a), zl, 1, f});
                        P.pts.push_back({xs(s), deg(a), z[s], 1, fp});
                        for (int q = 0; q <= std::abs(da); ++q) cut_at(g, t, xs(s), 2 * kPi * (last_a + (da < 0 ? -q : q)) / h.na, 0, zl);
                        linked = true;
                    }
                }
            }
            if (!linked) {
                if (last_a >= 0) P.pts.push_back({xs(last_i), deg(last_a), clear_z, 0, 0});
                P.pts.push_back({xs(s), deg(a), clear_z, 0, 0});
                const double over = std::min(clear_z, ceil01(std::max(z[s], stock_drop(g, t, xs(s), th, 0, z[s])) + 1.0));
                if (over < clear_z) P.pts.push_back({xs(s), deg(a), over, 0, 0});
                P.pts.push_back({xs(s), deg(a), z[s], 1, fp});
            }
            // along: points only where the line would leave the row by more than 0.01 mm upwards or anything downwards
            int i = s;
            // a wall steeper than 45 degrees between two samples: straight up before it, or straight down after it (a slanted line would
            // cut its corner off)
            auto steep = [&](int q) { return std::fabs(z[q + st] - z[q]) > h.dx; };
            while (i != e) {
                int best = i + st;
                if (steep(i)) {
                    if (z[best] > z[i]) P.pts.push_back({xs(i), deg(a), z[best], 1, f});
                    else P.pts.push_back({xs(best), deg(a), z[i], 1, f});
                    P.pts.push_back({xs(best), deg(a), z[best], 1, z[best] > z[i] ? f : fp});
                    i = best;
                    continue;
                }
                for (int j = i + 2 * st; (e - j) * st >= 0 && std::abs(j - i) <= 400; j += st) {
                    bool ok = !steep(j - st);
                    for (int q = i + st; q != j && ok; q += st) {
                        const double l = z[i] + (z[j] - z[i]) * (double)(q - i) / (j - i);
                        ok = l >= z[q] - 1e-9 && l <= z[q] + 0.012;
                    }
                    if (!ok) break;
                    best = j;
                }
                P.pts.push_back({xs(best), deg(a), z[best], 1, f});
                i = best;
            }
            for (int q = s;; q += st) {
                cut_at(g, t, xs(q), th, 0, z[q]);
                P.zmin = std::min(P.zmin, z[q]);
                if (q == e) break;
            }
            last_a = a;
            last_i = e;
            last_z = z[e];
        }
    }
    if (last_a >= 0) P.pts.push_back({xs(last_i), deg(last_a), clear_z, 0, 0});
}

std::string clean_name(std::string s) {
    for (char& c : s)
        if (c == '|' || c == '\n' || c == '\r' || c == ';' || (unsigned char)c > 126) c = ' ';
    return s;
}

// header + body in the Z1's dialect, with A words. `y` per point only in the test file.
struct Body {
    std::ostringstream s;
    double x = NAN, y = NAN, z = NAN, a = NAN, f = NAN;
    double cut_s = 0, rapid = 0;
    std::vector<double> op_s;
    void go(int motion, double nx, double ny, double nz, double na, double feed) {
        std::string l = motion ? "G1" : "G0";
        bool any = false;
        auto w = [&](char c, double v, double& cur) {
            if (!std::isnan(cur) && fmt2(cur) == fmt2(v)) return;
            l += std::string(" ") + c + fmt2(v);
            any = true;
        };
        const double ox = x, oz = z, oa = a, oy = y;
        w('X', nx, x); w('Y', ny, y); w('Z', nz, z); w('A', na, a);
        if (!any) return;
        x = nx; y = ny; z = nz; a = na;
        if (motion && (std::isnan(f) || f != feed)) { l += " F" + fmt2(feed); f = feed; }
        s << l << "\n";
        if (std::isnan(ox) || std::isnan(oz) || std::isnan(oa)) return;
        const double len = std::sqrt((x - ox) * (x - ox) + (y - oy) * (y - oy) + (z - oz) * (z - oz)), turn = std::fabs(a - oa);
        const double rate = std::min(kTurnMax, 360.0 * (motion ? feed : 1e9) / (2 * kPi * std::max(0.0, z) + kTurnExtra));
        const double sec = std::max(motion ? len / feed * 60 : len / 1200 * 60, turn / rate * 60);
        (motion ? cut_s : rapid) += sec;
        if (motion && !op_s.empty()) op_s.back() += sec;
    }
};

std::string header(const Job& job, const std::vector<std::pair<Operation, Tool>>& ops, double seconds) {
    std::ostringstream h;
    mkr_head(h);
    mkr_stock(h, job, job.rotary.square ? 0 : job.W, -job.L / 2);
    std::set<int> seen;
    for (auto& p : ops) {
        const Tool& t = p.second;
        if (!seen.insert(p.first.tool_number).second) continue;
        const char* ty = t.kind == ToolKind::Ball ? "ball" : t.kind == ToolKind::VBit ? "engraving" : "flat";
        h << ";@MKR|TOOL|number=" << p.first.tool_number << "|id=" << clean_name(t.id) << "|name=" << clean_name(t.name) << "|type=" << ty << "|handlediameter="
          << fmt2(2 * t.shank_r) << "|sticklength=0|shoulderlength=" << fmt2(t.flute) << "|flutelength=" << fmt2(t.flute) << "|diameter=" << fmt2(2 * t.R)
          << "|tipdiameter=" << fmt2(t.kind == ToolKind::VBit ? 2 * t.rt : 2 * t.R) << "|cornerradius=" << fmt2(t.kind == ToolKind::Ball ? t.R : 0)
          << "|angle=0|halfAngle=" << fmt2(t.half_angle) << "\n";
    }
    h << ";@MKR|TIME|seconds=" << fmt2(seconds) << "\n";
    for (size_t i = 0; i < ops.size(); ++i)
        h << ";@MKR|TOOLPATH|number=" << i + 1 << "|tool_number=" << ops[i].first.tool_number << "|name=[T" << ops[i].first.tool_number << "]" << clean_name(ops[i].first.name) << "\n";
    h << ";@MKR|END\n\n";
    h << "; ROTARY (4th axis): X0 = the face of the chuck, Y0 Z0 = the rotation axis, A0 = as clamped\n";
    h << "; UNVERIFIED on the machine: run the rotary test file first\n";
    return h.str();
}

std::string post_rotary(const Job& job, const std::vector<RPath>& ops, PostStats* st) {
    Body b;
    const double dir = job.rotary.reversed ? -1 : 1;
    const double safe = (job.rotary.square ? job.W / std::sqrt(2.0) : job.W / 2) + job.safe_z;
    b.s << "G90 G21\n";
    int loaded = -1;
    double turn = 0;  // A in the file counts on, so the part never spins back
    std::vector<std::pair<Operation, Tool>> list;
    for (size_t i = 0; i < ops.size(); ++i) {
        const RPath& P = ops[i];
        list.push_back({P.op, P.tool});
        b.op_s.push_back(0);
        b.s << ";@MKR|TOOLPATH_START|toolpath_number=" << i + 1 << "\n";
        if (i > 0) b.s << "M5\n";
        b.s << "\n; T" << P.op.tool_number << "-" << clean_name(P.tool.name) << "\n\n";
        if (P.op.tool_number != loaded) b.s << "T" << P.op.tool_number << " M6\n";
        loaded = P.op.tool_number;
        double prev = P.pts.front().a;
        if (i == 0) turn = prev;
        else {
            double d = std::remainder(prev - turn, 360.0);
            turn += d;
        }
        b.x = b.y = b.z = b.a = b.f = NAN;
        b.s << "G0 X" << fmt2(P.pts.front().x) << " Y0 A" << fmt2(dir * turn) << "\n";
        b.x = P.pts.front().x; b.y = 0; b.a = dir * turn;
        b.s << "S" << fmt2(P.op.rpm) << " M3\nG0 Z" << fmt2(safe) << "\n";
        b.z = safe;
        for (auto& p : P.pts) {
            turn += std::remainder(p.a - prev, 360.0);
            prev = p.a;
            b.go(p.motion, p.x, 0, p.z, dir * turn, p.feed);
        }
        b.go(0, b.x, 0, safe, b.a, 0);
    }
    b.s << "M05\nG0 A" << fmt2(360 * std::round(b.a / 360)) << "\nG28\nM02\n";
    std::string out = header(job, list, b.cut_s + b.rapid) + b.s.str();
    if (st) {
        st->cut_seconds = b.cut_s;
        st->rapid_seconds = b.rapid;
        st->op_cut_seconds = b.op_s;
        st->lines = std::count(out.begin(), out.end(), '\n');
    }
    return out;
}

struct RMove {  // as read back from the file (axis frame; a in degrees of the PART, direction taken out)
    double x0, y0, z0, a0, x1, y1, z1, a1;
    int motion, tool, toolpath, line;
    double feed;
    bool spindle;
};

std::vector<RMove> read_rotary(const std::string& text, double dir, std::vector<LintItem>& lint) {
    std::vector<RMove> out;
    double x = NAN, y = NAN, z = NAN, a = NAN, f = 0;
    int tool = -1, tp = 0, ln = 0;
    bool spin = false;
    std::istringstream in(text);
    std::string l;
    auto bad = [&](const std::string& m) { if (lint.size() < 50) lint.push_back({Sev::Error, ln, "rotary.read", m}); };
    while (std::getline(in, l)) {
        ++ln;
        if (!l.empty() && l.back() == '\r') l.pop_back();
        if (l.rfind(";@MKR|TOOLPATH_START", 0) == 0) { ++tp; continue; }
        const auto c = l.find(';');
        if (c != std::string::npos) l.resize(c);
        int motion = -1;
        std::map<char, double> w;
        const char* p = l.c_str();
        while (*p) {
            if (*p == ' ' || *p == '\t') { ++p; continue; }
            const char L = *p++;
            char* e = nullptr;
            const double v = std::strtod(p, &e);
            if (e == p || L < 'A' || L > 'Z') { bad("cannot read: " + l.substr(0, 60)); break; }
            p = e;
            if (L == 'G') {
                const int g = (int)std::lround(v);
                if (g == 0 || g == 1) motion = g;
                else if (g == 28) { x = y = z = NAN; }
                else if (g != 90 && g != 21) bad("G" + fmt2(v) + " is not used in rotary files");
            } else if (L == 'M') {
                const int m = (int)std::lround(v);
                if (m == 3) spin = true;
                else if (m == 5 || m == 2) spin = false;
                else if (m == 6) { spin = false; x = y = z = NAN; }
                else bad("M" + fmt2(v) + " is not used in rotary files");
            } else if (L == 'T') tool = (int)std::lround(v);
            else if (L == 'F') f = v;
            else if (L == 'S') {}
            else if (L == 'X' || L == 'Y' || L == 'Z' || L == 'A') w[L] = v;
            else bad(std::string("unknown word ") + L);
        }
        if (w.empty()) continue;
        if (motion < 0) { bad("position without G0 or G1"); continue; }
        RMove m;
        m.x0 = x; m.y0 = y; m.z0 = z; m.a0 = a;
        if (w.count('X')) x = w['X'];
        if (w.count('Y')) y = w['Y'];
        if (w.count('Z')) z = w['Z'];
        if (w.count('A')) a = dir * w['A'];
        m.x1 = x; m.y1 = y; m.z1 = z; m.a1 = a;
        m.motion = motion; m.tool = tool; m.toolpath = tp; m.line = ln; m.feed = f; m.spindle = spin;
        if (std::isnan(z)) continue;            // above everything after a bit change: the clearance height
        if (std::isnan(m.x0) || std::isnan(m.y0) || std::isnan(m.a0)) { bad("a move before X, Y and A are known"); continue; }
        if (std::isnan(m.z0)) { m.z0 = 1e3; m.x0 = x; m.y0 = y; m.a0 = a; }
        out.push_back(m);
    }
    return out;
}

GCodeFile view_moves(const std::vector<RMove>& mv, const std::string& text, double D) {
    GCodeFile g;
    g.n_lines = (int)std::count(text.begin(), text.end(), '\n');
    auto P = [&](double x, double y, double z, double a) {
        const double t = a * kPi / 180, c = std::cos(t), s = std::sin(t);  // back onto the part as clamped
        return V3{x, y * c + z * s + D / 2, -y * s + z * c - D / 2};
    };
    for (auto& m : mv) {
        const int n = std::max(1, (int)std::ceil(std::fabs(m.a1 - m.a0) / 4));
        const double z0 = std::min(m.z0, m.z1 + 20);
        for (int k = 0; k < n; ++k) {
            const double u = (double)k / n, v = (double)(k + 1) / n;
            Move q;
            q.a = P(m.x0 + (m.x1 - m.x0) * u, m.y0 + (m.y1 - m.y0) * u, z0 + (m.z1 - z0) * u, m.a0 + (m.a1 - m.a0) * u);
            q.b = P(m.x0 + (m.x1 - m.x0) * v, m.y0 + (m.y1 - m.y0) * v, z0 + (m.z1 - z0) * v, m.a0 + (m.a1 - m.a0) * v);
            q.motion = m.motion; q.feed = m.feed; q.tool = m.tool; q.toolpath = m.toolpath; q.line = m.line; q.spindle = m.spindle;
            g.moves.push_back(q);
        }
    }
    return g;
}

}  // namespace

RotaryGrid rotary_stock(double L, double D, bool square) {
    RotaryGrid g;
    g.nx = std::max(1, (int)std::ceil(L / g.res - 1e-9));
    g.na = 720;
    g.r_top = square ? D / std::sqrt(2.0) : D / 2;
    g.r.resize((size_t)g.nx * g.na);
    for (int a = 0; a < g.na; ++a) {
        const double t = g.angle(a), r = square ? D / 2 / std::max(std::fabs(std::cos(t)), std::fabs(std::sin(t))) : D / 2;
        for (int i = 0; i < g.nx; ++i) g.r[(size_t)i * g.na + a] = (float)r;
    }
    return g;
}

Mesh rotary_grid_mesh(const RotaryGrid& g, double D) {
    Mesh m;
    if (!g.ok()) return m;
    const int sa = 3;  // 1.5 degrees
    const int na = g.na / sa;
    for (int i = 0; i < g.nx; ++i)
        for (int a = 0; a < na; ++a) {
            const double t = g.angle(a * sa), r = g.at(i, a * sa);
            m.v.push_back({(i + 0.5) * g.res, r * std::sin(t) + D / 2, r * std::cos(t) - D / 2});
        }
    for (int i = 0; i + 1 < g.nx; ++i)
        for (int a = 0; a < na; ++a) {
            const int b = (a + 1) % na, p = i * na + a, q = i * na + b;
            m.f.push_back({p, p + na, q + na});
            m.f.push_back({p, q + na, q});
        }
    for (int e = 0; e < 2; ++e) {
        const int c = (int)m.v.size(), base = e ? (g.nx - 1) * na : 0;
        m.v.push_back({(e ? g.nx - 0.5 : 0.5) * g.res, D / 2, -D / 2});
        for (int a = 0; a < na; ++a) {
            const int p = base + a, q = base + (a + 1) % na;
            if (e) m.f.push_back({c, q, p}); else m.f.push_back({c, p, q});
        }
    }
    m.compute_bounds();
    return m;
}

Mesh rotary_model(const Job& job, const Mesh* raw) {
    Mesh m = raw ? *raw : load_stl(job.model);
    apply_model_transform(m, job.transform);
    m.compute_bounds();
    m.translate({job.L / 2 - (m.bmin.x + m.bmax.x) / 2, -(m.bmin.y + m.bmax.y) / 2, -(m.bmin.z + m.bmax.z) / 2});
    m.compute_bounds();
    return m;
}

RotarySizes rotary_sizes(const Job& job, const Mesh& m) {
    RotarySizes s;
    const RotarySettings& q = job.rotary;
    s.x0 = m.bmin.x;
    s.x1 = m.bmax.x;
    s.part_len = s.x1 - s.x0;
    for (auto& v : m.v) s.part_r = std::max(s.part_r, std::hypot(v.y, v.z));
    // the circle about the axis inside the part near each end: the part's top seen from 24 sides
    Tool pin;
    pin.kind = ToolKind::Flat;
    pin.R = 0.01;
    pin.flute = 1;
    pin.finalize();
    s.end_r[0] = s.end_r[1] = 1e9;
    for (int k = 0; k < 24; ++k) {
        const Mesh t = turned_top(m, 2 * kPi * k / 24, 0.1);
        const MeshIndex idx(t, 1.0);
        auto c = idx.make_ctx();
        for (int e = 0; e < 2; ++e) {
            const double z = idx.drop(e ? s.x1 - 0.5 : s.x0 + 0.5, 0, pin, c);
            s.end_r[e] = std::min(s.end_r[e], std::isfinite(z) ? std::max(0.0, z) : 0.0);
        }
    }
    double bit = 0, body = 0;
    for (auto& o : job.ops) {
        try {
            const Tool t = tool_from_library(job, o.tool_id, o.tool_number);
            bit = std::max(bit, t.r_cut + std::max(0.0, o.stock_to_leave));
            body = std::max(body, body_radius(t));
        } catch (...) {}
    }
    if (!(bit > 0)) { bit = 1.6; body = 11; }
    s.neck_r = q.neck_d > 0 ? q.neck_d / 2 : std::min({std::clamp(0.35 * s.part_r, 2.5, 5.0), 0.8 * s.end_r[0], 0.8 * s.end_r[1]});
    s.trench = q.trench > 0 ? q.trench : std::ceil((2 * bit + 1.0) * 2) / 2;
    // a chuck or tailstock that is not higher than the lowest the body ever hangs needs no room for the body
    const bool need_body = !(q.chuck_d > 0 && q.tail_d > 0);
    s.stub = q.stub > 0 ? q.stub : std::ceil((need_body ? std::max(3.0, body + kEndClear - bit) : std::max(3.0, kEndClear + 1)) * 2) / 2;
    s.L = std::ceil(s.part_len + 2 * (s.trench + s.stub) - 1e-9);
    const double need_r = s.part_r + 0.5;
    s.D = std::ceil(2 * need_r * 2 - 1e-9) / 2;
    s.r_out = q.square ? job.W / std::sqrt(2.0) : job.W / 2;
    return s;
}

GuardReport check_rotary(const Job& job, const std::string& gcode, const Mesh* part, int threads, RotaryResult* out) {
    const auto T0 = std::chrono::steady_clock::now();
    GuardReport R;
    R.L = job.L; R.W = job.W; R.H = job.H;
    R.model_used = part != nullptr;
    R.origin_shift = {0, job.W / 2, -job.H / 2};
    R.lint = lint_z1(parse_gcode(gcode, "rotary.nc"), LintKind::Rotary);
    const double dir = job.rotary.reversed ? -1 : 1;
    const std::vector<RMove> mv = read_rotary(gcode, dir, R.lint);
    std::map<int, Tool> tools;
    for (auto& o : job.ops)
        if (!tools.count(o.tool_number)) {
            Tool t = tool_from_library(job, o.tool_id, o.tool_number);
            t.number = o.tool_number;
            tools[o.tool_number] = t;
            R.tools.push_back(t);
        }
    std::map<std::pair<std::string, int>, Violation> worst;  // kind + line
    auto hit = [&](const char* kind, const RMove& m, double x, double y, double z, double depth, const std::string& detail, const char* part_ = "") {
        Violation v;
        v.kind = kind; v.line = m.line; v.x = x; v.y = y + job.W / 2; v.z = z - job.H / 2; v.depth = depth; v.detail = detail; v.part = part_;
        v.toolpath = m.toolpath; v.tool = m.tool;
        auto it = worst.find({kind, m.line});
        if (it == worst.end() || it->second.depth < depth) worst[{kind, m.line}] = v;
    };
    RotaryGrid g = rotary_stock(job.L, job.W, job.rotary.square);
    std::vector<float> colmax(g.nx);
    for (int i = 0; i < g.nx; ++i) colmax[i] = *std::max_element(g.r.begin() + (size_t)i * g.na, g.r.begin() + (size_t)(i + 1) * g.na);
    struct GS { double x, y, z; int m; };
    std::map<long long, std::vector<GS>> by_angle;  // gouge samples per angle (1e-3 deg)
    std::vector<OpReport> reps(1);
    double lowest = 1e300;
    long long n_samples = 0;
    for (size_t mi = 0; mi < mv.size(); ++mi) {
        if ((mi & 255) == 0) throw_if_cancelled();
        const RMove& m = mv[mi];
        while ((int)reps.size() <= m.toolpath) { reps.emplace_back(); reps.back().toolpath = (int)reps.size() - 1; }
        OpReport& rep = reps[m.toolpath];
        rep.tool = m.tool;
        ++rep.moves;
        auto ti = tools.find(m.tool);
        if (ti == tools.end()) { hit("routine", m, m.x1, m.y1, m.z1, 0, "no bit loaded that the job knows"); continue; }
        const Tool& t = ti->second;
        const double len = std::sqrt((m.x1 - m.x0) * (m.x1 - m.x0) + (m.y1 - m.y0) * (m.y1 - m.y0) + (std::min(m.z0, 1e3) - m.z1) * (std::min(m.z0, 1e3) - m.z1)), turn = std::fabs(m.a1 - m.a0);
        {
            const double f = m.motion ? std::max(1.0, m.feed) : 1200, rate = std::min(kTurnMax, 360 * f / (2 * kPi * std::max(0.0, m.z1) + kTurnExtra));
            if (m.z0 < 999) (m.motion ? rep.cut_s : rep.rapid_s) += std::max(len / f, turn / rate) * 60;
        }
        if (m.motion) {
            rep.zmin = std::isnan(rep.zmin) ? std::min(m.z0, m.z1) : std::min({rep.zmin, m.z0, m.z1});
            rep.zmax = std::isnan(rep.zmax) ? std::max(m.z0, m.z1) : std::max({rep.zmax, m.z0, m.z1});
        }
        // everything that sticks out: the chuck and the tailstock
        for (int e = 0; e < 2; ++e) {
            const double d = e ? job.rotary.tail_d : job.rotary.chuck_d;
            const double xe = e ? std::max(m.x0, m.x1) : std::min(m.x0, m.x1), gap = e ? job.L - xe : xe;  // from the axis of the bit to that face
            const double z = std::min(m.z0, m.z1);
            struct B { double r, h; const char* n; } bodies[4] = {{t.r_cut, 0, "bit"}, {t.shank_r, t.flute, "shank"},
                {std::isnan(t.collar_eff_r) ? 11.0 : t.collar_eff_r, std::isnan(t.stickout) ? t.flute : t.stickout, "collar"},
                {std::isnan(t.nut_r) ? 11.0 : t.nut_r, std::isnan(t.nut_bottom) ? (std::isnan(t.stickout) ? t.flute : t.stickout) : t.nut_bottom, "holder"}};
            for (auto& b : bodies) {
                const double in = b.r + kEndClear - gap;
                if (in <= 1e-6) continue;
                if (d > 0 && z + b.h >= d / 2 + kEndClear) continue;
                hit("keepout", m, xe, 0, z, in, std::string("the ") + b.n + " comes within " + fmt2(kEndClear) + " mm of the " + (e ? "tailstock" : "chuck") +
                        (d > 0 ? " (" + fmt2(d) + " mm across)" : " (not measured: nothing may pass over it)"), b.n);
                break;
            }
        }
        // samples along the move: 0.2 mm or a quarter of a degree
        const bool parked = m.z0 > 999;
        const int n = parked ? 1 : std::max(1, (int)std::ceil(std::max(len / 0.2, turn / 0.25) - 1e-6));
        for (int k = parked ? 1 : 0; k <= n; ++k) {
            const double u = (double)k / n, x = m.x0 + (m.x1 - m.x0) * u, y = m.y0 + (m.y1 - m.y0) * u, z = parked ? m.z1 : m.z0 + (m.z1 - m.z0) * u;
            const double a = m.a0 + (m.a1 - m.a0) * u, th = a * kPi / 180;
            ++n_samples;
            const double rr = std::max(body_radius(t), t.r_cut);
            double top = 0;
            for (int i = std::max(0, (int)((x - rr) / g.res)); i <= std::min(g.nx - 1, (int)((x + rr) / g.res)); ++i) top = std::max(top, (double)colmax[i]);
            if (part && z < 1e2 && z < part->bmax.z + part->bmax.y + 1e3) {
                if (z <= top + 0.5) by_angle[std::llround((a - 360 * std::floor(a / 360)) * 1000)].push_back({x, y, z, (int)mi});
            }
            if (m.motion) lowest = std::min(lowest, z);
            if (z >= top) continue;  // over everything
            if (m.motion == 0) {
                const double d = stock_drop(g, t, x, th, y, z) - z;
                if (d > 0.05) hit("rapid", m, x, y, z, d, "a rapid through stock");
            } else {
                const double cut = cut_at(g, t, x, th, y, z);
                if (cut > 0.05 && !m.spindle) hit("spindle_off", m, x, y, z, cut, "cutting with the spindle off");
            }
            // shank, collar and nut against what is left (known sizes, or 11 mm for an unmeasured collar)
            if (z + t.flute < top) {
                const Cells c = cells(g, x, th, y, std::max(0.05, z), rr);
                for (int i = c.i0; i <= c.i1; ++i) {
                    if (colmax[i] <= z + t.flute) continue;
                    const double dx = (i + 0.5) * g.res - x;
                    for (int ai = c.a0; ai <= c.a1; ++ai) {
                        const double phi = g.angle(ai) - th, r = g.at(i, wrap(ai, g.na)), zz = r * std::cos(phi), yy = r * std::sin(phi) - y, rho = std::sqrt(dx * dx + yy * yy);
                        if (zz < z + t.flute) continue;
                        Part which = Part::Shank;
                        double low = t.noncut_h(rho, &which);
                        if (!t.holder_known() && rho <= 11.0) low = std::min(low, std::isnan(t.stickout) ? t.flute : t.stickout);
                        if (zz > z + low + 0.05) hit("collision", m, x, y, z, zz - z - low, std::string("the ") + part_name(which) + " touches the stock", part_name(which));
                    }
                }
            }
        }
        // what the columns are now (only the ones this move touched)
        if (m.motion) {
            const int i0 = std::max(0, (int)((std::min(m.x0, m.x1) - t.r_cut) / g.res)), i1 = std::min(g.nx - 1, (int)((std::max(m.x0, m.x1) + t.r_cut) / g.res));
            if (mi % 16 == 0 || turn > 0)
                for (int i = i0; i <= i1; ++i) colmax[i] = *std::max_element(g.r.begin() + (size_t)i * g.na, g.r.begin() + (size_t)(i + 1) * g.na);
        }
    }
    if (lowest < 0) {
        for (auto& m : mv) if (m.motion && m.z1 < 0) { hit("below_stock", m, m.x1, m.y1, m.z1, -m.z1, "the tip goes below the rotation axis"); break; }
    }
    // the part itself: the exact model turned to each angle the file uses
    if (part) {
        const auto T1 = std::chrono::steady_clock::now();
        std::vector<std::pair<long long, const std::vector<GS>*>> jobs;
        for (auto& kv : by_angle) jobs.push_back({kv.first, &kv.second});
        std::vector<std::vector<std::pair<int, double>>> found(jobs.size());
        std::vector<double> deepest(jobs.size(), 0);
        parallel((int)jobs.size(), threads, [&](int j) {
            double half = 0;
            for (auto& s : *jobs[j].second) half = std::max(half, std::fabs(s.y) + tools.at(mv[s.m].tool).r_cut);
            const Mesh q = turned_top(*part, jobs[j].first / 1000.0 * kPi / 180, half + 0.1);
            const MeshIndex idx(q, 1.0);
            auto c = idx.make_ctx();
            for (size_t k = 0; k < jobs[j].second->size(); ++k) {
                const GS& s = (*jobs[j].second)[k];
                const double d = idx.drop(s.x, s.y, tools.at(mv[s.m].tool), c) - s.z;
                if (d > deepest[j]) deepest[j] = d;
                if (d > 0.02) found[j].push_back({(int)k, d});
            }
        });
        for (size_t j = 0; j < jobs.size(); ++j) {
            R.gouge_samples += (long long)jobs[j].second->size();
            R.model_gouge_max = std::max(R.model_gouge_max, deepest[j]);
            for (auto& f : found[j]) {
                const GS& s = (*jobs[j].second)[f.first];
                hit("gouge", mv[s.m], s.x, s.y, s.z, f.second, "cuts into the part");
                reps[mv[s.m].toolpath].max_gouge = std::max(reps[mv[s.m].toolpath].max_gouge, f.second);
            }
        }
        R.gouge_checked = R.gouge_samples;
        R.gouge_max = R.model_gouge_max;
        R.seconds_gouge = std::chrono::duration<double>(std::chrono::steady_clock::now() - T1).count();
        // held: a core of the wanted neck all the way from the chuck to the tailstock, outside the part
        const RotarySizes sz = rotary_sizes(job, *part);
        HoldReport& H = R.hold;
        H.ran = true;
        double thin = 1e300, at_x = 0;
        for (int i = 0; i < g.nx; ++i) {
            const double x = (i + 0.5) * g.res;
            if (x > sz.x0 + 0.2 && x < sz.x1 - 0.2) continue;
            for (int a = 0; a < g.na; ++a)
                if (g.at(i, a) < thin) { thin = g.at(i, a); at_x = x; }
        }
        H.tabs = 2;
        H.min_width = H.min_height = 2 * thin;
        H.frame_ok = true;
        H.held = thin >= sz.neck_r - 0.15 && sz.end_r[0] > 0.5 && sz.end_r[1] > 0.5;
        H.line = H.held ? "the part is held at both ends by a core at least " + fmt2(std::floor(2 * thin * 10) / 10) + " mm thick"
                        : "the part would come loose: at X " + fmt2(at_x) + " only " + fmt2(2 * thin) + " mm is left (" + fmt2(2 * sz.neck_r) + " mm wanted)";
        if (!H.held) {
            RMove m{};
            m.line = 0;
            hit("hold", m, at_x, 0, thin, std::max(0.01, sz.neck_r - thin), H.line);
        }
        // what is left above the part, along rays (the finishing's ridges)
        if (out) {
            double sum = 0, mx = 0;
            long long cnt = 0;
            Tool pin;
            pin.kind = ToolKind::Flat; pin.R = 0.01; pin.flute = 1; pin.finalize();
            for (int k = 0; k < 24; ++k) {
                const Mesh q = turned_top(*part, 2 * kPi * k / 24, 0.1);
                const MeshIndex idx(q, 1.0);
                auto c = idx.make_ctx();
                for (int i = (int)((sz.x0 + 1) / g.res); i < (int)((sz.x1 - 1) / g.res); i += 5) {
                    const double z = idx.drop((i + 0.5) * g.res, 0, pin, c);
                    if (!std::isfinite(z) || z <= 0) continue;
                    const double l = g.at(i, k * g.na / 24) - z;
                    sum += l; mx = std::max(mx, l); ++cnt;
                }
            }
            out->leftover_max = mx;
            out->leftover_mean = cnt ? sum / cnt : 0;
        }
    }
    for (auto& kv : worst) R.violations.push_back(kv.second);
    std::sort(R.violations.begin(), R.violations.end(), [](const Violation& a, const Violation& b) { return a.depth > b.depth; });
    // the machine
    const double reach_x = 203.55 - job.rotary.axis_plate_x;
    if (job.L > reach_x) R.lint.push_back({Sev::Error, 0, "rotary.reach", "the stock is " + fmt2(job.L) + " mm long; the bit reaches " + fmt2(reach_x) + " mm from the axis reference"});
    for (auto& v : R.violations) {
        OpReport& r = reps[std::clamp(v.toolpath, 0, (int)reps.size() - 1)];
        ++r.problems;
        if (v.kind == "collision" || v.kind == "rapid" || v.kind == "keepout") ++r.collisions;
    }
    for (size_t i = 1; i < reps.size() && i - 1 < job.ops.size(); ++i) reps[i].name = job.ops[i - 1].name;
    R.ops = reps;
    if (!job.rotary.direction_tested) R.unchecked.push_back("Which way the part turns for +A is UNVERIFIED on this machine: run the rotary test file on scrap first (wrong way round = a mirror image)");
    if (!(job.rotary.chuck_d > 0)) R.unchecked.push_back("The chuck was not measured: the bit and its holder stay clear of it along X at any height");
    if (!(job.rotary.tail_d > 0)) R.unchecked.push_back("The tailstock was not measured: the same");
    for (auto& t : R.tools)
        if (!t.holder_known()) R.unchecked.push_back("T" + std::to_string(t.number) + " " + t.name + ": collar and collet nut not measured, taken as 22 mm across from the end of the cutting length up");
    bool err = !R.violations.empty();
    for (auto& l : R.lint) err |= l.sev == Sev::Error;
    R.verdict = err ? "FAIL" : R.unchecked.empty() ? "PASS" : "UNCHECKED";
    R.sim.samples = n_samples;
    R.seconds_total = std::chrono::duration<double>(std::chrono::steady_clock::now() - T0).count();
    if (out) {
        out->stock = std::move(g);
        out->view = view_moves(mv, gcode, job.W);
    }
    return R;
}

namespace {

std::string sheet(const Job& job, const PipelineResult& R, const RotarySizes& s, const std::vector<RPath>& ops, const std::string& nc) {
    std::ostringstream o;
    const std::string bar = job.rotary.square ? "a square bar, " + fmt2(job.W) + " mm on each side" : "a round bar, " + fmt2(job.W) + " mm across";
    o << "# Setup sheet: " << job.name << " (4th axis)\n\nFile: `" << nc << "`. Verdict: **" << R.verdict << "**.\n\n";
    o << "**Rotary work from this app has not been run on the Z1 yet (UNVERIFIED). Run the rotary test file on scrap first.**\n\n";
    o << "## Stock\n\n- " << job.material_name2 << ", " << bar << ", **" << fmt2(job.L) << " mm free between the chuck and the tailstock** (plus what the chuck holds).\n";
    o << "- The part is " << fmt2(s.part_len) << " mm long and " << fmt2(2 * s.part_r) << " mm across at its widest. It lies from X " << fmt2(s.x0) << " to X " << fmt2(s.x1) << ".\n";
    o << "- Turn the stock by hand through a whole turn before you start: it must clear the bed and the L-bracket. How much room there is under the axis is UNVERIFIED.\n\n";
    o << "## In Makera's app\n\n1. Fit the rotary module, the chuck side as in Makera's manual. Clamp the stock, push the tailstock in and lock it.\n";
    o << "2. **Set Stock**: 4-axis, " << fmt2(job.L) << " mm long, " << fmt2(job.W) << " mm across.\n";
    o << "3. **Set Origin**: 4-axis origin, offsets X 0 / Y 0. The file's X0 is the **face of the chuck** and Y0 the rotation axis. Whether Makera's 4-axis origin is exactly at your chuck's face "
         "is UNVERIFIED: jog the bit over the edge of the chuck at a safe height and read X. If it is not 0, put the difference in as the X offset.\n";
    o << "4. **Auto Z: ON**, 4-axis. It touches a fixed place, not the stock, and sets **Z0 = the rotation axis**. No leveling and no margin scan on the 4th axis.\n";
    o << "5. Never set Z0 on the top of the stock: this file would then cut " << fmt2(s.r_out) << " mm too high.\n";
    o << "6. The part turns as it is clamped at A0. Do not turn it by hand after you set the origin.\n\n";
    o << "## Operations\n\n| # | Name | Bit | rpm | Feed | Plunge | Rows | Lowest above the axis |\n|---|---|---|---|---|---|---|---|\n";
    for (size_t i = 0; i < ops.size(); ++i)
        o << "| " << i + 1 << " | " << ops[i].op.name << " | T" << ops[i].op.tool_number << " " << ops[i].tool.name << " | " << fmt2(ops[i].op.rpm) << " | " << fmt2(ops[i].op.feed) << " | "
          << fmt2(ops[i].op.plunge_feed) << " | " << ops[i].rows << " | " << fmt2(ops[i].zmin) << " mm |\n";
    o << "\nCutting time about " << hms(R.stats.cut_seconds) << ". Every row runs along the stock; it turns a little between rows.\n\n";
    o << "## Taking the part off\n\n- " << R.guard.hold.line << ". The core is " << fmt2(2 * s.neck_r) << " mm across, in a " << fmt2(s.trench) << " mm wide cut at each end.\n";
    o << "- Take the stock out of the machine first. Saw through the core at both ends, close to the part, and sand the ends flush.\n\n";
    if (!R.guard.unchecked.empty()) {
        o << "## Not verified\n\n";
        for (auto& u : R.guard.unchecked) o << "- " << u << ".\n";
        o << "\n";
    }
    o << "## Before running\n\n1. The rotary test file on scrap of the same size.\n2. This file with the spindle running and nothing clamped, hand on the stop button.\n3. The job on scrap.\n4. The real piece.\n";
    return o.str();
}

}  // namespace

PipelineResult run_rotary(const Job& job, int threads, const std::function<void(const std::string&)>& progress, const std::string& nc_name, bool run_guard_) {
    PipelineResult R;
    const auto T0 = std::chrono::steady_clock::now();
    auto say = [&](const std::string& m) {
        char b[32];
        std::snprintf(b, sizeof b, "[%6.1fs] ", std::chrono::duration<double>(std::chrono::steady_clock::now() - T0).count());
        R.log.push_back(b + m);
        if (progress) progress(R.log.back());
    };
    try {
        auto res = std::make_shared<RotaryResult>();
        const Mesh part = rotary_model(job);
        const RotarySizes s = res->sizes = rotary_sizes(job, part);
        const std::string fix = " Fit to model gives " + fmt2(s.L) + " mm between chuck and tailstock and " + fmt2(s.D) + " mm across.";
        say("rotary: part " + fmt2(s.part_len) + " mm long, " + fmt2(2 * s.part_r) + " mm across; core " + fmt2(2 * s.neck_r) + " mm at each end");
        const double solid = job.W / 2;  // round radius, or half the side of a square bar: solid all round to here
        if (s.part_r > solid + 1e-6)
            throw RefusedError("REFUSED: the part is " + fmt2(2 * s.part_r) + " mm across when it turns and the stock only " + fmt2(job.W) + " mm." + fix);
        if (s.x0 < s.trench + s.stub - 1e-6)
            throw RefusedError("REFUSED: the stock is too short to hold the part at both ends: " + fmt2(job.L) + " mm between the chuck and the tailstock, " +
                               fmt2(std::ceil(s.part_len + 2 * (s.trench + s.stub) - 1e-9)) + " mm needed." + fix);
        for (int e = 0; e < 2; ++e)
            if (s.end_r[e] < 1.5)
                throw RefusedError(std::string("REFUSED: at its ") + (e ? "tailstock" : "chuck") + " end the part has nothing on the rotation axis to hold it by. Turn the model so that "
                                   "its long middle line lies along X, or give that end a flat of at least 4 mm.");
        if (s.neck_r < 1.5) throw RefusedError("REFUSED: a core of " + fmt2(2 * s.neck_r) + " mm is too thin to hold the part. Use at least 3 mm, or 0 for automatic.");
        if (s.neck_r > std::min(s.end_r[0], s.end_r[1])) say("note: the core is wider than the part's end: it leaves a ring to sand off");
        // what must stay: the part, the core at both ends, the stock at the chuck and the tailstock
        Mesh target = part;
        add_cylinder(target, 0, s.x0 + 0.5, s.neck_r);
        add_cylinder(target, s.x1 - 0.5, job.L, s.neck_r);
        const double wall0 = s.x0 - s.trench, wall1 = s.x1 + s.trench;
        add_cylinder(target, 0, wall0, s.r_out + 0.01);
        add_cylinder(target, wall1, job.L, s.r_out + 0.01);
        target.compute_bounds();
        const double clear_z = ceil01(s.r_out + std::max(2.0, std::min(job.start_z, 5.0)));
        RotaryGrid g = rotary_stock(job.L, job.W, job.rotary.square);
        std::vector<RPath> ops;
        bool xdir = false, forward = true;
        for (auto& op : job.ops) {
            throw_if_cancelled();
            if (op.type != OpType::Roughing && op.type != OpType::Finishing)
                throw RefusedError(op.name + " REFUSED: a 4th-axis job has roughing and finishing toolpaths only.");
            RPath P;
            P.op = op;
            P.tool = tool_from_library(job, op.tool_id, op.tool_number);
            const Tool& t = P.tool;
            if (!(op.feed > 0) || !(op.plunge_feed > 0) || op.feed > job.max_feed || op.plunge_feed > job.max_feed)
                throw RefusedError(op.name + " REFUSED: feeds must be above 0 and at most " + fmt2(job.max_feed) + " mm/min.");
            const double need = s.r_out - s.neck_r;
            if (t.flute + 1e-9 < need && op.type == OpType::Roughing)
                throw RefusedError(op.name + " REFUSED: the bit cuts " + fmt2(t.flute) + " mm deep and the job goes " + fmt2(need) + " mm into the stock. Use a bit with a longer cutting length, "
                                   "thinner stock or a thicker core.");
            const double margin = t.r_cut + (op.type == OpType::Roughing ? std::max(0.0, op.stock_to_leave) : 0) + 0.02;
            say(op.name + ": generating with " + op.tool_id);
            if (op.type == OpType::Roughing) {
                if (t.kind == ToolKind::VBit) throw RefusedError(op.name + " REFUSED: roughing needs a flat or ball bit.");
                if (!(op.stepdown > 0) || !(op.stepover > 0)) throw RefusedError(op.name + " REFUSED: stepdown and stepover must be above 0.");
                const double leave = std::max(0.0, op.stock_to_leave);
                Tool fat = t;  // the leave on every side
                fat.R += leave;
                fat.finalize();
                const Heights h = heights(target, fat, 360, ceil01(wall0 + margin), wall1 - margin, 0.2, threads);
                double low = 1e300;
                for (float z : h.z) low = std::min(low, (double)z);
                low += leave;
                for (double z = s.r_out - op.stepdown;; z -= op.stepdown) {
                    const double lv = std::max(z, low);
                    const int n = std::clamp((int)std::ceil(2 * kPi * (lv + op.stepdown) / op.stepover), 12, 360);
                    const int before = P.rows;
                    rows_pass(P, g, h, n, forward, [&](int a, int i) { return std::max(lv, h.at(a, i) + leave); }, 0.05, clear_z, xdir);
                    if (P.rows > before) { ++P.levels; forward = !forward; }
                    if (lv <= low + 1e-9) break;
                }
            } else {
                double so = std::isfinite(op.scallop) && op.scallop > 0 ? stepover_from_scallop(t, op.scallop) : op.stepover;
                if (!(so > 0)) so = op.stepover;
                if (!(so > 0)) throw RefusedError(op.name + " REFUSED: finishing needs a stepover, or a ball or V-bit with a ridge height.");
                const int n = std::clamp((int)std::ceil(2 * kPi * s.part_r / so), 24, 1440);
                if (n == 1440) P.notes.push_back("rows as fine as they go: a quarter of a degree");
                const double x0 = std::max(wall0 + margin, s.x0 - t.r_cut - 0.5), x1 = std::min(wall1 - margin, s.x1 + t.r_cut + 0.5);
                const Heights h = heights(target, t, n * std::max(1, (int)std::ceil(360.0 / n)), ceil01(x0), x1, 0.05, threads);
                rows_pass(P, g, h, n, forward, [&](int a, int i) { return (double)h.at(a, i); }, 0.01, clear_z, xdir);
                forward = !forward;
                P.notes.push_back(std::to_string(n) + " rows around, " + fmt2(2 * kPi * s.part_r / n) + " mm apart at the widest place");
            }
            if (P.pts.empty()) { R.skipped.push_back(op.name + ": nothing left to cut"); say(R.skipped.back()); continue; }
            say(op.name + ": " + std::to_string(P.pts.size()) + " points, " + std::to_string(P.rows) + " rows" + (P.levels ? ", " + std::to_string(P.levels) + " levels" : "") + ", lowest " + fmt2(P.zmin) + " mm above the axis");
            for (auto& q : P.notes) say("  " + q);
            ops.push_back(std::move(P));
        }
        if (ops.empty()) throw RefusedError("nothing to cut");
        for (auto& P : ops) R.op_names.push_back(P.op.name);
        R.gcode = post_rotary(job, ops, &R.stats);
        say("posted " + std::to_string(R.stats.lines) + " lines, cutting time " + hms(R.stats.cut_seconds));
        res->stock = g;
        R.rotary = res;
        if (!run_guard_) {
            std::vector<LintItem> l;
            res->view = view_moves(read_rotary(R.gcode, job.rotary.reversed ? -1 : 1, l), R.gcode, job.W);
            R.verdict = "NOT CHECKED";
            return R;
        }
        say("guard: checking (the exact model at every angle + the stock around the axis)");
        Job shown = job;  // toolpaths that had nothing to cut are not in the file
        shown.ops.clear();
        for (auto& P : ops) shown.ops.push_back(P.op);
        R.guard = check_rotary(shown, R.gcode, &part, threads, res.get());
        R.guard_ran = true;
        R.guard_options.gcode = nc_name;
        R.guard_options.rotary = true;
        R.guard_options.model = job.model;
        R.verdict = R.guard.verdict;
        say("guard: " + R.verdict + "; " + R.guard.hold.line);
        say("left above the part: " + fmt2(res->leftover_mean) + " mm on average, " + fmt2(res->leftover_max) + " mm at most (along the radius)");
        if (R.verdict == "FAIL") R.refusal = text_summary(R.guard, R.guard_options);
        else R.setup_sheet = sheet(job, R, s, ops, nc_name);
    } catch (const CancelledError&) {
        R.verdict = "CANCELLED";
    } catch (const RefusedError& e) {
        R.verdict = "REFUSED";
        R.refusal = e.what();
        R.gcode.clear();
        say(e.what());
    }
    return R;
}

std::string rotary_test_gcode(const Job& job, std::string* sheet_) {
    const double Ro = job.W / 2;
    if (job.ops.empty()) throw RefusedError("The rotary test file uses the first toolpath's bit: add a toolpath first.");
    Operation op = job.ops.front();
    op.name = "Rotary test";
    const Tool t = tool_from_library(job, op.tool_id, op.tool_number);
    if (t.kind != ToolKind::Flat) throw RefusedError("The rotary test file needs a flat bit in the first toolpath.");
    if (job.rotary.square) throw RefusedError("The rotary test file is for a round bar: set the stock to round first.");
    Job j = job;
    j.ops = {op};
    const double body = body_radius(t), X = std::ceil(body + kEndClear + 1), need = X + 34 + body + kEndClear + 1;
    if (job.L < need) throw RefusedError("The rotary test needs " + fmt2(std::ceil(need)) + " mm between the chuck and the tailstock.");
    const double dir = job.rotary.reversed ? -1 : 1, safe = Ro + job.safe_z, clear = Ro + 3, f = std::min(op.feed, 600.0), fp = op.plunge_feed, d = 0.6, flat = 1.0;
    Body b;
    b.op_s.push_back(0);
    b.s << "G90 G21\n;@MKR|TOOLPATH_START|toolpath_number=1\n\n; T" << op.tool_number << "-" << clean_name(t.name) << "\n\nT" << op.tool_number << " M6\n";
    b.s << "G0 X" << fmt2(X) << " Y0 A0\nS" << fmt2(op.rpm) << " M3\nG0 Z" << fmt2(safe) << "\n";
    b.x = X; b.y = 0; b.a = 0; b.z = safe;
    auto line = [&](double x0, double x1, double y, double a, double z) {
        b.go(0, b.x, b.y, clear, b.a, 0);
        b.go(0, x0, y, clear, dir * a, 0);
        b.go(1, x0, y, z, dir * a, fp);
        b.go(1, x1, y, z, dir * a, f);
        b.go(0, x1, y, clear, dir * a, 0);
    };
    b.s << "; the long line, then the short line 40 degrees on\n";
    line(X, X + 14, 0, 0, Ro - d);
    line(X, X + 6, 0, 40, Ro - d);
    b.s << "; two flats opposite each other: measure across them\n";
    const double half = std::sqrt(std::max(0.0, Ro * Ro - (Ro - flat) * (Ro - flat)));
    const int n = std::max(1, (int)std::ceil((2 * half - 2 * t.R + 0.6) / (1.6 * t.R)));
    for (double a : {90.0, 270.0})
        for (int k = 0; k <= n; ++k) {
            const double span = std::max(0.0, half - t.R + 0.3), y = n ? -span + 2 * span * k / n : 0;
            line(X + 22, X + 34, y, a, Ro - flat);
        }
    b.go(0, b.x, b.y, safe, b.a, 0);
    b.go(0, b.x, 0, safe, 0, 0);
    b.s << "M05\nG28\nM02\n";
    if (sheet_) {
        std::ostringstream o;
        o << "# Rotary test on scrap\n\nA round piece of scrap, " << fmt2(job.W) << " mm across, " << fmt2(job.L) << " mm between the chuck and the tailstock. Bit: T" << op.tool_number << " " << t.name
          << ". UNVERIFIED on the machine: run it first with nothing clamped, hand on the stop button.\n\nSet the origin as on the rotary setup sheet (4-axis origin, Auto Z on, Z0 = the rotation axis).\n\n";
        o << "1. **Which way it turns.** Near the chuck are two shallow lines along the stock: a long one (14 mm) and a short one (6 mm), 40 degrees apart. Look along the stock **from the tailstock towards "
             "the chuck**. If the short line is **clockwise** from the long one, the setting is right" << (job.rotary.reversed ? " (\"turns the other way\" on)" : "") <<
             ". If it is anticlockwise, switch **\"The part turns the other way\"** in step 1. Then tick \"Direction tested\".\n";
        o << "2. **Z zero.** At X " << fmt2(X + 22) << " to " << fmt2(X + 34) << " are two flats opposite each other. Measure across them with a caliper: it should read **" << fmt2(2 * (Ro - flat)) <<
             " mm**. Half of the difference is the error in Z0 (reading too big = Z0 is too high).\n";
        o << "3. **X zero.** The lines start " << fmt2(X - t.R) << " mm from the face of the chuck.\n";
        *sheet_ = o.str();
    }
    return header(j, {{op, t}}, b.cut_s + b.rapid) + b.s.str();
}

}  // namespace z1
