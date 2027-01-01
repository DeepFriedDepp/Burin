#include "z1cam/thread.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "z1cam/post.hpp"

namespace z1 {

std::string thread_name(const Tool& t) {
    char b[48];
    std::snprintf(b, sizeof b, "M%g x %g", t.thread_d, t.thread_pitch);
    return b;
}

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGrid = 0.012;  // the file's 0.01 mm steps

// how far down the tools before move `upto` opened the stock at (x, y): 0 = untouched
// (a file for one bit starts on the stock the bits before it left, a grid of 0.1 mm cells: at the hole's edge the cells beside it decide)
double opened(const GCodeFile& g, const std::vector<const Tool*>& tool_of, size_t upto, const StockGrid* initial, double x, double y, bool wall) {
    double low = 0;
    if (initial && initial->ok()) {
        low = initial->at(x, y);
        for (int i = -1; i <= 1; ++i)
            for (int j = -1; j <= 1; ++j) {
                const double z = initial->at(x + i * initial->res, y + j * initial->res);
                low = wall ? std::max(low, z) : std::min(low, z);
            }
        low = std::min(0.0, low);
    }
    for (size_t i = 0; i < upto; ++i) {
        const Move& m = g.moves[i];
        if (m.fw || m.motion == 0 || m.tool < 0 || m.tool >= (int)tool_of.size() || !tool_of[m.tool]) continue;
        if (!(std::min(m.a.z, m.b.z) < low)) continue;  // also skips unknown positions
        const Tool& t = *tool_of[m.tool];
        const double r = t.r_cut + 0.002;
        if (std::min(m.a.x, m.b.x) - r > x || std::max(m.a.x, m.b.x) + r < x || std::min(m.a.y, m.b.y) - r > y || std::max(m.a.y, m.b.y) + r < y) continue;
        const double len = std::hypot(m.b.x - m.a.x, m.b.y - m.a.y);
        const int n = std::max(1, (int)std::ceil(len / 0.02));
        for (int k = 0; k <= n; ++k) {
            const double u = (double)k / n, d = std::hypot(m.a.x + (m.b.x - m.a.x) * u - x, m.a.y + (m.b.y - m.a.y) * u - y);
            if (d <= r) low = std::min(low, m.a.z + (m.b.z - m.a.z) * u + t.cut_h(std::min(d, t.r_cut)));
        }
    }
    return low;
}
}  // namespace

std::vector<ThreadHole> check_threads(const GCodeFile& g, const std::vector<Tool>& tools, const StockGrid* initial, std::vector<Violation>& bad) {
    std::vector<ThreadHole> holes;
    std::vector<const Tool*> tool_of;
    for (auto& t : tools)
        if (t.number >= 0) {
            if ((int)tool_of.size() <= t.number) tool_of.resize(t.number + 1);
            tool_of[t.number] = &t;
        }
    auto fail = [&](const Move& m, double amount, const std::string& why) {
        Violation v{"thread", m.line, m.b.x, m.b.y, m.b.z, amount, why};
        v.toolpath = m.toolpath;
        v.tool = m.tool;
        bad.push_back(v);
    };
    auto is_mill = [&](const Move& m) { return !m.fw && m.tool >= 0 && m.tool < (int)tool_of.size() && tool_of[m.tool] && tool_of[m.tool]->thread_d > 0; };
    for (size_t i = 0; i < g.moves.size(); ++i) {
        const Move& m = g.moves[i];
        if (!is_mill(m) || !(std::min(m.a.z, m.b.z) < -1e-9)) continue;
        const Tool& t = *tool_of[m.tool];
        const double p = t.thread_pitch;
        // ---- a pass starts straight down, in the middle of its hole
        if (m.motion == 0 || std::hypot(m.b.x - m.a.x, m.b.y - m.a.y) > 1e-6 || !(m.b.z < m.a.z)) {
            if (!(m.motion == 0 && m.b.z > m.a.z && std::hypot(m.b.x - m.a.x, m.b.y - m.a.y) < 1e-6 && m.a.z > -1e-6))
                fail(m, -std::min(m.a.z, m.b.z), "the thread mill moves inside the stock without going down the middle of a hole first");
            continue;
        }
        const double cx = m.b.x, cy = m.b.y, bottom = m.b.z;
        size_t e = i + 1;  // the pass: up to the next straight way down, a rapid, or another tool
        double rmax = 0;
        for (; e < g.moves.size() && is_mill(g.moves[e]) && g.moves[e].tool == m.tool && g.moves[e].motion != 0; ++e) {
            const Move& q = g.moves[e];
            if (std::hypot(q.b.x - q.a.x, q.b.y - q.a.y) < 1e-6 && q.b.z < q.a.z) break;
            rmax = std::max(rmax, std::hypot(q.b.x - cx, q.b.y - cy));
        }
        // ---- one pitch per turn, anticlockwise, all the way up and out over the top
        double ang = 0, last = 0, a0 = 0, z0 = 0, helix_from = NAN, helix_to = NAN;
        bool have = false;
        for (size_t k = i + 1; k < e; ++k) {
            const Move& q = g.moves[k];
            const double r = std::hypot(q.b.x - cx, q.b.y - cy);
            if (r < 0.05 && r < 0.2 * rmax) continue;  // at the middle the angle says nothing
            const double a = std::atan2(q.b.y - cy, q.b.x - cx);
            if (!have) { have = true; last = a; a0 = 0; ang = 0; z0 = q.b.z; }
            double d = a - last;
            while (d > kPi) d -= 2 * kPi;
            while (d <= -kPi) d += 2 * kPi;
            last = a;
            ang += d;
            const double want = z0 + p * (ang - a0) / (2 * kPi), tol = 0.025 + p / (2 * kPi) * 2 * kGrid / r;
            if (d < -kGrid / r) { fail(q, r, "the thread mill turns clockwise: that is a left-hand thread"); break; }
            if (std::fabs(q.b.z - want) > tol) {
                fail(q, std::fabs(q.b.z - want), "the mill does not climb one pitch (" + fmt2(p) + " mm) per turn: the thread would be cut away");
                break;
            }
            if (d > 0.8) { fail(q, d, "the turns are too coarse to be round"); break; }
            if (r > rmax - kGrid) {
                if (std::isnan(helix_from)) helix_from = q.b.z;
                helix_to = q.b.z;
            }
        }
        if (std::isnan(helix_from)) fail(m, -bottom, "the thread mill goes down but cuts no thread");
        else {
            if (helix_from > bottom + p) fail(m, helix_from - bottom, "the thread starts more than one pitch above the mill's lowest point");
            if (helix_to < -1e-6) fail(g.moves[e - 1], -helix_to, "the thread stops below the top of the stock");
        }
        // ---- the hole it belongs to
        ThreadHole* h = nullptr;
        for (auto& q : holes)
            if (q.tool == m.tool && std::hypot(q.x - cx, q.y - cy) < 0.02) h = &q;
        const double dia = 2 * (rmax + t.R);
        if (!h) {
            holes.push_back({cx, cy, 0, 0, 0, 0, m.tool});
            h = &holes.back();
            // open for the mill to its lowest point, and not wider than the thread's middle
            double clear = -1e9, wall = 0;
            for (double r : {0.0, t.R / 2, t.R})
                for (int k = 0; k < (r > 0 ? 16 : 1); ++k)
                    clear = std::max(clear, opened(g, tool_of, i, initial, cx + r * std::cos(k * kPi / 8), cy + r * std::sin(k * kPi / 8), false));
            const double rp = (t.thread_d - 0.6495 * p) / 2;  // pitch diameter: where the thread is as thick as the gap
            for (int k = 0; k < 16; ++k) wall = std::min(wall, opened(g, tool_of, i, initial, cx + rp * std::cos(k * kPi / 8), cy + rp * std::sin(k * kPi / 8), true));
            h->clear = std::max(0.0, -clear);
            if (clear > bottom + 0.011)
                fail(m, clear - bottom, h->clear < 0.01 ? (opened(g, tool_of, i, initial, cx, cy, false) < -0.01 ? "the hole is too narrow for the thread mill, or not where it goes down: it needs "
                                                                                                                                     : "there is no hole here for the thread mill: it needs ") + fmt2(t.thread_drill) + " mm, made before the thread"
                                                        : "the hole is open for the thread mill only " + fmt2(h->clear) + " mm deep, but it goes " + fmt2(-bottom) +
                                                              " mm deep: a drill's point leaves the bottom narrower. Make the thread shallower or the hole deeper");
            // a countersink at the top is fine; a hole that is too wide further down is not
            if (wall < std::max(bottom, -1.5 * p)) fail(m, -wall, "the hole is too wide for " + thread_name(t) + ": too little wall is left for the thread");
        }
        h->depth = std::max(h->depth, -bottom);
        h->diameter = std::max(h->diameter, dia);
        ++h->passes;
        i = e - 1;
    }
    for (auto& h : holes) {
        const Tool& t = *tool_of[h.tool];
        const double off = h.diameter - t.thread_d;
        if (off < -0.03 || off > 0.35)
            for (auto& m : g.moves)
                if (is_mill(m) && m.tool == h.tool && std::hypot(m.b.x - h.x, m.b.y - h.y) < 0.02 && m.b.z < 0) {
                    fail(m, std::fabs(off), "the thread is cut to " + fmt2(h.diameter) + " mm, " + thread_name(t) + " needs " + fmt2(t.thread_d) + " mm");
                    break;
                }
    }
    return holes;
}

}  // namespace z1
