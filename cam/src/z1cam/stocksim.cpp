#include "z1cam/stocksim.hpp"
#include "z1cam/cancel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <unordered_map>

namespace z1 {

namespace {
struct KCell {
    int di, dj;
};
}  // namespace

SimResult simulate(const GCodeFile& g, const std::vector<Tool>& tools, double L, double W, double H,
                   const SimOptions& o) {
    auto t0 = std::chrono::steady_clock::now();
    SimResult r;
    double maxR = 0;
    for (auto& t : tools) maxR = std::max(maxR, t.max_r());
    // margin is a whole number of cells so cell centres sit at (k + 0.5) * res from the stock origin
    const double margin = std::ceil((maxR + 2 * o.res + 1.0) / o.res) * o.res;
    r.res = o.res;
    r.x0 = -margin;
    r.y0 = -margin;
    r.nx = (int)std::ceil((L + 2 * margin) / o.res);
    r.ny = (int)std::ceil((W + 2 * margin) / o.res);
    if (o.wx1 > o.wx0 && o.wy1 > o.wy0) {  // a window (cell centres stay at (k + 0.5) * res from the stock origin)
        r.x0 = std::floor(o.wx0 / o.res) * o.res;
        r.y0 = std::floor(o.wy0 / o.res) * o.res;
        r.nx = std::max(1, (int)std::ceil((o.wx1 - r.x0) / o.res));
        r.ny = std::max(1, (int)std::ceil((o.wy1 - r.y0) / o.res));
    }
    const float AIR = -1e9f;
    r.stock.assign((size_t)r.nx * r.ny, AIR);
    r.hitmap.assign(r.stock.size(), 0.f);
    r.rapidmap.assign(r.stock.size(), 0.f);
    r.hitkind.assign(r.stock.size(), HK_None);
    r.hitline.assign(r.stock.size(), 0);
    r.cut_tool.assign(r.stock.size(), (short)-1);
    for (int j = 0; j < r.ny; ++j) {
        double y = r.y0 + (j + 0.5) * o.res;
        if (y < 0 || y > W) continue;
        for (int i = 0; i < r.nx; ++i) {
            double x = r.x0 + (i + 0.5) * o.res;
            if (x < 0 || x > L) continue;
            float v = 0.f;
            // a later pass starts from the stock the earlier passes left
            if (o.initial && o.initial->ok()) {
                const float s0 = o.initial->at(x, y, 0.f);
                v = s0 <= AIR ? 0.f : std::min(0.f, s0);
            }
            r.stock[(size_t)j * r.nx + i] = v;
        }
    }
    (void)H;
    std::unordered_map<int, const Tool*> tmap;
    for (auto& t : tools) tmap[t.number] = &t;

    const Tool* cur = nullptr;
    int cur_num = -1;
    std::vector<KCell> kern;
    int kn = 0;
    std::unordered_map<long long, SimHit> worst;  // per line (and routine)
    std::vector<char> spindle_off_line_seen;
    int cur_tp = g.moves.empty() ? 0 : g.moves.front().toolpath;

    size_t mi = 0;
    for (const Move& m : g.moves) {
        if (cancel_requested()) break;
        if (o.max_moves && mi++ >= o.max_moves) break;
        if (m.toolpath != cur_tp) {
            if (o.on_toolpath_end) o.on_toolpath_end(cur_tp, r);
            cur_tp = m.toolpath;
        }
        if (std::isnan(m.b.x) || std::isnan(m.b.y) || std::isnan(m.b.z)) continue;  // position not yet known
        if (m.tool != cur_num) {
            cur_num = m.tool;
            auto it = tmap.find(m.tool);
            cur = it == tmap.end() ? nullptr : it->second;
            kern.clear();
            if (cur) {
                kn = (int)std::ceil(cur->max_r() / o.res) + 1;
                for (int dj = -kn; dj <= kn; ++dj)
                    for (int di = -kn; di <= kn; ++di)
                        if (std::hypot(di, dj) * o.res <= cur->max_r() + 1.5 * o.res) kern.push_back({di, dj});
            }
        }
        if (!cur) continue;
        const Tool& t = *cur;
        V3 a = m.a, b = m.b;
        // Unknown start (first moves of a file): assume the tool comes straight down from above.
        if (std::isnan(a.x) || std::isnan(a.y)) { a.x = b.x; a.y = b.y; }
        if (std::isnan(a.z)) a.z = std::max(b.z, 50.0);
        double len = std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
        int n = std::max(1, (int)std::ceil(len / o.step));
        // whole-body check and no material removal: G0, the firmware's own routine moves, and the probe
        const bool rapid = m.motion == 0 || m.fw || t.probe;
        const bool cuts = !rapid;
        for (int k = 1; k <= n; ++k) {
            double u = (double)k / n;
            double x = a.x + (b.x - a.x) * u, y = a.y + (b.y - a.y) * u, z = a.z + (b.z - a.z) * u;
            ++r.samples;
            r.samples_per_toolpath[m.toolpath]++;
            int ci = (int)std::lround((x - r.x0) / o.res - 0.5);
            int cj = (int)std::lround((y - r.y0) / o.res - 0.5);
            // whole kernel outside the grid -> the tool cannot reach any stock (the margin is air)
            if (ci + kn < 0 || cj + kn < 0 || ci - kn >= r.nx || cj - kn >= r.ny) continue;
            const bool clip = ci - kn < 0 || cj - kn < 0 || ci + kn >= r.nx || cj + kn >= r.ny;
            double dmax = 0;
            Part dpart = Part::Shank;
            bool removed_any = false;
            for (const KCell& kc : kern) {
                int ii = ci + kc.di, jj = cj + kc.dj;
                if (clip && (ii < 0 || jj < 0 || ii >= r.nx || jj >= r.ny)) continue;  // per-cell clip, never skip the sample
                double px = r.x0 + (ii + 0.5) * o.res - x, py = r.y0 + (jj + 0.5) * o.res - y;
                double rr = std::sqrt(px * px + py * py);
                size_t idx = (size_t)jj * r.nx + ii;
                float s = r.stock[idx];
                if (s <= AIR) continue;
                // check
                if (rapid) {
                    double bh = t.body_h(rr);
                    if (bh < kInf) {
                        double over = s - (z + bh);
                        if (over > o.tol) {
                            if (over > dmax) { dmax = over; dpart = Part::Cutting; }
                            if (!r.hitline[idx]) r.hitline[idx] = m.line;
                            if (over > r.rapidmap[idx]) {
                                r.rapidmap[idx] = (float)over;
                                if (over >= r.hitmap[idx]) r.hitkind[idx] = (m.fw || t.probe) ? HK_Probe : HK_Rapid;
                            }
                        }
                    }
                } else {
                    Part p;
                    double nh = t.noncut_h(rr, &p);
                    if (nh < kInf) {
                        double over = s - (z + nh);
                        if (over > o.tol) {
                            if (over > dmax) { dmax = over; dpart = p; }
                            if (!r.hitline[idx]) r.hitline[idx] = m.line;
                            if (over > r.hitmap[idx]) {
                                r.hitmap[idx] = (float)over;
                                if (over >= r.rapidmap[idx])
                                    r.hitkind[idx] = p == Part::Collar ? HK_Collar : p == Part::Holder ? HK_Holder : HK_Shank;
                            }
                        }
                    }
                }
                // remove under the cutting profile
                if (cuts && rr <= t.r_cut) {
                    float nz = (float)(z + t.cut_h(rr));
                    if (nz < s - 1e-6f) {
                        if (nz < s - (float)o.tol) removed_any = true;
                        r.stock[idx] = nz;
                        r.cut_tool[idx] = (short)m.tool;
                    }
                }
            }
            if (removed_any && !m.spindle) {
                ++r.spindle_off_cut_samples;
                if (r.spindle_off_cut_lines.empty() || r.spindle_off_cut_lines.back() != m.line)
                    r.spindle_off_cut_lines.push_back(m.line);
            }
            if (dmax > 0) {
                if (rapid) { ++r.rapid_samples; r.max_rapid_depth = std::max(r.max_rapid_depth, dmax); }
                else { ++r.collision_samples; r.max_depth = std::max(r.max_depth, dmax); }
                const long long key = (long long)m.line * 4096 + (m.routine + 1);
                auto it = worst.find(key);
                if (it == worst.end() || dmax > it->second.depth)
                    worst[key] = SimHit{m.line, x, y, z, dmax, dpart, rapid, m.fw, m.routine, m.toolpath, m.tool};
            }
        }
    }
    if (o.on_toolpath_end && !cancel_requested()) o.on_toolpath_end(cur_tp, r);
    r.hits.reserve(worst.size());
    for (auto& kv : worst) r.hits.push_back(kv.second);
    std::sort(r.hits.begin(), r.hits.end(), [](const SimHit& a, const SimHit& b) { return a.depth > b.depth; });
    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return r;
}

StockGrid stock_grid(const SimResult& r) {
    StockGrid g;
    g.nx = r.nx; g.ny = r.ny; g.x0 = r.x0; g.y0 = r.y0; g.res = r.res;
    g.z = r.stock;
    return g;
}

StockGrid fresh_stock(double L, double W, double res, double margin) {
    StockGrid g;
    margin = std::ceil(margin / res) * res;
    g.res = res;
    g.x0 = -margin;
    g.y0 = -margin;
    g.nx = (int)std::ceil((L + 2 * margin) / res);
    g.ny = (int)std::ceil((W + 2 * margin) / res);
    g.z.assign((size_t)g.nx * g.ny, -1e9f);
    for (int j = 0; j < g.ny; ++j) {
        const double y = g.y0 + (j + 0.5) * res;
        if (y < 0 || y > W) continue;
        for (int i = 0; i < g.nx; ++i) {
            const double x = g.x0 + (i + 0.5) * res;
            if (x >= 0 && x <= L) g.z[(size_t)j * g.nx + i] = 0.f;
        }
    }
    return g;
}

StockGrid max_filter(const StockGrid& g, double r) {
    StockGrid out = g;
    if (!g.ok()) return out;
    const int h = std::max(0, (int)std::ceil(r / g.res - 1e-9));
    if (h == 0) return out;
    const int nx = g.nx, ny = g.ny;
    std::vector<float> tmp(g.z.size());
    // running max with a monotone deque per row / column: O(n) whatever the radius
    std::vector<int> dq(std::max(nx, ny) + 1);
    auto pass = [&](const float* src, float* dst, int n, size_t stride) {
        int head = 0, tail = 0;
        int next = 0;
        for (int i = 0; i < n; ++i) {
            const int hi = std::min(n - 1, i + h);
            for (; next <= hi; ++next) {
                const float v = src[(size_t)next * stride];
                while (tail > head && src[(size_t)dq[tail - 1] * stride] <= v) --tail;
                dq[tail++] = next;
            }
            while (dq[head] < i - h) ++head;
            dst[(size_t)i * stride] = src[(size_t)dq[head] * stride];
        }
    };
    for (int j = 0; j < ny; ++j) pass(&g.z[(size_t)j * nx], &tmp[(size_t)j * nx], nx, 1);
    for (int i = 0; i < nx; ++i) pass(&tmp[i], &out.z[i], ny, (size_t)nx);
    return out;
}

}  // namespace z1
