#include "z1cam/stockplayer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace z1 {

namespace {
constexpr float kAir = -1e9f;
}

StockPlayer::StockPlayer(const GCodeFile& g, const std::vector<Tool>& tools, double L, double W, double H, double max_cells,
                         double rapid_mm_min)
    : m_tools(tools), m_H(H) {
    // complete moves only (both ends known)
    for (size_t k = 0; k < g.moves.size(); ++k) {
        const Move& m = g.moves[k];
        if (!std::isnan(m.a.x) && !std::isnan(m.a.y) && !std::isnan(m.a.z) && !std::isnan(m.b.x) && !std::isnan(m.b.y) && !std::isnan(m.b.z)) {
            m_moves.push_back(m);
            m_orig.push_back(k);
        }
    }
    double t = 0;
    for (auto& m : m_moves) {
        double len = std::sqrt((m.b.x - m.a.x) * (m.b.x - m.a.x) + (m.b.y - m.a.y) * (m.b.y - m.a.y) + (m.b.z - m.a.z) * (m.b.z - m.a.z));
        if (m.motion == 0 || !(m.feed > 0)) t += rapid_mm_min > 0 ? len / rapid_mm_min * 60.0 : rapid_seconds(m.a, m.b);
        else t += feed_seconds(m.a, m.b, m.feed);  // Z at most 600 mm/min
        m_end.push_back(t);
    }
    const double res = std::max(0.1, std::sqrt(L * W / std::max(1.0, max_cells)));
    m_view.res = res;
    m_view.x0 = 0;
    m_view.y0 = 0;
    m_view.nx = std::max(2, (int)std::ceil(L / res));
    m_view.ny = std::max(2, (int)std::ceil(W / res));
    m_view.hitmap.assign((size_t)m_view.nx * m_view.ny, 0.0f);
    m_view.rapidmap.assign((size_t)m_view.nx * m_view.ny, 0.0f);
    m_view.cut_tool.assign((size_t)m_view.nx * m_view.ny, (short)-1);
    m_every = std::max<size_t>(500, m_moves.size() / 40);
    reset();
}

void StockPlayer::reset() {
    m_view.stock.assign((size_t)m_view.nx * m_view.ny, 0.0f);
    m_view.cut_tool.assign((size_t)m_view.nx * m_view.ny, (short)-1);
    m_done = 0;
    m_part = 0;
    m_cur = 0;
    m_t = 0;
    m_tip = m_moves.empty() ? V3{0, 0, 15} : m_moves[0].a;
    ++m_version;
}

// remove material under the cutting part along the move, between fractions f0 and f1
void StockPlayer::stamp(const Move& m, double f0, double f1) {
    const Tool* t = nullptr;
    for (auto& x : m_tools)
        if (x.number == m.tool) { t = &x; break; }
    if (!t || f1 <= f0 || m.fw || t->probe) return;  // routine motion and the probe never cut
    const double za = m.a.z + (m.b.z - m.a.z) * f0, zb = m.a.z + (m.b.z - m.a.z) * f1;
    if (std::min(za, zb) >= 0) return;  // above the stock top
    const double res = m_view.res, R = t->r_cut;
    const double len = std::sqrt((m.b.x - m.a.x) * (m.b.x - m.a.x) + (m.b.y - m.a.y) * (m.b.y - m.a.y) + (m.b.z - m.a.z) * (m.b.z - m.a.z));
    const int n = std::max(1, (int)std::ceil(len * (f1 - f0) / (res * 0.5)));
    const int nx = m_view.nx, ny = m_view.ny;
    for (int k = 0; k <= n; ++k) {
        const double u = f0 + (f1 - f0) * k / n;
        const double x = m.a.x + (m.b.x - m.a.x) * u, y = m.a.y + (m.b.y - m.a.y) * u, z = m.a.z + (m.b.z - m.a.z) * u;
        if (z >= 0) continue;
        const int i0 = std::max(0, (int)std::floor((x - R) / res)), i1 = std::min(nx - 1, (int)std::floor((x + R) / res));
        const int j0 = std::max(0, (int)std::floor((y - R) / res)), j1 = std::min(ny - 1, (int)std::floor((y + R) / res));
        for (int j = j0; j <= j1; ++j) {
            const double cy = (j + 0.5) * res - y;
            for (int i = i0; i <= i1; ++i) {
                const double cx = (i + 0.5) * res - x;
                const double r = std::sqrt(cx * cx + cy * cy);
                if (r > R) continue;
                double zc = z + t->cut_h(r);
                float& h = m_view.stock[(size_t)j * nx + i];
                if (h == kAir) continue;
                if (zc <= -m_H + 1e-6) { h = kAir; m_view.cut_tool[(size_t)j * nx + i] = (short)m.tool; }  // cut through the stock
                else if (zc < h) { h = (float)zc; m_view.cut_tool[(size_t)j * nx + i] = (short)m.tool; }
            }
        }
    }
}

bool StockPlayer::seek_time(double t, double budget_ms) {
    if (m_moves.empty()) return true;
    t = std::clamp(t, 0.0, total_time());
    const auto T0 = std::chrono::steady_clock::now();
    auto over = [&]() {
        return budget_ms > 0 && std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count() > budget_ms;
    };
    // target: move index and fraction
    size_t idx = std::lower_bound(m_end.begin(), m_end.end(), t) - m_end.begin();
    if (idx >= m_moves.size()) idx = m_moves.size() - 1;
    const double ts = time_of_move(idx), te = m_end[idx];
    const double frac = te > ts ? std::clamp((t - ts) / (te - ts), 0.0, 1.0) : 1.0;
    // going back: restore the latest checkpoint at or before the target
    if (idx < m_done || (idx == m_done && frac < m_part)) {
        size_t best = 0;
        const Checkpoint* snap = nullptr;
        for (auto& c : m_checkpoints)
            if (c.move <= idx && c.move >= best) { best = c.move; snap = &c; }
        reset();
        if (snap) { m_view.stock = snap->stock; m_view.cut_tool = snap->cut_tool; m_done = best; }
        ++m_version;
    }
    bool changed = false;
    while (m_done < idx) {
        stamp(m_moves[m_done], m_part, 1.0);
        ++m_done;
        m_part = 0;
        changed = true;
        if (m_done % m_every == 0) {
            bool have = false;
            for (auto& c : m_checkpoints) have |= c.move == m_done;
            if (!have) m_checkpoints.push_back({m_done, m_view.stock, m_view.cut_tool});
        }
        if (over()) break;
    }
    if (m_done == idx && frac > m_part) {
        stamp(m_moves[idx], m_part, frac);
        m_part = frac;
        changed = true;
    }
    const bool reached = m_done == idx;
    const Move& cm = m_moves[m_done < m_moves.size() ? m_done : m_moves.size() - 1];
    const double f = reached ? frac : 1.0;
    m_cur = std::min(m_done, m_moves.size() - 1);
    m_tip = {cm.a.x + (cm.b.x - cm.a.x) * f, cm.a.y + (cm.b.y - cm.a.y) * f, cm.a.z + (cm.b.z - cm.a.z) * f};
    m_t = reached ? t : time_of_move(m_done);
    if (changed) ++m_version;
    return reached;
}

}  // namespace z1
