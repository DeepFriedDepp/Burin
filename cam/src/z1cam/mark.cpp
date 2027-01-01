#include "z1cam/mark.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <sstream>

namespace z1 {

float JobMark::at(float u, float v) const {
    if (empty()) return 0;
    const float x = std::clamp(u, 0.0f, 1.0f) * (nx - 1), y = std::clamp(v, 0.0f, 1.0f) * (ny - 1);
    const int i = std::min((int)x, nx - 2), j = std::min((int)y, ny - 2);
    const float fx = x - i, fy = y - j;
    auto Z = [&](int a, int b) { return z[(size_t)b * nx + a] / 255.0f; };
    return (Z(i, j) * (1 - fx) + Z(i + 1, j) * fx) * (1 - fy) + (Z(i, j + 1) * (1 - fx) + Z(i + 1, j + 1) * fx) * fy;
}

JobMark make_mark(const Mesh& m) {
    JobMark r;
    const double sx = m.bmax.x - m.bmin.x, sy = m.bmax.y - m.bmin.y, sz = m.bmax.z - m.bmin.z;
    if (m.f.empty() || !(sx > 1e-6) || !(sy > 1e-6) || !(sz > 1e-6)) return r;
    const double big = std::max(sx, sy);
    const int nx = std::max(8, (int)std::lround(kMarkSamples * sx / big)), ny = std::max(8, (int)std::lround(kMarkSamples * sy / big));
    const float none = -std::numeric_limits<float>::infinity();
    std::vector<float> h((size_t)nx * ny, none);
    const double dx = sx / nx, dy = sy / ny;  // samples at the cell centres: never exactly on the model's outer walls
    for (auto& f : m.f) {
        const V3 &a = m.v[f[0]], &b = m.v[f[1]], &c = m.v[f[2]];
        const double det = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
        if (std::fabs(det) < 1e-12) continue;  // a wall seen from above
        const int i0 = std::max(0, (int)std::ceil((std::min({a.x, b.x, c.x}) - m.bmin.x) / dx - 0.5)),
                  i1 = std::min(nx - 1, (int)std::floor((std::max({a.x, b.x, c.x}) - m.bmin.x) / dx - 0.5)),
                  j0 = std::max(0, (int)std::ceil((std::min({a.y, b.y, c.y}) - m.bmin.y) / dy - 0.5)),
                  j1 = std::min(ny - 1, (int)std::floor((std::max({a.y, b.y, c.y}) - m.bmin.y) / dy - 0.5));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                const double x = m.bmin.x + (i + 0.5) * dx, y = m.bmin.y + (j + 0.5) * dy;
                const double u = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / det, v = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / det;
                if (u < -1e-9 || v < -1e-9 || u + v > 1 + 1e-9) continue;
                float& q = h[(size_t)j * nx + i];
                q = std::max(q, (float)(u * a.z + v * b.z + (1 - u - v) * c.z));
            }
    }
    // holes in the view from above are the floor; then a light blur, so the terraces are shapes and not noise
    for (float& q : h)
        if (q == none) q = (float)m.bmin.z;
    for (int pass = 0; pass < 2; ++pass) {
        std::vector<float> g(h.size());
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                float s = 0;
                int n = 0;
                for (int b = std::max(0, j - 1); b <= std::min(ny - 1, j + 1); ++b)
                    for (int a = std::max(0, i - 1); a <= std::min(nx - 1, i + 1); ++a) { s += h[(size_t)b * nx + a]; ++n; }
                g[(size_t)j * nx + i] = s / n;
            }
        h.swap(g);
    }
    std::vector<float> t = h;
    std::sort(t.begin(), t.end());
    const float lo = t[t.size() / 50], hi = t[t.size() - 1 - t.size() / 50];  // one stray spike does not flatten the rest
    if (!(hi - lo > 1e-4f)) return r;
    r.nx = nx;
    r.ny = ny;
    r.w = (float)(sx / big);
    r.h = (float)(sy / big);
    r.z.resize(h.size());
    for (size_t k = 0; k < h.size(); ++k) r.z[k] = (uint8_t)std::lround(std::clamp((h[k] - lo) / (hi - lo), 0.0f, 1.0f) * 255);
    return r;
}

std::vector<MarkLine> mark_lines(const JobMark& m, int levels) {
    std::vector<MarkLine> out;
    if (m.empty()) return out;
    for (int lv = 1; lv < levels; ++lv) {
        const float t = 255.0f * lv / levels + 0.37f;  // never exactly on a sample
        std::multimap<std::pair<long, long>, std::pair<std::array<float, 2>, std::array<float, 2>>> seg;  // by either end
        auto key = [](const std::array<float, 2>& p) { return std::make_pair(std::lround(p[0] * 1e5f), std::lround(p[1] * 1e5f)); };
        std::vector<std::pair<std::array<float, 2>, std::array<float, 2>>> all;
        auto Z = [&](int i, int j) { return (float)m.z[(size_t)j * m.nx + i]; };
        for (int j = 0; j + 1 < m.ny; ++j)
            for (int i = 0; i + 1 < m.nx; ++i) {
                const float c[4] = {Z(i, j), Z(i + 1, j), Z(i + 1, j + 1), Z(i, j + 1)};
                const int px[4] = {i, i + 1, i + 1, i}, py[4] = {j, j, j + 1, j + 1};
                std::vector<std::array<float, 2>> e;
                for (int k = 0; k < 4; ++k) {
                    const int n = (k + 1) % 4;
                    if ((c[k] > t) == (c[n] > t)) continue;
                    // from the lower-numbered grid node, so the neighbour cell computes the same point
                    const bool sw = px[k] + py[k] > px[n] + py[n];
                    const int a = sw ? n : k, b = sw ? k : n;
                    const float f = (t - c[a]) / (c[b] - c[a]);
                    e.push_back({(px[a] + f * (px[b] - px[a])) / (m.nx - 1), (py[a] + f * (py[b] - py[a])) / (m.ny - 1)});
                }
                for (size_t k = 0; k + 1 < e.size(); k += 2) all.push_back({e[k], e[k + 1]});
            }
        std::map<std::pair<long, long>, std::vector<int>> at;
        for (int k = 0; k < (int)all.size(); ++k) { at[key(all[k].first)].push_back(k); at[key(all[k].second)].push_back(k); }
        std::vector<char> used(all.size(), 0);
        for (int s0 = 0; s0 < (int)all.size(); ++s0) {
            if (used[s0]) continue;
            used[s0] = 1;
            std::vector<std::array<float, 2>> fwd{all[s0].first, all[s0].second}, back;
            for (int dir = 0; dir < 2; ++dir) {
                std::array<float, 2> end = dir ? all[s0].first : all[s0].second;
                for (;;) {
                    int next = -1;
                    for (int k : at[key(end)])
                        if (!used[k]) { next = k; break; }
                    if (next < 0) break;
                    used[next] = 1;
                    end = key(all[next].first) == key(end) ? all[next].second : all[next].first;
                    (dir ? back : fwd).push_back(end);
                }
            }
            std::reverse(back.begin(), back.end());
            back.insert(back.end(), fwd.begin(), fwd.end());
            double len = 0;
            for (size_t k = 1; k < back.size(); ++k) len += std::hypot((back[k][0] - back[k - 1][0]) * m.w, (back[k][1] - back[k - 1][1]) * m.h);
            if (len < 0.10) continue;  // specks
            MarkLine L;
            L.level = lv;
            // every second point is enough at this size (both ends stay)
            for (size_t k = 0; k < back.size(); ++k)
                if (k % 2 == 0 || k + 1 == back.size()) L.p.push_back(back[k]);
            out.push_back(std::move(L));
        }
    }
    return out;
}

std::vector<uint8_t> mark_image(const JobMark& m, int W, int H, const MarkInk& ink) {
    std::vector<uint8_t> px((size_t)std::max(0, W) * std::max(0, H) * 4, 0);
    if (m.empty() || W < 4 || H < 4) return px;
    // seen a little from the front: every terrace stands `rise` higher than the one below and shows its front wall under its edge
    const float rise = 0.020f, S = 3;
    const float total = rise * (kMarkLevels - 1), base = 0.05f;  // the board's own thickness
    const float k = std::min(W / m.w, H / (m.h + total + base));   // pixels per unit
    const float x0 = (W - m.w * k) / 2, y0 = (H - (m.h + total + base) * k) / 2;
    auto level = [&](float u, float v) { return u < 0 || u > 1 || v < 0 || v > 1 ? -1 : std::min(kMarkLevels - 1, (int)(m.at(u, v) * kMarkLevels)); };
    auto mix = [](const std::array<uint8_t, 3>& a, const std::array<uint8_t, 3>& b, float t, float g, float* c) {
        for (int i = 0; i < 3; ++i) c[i] = std::clamp((a[i] + (b[i] - a[i]) * t) * g, 0.0f, 255.0f);
    };
    for (int py = 0; py < H; ++py)
        for (int qx = 0; qx < W; ++qx) {
            float acc[4] = {0, 0, 0, 0};
            for (int s = 0; s < (int)(S * S); ++s) {
                const float X = (qx + ((s % 3) + 0.5f) / S - x0) / k, Y = (py + ((s / 3) + 0.5f) / S - y0) / k;  // Y down from the top of the picture
                const float u = X / m.w;
                if (u < 0 || u > 1) continue;
                float c[3];
                bool hit = false;
                for (int lv = kMarkLevels - 1; lv >= 0 && !hit; --lv) {  // the highest terrace that covers this point wins
                    const float v = 1 - (Y - (total - lv * rise)) / m.h;  // its top face, shifted up by its height
                    if (level(u, v) >= lv && v >= 0 && v <= 1) {
                        // a lit rim where the terrace falls away to the upper left, else flat
                        const bool rim = level(u - 0.010f, v + 0.010f) < lv;
                        mix(ink.low, ink.high, lv / (float)(kMarkLevels - 1), rim ? 1.10f : 1.0f, c);
                        hit = true;
                    } else {  // its wall: the face is just above this point
                        const float depth = lv ? rise : base;
                        for (float d = depth * 0.25f; d <= depth && !hit; d += depth * 0.25f)
                            if (const float w = v + d / m.h; w >= 0 && w <= 1 && level(u, w) >= lv) {
                                mix(ink.wall, ink.low, lv ? 0.15f + 0.35f * lv / kMarkLevels : 0.0f, 1.0f, c);
                                hit = true;
                            }
                    }
                }
                if (!hit) continue;
                for (int i = 0; i < 3; ++i) acc[i] += c[i];
                acc[3] += 1;
            }
            uint8_t* o = &px[((size_t)py * W + qx) * 4];
            if (acc[3] > 0) {
                for (int i = 0; i < 3; ++i) o[i] = (uint8_t)std::lround(acc[i] / acc[3]);
                o[3] = (uint8_t)std::lround(255 * acc[3] / (S * S));
            }
        }
    return px;
}

std::string mark_svg(const JobMark& m, double size) {
    if (m.empty()) return {};
    char b[160];
    const double k = size - 2;
    std::snprintf(b, sizeof b, "<svg class=\"mark\" width=\"%.0f\" height=\"%.0f\" viewBox=\"0 0 %.1f %.1f\" ", m.w * k + 2,
                  m.h * k + 2, m.w * k + 2, m.h * k + 2);
    std::string s = b;
    s += "role=\"img\" aria-label=\"Job mark: contour map of this relief\" fill=\"none\" stroke=\"currentColor\" stroke-linejoin=\"round\">";
    std::snprintf(b, sizeof b, "<rect x=\"1\" y=\"1\" width=\"%.1f\" height=\"%.1f\" rx=\"2\" stroke-width=\"1.6\"/>", m.w * k, m.h * k);
    s += b;
    for (auto& l : mark_lines(m)) {
        s += "<path stroke-width=\"1\" d=\"";
        for (size_t i = 0; i < l.p.size(); ++i) {
            std::snprintf(b, sizeof b, "%s%.1f %.1f", i ? "L" : "M", 1 + l.p[i][0] * m.w * k, 1 + (1 - l.p[i][1]) * m.h * k);
            s += b;
        }
        s += "\"/>";
    }
    return s + "</svg>";
}

std::string mark_save(const JobMark& m) {
    if (m.empty()) return {};
    char b[80];
    std::snprintf(b, sizeof b, "z1mark1 %d %d %.5f %.5f ", m.nx, m.ny, m.w, m.h);
    std::string s = b;
    static const char* hex = "0123456789abcdef";
    for (uint8_t v : m.z) { s += hex[v >> 4]; s += hex[v & 15]; }
    return s;
}

JobMark mark_load(const std::string& text) {
    JobMark m;
    std::istringstream in(text);
    std::string tag, hex;
    if (!(in >> tag >> m.nx >> m.ny >> m.w >> m.h >> hex) || tag != "z1mark1" || m.nx < 2 || m.ny < 2 || m.nx > 4 * kMarkSamples || m.ny > 4 * kMarkSamples ||
        hex.size() != (size_t)m.nx * m.ny * 2 || !(m.w > 0 && m.w <= 1) || !(m.h > 0 && m.h <= 1))
        return {};
    auto d = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; };
    for (size_t i = 0; i < hex.size(); i += 2) {
        const int a = d(hex[i]), b = d(hex[i + 1]);
        if (a < 0 || b < 0) return {};
        m.z.push_back((uint8_t)(a * 16 + b));
    }
    return m;
}

}  // namespace z1
