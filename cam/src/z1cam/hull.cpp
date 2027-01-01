#include "z1cam/hull.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace z1 {

namespace {
inline V3 cross3(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double dot3(const V3& u, const V3& v) { return u.x * v.x + u.y * v.y + u.z * v.z; }
inline double len3(const V3& a) { return std::sqrt(dot3(a, a)); }

struct Face {
    int v[3];
    V3 n;
    double d = 0;
    std::vector<int> out;  // points outside this face
    bool alive = true;
};
inline uint64_t ekey(int u, int v) { return ((uint64_t)(uint32_t)u << 32) | (uint32_t)v; }
}  // namespace

Hull convex_hull(const std::vector<V3>& P, double eps) {
    Hull H;
    const int n = (int)P.size();
    if (n < 4) return H;
    V3 lo = P[0], hi = P[0];
    for (auto& p : P) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    const double diag = len3(hi - lo);
    if (diag <= 0) return H;
    if (eps <= 0) eps = 1e-9 * diag;

    // initial simplex: the most distant pair among the axis extremes, then the farthest from that line and plane
    int ext[6] = {0, 0, 0, 0, 0, 0};
    for (int i = 0; i < n; ++i) {
        if (P[i].x < P[ext[0]].x) ext[0] = i;
        if (P[i].x > P[ext[1]].x) ext[1] = i;
        if (P[i].y < P[ext[2]].y) ext[2] = i;
        if (P[i].y > P[ext[3]].y) ext[3] = i;
        if (P[i].z < P[ext[4]].z) ext[4] = i;
        if (P[i].z > P[ext[5]].z) ext[5] = i;
    }
    int i0 = ext[0], i1 = ext[1];
    double best = -1;
    for (int a = 0; a < 6; ++a)
        for (int b = a + 1; b < 6; ++b) {
            const double dd = len3(P[ext[a]] - P[ext[b]]);
            if (dd > best) { best = dd; i0 = ext[a]; i1 = ext[b]; }
        }
    if (best <= eps) return H;
    const V3 dir = (P[i1] - P[i0]) * (1 / best);
    int i2 = -1;
    best = eps;
    for (int i = 0; i < n; ++i) {
        const double dd = len3(cross3(P[i] - P[i0], dir));
        if (dd > best) { best = dd; i2 = i; }
    }
    if (i2 < 0) return H;
    V3 pn = cross3(P[i1] - P[i0], P[i2] - P[i0]);
    pn = pn * (1 / len3(pn));
    int i3 = -1;
    best = eps;
    for (int i = 0; i < n; ++i) {
        const double dd = std::fabs(dot3(P[i] - P[i0], pn));
        if (dd > best) { best = dd; i3 = i; }
    }
    if (i3 < 0) return H;

    std::vector<Face> F;
    std::unordered_map<uint64_t, int> edge;  // directed edge (in face winding) -> face
    auto make = [&](int a, int b, int c) {
        Face f;
        f.v[0] = a; f.v[1] = b; f.v[2] = c;
        V3 nn = cross3(P[b] - P[a], P[c] - P[a]);
        const double l = len3(nn);
        f.n = l > 0 ? nn * (1 / l) : V3{0, 0, 0};
        f.d = dot3(f.n, P[a]);
        const int id = (int)F.size();
        F.push_back(std::move(f));
        edge[ekey(a, b)] = id;
        edge[ekey(b, c)] = id;
        edge[ekey(c, a)] = id;
        return id;
    };
    {
        const int s[4] = {i0, i1, i2, i3};
        const int tri[4][4] = {{0, 1, 2, 3}, {0, 1, 3, 2}, {0, 2, 3, 1}, {1, 2, 3, 0}};
        for (auto& t : tri) {
            int a = s[t[0]], b = s[t[1]], c = s[t[2]];
            const V3 nn = cross3(P[b] - P[a], P[c] - P[a]);
            if (dot3(nn, P[s[t[3]]] - P[a]) > 0) std::swap(b, c);  // the opposite vertex must lie behind
            make(a, b, c);
        }
    }
    auto dist = [&](const Face& f, int i) { return dot3(f.n, P[i]) - f.d; };
    for (int i = 0; i < n; ++i) {
        if (i == i0 || i == i1 || i == i2 || i == i3) continue;
        int bf = -1;
        double bd = eps;
        for (int k = 0; k < 4; ++k) {
            const double dd = dist(F[k], i);
            if (dd > bd) { bd = dd; bf = k; }
        }
        if (bf >= 0) F[bf].out.push_back(i);
    }

    std::vector<int> work;
    for (int k = 0; k < 4; ++k) if (!F[k].out.empty()) work.push_back(k);
    std::vector<int> visible, stack, orphans, created;
    std::vector<std::pair<int, int>> horizon;
    std::vector<char> vis_mark;
    int guard = 0;
    while (!work.empty()) {
        const int fi = work.back();
        work.pop_back();
        if (!F[fi].alive || F[fi].out.empty()) continue;
        if (++guard > 4 * n + 100) break;  // numerical safety net
        // farthest outside point
        int p = F[fi].out[0];
        double pd = -1;
        for (int i : F[fi].out) {
            const double dd = dist(F[fi], i);
            if (dd > pd) { pd = dd; p = i; }
        }
        // visible faces (connected region round fi)
        visible.clear();
        stack.assign(1, fi);
        vis_mark.assign(F.size(), 0);
        vis_mark[fi] = 1;
        while (!stack.empty()) {
            const int f = stack.back();
            stack.pop_back();
            visible.push_back(f);
            for (int e = 0; e < 3; ++e) {
                const int u = F[f].v[e], w = F[f].v[(e + 1) % 3];
                auto it = edge.find(ekey(w, u));
                if (it == edge.end()) continue;
                const int g = it->second;
                if (vis_mark[g] || !F[g].alive) continue;
                if (dist(F[g], p) > eps) { vis_mark[g] = 1; stack.push_back(g); }
                else vis_mark[g] = 2;  // seen, not visible
            }
        }
        // horizon: edges of visible faces whose neighbour is not visible
        horizon.clear();
        for (int f : visible)
            for (int e = 0; e < 3; ++e) {
                const int u = F[f].v[e], w = F[f].v[(e + 1) % 3];
                auto it = edge.find(ekey(w, u));
                const bool nb_visible = it != edge.end() && it->second < (int)vis_mark.size() && vis_mark[it->second] == 1;
                if (!nb_visible) horizon.push_back({u, w});
            }
        orphans.clear();
        for (int f : visible) {
            for (int i : F[f].out) if (i != p) orphans.push_back(i);
            F[f].out.clear();
            F[f].alive = false;
            for (int e = 0; e < 3; ++e) {
                auto it = edge.find(ekey(F[f].v[e], F[f].v[(e + 1) % 3]));
                if (it != edge.end() && it->second == f) edge.erase(it);
            }
        }
        created.clear();
        for (auto& h : horizon) created.push_back(make(h.first, h.second, p));
        for (int i : orphans) {
            int bf = -1;
            double bd = eps;
            for (int f : created) {
                const double dd = dist(F[f], i);
                if (dd > bd) { bd = dd; bf = f; }
            }
            if (bf >= 0) F[bf].out.push_back(i);
        }
        for (int f : created) if (!F[f].out.empty()) work.push_back(f);
    }

    std::unordered_map<int, int> remap;
    for (auto& f : F) {
        if (!f.alive) continue;
        std::array<int, 3> t;
        for (int e = 0; e < 3; ++e) {
            auto it = remap.find(f.v[e]);
            if (it == remap.end()) {
                it = remap.emplace(f.v[e], (int)H.pts.size()).first;
                H.pts.push_back(P[f.v[e]]);
            }
            t[e] = it->second;
        }
        H.tris.push_back(t);
    }
    H.ok = H.tris.size() >= 4;
    return H;
}

}  // namespace z1
