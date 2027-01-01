#include "z1cam/scene.hpp"

#include <algorithm>
#include <atomic>
#include <thread>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <unordered_map>

#include "z1cam/cutout.hpp"
#include "z1cam/hull.hpp"
#include "z1cam/mesh_index.hpp"

namespace z1 {

namespace {
void add_frame(Mesh& m, double L, double W, double x0, double y0, double x1, double y1) {
    auto quad = [&](double ax, double ay, double bx, double by) {
        if (bx - ax <= 1e-9 || by - ay <= 1e-9) return;
        int b = (int)m.v.size();
        m.v.push_back({ax, ay, 0}); m.v.push_back({bx, ay, 0}); m.v.push_back({bx, by, 0}); m.v.push_back({ax, by, 0});
        m.f.push_back({b, b + 1, b + 2});
        m.f.push_back({b, b + 2, b + 3});
    };
    // exactly the stock rectangle: beyond it there is air, which may be cut freely
    x0 = std::clamp(x0, 0.0, L); x1 = std::clamp(x1, 0.0, L);
    y0 = std::clamp(y0, 0.0, W); y1 = std::clamp(y1, 0.0, W);
    quad(0, 0, L, y0);
    quad(0, y1, L, W);
    quad(0, y0, x0, y1);
    quad(x1, y0, L, y1);
    m.compute_bounds();
}
// Stock top inside the model's bounding rectangle but outside its silhouette (rotated models,
// gaps between parts): cells of `res` whose centre the model does not cover, merged into runs per
// row. The boundary is a staircase within res/sqrt(2) of the true outline.
int add_silhouette_frame(Mesh& target, const Mesh& model, double L, double W, double x0, double y0, double x1, double y1, double res) {
    x0 = std::max(x0, 0.0); y0 = std::max(y0, 0.0);
    x1 = std::min(x1, L); y1 = std::min(y1, W);
    if (x1 <= x0 || y1 <= y0) return 0;
    MeshIndex idx(model, 1.0);
    const int nx = (int)std::ceil((x1 - x0) / res), ny = (int)std::ceil((y1 - y0) / res);
    std::vector<std::vector<std::pair<int, int>>> runs(ny);
    std::atomic<int> next{0};
    std::vector<std::thread> th;
    const int nth = (int)std::max(1u, std::thread::hardware_concurrency());
    for (int t = 0; t < nth; ++t)
        th.emplace_back([&]() {
            auto c = idx.make_ctx();
            for (int j; (j = next.fetch_add(1)) < ny;) {
                const double y = y0 + (j + 0.5) * res;
                int start = -1;
                for (int i = 0; i <= nx; ++i) {
                    const bool open = i < nx && !idx.covered(x0 + (i + 0.5) * res, y, c);
                    if (open && start < 0) start = i;
                    if (!open && start >= 0) { runs[j].push_back({start, i}); start = -1; }
                }
            }
        });
    for (auto& t : th) t.join();
    int quads = 0;
    for (int j = 0; j < ny; ++j)
        for (auto& r : runs[j]) {
            const double ax = x0 + r.first * res, bx = std::min(x1, x0 + r.second * res);
            const double ay = y0 + j * res, by = std::min(y1, y0 + (j + 1) * res);
            int b = (int)target.v.size();
            target.v.push_back({ax, ay, 0}); target.v.push_back({bx, ay, 0}); target.v.push_back({bx, by, 0}); target.v.push_back({ax, by, 0});
            target.f.push_back({b, b + 1, b + 2});
            target.f.push_back({b, b + 2, b + 3});
            ++quads;
        }
    target.compute_bounds();
    return quads;
}
}  // namespace (anon)

bool ModelTransform::oriented() const {
    static const double I[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    for (int k = 0; k < 9; ++k)
        if (std::fabs(orient[k] - I[k]) > 1e-12) return true;
    return false;
}

std::string ModelTransform::key() const {
    char b[200];
    std::snprintf(b, sizeof b, "%.12g,%.12g,%.12g,%d,%.12g,%.12g", rotate, scale, scale_z, (int)mirror, ox, oy);
    std::string k = b;
    if (unit != 1) { std::snprintf(b, sizeof b, ",u%.12g", unit); k += b; }
    if (stretch_y != 1) { std::snprintf(b, sizeof b, ",sy%.12g", stretch_y); k += b; }
    if (oriented()) {
        k += ",o";
        for (double v : orient) { std::snprintf(b, sizeof b, "%.12g;", v); k += b; }
    }
    return k;
}

void mat3_mul(const double A[9], const double B[9], double out[9]) {
    double r[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
    for (int k = 0; k < 9; ++k) out[k] = r[k];
}

void mat3_axis(int axis, double deg, double out[9]) {
    // exact for multiples of 90 degrees (no 1e-17 residue)
    double a = std::fmod(deg, 360.0);
    if (a < 0) a += 360;
    double c, s;
    if (a == 0) { c = 1; s = 0; }
    else if (a == 90) { c = 0; s = 1; }
    else if (a == 180) { c = -1; s = 0; }
    else if (a == 270) { c = 0; s = -1; }
    else { c = std::cos(a * M_PI / 180); s = std::sin(a * M_PI / 180); }
    const double X[9] = {1, 0, 0, 0, c, -s, 0, s, c};
    const double Y[9] = {c, 0, s, 0, 1, 0, -s, 0, c};
    const double Z[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
    const double* M = axis == 0 ? X : axis == 1 ? Y : Z;
    for (int k = 0; k < 9; ++k) out[k] = M[k];
}

void mat3_to_down(const V3& n0, double out[9]) {
    const double nl = std::sqrt(n0.x * n0.x + n0.y * n0.y + n0.z * n0.z);
    const V3 n = nl > 0 ? V3{n0.x / nl, n0.y / nl, n0.z / nl} : V3{0, 0, -1};
    const double c = -n.z;                     // n . (0,0,-1)
    const V3 a{-n.y, n.x, 0};                  // n x (0,0,-1)
    const double sn = std::sqrt(a.x * a.x + a.y * a.y);
    static const double I[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    if (sn < 1e-12) {
        if (c > 0) { for (int k = 0; k < 9; ++k) out[k] = I[k]; }
        else mat3_axis(0, 180, out);          // facing straight up: turn over about X
        return;
    }
    const double kx = a.x / sn, ky = a.y / sn, kz = 0;
    const double K[9] = {0, -kz, ky, kz, 0, -kx, -ky, kx, 0};
    double K2[9];
    mat3_mul(K, K, K2);
    for (int k = 0; k < 9; ++k) out[k] = I[k] + sn * K[k] + (1 - c) * K2[k];  // Rodrigues
}

std::vector<FlatFace> flat_faces(const Mesh& m, int max_faces) {
    std::vector<FlatFace> out;
    if (m.f.empty() || m.v.size() < 4) return out;
    const Hull h = convex_hull(m.v);
    if (!h.ok) return out;
    V3 lo = m.v[0], hi = m.v[0];
    for (auto& v : m.v) {
        lo = {std::min(lo.x, v.x), std::min(lo.y, v.y), std::min(lo.z, v.z)};
        hi = {std::max(hi.x, v.x), std::max(hi.y, v.y), std::max(hi.z, v.z)};
    }
    const double diag = std::sqrt((hi.x - lo.x) * (hi.x - lo.x) + (hi.y - lo.y) * (hi.y - lo.y) + (hi.z - lo.z) * (hi.z - lo.z));
    const double tol = std::max(0.02, 1e-4 * diag);
    const double cos_merge = std::cos(1.0 * M_PI / 180);
    // hull triangles grouped into planar faces (coplanar within 1 degree and `tol`)
    struct Tri { V3 n; double a, d; int k; };
    std::vector<Tri> tris;
    for (int k = 0; k < (int)h.tris.size(); ++k) {
        const V3 &A = h.pts[h.tris[k][0]], &B = h.pts[h.tris[k][1]], &C = h.pts[h.tris[k][2]];
        const V3 u = B - A, w = C - A;
        V3 n{u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x};
        const double l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        if (l < 1e-12) continue;
        n = n * (1 / l);
        tris.push_back({n, l / 2, n.x * A.x + n.y * A.y + n.z * A.z, k});
    }
    std::sort(tris.begin(), tris.end(), [](const Tri& a, const Tri& b) { return a.a > b.a; });
    struct Group { V3 n; double d, area; std::vector<int> verts; };
    std::vector<Group> groups;
    for (auto& t : tris) {
        Group* g = nullptr;
        for (auto& G : groups)
            if (G.n.x * t.n.x + G.n.y * t.n.y + G.n.z * t.n.z > cos_merge && std::fabs(G.d - t.d) < tol) { g = &G; break; }
        if (!g) { groups.push_back({t.n, t.d, 0, {}}); g = &groups.back(); }
        g->area += t.a;
        for (int e = 0; e < 3; ++e) g->verts.push_back(h.tris[t.k][e]);
    }
    std::sort(groups.begin(), groups.end(), [](const Group& a, const Group& b) { return a.area > b.area; });
    if (groups.size() > 40) groups.resize(40);
    // mesh triangle normals and areas once, for the contact area of each candidate
    std::vector<V3> fn(m.f.size());
    std::vector<double> fa(m.f.size());
    for (size_t i = 0; i < m.f.size(); ++i) {
        const V3& a = m.v[m.f[i][0]]; const V3& b = m.v[m.f[i][1]]; const V3& c = m.v[m.f[i][2]];
        const V3 u = b - a, w = c - a;
        V3 n{u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x};
        const double l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        fa[i] = l / 2;
        fn[i] = l > 1e-12 ? n * (1 / l) : V3{0, 0, 0};
    }
    const double cos_tol = std::cos(2.0 * M_PI / 180);
    for (auto& g : groups) {
        FlatFace f;
        f.n = g.n;
        // outline: 2D convex hull of the group's vertices in the face plane (monotone chain)
        const V3 ax = std::fabs(g.n.z) < 0.9 ? V3{0, 0, 1} : V3{1, 0, 0};
        V3 e1{ax.y * g.n.z - ax.z * g.n.y, ax.z * g.n.x - ax.x * g.n.z, ax.x * g.n.y - ax.y * g.n.x};
        e1 = e1 * (1 / std::sqrt(e1.x * e1.x + e1.y * e1.y + e1.z * e1.z));
        const V3 e2{g.n.y * e1.z - g.n.z * e1.y, g.n.z * e1.x - g.n.x * e1.z, g.n.x * e1.y - g.n.y * e1.x};
        std::sort(g.verts.begin(), g.verts.end());
        g.verts.erase(std::unique(g.verts.begin(), g.verts.end()), g.verts.end());
        std::vector<std::pair<std::pair<double, double>, int>> q;
        for (int vi : g.verts) {
            const V3& p = h.pts[vi];
            q.push_back({{p.x * e1.x + p.y * e1.y + p.z * e1.z, p.x * e2.x + p.y * e2.y + p.z * e2.z}, vi});
        }
        std::sort(q.begin(), q.end());
        auto cr = [&](int o, int a, int b) {
            return (q[a].first.first - q[o].first.first) * (q[b].first.second - q[o].first.second) -
                   (q[a].first.second - q[o].first.second) * (q[b].first.first - q[o].first.first);
        };
        std::vector<int> st;
        if (q.size() >= 3) {
            for (int pass = 0; pass < 2; ++pass) {
                const size_t base = st.size();
                for (int ii = 0; ii < (int)q.size(); ++ii) {
                    const int i = pass == 0 ? ii : (int)q.size() - 1 - ii;
                    while (st.size() >= base + 2 && cr(st[st.size() - 2], st.back(), i) <= 0) st.pop_back();
                    st.push_back(i);
                }
                st.pop_back();
            }
        }
        double area2 = 0;
        for (size_t i = 0; i < st.size(); ++i) {
            const auto& a = q[st[i]].first;
            const auto& b = q[st[(i + 1) % st.size()]].first;
            area2 += a.first * b.second - a.second * b.first;
        }
        for (int i : st) f.outline.push_back(h.pts[q[i].second]);
        f.area = std::max(g.area, std::fabs(area2) / 2);
        // mesh triangles lying in this supporting plane (the real contact)
        for (size_t i = 0; i < m.f.size(); ++i) {
            if (fa[i] <= 0 || fn[i].x * g.n.x + fn[i].y * g.n.y + fn[i].z * g.n.z < cos_tol) continue;
            bool on = true;
            for (int k = 0; k < 3 && on; ++k) {
                const V3& v = m.v[m.f[i][k]];
                on = v.x * g.n.x + v.y * g.n.y + v.z * g.n.z > g.d - tol;
            }
            if (on) f.contact += fa[i];
        }
        if (f.area > 0) out.push_back(std::move(f));
    }
    std::sort(out.begin(), out.end(), [](const FlatFace& a, const FlatFace& b) { return a.area > b.area; });
    if ((int)out.size() > max_faces) out.resize(max_faces);
    return out;
}

void apply_model_transform(Mesh& m, const ModelTransform& t) {
    if (t.unit != 1) {
        for (auto& v : m.v) v = v * t.unit;
        m.compute_bounds();
    }
    if (t.oriented()) {
        m.compute_bounds();
        const V3 c = (m.bmin + m.bmax) * 0.5;
        const double* R = t.orient;
        for (auto& v : m.v) {
            const V3 d = v - c;
            v = {c.x + R[0] * d.x + R[1] * d.y + R[2] * d.z, c.y + R[3] * d.x + R[4] * d.y + R[5] * d.z, c.z + R[6] * d.x + R[7] * d.y + R[8] * d.z};
        }
        m.compute_bounds();
    }
    if (t.rotate == 0 && t.scale == 1 && t.stretch_y == 1 && t.scale_z == 1 && !t.mirror) return;
    m.compute_bounds();
    const double cx = (m.bmin.x + m.bmax.x) / 2, cy = (m.bmin.y + m.bmax.y) / 2, top = m.bmax.z;
    const double a = t.rotate * M_PI / 180, c = std::cos(a), sn = std::sin(a);
    for (auto& v : m.v) {
        double x = v.x - cx, y = v.y - cy;
        if (t.mirror) x = -x;
        x *= t.scale; y *= t.scale * t.stretch_y;
        v = {cx + x * c - y * sn, cy + x * sn + y * c, top + (v.z - top) * t.scale_z};
    }
    if (t.mirror)  // keep the facets' winding (outward normals) after the reflection
        for (auto& f : m.f) std::swap(f[1], f[2]);
    m.compute_bounds();
}

Scene build_scene(const std::string& stl, double L, double W, double H, const std::string& placement, bool stock_top_frame,
                  const ModelTransform& t, const Mesh* preloaded, bool allow_tall) {
    Scene s;
    s.L = L; s.W = W; s.H = H;
    s.model = preloaded ? *preloaded : load_stl(stl);
    Mesh& m = s.model;
    apply_model_transform(m, t);
    if (t.unit != 1) {
        char b[120];
        std::snprintf(b, sizeof b, "model units converted: x%.4g (%s)", t.unit, t.unit == 10 ? "cm" : t.unit == 25.4 ? "inch" : "custom");
        s.notes.push_back(b);
    }
    if (t.oriented()) s.notes.push_back("model re-oriented (lay flat / turned about X or Y)");
    if (t.rotate != 0 || t.scale != 1 || t.stretch_y != 1 || t.scale_z != 1 || t.mirror) {
        char b[240];
        std::snprintf(b, sizeof b, "model transformed: rotated %.2f deg, scaled %.2f %% (Y %.2f %%, height %.2f %%)%s", t.rotate,
                      t.scale * 100, t.scale * t.stretch_y * 100, t.scale_z * 100, t.mirror ? ", mirrored" : "");
        s.notes.push_back(b);
    }
    double mw = m.bmax.x - m.bmin.x, mh = m.bmax.y - m.bmin.y, mz = m.bmax.z - m.bmin.z;
    if (placement == "makera") {
        s.dx = (L - mw) / 2; s.dy = (W - mh) / 2; s.dz = -(H + mz) / 2;
        s.notes.push_back("model placed like Makera Studio: centred in X/Y and Z on the stock");
    } else if (placement == "top") {
        s.dx = (L - mw) / 2; s.dy = (W - mh) / 2; s.dz = -mz;
        s.notes.push_back("model centred in X/Y, model top at the stock top");
    } else if (placement == "floor") {
        s.dx = (L - mw) / 2; s.dy = (W - mh) / 2; s.dz = -H;
        s.notes.push_back("model centred in X/Y, dropped to the stock floor (lowest point at the stock bottom)");
    }
    const bool centred = placement == "makera" || placement == "top" || placement == "floor";
    if (centred) {
        s.dx += t.ox; s.dy += t.oy;
        if (t.ox != 0 || t.oy != 0) s.notes.push_back("model moved off centre by the job's offset");
    }
    if (centred) {
        // placed above
    } else if (placement == "none") {
        s.dx = m.bmin.x; s.dy = m.bmin.y; s.dz = m.bmin.z;
        s.notes.push_back("model used in its own STL coordinates");
    } else {
        if (std::sscanf(placement.c_str(), "%lf,%lf,%lf", &s.dx, &s.dy, &s.dz) != 3)
            throw std::runtime_error("bad placement '" + placement + "'");
        s.notes.push_back("model placed at the given offset");
    }
    if (mz > H + 1e-9) {
        if (!allow_tall) throw std::runtime_error("model is taller than the stock");
        s.too_tall = true;
        s.notes.push_back("WARNING: model is taller than the stock (shown only; the CAM refuses this)");
    }
    m.translate({s.dx - m.bmin.x, s.dy - m.bmin.y, s.dz - m.bmin.z});
    if (m.bmax.z > 1e-6) s.notes.push_back("WARNING: model sticks out above the stock top");
    if (m.bmin.z < -H - 1e-6) s.notes.push_back("WARNING: model reaches below the stock bottom");
    s.fx0 = m.bmin.x; s.fy0 = m.bmin.y; s.fx1 = m.bmax.x; s.fy1 = m.bmax.y;
    {
        MeshIndex probe(m, 1.0);
        auto c = probe.make_ctx();
        long long tot = 0, cov = 0;
        for (double y = s.fy0 + 0.25; y < s.fy1; y += 0.5)
            for (double x = s.fx0 + 0.25; x < s.fx1; x += 0.5) { ++tot; cov += probe.covered(x, y, c) ? 1 : 0; }
        s.silhouette_coverage = tot ? (double)cov / tot : 0;
        char b[160];
        std::snprintf(b, sizeof b, "model silhouette covers %.2f%% of its bounding rectangle", s.silhouette_coverage * 100);
        s.notes.push_back(b);
    }
    s.target = m;
    s.frame = stock_top_frame;
    if (stock_top_frame) {
        add_frame(s.target, L, W, s.fx0, s.fy0, s.fx1, s.fy1);
        s.notes.push_back("outside the model's footprint the target surface is the uncut stock top (z=0)");
        if (s.silhouette_coverage < 0.995) {
            int q = add_silhouette_frame(s.target, s.model, L, W, s.fx0, s.fy0, s.fx1, s.fy1, 0.1);
            s.silhouette_frame = true;
            char b[200];
            std::snprintf(b, sizeof b, "silhouette not rectangular: stock top also kept inside the bounding rectangle, outside the "
                          "model's outline (%d strips, 0.1 mm cells)", q);
            s.notes.push_back(b);
        }
    } else {
        s.notes.push_back("outside mode = floor: only the model surface is protected (\"cut to floor\")");
    }
    return s;
}

void apply_edge_band(Scene& s, const EdgeBand& b) {
    if (!b.on() || !s.frame) return;
    MeshIndex idx(s.model, 1.0);
    const MPoly outline = model_outline(s.model, idx);
    const RegionIndex ri(outline, 2.0);
    const double res = 0.1;
    const int nx = (int)std::ceil(s.L / res - 1e-9), ny = (int)std::ceil(s.W / res - 1e-9);
    const double bx0 = s.model.bmin.x - b.width, bx1 = s.model.bmax.x + b.width, by0 = s.model.bmin.y - b.width, by1 = s.model.bmax.y + b.width;
    // 0 = under the model (nothing added), 1 = trench floor, 2 = stock top
    struct Run { int i0, i1; char k; };
    std::vector<std::vector<Run>> runs(ny);
    std::atomic<int> next{0};
    std::vector<std::thread> th;
    const int nth = (int)std::max(1u, std::thread::hardware_concurrency());
    for (int t = 0; t < nth; ++t)
        th.emplace_back([&]() {
            auto ctx = idx.make_ctx();
            for (int j; (j = next.fetch_add(1)) < ny;) {
                const double y = (j + 0.5) * res;
                char cur = 0;
                int start = 0;
                for (int i = 0; i <= nx; ++i) {
                    char k = 0;
                    if (i < nx) {
                        const double x = (i + 0.5) * res;
                        if (x < bx0 || x > bx1 || y < by0 || y > by1) k = 2;
                        else if (ri.inside(x, y)) k = b.openings && !idx.covered(x, y, ctx) ? 1 : 0;
                        else k = ri.boundary_dist(x, y, b.width) >= b.width ? 2 : 1;
                    }
                    if (i == nx || k != cur) {
                        if (cur && i > start) runs[j].push_back({start, i, cur});
                        cur = k;
                        start = i;
                    }
                }
            }
        });
    for (auto& t : th) t.join();
    s.target = s.model;
    for (int j = 0; j < ny; ++j)
        for (auto& r : runs[j]) {
            int j1 = j + 1;  // the same run in the rows above: one quad
            for (; j1 < ny; ++j1) {
                auto it = std::find_if(runs[j1].begin(), runs[j1].end(), [&](const Run& q) { return q.i0 == r.i0 && q.i1 == r.i1 && q.k == r.k; });
                if (it == runs[j1].end()) break;
                it->k = 0;
            }
            if (!r.k) continue;
            const double z = r.k == 1 ? b.z : 0.0;
            const double ax = r.i0 * res, bx = std::min(s.L, r.i1 * res), ay = j * res, by = std::min(s.W, j1 * res);
            const int v = (int)s.target.v.size();
            s.target.v.push_back({ax, ay, z}); s.target.v.push_back({bx, ay, z}); s.target.v.push_back({bx, by, z}); s.target.v.push_back({ax, by, z});
            s.target.f.push_back({v, v + 1, v + 2});
            s.target.f.push_back({v, v + 2, v + 3});
        }
    s.target.compute_bounds();
    s.silhouette_frame = true;
    s.band = b.width;
    s.band_z = b.z;
    char t[240];
    std::snprintf(t, sizeof t, "the part is cut out: a trench %.2f mm wide and %.2f mm deep around its outline, so the bits reach its edge", b.width, -b.z);
    s.notes.push_back(t);
}

}  // namespace z1
