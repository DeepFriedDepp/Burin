#include "viewer.hpp"
#include "look.hpp"
#include "ui_common.hpp"

#include <algorithm>
#include <cmath>

namespace z1app {

namespace {
void push_line(std::vector<float>& v, Vec3 a, Vec3 b, Vec3 c) {
    v.insert(v.end(), {a.x, a.y, a.z, c.x, c.y, c.z, b.x, b.y, b.z, c.x, c.y, c.z});
}
// the new look's toolpath colours: apart from maple, plaster and every collision colour; darker on the light theme (KerfGL's line gain)
const Vec3 kOpPaletteKerf[] = {{0.36f, 0.86f, 0.90f}, {0.98f, 0.66f, 0.36f}, {0.62f, 0.90f, 0.48f}, {0.80f, 0.62f, 0.98f}, {0.96f, 0.90f, 0.48f}, {0.52f, 0.70f, 1.00f}};
const Vec3 kOpPalette[] = {{0.20f, 0.75f, 0.85f}, {1.00f, 0.55f, 0.15f}, {0.55f, 0.85f, 0.35f},
                           {0.85f, 0.45f, 0.85f}, {0.95f, 0.85f, 0.30f}, {0.45f, 0.60f, 1.00f}};
void box_lines(std::vector<float>& out, Vec3 lo, Vec3 hi, Vec3 c) {
    Vec3 p[8] = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
                 {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (auto& k : e) push_line(out, p[k[0]], p[k[1]], c);
}
void box_faces(std::vector<float>& v, std::vector<uint32_t>& idx, Vec3 lo, Vec3 hi, Vec3 fc) {
    Vec3 p[8] = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
                 {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    const int F[6][4] = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {2, 3, 7, 6}, {1, 2, 6, 5}, {3, 0, 4, 7}};
    const Vec3 N[6] = {{0, 0, -1}, {0, 0, 1}, {0, -1, 0}, {0, 1, 0}, {1, 0, 0}, {-1, 0, 0}};
    for (int f = 0; f < 6; ++f) {
        uint32_t b = (uint32_t)(v.size() / 9);
        for (int q = 0; q < 4; ++q) {
            Vec3 P = p[F[f][q]];
            v.insert(v.end(), {P.x, P.y, P.z, N[f].x, N[f].y, N[f].z, fc.x, fc.y, fc.z});
        }
        idx.insert(idx.end(), {b, b + 1, b + 2, b, b + 2, b + 3});
    }
}
void cross3(std::vector<float>& out, Vec3 p, float s, Vec3 c) {
    push_line(out, {p.x - s, p.y, p.z}, {p.x + s, p.y, p.z}, c);
    push_line(out, {p.x, p.y - s, p.z}, {p.x, p.y + s, p.z}, c);
    push_line(out, {p.x, p.y, p.z - s}, {p.x, p.y, p.z + s}, c);
}
}  // namespace

namespace {
double lin_c(double c) { return c <= 0.03928 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4); }
double lum3(Vec3 c) { return 0.2126 * lin_c(c.x) + 0.7152 * lin_c(c.y) + 0.0722 * lin_c(c.z); }
// the same hue, mixed towards black (light theme) or white (dark theme) until it stands 3.2:1 against the view
Vec3 readable_on(Vec3 c, const float* bg) {
    const double lb = lum3({bg[0], bg[1], bg[2]});
    const bool dark_bg = lb < 0.2;
    for (int i = 0; i <= 40; ++i) {
        const float t = i / 40.0f;
        const Vec3 m = dark_bg ? Vec3{c.x + (1 - c.x) * t, c.y + (1 - c.y) * t, c.z + (1 - c.z) * t} : Vec3{c.x * (1 - t), c.y * (1 - t), c.z * (1 - t)};
        double a = lum3(m), b = lb;
        if (a < b) std::swap(a, b);
        if ((a + 0.05) / (b + 0.05) >= 3.2) return m;
    }
    return dark_bg ? Vec3{1, 1, 1} : Vec3{0, 0, 0};
}
}  // namespace

double kind_contrast(Vec3 c, const float* bg) {
    double a = lum3(c), b = lum3({bg[0], bg[1], bg[2]});
    if (a < b) std::swap(a, b);
    return (a + 0.05) / (b + 0.05);
}

const std::vector<KindColour>& kind_colours() {
    static std::vector<KindColour> per_theme[2];
    static int built[2] = {-1, -1};
    const int L = pal().light ? 1 : 0;
    if (built[L] == theme_version()) return per_theme[L];
    built[L] = theme_version();
    per_theme[L] = kind_colours_base();
    // new look, dark: the red starts full instead of being mixed with white until it reads on the navy (that made it pink)
    if (look_new() && !pal().light)
        for (auto& k : per_theme[L])
            if (std::string(k.key) == "shank") k.c = {1.0f, 0.17f, 0.12f};
    for (auto& k : per_theme[L]) k.c = readable_on(k.c, pal().view_bg);
    return per_theme[L];
}

const std::vector<KindColour>& kind_colours_base() {
    static const std::vector<KindColour> k = {
        {"shank", "shank in material", {0.90f, 0.15f, 0.12f}},
        {"collar", "stop collar in material", {0.62f, 0.22f, 0.88f}},
        {"holder", "collet nut / holder in material", {0.98f, 0.48f, 0.10f}},
        {"reach", "beyond the tool's reach", {0.55f, 0.00f, 0.05f}},
        {"rapid", "rapid through material", {1.00f, 0.40f, 0.75f}},
        {"gouge", "gouge into the model", {1.00f, 0.90f, 0.10f}},
        {"stock_top", "cuts the kept stock top", {0.95f, 0.80f, 0.45f}},
        {"outside", "outside the stock / model off the stock", {0.10f, 0.85f, 0.95f}},
        {"outside_bed", "out of the machine's reach", {0.20f, 0.55f, 1.00f}},
        {"app_scan", "Makera's margin scan out of reach", {0.30f, 0.65f, 1.00f}},
        {"app_probe", "Makera's Auto Z point unusable", {0.40f, 0.75f, 1.00f}},
        {"clamp", "hits a clamp", {0.25f, 0.35f, 1.00f}},
        {"keepout", "hits the tool sensor", {0.95f, 0.95f, 0.95f}},
        {"probe", "probe / routine move in material", {0.20f, 0.85f, 0.40f}},
        {"design", "outside the design's areas", {0.95f, 0.65f, 0.20f}},
        {"routine", "routine problem", {0.60f, 1.00f, 0.60f}},
        {"spindle_off", "cuts with the spindle off", {0.70f, 0.70f, 0.70f}},
    };
    return k;
}

Vec3 kind_colour(const std::string& kind, const std::string& part) {
    std::string key = kind;
    if (kind == "collision") key = (part == "shank" || part == "collar" || part == "holder") ? part : "probe";
    if (kind == "outside_rect" || kind == "below_stock" || kind == "model_outside") key = "outside";
    for (auto& k : kind_colours())
        if (key == k.key) return k.c;
    return {1, 1, 1};
}

Vec3 tool_colour(int t) {
    static const Vec3 pal[] = {{0.30f, 0.70f, 0.95f}, {0.95f, 0.75f, 0.25f}, {0.45f, 0.90f, 0.50f}, {0.95f, 0.50f, 0.70f},
                               {0.70f, 0.60f, 1.00f}, {0.40f, 0.95f, 0.90f}, {0.95f, 0.95f, 0.55f}, {0.80f, 0.55f, 0.35f}};
    if (t < 1) return {0.80f, 0.62f, 0.40f};
    return pal[(t - 1) % 8];
}

bool Viewer::init() {
    if (!m_r.init()) return false;
    m_k.init();
    rebuild_static();
    return true;
}

void Viewer::set_stock(float L, float W, float H) {
    m_L = L; m_W = W; m_H = H;
    rebuild_static();
}

void Viewer::set_bed(const z1::Machine& m, float sx, float sy, bool bracket_on) {
    m_bed_x = (float)m.bed_x; m_bed_y = (float)m.bed_y;
    m_sx = sx; m_sy = sy;
    m_keepouts = m.keepouts;
    if (bracket_on)  // the L-bracket, drawn like a keep-out in metal grey
        for (auto& k : z1::bracket_keepouts(m.bracket)) m_keepouts.push_back(k);
    rebuild_static();
}

void Viewer::set_rotary(bool on, bool round) {
    if (on == m_rotary && round == m_round) return;
    m_rotary = on;
    m_round = round;
    rebuild_static();
}

void Viewer::set_carved(const z1::Mesh& m) { m_carved = m; }

void Viewer::rebuild_static() {
    // Z1 work area grid at the stock bottom (the bed), 10 mm pitch, in work coordinates
    std::vector<float> g;
    const float under = m_rotary ? 15.0f : 0.0f;  // the bar hangs over the bed (how high is not known: a picture only)
    const float z = -m_H - 0.02f - under, ox = -m_sx, oy = -m_sy;
    const int nx = (int)std::floor(m_bed_x / 10 + 1e-3f), ny = (int)std::floor(m_bed_y / 10 + 1e-3f);
    for (int i = 0; i <= nx; ++i) {
        float t = ox + i * 10.0f;
        const float* gc = (i % 5 == 0) ? pal().grid_major : pal().grid_minor;
        Vec3 c{gc[0], gc[1], gc[2]};
        push_line(g, {t, oy, z}, {t, oy + m_bed_y, z}, c);
    }
    for (int j = 0; j <= ny; ++j) {
        float t = oy + j * 10.0f;
        const float* gc = (j % 5 == 0) ? pal().grid_major : pal().grid_minor;
        Vec3 c{gc[0], gc[1], gc[2]};
        push_line(g, {ox, t, z}, {ox + m_bed_x, t, z}, c);
    }
    m_grid.upload(g);
    if (look_new()) {  // the plate the grid is engraved in, and the uncut block
        std::vector<float> v;
        std::vector<uint32_t> idx;
        box_faces(v, idx, {ox, oy, -m_H - 7.0f - under}, {ox + m_bed_x, oy + m_bed_y, -m_H - 0.06f - under}, {1, 1, 1});
        m_plate.upload(v, idx);
        v.clear();
        idx.clear();
        if (m_rotary && m_round) {
            const int n = 96;
            const float r = m_W / 2;
            auto put = [&](float x, float t, Vec3 nn, float rr) {
                v.insert(v.end(), {x, r + rr * std::sin(t), -r + rr * std::cos(t), nn.x, nn.y, nn.z, 1.0f, 1.0f, 1.0f});
            };
            for (int i = 0; i < n; ++i) {
                const float t0 = 2 * (float)M_PI * i / n, t1 = 2 * (float)M_PI * (i + 1) / n;
                const Vec3 a{0, std::sin(t0), std::cos(t0)}, b{0, std::sin(t1), std::cos(t1)};
                uint32_t k = (uint32_t)(v.size() / 9);
                put(0, t0, a, r); put(m_L, t0, a, r); put(m_L, t1, b, r); put(0, t1, b, r);
                idx.insert(idx.end(), {k, k + 2, k + 1, k, k + 3, k + 2});
                k = (uint32_t)(v.size() / 9);
                put(0, 0, {-1, 0, 0}, 0); put(0, t0, {-1, 0, 0}, r); put(0, t1, {-1, 0, 0}, r);
                put(m_L, 0, {1, 0, 0}, 0); put(m_L, t0, {1, 0, 0}, r); put(m_L, t1, {1, 0, 0}, r);
                idx.insert(idx.end(), {k, k + 2, k + 1, k + 3, k + 4, k + 5});
            }
        } else
        box_faces(v, idx, {0, 0, -m_H}, {m_L, m_W, 0}, {1, 1, 1});
        for (size_t i = 0; i < v.size(); i += 9)
            for (int a = 3; a < 6; ++a) v[i + a] *= 2;  // plain stock: it gets the material (kerf_gl.cpp)
        m_block.upload(v, idx);
    }
    // keep-outs: red boxes from the bed up to their top (unknown top drawn 30 mm tall)
    {
        std::vector<float> kl, kv, bv;
        std::vector<uint32_t> ki, bi;
        for (auto& k : m_keepouts) {
            if (k.bracket && look_new() && m_k.ok()) {  // a steel angle, not a red-box relative
                box_faces(bv, bi, {ox + (float)k.x0, oy + (float)k.y0, -m_H}, {ox + (float)k.x1, oy + (float)k.y1, -m_H + (std::isnan(k.z_top) ? 30.0f : (float)k.z_top)},
                          pal().light ? Vec3{0.66f, 0.70f, 0.75f} : Vec3{0.38f, 0.42f, 0.48f});
                continue;
            }
            const bool known = !std::isnan(k.z_top);
            const float x0 = ox + (float)k.x0, x1 = ox + (float)k.x1, y0 = oy + (float)k.y0, y1 = oy + (float)k.y1;
            const float z0 = -m_H, z1 = -m_H + (known ? (float)k.z_top : 30.0f);
            Vec3 lc = k.bracket ? (pal().light ? Vec3{0.30f, 0.32f, 0.37f} : Vec3{0.80f, 0.82f, 0.86f}) : k.measured ? Vec3{0.95f, 0.30f, 0.25f} : Vec3{0.95f, 0.55f, 0.20f};
            Vec3 p[8] = {{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}};
            int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
            for (auto& q : e) push_line(kl, p[q[0]], p[q[1]], lc);
            // faces (flat normals)
            const int F[6][4] = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {2, 3, 7, 6}, {1, 2, 6, 5}, {3, 0, 4, 7}};
            const Vec3 N[6] = {{0, 0, -1}, {0, 0, 1}, {0, -1, 0}, {0, 1, 0}, {1, 0, 0}, {-1, 0, 0}};
            Vec3 fc = k.bracket ? Vec3{0.55f, 0.57f, 0.62f} : Vec3{0.80f, 0.22f, 0.18f};
            for (int f = 0; f < 6; ++f) {
                uint32_t b = (uint32_t)(kv.size() / 9);
                for (int q = 0; q < 4; ++q) {
                    Vec3 P = p[F[f][q]];
                    kv.insert(kv.end(), {P.x, P.y, P.z, N[f].x, N[f].y, N[f].z, fc.x, fc.y, fc.z});
                }
                ki.insert(ki.end(), {b, b + 1, b + 2, b, b + 2, b + 3});
            }
        }
        if (bv.empty()) m_bracket_mesh.release();
        else m_bracket_mesh.upload(bv, bi);
        m_keepout_lines.upload(kl);
        if (kv.empty()) m_keepout_mesh.release();
        else m_keepout_mesh.upload(kv, ki);
    }
    // stock box edges
    std::vector<float> b;
    Vec3 c = pal().light ? Vec3{0.55f, 0.38f, 0.12f} : Vec3{0.85f, 0.75f, 0.55f};  // readable on both views
    if (look_new()) c = pal().light ? Vec3{0.45f, 0.29f, 0.13f} : Vec3{0.94f, 0.82f, 0.63f};
    float L = m_L, W = m_W, H = m_H;
    Vec3 p[8] = {{0, 0, -H}, {L, 0, -H}, {L, W, -H}, {0, W, -H}, {0, 0, 0}, {L, 0, 0}, {L, W, 0}, {0, W, 0}};
    int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    if (m_rotary && m_round) {
        const float r = W / 2;
        auto at = [&](float x, int i) { const float t = 2 * (float)M_PI * i / 72; return Vec3{x, r + r * std::sin(t), -r + r * std::cos(t)}; };
        for (int i = 0; i < 72; ++i) {
            push_line(b, at(0, i), at(0, i + 1), c);
            push_line(b, at(L, i), at(L, i + 1), c);
            if (i % 18 == 0) push_line(b, at(0, i), at(L, i), c);
        }
    } else
    for (auto& k : e) push_line(b, p[k[0]], p[k[1]], c);
    if (m_rotary) push_line(b, {-12, W / 2, -H / 2}, {L + 12, W / 2, -H / 2}, {0.95f, 0.45f, 0.20f});  // the axis
    m_stock_box.upload(b);
    rebuild_origin();
    rebuild_clamps();
}

void Viewer::set_origin(const z1::WorkOrigin& o) {
    m_origin = o;
    rebuild_origin();
}

void Viewer::rebuild_origin() {
    // the work origin: a 90-degree corner marker along the stock edges (a cross for the centre) and an X/Y/Z triad
    z1::V3 o = z1::origin_in_stock(m_origin, m_L, m_W, m_H);
    if (m_rotary) o = {0, m_W / 2, -m_H / 2};
    m_origin_pos = {(float)o.x, (float)o.y, (float)o.z};
    std::vector<float> a;
    const Vec3 P = m_origin_pos;
    const float tri = std::max(15.0f, std::min(m_L, m_W) * 0.18f);
    push_line(a, P, {P.x + tri, P.y, P.z}, {0.95f, 0.25f, 0.25f});
    push_line(a, P, {P.x, P.y + tri, P.z}, {0.30f, 0.90f, 0.30f});
    push_line(a, P, {P.x, P.y, P.z + tri}, {0.30f, 0.50f, 1.00f});
    const Vec3 yel{1.0f, 0.85f, 0.15f};
    const int sx = z1::corner_sx(m_origin.corner), sy = z1::corner_sy(m_origin.corner);
    const float leg = std::max(8.0f, std::min(m_L, m_W) * 0.12f);
    if (!m_rotary)
    for (float dz : {0.0f, 0.15f, 0.3f}) {  // thicker look
        if (m_origin.corner == z1::OriginCorner::Centre) {
            push_line(a, {P.x - leg, P.y, P.z + dz}, {P.x + leg, P.y, P.z + dz}, yel);
            push_line(a, {P.x, P.y - leg, P.z + dz}, {P.x, P.y + leg, P.z + dz}, yel);
        } else {
            push_line(a, {P.x, P.y, P.z + dz}, {P.x + sx * leg, P.y, P.z + dz}, yel);
            push_line(a, {P.x, P.y, P.z + dz}, {P.x, P.y + sy * leg, P.z + dz}, yel);
            // the vertical stock edge at that corner, so the corner reads in 3D
            push_line(a, {P.x, P.y, -m_H}, {P.x, P.y, 0}, yel);
        }
    }
    m_axes.upload(a);
}

void Viewer::set_clamps(const std::vector<z1::KeepOut>& clamps) {
    m_clamps = clamps;
    rebuild_clamps();
}

void Viewer::rebuild_clamps() {
    std::vector<float> l, v;
    std::vector<uint32_t> idx;
    const float ox = -m_sx, oy = -m_sy;
    for (auto& k : m_clamps) {
        const float top = std::isnan(k.z_top) ? 30.0f : (float)k.z_top;
        Vec3 lo{ox + (float)k.x0, oy + (float)k.y0, -m_H}, hi{ox + (float)k.x1, oy + (float)k.y1, -m_H + top};
        box_lines(l, lo, hi, {0.35f, 0.50f, 1.00f});
        box_faces(v, idx, lo, hi, {0.25f, 0.35f, 0.85f});
    }
    m_clamp_lines.upload(l);
    if (v.empty()) m_clamp_mesh.release();
    else m_clamp_mesh.upload(v, idx);
}

void Viewer::set_routines(const z1::RoutinePlan* p) {
    std::vector<float> l;
    if (p) {
        const Vec3 green{0.25f, 0.95f, 0.45f}, cyan{0.25f, 0.85f, 1.0f}, white{0.95f, 0.95f, 0.95f};
        if (p->have_xy && !p->xy_touch.empty()) {
            const z1::V3 s = p->xy_start;
            cross3(l, {(float)s.x, (float)s.y, (float)s.z}, 3.0f, green);
            for (size_t i = 1; i < p->xy_touch.size(); ++i) {
                const z1::V3 t = p->xy_touch[i];
                const Vec3 T{(float)t.x, (float)t.y, (float)t.z};
                cross3(l, T, 2.0f, green);
                // the probe's path towards the face: from outside, at the probing depth
                const float dx = (float)(t.x - s.x), dy = (float)(t.y - s.y);
                Vec3 out = T;
                if (std::fabs(dx) > std::fabs(dy)) out.x += dx > 0 ? 8.0f : -8.0f;
                else out.y += dy > 0 ? 8.0f : -8.0f;
                push_line(l, out, T, green);
                push_line(l, {out.x, out.y, 3.0f}, out, green);
            }
        }
        if (p->have_z) {
            const z1::V3 z = p->z_point;
            cross3(l, {(float)z.x, (float)z.y, (float)z.z}, 3.0f, cyan);
            push_line(l, {(float)z.x, (float)z.y, (float)z.z}, {(float)z.x, (float)z.y, (float)z.z + 12}, cyan);
        }
        for (auto& g : p->grid) {
            const Vec3 G{(float)g.x, (float)g.y, 0.05f};
            push_line(l, {G.x - 1.2f, G.y, G.z}, {G.x + 1.2f, G.y, G.z}, white);
            push_line(l, {G.x, G.y - 1.2f, G.z}, {G.x, G.y + 1.2f, G.z}, white);
        }
        if (p->have_grid) {
            const float x0 = (float)p->grid_x0, y0 = (float)p->grid_y0, x1 = x0 + (float)p->grid_w, y1 = y0 + (float)p->grid_d;
            const Vec3 gc{0.70f, 0.70f, 0.75f};
            push_line(l, {x0, y0, 0.05f}, {x1, y0, 0.05f}, gc);
            push_line(l, {x1, y0, 0.05f}, {x1, y1, 0.05f}, gc);
            push_line(l, {x1, y1, 0.05f}, {x0, y1, 0.05f}, gc);
            push_line(l, {x0, y1, 0.05f}, {x0, y0, 0.05f}, gc);
        }
        if (p->have_trace) {
            const float z = 0.1f;
            const float x0 = (float)p->ex0, y0 = (float)p->ey0, x1 = (float)p->ex1, y1 = (float)p->ey1;
            const Vec3 tc = pal().light ? Vec3{0.85f, 0.38f, 0.0f} : Vec3{1.0f, 0.55f, 0.15f};
            for (int k = 0; k < 40; ++k) {  // dashed rectangle
                auto dash = [&](Vec3 a, Vec3 b) {
                    const float t0 = k / 40.0f, t1 = (k + 0.5f) / 40.0f;
                    push_line(l, a + (b - a) * t0, a + (b - a) * t1, tc);
                };
                dash({x0, y0, z}, {x0, y1, z});
                dash({x0, y1, z}, {x1, y1, z});
                dash({x1, y1, z}, {x1, y0, z});
                dash({x1, y0, z}, {x0, y0, z});
            }
        }
    }
    m_routine_lines.upload(l);
}

void Viewer::set_markers(const std::vector<Marker>& ms) {
    std::vector<float> l;
    for (auto& m : ms) cross3(l, m.p, m.size, m.c);
    m_marker_lines.upload(l);
    m_markers_n = (int)ms.size();
}

bool Viewer::project(Vec3 p, float& sx, float& sy) const {
    const float* M = m_vp.m;
    const float cx = M[0] * p.x + M[4] * p.y + M[8] * p.z + M[12];
    const float cy = M[1] * p.x + M[5] * p.y + M[9] * p.z + M[13];
    const float cw = M[3] * p.x + M[7] * p.y + M[11] * p.z + M[15];
    if (cw <= 1e-6f) return false;
    sx = scr_x + (cx / cw * 0.5f + 0.5f) * scr_w;
    sy = scr_y + (1 - (cy / cw * 0.5f + 0.5f)) * scr_h;
    return true;
}

bool Viewer::ray(float mx, float my, Vec3& o, Vec3& d) const {
    if (scr_w <= 1 || scr_h <= 1) return false;
    const Vec3 eye = cam.eye(), f = normalize(cam.target - eye), r = normalize(cross(f, {0, 0, 1})), u = cross(r, f);
    const float nx = (mx - scr_x) / scr_w * 2 - 1, ny = 1 - (my - scr_y) / scr_h * 2, t = std::tan(cam.fov / 2);
    o = eye;
    d = normalize(f + r * (nx * t * scr_w / scr_h) + u * (ny * t));
    return true;
}

void Viewer::set_model(const z1::Mesh* m) {
    m_have_model = false;
    m_model.release();
    if (!m || m->f.empty()) return;
    std::vector<Vec3> nrm(m->v.size(), Vec3{});
    for (auto& f : m->f) {
        auto P = [&](int i) { return Vec3{(float)m->v[i].x, (float)m->v[i].y, (float)m->v[i].z}; };
        Vec3 n = cross(P(f[1]) - P(f[0]), P(f[2]) - P(f[0]));  // area weighted
        for (int k = 0; k < 3; ++k) nrm[f[k]] = nrm[f[k]] + n;
    }
    std::vector<float> v;
    v.reserve(m->v.size() * 9);
    for (size_t i = 0; i < m->v.size(); ++i) {
        Vec3 n = normalize(nrm[i]);
        v.insert(v.end(), {(float)m->v[i].x, (float)m->v[i].y, (float)m->v[i].z, n.x, n.y, n.z, 0.62f, 0.70f, 0.80f});
    }
    std::vector<uint32_t> idx;
    idx.reserve(m->f.size() * 3);
    for (auto& f : m->f) idx.insert(idx.end(), {(uint32_t)f[0], (uint32_t)f[1], (uint32_t)f[2]});
    m_model.upload(v, idx);
    m_model_min = {(float)m->bmin.x, (float)m->bmin.y, (float)m->bmin.z};
    m_model_max = {(float)m->bmax.x, (float)m->bmax.y, (float)m->bmax.z};
    m_have_model = true;
}

void Viewer::set_design(const z1::Design* d, const std::vector<int>& highlight) {
    std::vector<float> v;
    if (d) {
        const float z = 0.05f;
        for (auto& s : d->shapes) {
            const bool hl = std::find(highlight.begin(), highlight.end(), s.id) != highlight.end();
            const Vec3 c = hl ? Vec3{1.0f, 0.55f, 0.15f} : Vec3{0.55f, 0.75f, 0.95f};
            auto add = [&](const z1::Path2& p) {
                for (size_t i = 1; i < p.size(); ++i)
                    push_line(v, {(float)p[i - 1].x(), (float)p[i - 1].y(), z}, {(float)p[i].x(), (float)p[i].y(), z}, c);
            };
            for (auto& r : s.rings) add(r);
            for (auto& l : s.lines) add(l);
        }
    }
    m_design.upload(v);
}

void Viewer::set_toolpaths(const z1::GCodeFile& g, const std::vector<std::string>& names) {
    for (auto& pb : m_paths)
        for (auto& b : pb) b.lines.release();
    m_paths.clear();
    m_moves = 0;
    op_names = names;
    int nops = (int)names.size();
    for (auto& m : g.moves) nops = std::max(nops, m.toolpath);
    if (nops <= 0) nops = 1;
    while ((int)op_names.size() < nops) op_names.push_back("Toolpath " + std::to_string(op_names.size() + 1));
    op_visible.assign(nops, 1);
    op_stale.assign(nops, 0);
    op_colors.clear();
    for (int i = 0; i < nops; ++i) op_colors.push_back(look_new() ? kOpPaletteKerf[i % 6] : kOpPalette[i % 6]);
    std::vector<std::vector<float>> data(nops * 3);
    std::vector<std::vector<long long>> segm(nops * 3);
    long long k = 0;
    for (auto& m : g.moves) {
        ++k;
        if (std::isnan(m.a.x) || std::isnan(m.a.y) || std::isnan(m.a.z) || std::isnan(m.b.x) || std::isnan(m.b.z)) continue;
        int op = std::clamp(m.toolpath - 1, 0, nops - 1);
        bool pure_z = m.a.x == m.b.x && m.a.y == m.b.y;
        int cat = m.motion == 0 ? 2 : (pure_z ? 1 : 0);
        Vec3 c = cat == 0 ? op_colors[op] : (cat == 1 ? Vec3{0.75f, 0.75f, 0.78f} : Vec3{0.35f, 0.55f, 0.95f});
        push_line(data[op * 3 + cat], {(float)m.a.x, (float)m.a.y, (float)m.a.z}, {(float)m.b.x, (float)m.b.y, (float)m.b.z}, c);
        segm[op * 3 + cat].push_back(k);
    }
    m_moves = k;
    m_paths.resize(nops);
    for (int op = 0; op < nops; ++op)
        for (int c = 0; c < 3; ++c) {
            m_paths[op][c].lines.upload(data[op * 3 + c]);
            m_paths[op][c].seg_move = std::move(segm[op * 3 + c]);
        }
    move_limit = -1;
}

void Viewer::set_sim(const z1::SimResult* s, const z1::SimResult* contacts, int up_to_line) {
    m_sim.release();
    m_last_sim = s;
    if (s && s->nx < 2 && !m_carved.f.empty()) {
        std::vector<Vec3> nr(m_carved.v.size(), Vec3{});
        auto P = [&](int i) { return Vec3{(float)m_carved.v[i].x, (float)m_carved.v[i].y, (float)m_carved.v[i].z}; };
        for (auto& f : m_carved.f) {
            const Vec3 n = cross(P(f[1]) - P(f[0]), P(f[2]) - P(f[0]));
            for (int k = 0; k < 3; ++k) nr[f[k]] = nr[f[k]] + n;
        }
        std::vector<float> v;
        v.reserve(m_carved.v.size() * 9);
        for (size_t i = 0; i < m_carved.v.size(); ++i) {
            const Vec3 p = P((int)i), n = normalize(nr[i]) * 2.0f;  // length 2: plain stock (kerf_gl.cpp)
            v.insert(v.end(), {p.x, p.y, p.z, n.x, n.y, n.z, 0.80f, 0.62f, 0.40f});
        }
        std::vector<uint32_t> idx;
        idx.reserve(m_carved.f.size() * 3);
        for (auto& f : m_carved.f) idx.insert(idx.end(), {(uint32_t)f[0], (uint32_t)f[1], (uint32_t)f[2]});
        m_sim.upload(v, idx);
        return;
    }
    if (!s || s->nx < 2) return;
    // decimate to ~0.2 mm for a light mesh
    const int step = s->res < 0.15 ? 2 : 1;
    const int nx = (s->nx - 1) / step + 1, ny = (s->ny - 1) / step + 1;
    const float AIRF = -1e8f;
    auto H = [&](int i, int j) { return s->stock[(size_t)(j * step) * s->nx + (size_t)(i * step)]; };
    auto X = [&](int i) { return (float)(s->x0 + (i * step + 0.5) * s->res); };
    auto Y = [&](int j) { return (float)(s->y0 + (j * step + 0.5) * s->res); };
    std::vector<float> v((size_t)nx * ny * 9, 0.0f);
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            float h = H(i, j);
            float hl = H(std::max(0, i - 1), j), hr = H(std::min(nx - 1, i + 1), j);
            float hd = H(i, std::max(0, j - 1)), hu = H(i, std::min(ny - 1, j + 1));
            if (hl < AIRF) hl = h; if (hr < AIRF) hr = h; if (hd < AIRF) hd = h; if (hu < AIRF) hu = h;
            float dxs = (float)(2 * step * s->res);
            Vec3 n = normalize(Vec3{-(hr - hl) / dxs, -(hu - hd) / dxs, 1});
            size_t cell = (size_t)(j * step) * s->nx + (size_t)(i * step);
            Vec3 col{0.80f, 0.62f, 0.40f};  // wood
            bool plain = true;              // no data on this cell: the new look gives it the stock's material
            if (sim_colour_mode == 1 && !s->cut_tool.empty() && s->cut_tool[cell] >= 0) { col = tool_colour(s->cut_tool[cell]); plain = false; }
            if (sim_colour_mode >= 2 && m_acc && m_acc_res > 0) plain = false;
            if (sim_colour_mode == 2 && m_acc && m_acc_res > 0) {  // grey = as Normal; yellow -> red up to the budget; magenta beyond
                const int ai = (int)std::floor((X(i) - m_acc_x0) / m_acc_res), aj = (int)std::floor((Y(j) - m_acc_y0) / m_acc_res);
                float e = 0;
                if (ai >= 0 && aj >= 0 && ai < m_acc_nx && aj < m_acc_ny) e = (*m_acc)[(size_t)aj * m_acc_nx + ai];
                const float t = m_acc_budget > 0 ? (float)(e / m_acc_budget) : 0.0f;
                if (t <= 0.02f) col = {0.70f, 0.70f, 0.72f};
                else if (t <= 1.0f) col = {0.95f, 0.85f - 0.70f * t, 0.15f};
                else col = {0.85f, 0.10f, 0.85f};
            }
            if (sim_colour_mode == 3 && m_acc && m_acc_res > 0) {  // detail map: teal = the detail pass cut, red = still missed
                const int ai = (int)std::floor((X(i) - m_acc_x0) / m_acc_res), aj = (int)std::floor((Y(j) - m_acc_y0) / m_acc_res);
                float e = 0;
                if (ai >= 0 && aj >= 0 && ai < m_acc_nx && aj < m_acc_ny) e = (*m_acc)[(size_t)aj * m_acc_nx + ai];
                col = e > 0.5f ? Vec3{0.90f, 0.18f, 0.20f} : e < -0.5f ? Vec3{0.10f, 0.62f, 0.72f} : Vec3{0.70f, 0.70f, 0.72f};
            }
            float depth = h < AIRF ? 0 : std::clamp(-h / std::max(1.0f, m_H), 0.0f, 1.0f);
            col = col * (1.0f - 0.35f * depth);
            unsigned char live = z1::HK_None;  // playback: the exact result's contact here, once playback has passed it
            if (contacts && !contacts->hitline.empty() && s->hitkind.empty()) {
                const int ci = (int)std::floor((X(i) - contacts->x0) / contacts->res), cj = (int)std::floor((Y(j) - contacts->y0) / contacts->res);
                if (ci >= 0 && cj >= 0 && ci < contacts->nx && cj < contacts->ny) {
                    const size_t cc = (size_t)cj * contacts->nx + ci;
                    if (contacts->hitline[cc] > 0 && contacts->hitline[cc] <= up_to_line) live = contacts->hitkind[cc];
                }
            }
            if (live != z1::HK_None || (!s->hitkind.empty() ? s->hitkind[cell] != z1::HK_None : s->hitmap[cell] > 0 || s->rapidmap[cell] > 0)) plain = false;
            if (live != z1::HK_None) {
                switch (live) {
                    case z1::HK_Shank: col = kind_colour("collision", "shank"); break;
                    case z1::HK_Collar: col = kind_colour("collision", "collar"); break;
                    case z1::HK_Holder: col = kind_colour("collision", "holder"); break;
                    case z1::HK_Rapid: col = kind_colour("rapid", ""); break;
                    default: col = kind_colour("collision", "probe"); break;
                }
            } else if (!s->hitkind.empty() && s->hitkind[cell] != z1::HK_None) {
                switch (s->hitkind[cell]) {  // Makera's colours: shank red, collar purple, holder (spindle) orange
                    case z1::HK_Shank: col = kind_colour("collision", "shank"); break;
                    case z1::HK_Collar: col = kind_colour("collision", "collar"); break;
                    case z1::HK_Holder: col = kind_colour("collision", "holder"); break;
                    case z1::HK_Rapid: col = kind_colour("rapid", ""); break;
                    default: col = kind_colour("collision", "probe"); break;
                }
            } else {
                if (s->hitmap[cell] > 0) col = kind_colour("collision", "shank");
                if (s->rapidmap[cell] > 0) col = kind_colour("rapid", "");
            }
            float* p = &v[((size_t)j * nx + i) * 9];
            p[0] = X(i); p[1] = Y(j); p[2] = h < AIRF ? -m_H : h;
            const float nl = plain ? 2.0f : 1.0f;
            p[3] = n.x * nl; p[4] = n.y * nl; p[5] = n.z * nl;
            p[6] = col.x; p[7] = col.y; p[8] = col.z;
        }
    std::vector<uint32_t> idx;
    idx.reserve((size_t)(nx - 1) * (ny - 1) * 6);
    for (int j = 0; j + 1 < ny; ++j)
        for (int i = 0; i + 1 < nx; ++i) {
            if (H(i, j) < AIRF || H(i + 1, j) < AIRF || H(i, j + 1) < AIRF || H(i + 1, j + 1) < AIRF) continue;
            uint32_t a = (uint32_t)(j * nx + i), b = a + 1, c = a + (uint32_t)nx, d = c + 1;
            idx.insert(idx.end(), {a, b, d, a, d, c});
        }
    // stock side walls: from the carved edge down to the stock bottom, so it reads as a solid block
    int i0 = nx, i1 = -1, j0 = ny, j1 = -1;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            if (H(i, j) > AIRF) { i0 = std::min(i0, i); i1 = std::max(i1, i); j0 = std::min(j0, j); j1 = std::max(j1, j); }
    if (i1 > i0 && j1 > j0) {
        const Vec3 wall{0.62f, 0.46f, 0.30f};
        auto wall_strip = [&](int n, auto pos_of, Vec3 nrm) {
            for (int k = 0; k + 1 < n; ++k) {
                Vec3 a = pos_of(k), b = pos_of(k + 1);
                uint32_t base = (uint32_t)(v.size() / 9);
                for (Vec3 p : {a, b, Vec3{b.x, b.y, -m_H}, Vec3{a.x, a.y, -m_H}})
                    v.insert(v.end(), {p.x, p.y, p.z, nrm.x, nrm.y, nrm.z, wall.x, wall.y, wall.z});
                idx.insert(idx.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
            }
        };
        auto top = [&](int i, int j) { return Vec3{X(i), Y(j), H(i, j)}; };
        wall_strip(i1 - i0 + 1, [&](int k) { return top(i0 + k, j0); }, {0, -2, 0});  // length 2: plain stock (kerf_gl.cpp)
        wall_strip(i1 - i0 + 1, [&](int k) { return top(i0 + k, j1); }, {0, 2, 0});
        wall_strip(j1 - j0 + 1, [&](int k) { return top(i0, j0 + k); }, {-2, 0, 0});
        wall_strip(j1 - j0 + 1, [&](int k) { return top(i1, j0 + k); }, {2, 0, 0});
    }
    m_sim.upload(v, idx);
}

void Viewer::focus(float x, float y, float z) {
    std::vector<float> m;
    const Vec3 c{1.0f, 0.95f, 0.2f};
    const float s = 4;
    push_line(m, {x - s, y, z}, {x + s, y, z}, c);
    push_line(m, {x, y - s, z}, {x, y + s, z}, c);
    push_line(m, {x, y, z - s}, {x, y, z + 3 * s}, c);
    m_marker.upload(m);
    m_have_marker = true;
    cam.target = {x, y, z};
    cam.distance = 45;
}

void Viewer::set_tool(const z1::Tool* t) {
    m_tool.release();
    if (!t) return;
    // profile (radius, height above the tip, colour) revolved about Z
    struct Pt { float r, h; Vec3 c; };
    const Vec3 cut{0.78f, 0.80f, 0.84f}, shank{0.62f, 0.64f, 0.68f}, collar{0.62f, 0.30f, 0.85f}, nut{0.95f, 0.55f, 0.20f};
    std::vector<Pt> p;
    const int nr = 12;
    const float fl = (float)std::max(t->flute, t->cut_h(t->r_cut) + 0.1);
    const bool K = look_new();
    auto coated = [&](float h) {  // the coating runs up the cutting edge: gold at the tip, teal, blue, violet, gold
        if (!K) return cut;
        const ImVec4 c = ImGui::ColorConvertU32ToFloat4(coat_at(1.0f - 0.92f * std::clamp(h / std::max(0.5f, fl), 0.0f, 1.0f)));
        return Vec3{c.x * 0.80f + 0.18f, c.y * 0.80f + 0.18f, c.z * 0.80f + 0.18f};
    };
    for (int i = 0; i <= nr; ++i) {
        float r = (float)(t->r_cut * i / nr);
        p.push_back({r, (float)t->cut_h(r), coated((float)t->cut_h(r))});
    }
    if (const float h0 = (float)t->cut_h(t->r_cut); K)
        for (int i = 1; i < 12; ++i) p.push_back({(float)t->r_cut, h0 + (fl - h0) * i / 12, coated(h0 + (fl - h0) * i / 12)});
    p.push_back({(float)t->r_cut, fl, coated(fl)});
    p.push_back({(float)t->shank_r, fl, shank});
    const float so = std::isnan(t->stickout) ? fl + 12.0f : (float)t->stickout;
    p.push_back({(float)t->shank_r, so, shank});
    if (!std::isnan(t->stickout)) {
        float cr = std::isnan(t->collar_r) ? (float)t->shank_r : (float)t->collar_r;
        float ch = std::isnan(t->collar_h) ? 3.0f : (float)t->collar_h;
        p.push_back({cr, so, collar});
        p.push_back({cr, so + ch, collar});
        if (!std::isnan(t->nut_r) && !std::isnan(t->nut_bottom)) {
            float nh = std::isnan(t->nut_h) ? 8.0f : (float)t->nut_h;
            p.push_back({(float)t->nut_r, (float)t->nut_bottom, nut});
            p.push_back({(float)t->nut_r, (float)t->nut_bottom + nh, nut});
        }
    }
    const int seg = 32;
    std::vector<float> v;
    std::vector<uint32_t> idx;
    for (size_t k = 0; k + 1 < p.size(); ++k) {
        const Pt &a = p[k], &b = p[k + 1];
        float dr = b.r - a.r, dh = b.h - a.h;
        float ln = std::sqrt(dr * dr + dh * dh);
        if (ln < 1e-6f) continue;
        float nr_ = dh / ln, nz = -dr / ln;  // outward normal of the profile edge
        uint32_t base = (uint32_t)(v.size() / 9);
        for (int s = 0; s <= seg; ++s) {
            float ang = 2.0f * 3.14159265f * s / seg, c = std::cos(ang), sn = std::sin(ang);
            for (const Pt* q : {&a, &b})
                v.insert(v.end(), {q->r * c, q->r * sn, q->h, nr_ * c, nr_ * sn, nz, (K && &b != p.data() && q == &a && k < p.size() - 3 ? a : b).c.x,
                                   (K && q == &a && k < p.size() - 3 ? a : b).c.y, (K && q == &a && k < p.size() - 3 ? a : b).c.z});
        }
        for (int s = 0; s < seg; ++s) {
            uint32_t i0 = base + 2 * s, i1 = i0 + 1, i2 = i0 + 2, i3 = i0 + 3;
            idx.insert(idx.end(), {i0, i2, i3, i0, i3, i1});
        }
    }
    m_tool.upload(v, idx);
}

void Viewer::frame_all() {
    Vec3 lo{0, 0, -m_H}, hi{m_L, m_W, 0};
    if (m_have_model) {
        lo = {std::min(lo.x, m_model_min.x), std::min(lo.y, m_model_min.y), std::min(lo.z, m_model_min.z)};
        hi = {std::max(hi.x, m_model_max.x), std::max(hi.y, m_model_max.y), std::max(hi.z, m_model_max.z)};
    }
    cam.frame(lo, hi);
}

void Viewer::draw_paths(const PathBuffer& pb) const {
    GLsizei segs = (GLsizei)pb.seg_move.size();
    if (move_limit >= 0)
        segs = (GLsizei)(std::lower_bound(pb.seg_move.begin(), pb.seg_move.end(), move_limit) - pb.seg_move.begin());
    pb.lines.draw(0, segs * 2);
}

void Viewer::render(int x, int y, int w, int h) {
    if (w <= 0 || h <= 0) return;
    glViewport(x, y, w, h);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    Mat4 vp = cam.view_proj((float)w / (float)h);
    m_vp = vp;
    Vec3 light = normalize(cam.eye() - cam.target + Vec3{0, 0, cam.distance * 0.6f});

    // the new look draws the same things with its own surfaces (kerf_gl.cpp); Classic is what it was
    const bool K = look_new() && m_k.ok();
    const bool sim_shown = show_sim && !m_sim.empty();
    KerfGL::Solid S;
    if (K) {
        auto f3 = [](ImU32 u) { const ImVec4 q = ImGui::ColorConvertU32ToFloat4(u); return Vec3{q.x, q.y, q.z}; };
        const Vec3 g0 = f3(kerf().view0), g1 = f3(kerf().view1);
        S.vp = vp;
        S.cam = &cam;
        S.light = pal().light;
        // the nearest first, so that no pixel's grain is worked out and then covered: the board or the model, the plate, the ground
        S.base = stock_material.base;
        S.dark = stock_material.dark;
        glEnable(GL_STENCIL_TEST);  // where the board or the model is, for the lines that are drawn over everything else
        glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
        glStencilFunc(GL_ALWAYS, 1, 1);
        if (sim_shown) {
            S.surface = stock_material.surface;
            m_k.begin(S);
            m_sim.draw();
        } else if (show_model && m_have_model) {
            S.surface = Surface::Plaster;
            S.model = model_xf;
            S.base = pal().light ? Vec3{0.78f, 0.83f, 0.86f} : Vec3{0.61f, 0.66f, 0.70f};
            S.tint = {0.93f, 0.76f, 0.50f};
            S.tint_amount = model_selected ? 0.62f : (hover_model ? 0.25f : 0.0f);
            m_k.begin(S);
            m_model.draw();
            S.model = Mat4();
            S.tint_amount = 0;
        }
        glStencilFunc(GL_ALWAYS, 0, 1);
        S.base = pal().light ? Vec3{0.86f, 0.90f, 0.91f} : Vec3{0.166f, 0.212f, 0.277f};  // collision colours keep 3:1 on the plate too
        S.stock[2] = m_L;
        S.stock[3] = m_W;
        S.shadow = pal().light ? 0.42f : 0.66f;
        m_k.begin_plate(S);
        m_plate.draw();
        if (!m_bracket_mesh.empty() && show_keepouts) {
            S.surface = Surface::Steel;
            m_k.begin(S);
            m_bracket_mesh.draw();
        }
        glDisable(GL_STENCIL_TEST);
        m_k.backdrop(&g0.x, &g1.x);
        S.base = stock_material.base;
        S.dark = stock_material.dark;
    }
    auto lines = [&](const Mat4& m) {
        if (K) m_k.begin_lines(m, pal().light ? 0.62f : 1.0f);
        else m_r.begin_lines(m);
    };
    if (K) m_k.begin_lines(vp, 1.0f);  // the grid's colours are the theme's own
    else m_r.begin_lines(vp);
    m_grid.draw(0, m_grid.vertex_count);
    if (K && show_stock && !sim_shown && !m_block.empty()) {
        // the uncut stock: a solid block when nothing is inside it yet; with a model, its far walls and floor (the near ones come last, thin)
        const bool ghost = show_model && m_have_model;
        S.surface = stock_material.surface;
        S.alpha = ghost ? 0.62f : 1.0f;
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_CULL_FACE);
        glCullFace(ghost ? GL_FRONT : GL_BACK);
        if (ghost) glDepthMask(GL_FALSE);
        m_k.begin(S);
        m_block.draw();
        glDepthMask(GL_TRUE);
        glDisable(GL_CULL_FACE);
        glDisable(GL_BLEND);
        S.alpha = 1;
    }
    m_r.begin_lines(vp);
    // over everything but the model and the carved board, which hide what is behind them (Classic draws those later; here they are drawn already)
    auto over_all = [&](auto& lines_of) {
        glDepthFunc(GL_ALWAYS);
        if (K) { glEnable(GL_STENCIL_TEST); glStencilFunc(GL_EQUAL, 0, 1); glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP); }
        lines_of.draw(0, lines_of.vertex_count);
        glDepthFunc(GL_LEQUAL);
        if (K) {
            glStencilFunc(GL_EQUAL, 1, 1);
            lines_of.draw(0, lines_of.vertex_count);
            glDisable(GL_STENCIL_TEST);
        }
    };
    if (show_origin) over_all(m_axes);
    if (show_routines && m_routine_lines.vertex_count > 0) over_all(m_routine_lines);

    const bool sim_on = show_sim && !m_sim.empty();
    drawn_paths = 0;
    drawn_sim = sim_on;
    drawn_tool = show_tool && !m_tool.empty();
    drawn_markers = show_markers && result_markers && m_marker_lines.vertex_count > 0;
    if (sim_on && K) {  // drawn first
    } else if (sim_on) {
        m_r.begin_lit(vp, light, 1.0f);
        m_sim.draw();
    } else if (K && show_model && m_have_model) {
        if (show_stock && !m_block.empty()) {  // the near walls of the stock, thin
            S.surface = stock_material.surface;
            S.base = stock_material.base;
            S.dark = stock_material.dark;
            S.alpha = 0.20f;
            S.ghost_top = true;
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glEnable(GL_CULL_FACE);
            glCullFace(GL_BACK);
            glDepthMask(GL_FALSE);
            m_k.begin(S);
            m_block.draw();
            glDepthMask(GL_TRUE);
            glDisable(GL_CULL_FACE);
            glDisable(GL_BLEND);
            S.alpha = 1;
            S.ghost_top = false;
        }
    } else if (show_model && m_have_model) {
        const Vec3 sel{1.0f, 0.58f, 0.25f};
        m_r.begin_lit(vp * model_xf, light, 1.0f, sel, model_selected ? 0.45f : (hover_model ? 0.18f : 0.0f));
        m_model.draw();
    }
    if (model_selected && m_have_model) {
        std::vector<float> b;
        const Vec3 lo = m_model_min, hi = m_model_max, c = !K ? Vec3{1.0f, 0.55f, 0.15f} : pal().light ? Vec3{0.49f, 0.29f, 0.10f} : Vec3{0.96f, 0.82f, 0.60f};
        Vec3 p[8] = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
                     {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
        int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
        for (auto& k : e) push_line(b, p[k[0]], p[k[1]], c);
        m_sel.upload(b);
        m_r.begin_lines(vp * model_xf);
        glDepthFunc(GL_ALWAYS);
        m_sel.draw(0, m_sel.vertex_count);
        glDepthFunc(GL_LEQUAL);
    }
    if (show_tool && !m_tool.empty()) {
        if (K) {
            S.surface = Surface::Steel;
            S.model = Mat4::translate(tool_pos);
            m_k.begin(S);
            S.model = Mat4();
        } else m_r.begin_lit(vp * Mat4::translate(tool_pos), light, 1.0f);
        m_tool.draw();
    }
    if (show_paths) {
        lines(vp);
        glDepthFunc(sim_on ? GL_LEQUAL : GL_ALWAYS);  // paths over the model when not simulating
        for (size_t op = 0; op < m_paths.size(); ++op) {
            if (op < op_visible.size() && !op_visible[op]) continue;
            if (op < op_stale.size() && op_stale[op]) continue;
            drawn_paths += m_paths[op][0].lines.vertex_count > 0;
            draw_paths(m_paths[op][0]);
            if (show_plunges) draw_paths(m_paths[op][1]);
            if (show_rapids) draw_paths(m_paths[op][2]);
        }
        glDepthFunc(GL_LEQUAL);
    }
    if (show_stock) {
        m_r.begin_lines(vp);
        m_stock_box.draw(0, m_stock_box.vertex_count);
    }
    if (show_design && m_design.vertex_count > 0) {
        m_r.begin_lines(vp);
        glDepthFunc(GL_ALWAYS);
        m_design.draw(0, m_design.vertex_count);
        glDepthFunc(GL_LEQUAL);
    }
    if (m_have_marker) {
        m_r.begin_lines(vp);
        glDepthFunc(GL_ALWAYS);
        m_marker.draw(0, m_marker.vertex_count);
        glDepthFunc(GL_LEQUAL);
    }
    if (drawn_markers) {
        m_r.begin_lines(vp);
        glDepthFunc(GL_ALWAYS);
        m_marker_lines.draw(0, m_marker_lines.vertex_count);
        glDepthFunc(GL_LEQUAL);
    }
    if (show_keepouts && m_clamp_lines.vertex_count > 0) {
        m_r.begin_lines(vp);
        m_clamp_lines.draw(0, m_clamp_lines.vertex_count);
        if (!m_clamp_mesh.empty()) {
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
            m_r.begin_lit(vp, light, 0.35f);
            m_clamp_mesh.draw();
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }
    if (show_keepouts && !m_keepouts.empty()) {
        m_r.begin_lines(vp);
        m_keepout_lines.draw(0, m_keepout_lines.vertex_count);
        if (!m_keepout_mesh.empty()) {
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
            m_r.begin_lit(vp, light, 0.35f);
            m_keepout_mesh.draw();
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }
}

}  // namespace z1app
