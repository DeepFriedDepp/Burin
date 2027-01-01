#include "toollib_ui.hpp"

#include <GL/glew.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

#include "gfx.hpp"
#include "imgui_stdlib.h"
#include "kerf_gl.hpp"
#include "look.hpp"
#include "ui_common.hpp"
#include "z1cam/job.hpp"

namespace fs = std::filesystem;

namespace z1app {

namespace {
double jn(const z1::Json* e, const char* k) {
    if (!e) return NAN;
    const z1::Json* v = e->get(k);
    return v && v->t == z1::Json::T::Num ? v->num : NAN;
}
bool jbool(const z1::Json* e, const char* k) {
    const z1::Json* v = e ? e->get(k) : nullptr;
    return v && v->t == z1::Json::T::Bool && v->b;
}
std::string js(const z1::Json& e, const char* k, const std::string& d = "") {
    const z1::Json* v = e.get(k);
    return v && v->t == z1::Json::T::Str ? v->str : d;
}
z1::Json jnum_or_null(double v) {
    if (std::isnan(v)) return z1::Json{};
    return z1::json_num(v);
}
const char* type_label(const std::string& t, const std::string& shape) {
    if (shape == "corn") return "Corn / burr";
    if (t == "flat") return "Flat end";
    if (t == "ball") return "Ball nose";
    if (t == "bull") return "Bull nose";
    if (t == "vbit") return "V-bit";
    if (t == "chamfer") return "Chamfer";
    if (t == "tapered_ball") return "Tapered ball";
    if (t == "drill") return "Drill";
    if (t == "thread_mill") return "Thread mill";
    return t.empty() ? "?" : t.c_str();
}
std::string path_text(const std::vector<std::string>& g) {
    std::string r;
    for (auto& p : g) r += (r.empty() ? "" : " / ") + p;
    return r;
}
std::string fmt_mm(double v, const char* f = "%.4g") {
    if (std::isnan(v)) return "-";
    char b[40];
    std::snprintf(b, sizeof b, f, v);
    return b;
}
}  // namespace

// ---- geometry for the drawing ------------------------------------------------------------------------
ToolGeom tool_geom(const z1::Json& e, const std::vector<std::string>& group) {
    ToolGeom g;
    g.type = js(e, "type");
    g.shape = js(e, "shape");
    const std::string name = js(e, "name");
    if (g.shape.empty() && g.type == "flat") {
        for (auto& p : group) if (p.find("Corn") != std::string::npos) g.shape = "corn";
        if (name.find("Corn") != std::string::npos || name.find("corn") != std::string::npos) g.shape = "corn";
    }
    g.ds = jn(&e, "shank_diameter");
    g.ls = jn(&e, "shoulder_length");
    g.lc = jn(&e, "cutting_length");
    const double tip = jn(&e, "tip_diameter"), maxd = jn(&e, "max_diameter");
    if (g.type == "vbit" || g.type == "chamfer") {
        g.tip = std::isnan(tip) ? 0 : tip;
        g.angle = jn(&e, "included_angle_deg");
        g.dc = std::isnan(maxd) ? g.ds : maxd;
    } else if (g.type == "tapered_ball") {
        g.tip = tip;
        g.taper = jn(&e, "taper_angle_deg");
        g.dc = std::isnan(maxd) ? g.ds : maxd;
    } else {
        g.dc = std::isnan(tip) ? g.ds : tip;
        if (g.type == "ball") g.corner = g.dc / 2;
        if (g.type == "bull") g.corner = jn(&e, "corner_radius");
        if (g.type == "drill") g.point = jn(&e, "included_angle_deg");
        if (g.type == "thread_mill")
            if (const z1::Json* t = e.get("thread")) { g.pitch = jn(t, "pitch"); g.angle = jn(t, "angle_deg"); }
    }
    g.so = jn(&e, "stickout");
    if (const z1::Json* c = e.get("collar")) { g.collar_d = jn(c, "diameter"); g.collar_h = jn(c, "height"); }
    if (const z1::Json* h = e.get("holder")) { g.nut_d = jn(h, "collet_nut_diameter"); g.nut_h = jn(h, "collet_nut_height"); }
    return g;
}

namespace {
void dashed(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 c, float t, float dash) {
    const float L = std::hypot(b.x - a.x, b.y - a.y);
    if (L < 1) return;
    const int n = std::max(1, (int)(L / dash));
    for (int i = 0; i < n; i += 2) {
        const float t0 = (float)i / n, t1 = std::min(1.0f, (float)(i + 1) / n);
        dl->AddLine({a.x + (b.x - a.x) * t0, a.y + (b.y - a.y) * t0}, {a.x + (b.x - a.x) * t1, a.y + (b.y - a.y) * t1}, c, t);
    }
}
void dashed_rect(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 c, float t, float dash) {
    dashed(dl, a, {b.x, a.y}, c, t, dash);
    dashed(dl, {b.x, a.y}, b, c, t, dash);
    dashed(dl, b, {a.x, b.y}, c, t, dash);
    dashed(dl, {a.x, b.y}, a, c, t, dash);
}
// a dimension arrow between a and b (heads at both ends)
void dim_arrow(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 c, float sc, bool dash = false) {
    if (dash) dashed(dl, a, b, c, 1.2f * sc, 5 * sc);
    else dl->AddLine(a, b, c, 1.2f * sc);
    const float dx = b.x - a.x, dy = b.y - a.y, l = std::max(1.0f, std::hypot(dx, dy)), ux = dx / l, uy = dy / l, h = 6 * sc, w = 3 * sc;
    dl->AddTriangleFilled(a, {a.x + ux * h - uy * w, a.y + uy * h + ux * w}, {a.x + ux * h + uy * w, a.y + uy * h - ux * w}, c);
    dl->AddTriangleFilled(b, {b.x - ux * h - uy * w, b.y - uy * h + ux * w}, {b.x - ux * h + uy * w, b.y - uy * h - ux * w}, c);
}
}  // namespace

// what a bit's drawing lies on
static void drawing_paper(ImDrawList* dl, ImVec2 a, ImVec2 b, float sc) {
    if (!look_new()) { dl->AddRectFilled(a, b, pal().light ? IM_COL32(228, 231, 236, 255) : IM_COL32(32, 34, 40, 255), 5 * sc); return; }
    ground(dl, a, b, kerf().view0, kerf().view1);
    dl->AddRect(a, b, kerf().line, 0);
}
void draw_tool_profile(ImDrawList* dl, ImVec2 p0, ImVec2 size, const ToolGeom& g0, float sc, bool callouts, const std::string& hl) {
    ToolGeom g = g0;
    if (std::isnan(g.ds) || g.ds <= 0) g.ds = std::isnan(g.dc) ? 3.175 : g.dc;
    if (std::isnan(g.dc) || g.dc <= 0) g.dc = g.ds;
    if (std::isnan(g.lc) || g.lc <= 0) g.lc = 5;
    const double R = g.dc / 2, rs = g.ds / 2;
    const bool v = g.type == "vbit" || g.type == "chamfer";
    const double half = v && !std::isnan(g.angle) && g.angle > 0 ? g.angle / 2 * M_PI / 180 : 0;
    const double rtip = v ? std::max(0.0, (std::isnan(g.tip) ? 0 : g.tip) / 2) : 0;
    const double hcone = v && half > 0 ? (R - rtip) / std::tan(half) : 0;
    // heights (mm above the tip)
    const double lc = g.lc, ls = std::isnan(g.ls) || g.ls < lc ? std::max(lc, hcone) : g.ls;
    const bool so_known = !std::isnan(g.so);
    const double so = so_known ? g.so : std::max(ls, lc) + 8;  // assumed, drawn dashed
    const double ch = std::isnan(g.collar_h) ? 3 : g.collar_h, cd = std::isnan(g.collar_d) ? g.ds * 1.9 : g.collar_d;
    const double nh = std::isnan(g.nut_h) ? 8 : g.nut_h, nd = std::isnan(g.nut_d) ? std::max(cd * 1.6, g.ds * 4) : g.nut_d;
    const double top = so + ch + nh + 2;
    const double rmax = std::max({R, rs, cd / 2, nd / 2});
    // layout: margins for the callouts
    const float ml = (callouts ? 70 : 10) * sc, mr = (callouts ? 150 : 10) * sc, mt = (callouts ? 18 : 6) * sc, mb = (callouts ? 46 : 6) * sc;
    const double k = std::min((size.y - mt - mb) / top, (size.x - ml - mr) / (2 * rmax));
    const float cx = p0.x + ml + (float)((size.x - ml - mr) / 2), base = p0.y + size.y - mb;
    auto X = [&](double r) { return cx + (float)(r * k); };
    auto Y = [&](double z) { return base - (float)(z * k); };
    // the same drawing in both themes; only the callout colours change with the background
    const bool LT = pal().light, K = look_new();
    const ImU32 steel = IM_COL32(150, 156, 166, 255), steel_hi = IM_COL32(205, 210, 218, 255), steel_lo = IM_COL32(95, 100, 110, 255);
    const ImU32 cut_c = IM_COL32(185, 192, 204, 255), edge = K ? IM_COL32(12, 18, 32, 255) : IM_COL32(40, 42, 48, 255),
                dim = K ? pal().draw_dim : LT ? IM_COL32(150, 90, 0, 255) : IM_COL32(255, 205, 90, 255);
    const ImU32 collar_c = IM_COL32(160, 60, 220, 255), nut_c = IM_COL32(245, 125, 30, 255), unk = LT ? IM_COL32(95, 95, 105, 255) : IM_COL32(170, 170, 180, 255);
    auto shaded_rect = [&](double r, double z0, double z1, ImU32 lo, ImU32 hi) {
        if (z1 <= z0 || r <= 0) return;
        const float x0 = X(-r), x1 = X(r), xm = X(0);
        if (K) {  // a ground cylinder: the light a third in from the left, a second thin reflection near the right edge
            const float xl = x0 + (x1 - x0) * 0.32f, xr = x0 + (x1 - x0) * 0.86f;
            dl->AddRectFilledMultiColor({x0, Y(z1)}, {xl, Y(z0)}, lo, hi, hi, lo);
            dl->AddRectFilledMultiColor({xl, Y(z1)}, {xr, Y(z0)}, hi, lo, lo, hi);
            const ImU32 lo2 = mix_col(lo, hi, 0.45f);
            dl->AddRectFilledMultiColor({xr, Y(z1)}, {x1, Y(z0)}, lo, lo2, lo2, lo);
        } else {
        dl->AddRectFilledMultiColor({x0, Y(z1)}, {xm, Y(z0)}, lo, hi, hi, lo);
        dl->AddRectFilledMultiColor({xm, Y(z1)}, {x1, Y(z0)}, hi, lo, lo, hi);
        }
        dl->AddRect({x0, Y(z1)}, {x1, Y(z0)}, edge, 0, 0, 1.0f * sc);
    };
    // shank, from the shoulder to the top (under the collar and the nut)
    shaded_rect(rs, ls, so_known ? so + ch + nh : top - 2, steel_lo, steel_hi);
    // neck between the flutes and the shoulder (when the cutting diameter differs from the shank)
    const double r_at_lc = v ? std::min(R, rtip + lc * std::tan(half)) : R;
    if (ls > lc + 1e-6 || std::fabs(r_at_lc - rs) > 1e-6) {
        const double zt = std::max(ls, lc + 1e-3), cone = std::min(zt - lc, std::fabs(rs - r_at_lc) * 1.2);
        ImVec2 q[4] = {{X(-r_at_lc), Y(lc)}, {X(r_at_lc), Y(lc)}, {X(r_at_lc), Y(zt - cone)}, {X(-r_at_lc), Y(zt - cone)}};
        dl->AddConvexPolyFilled(q, 4, steel);
        ImVec2 c4[4] = {{X(-r_at_lc), Y(zt - cone)}, {X(r_at_lc), Y(zt - cone)}, {X(rs), Y(zt)}, {X(-rs), Y(zt)}};
        dl->AddConvexPolyFilled(c4, 4, steel);
        dl->AddPolyline(c4, 4, edge, ImDrawFlags_Closed, 1.0f * sc);
    }
    // the cutting part
    std::vector<ImVec2> right;  // right half outline from the tip up to lc
    if (g.type == "ball" || g.type == "tapered_ball") {
        const double rb = g.type == "ball" ? R : std::max(0.05, (std::isnan(g.tip) ? g.dc * 0.3 : g.tip) / 2);
        for (int i = 0; i <= 12; ++i) {
            const double a = -M_PI / 2 + i * (M_PI / 2) / 12;
            right.push_back({X(rb * std::cos(a)), Y(rb + rb * std::sin(a))});
        }
        if (g.type == "tapered_ball") right.push_back({X(R), Y(lc)});
        else right.push_back({X(R), Y(lc)});
    } else if (g.type == "bull") {
        const double cr = std::clamp(std::isnan(g.corner) ? R * 0.25 : g.corner, 0.0, R);
        right.push_back({X(0), Y(0)});
        for (int i = 0; i <= 8; ++i) {
            const double a = -M_PI / 2 + i * (M_PI / 2) / 8;
            right.push_back({X(R - cr + cr * std::cos(a)), Y(cr + cr * std::sin(a))});
        }
        right.push_back({X(R), Y(lc)});
    } else if (v) {
        right.push_back({X(rtip), Y(0)});
        if (hcone < lc) { right.push_back({X(R), Y(hcone)}); right.push_back({X(R), Y(lc)}); }
        else right.push_back({X(r_at_lc), Y(lc)});
    } else if (g.type == "drill") {
        const double pa = (std::isnan(g.point) ? 118 : g.point) / 2 * M_PI / 180, hp = R / std::tan(pa);
        right.push_back({X(0), Y(0)});
        right.push_back({X(R), Y(std::min(hp, lc))});
        right.push_back({X(R), Y(lc)});
    } else {  // flat, corn, thread mill
        right.push_back({X(0), Y(0)});
        right.push_back({X(R), Y(0)});
        right.push_back({X(R), Y(lc)});
    }
    std::vector<ImVec2> poly;
    for (auto it = right.rbegin(); it != right.rend(); ++it) poly.push_back({2 * cx - it->x, it->y});
    for (auto& p : right) poly.push_back(p);
    // fill the (convex) cutting outline, shade it, then the flute pattern
    dl->AddConvexPolyFilled(poly.data(), (int)poly.size(), cut_c);
    if (K) {  // the coating: the same film as in the 3D view, gold at the tip, up along the cutting length
        const int n = 28;
        const float ytop = Y(lc), ybot = Y(0), xl = X(-R), xr = X(R);
        // clip band by band; inside each band the outline's own width at that height
        auto half_at = [&](float yy) {
            float hw = 0;
            for (size_t i = 0; i + 1 < right.size(); ++i) {
                const ImVec2 &a = right[i], &b2 = right[i + 1];
                const float lo_ = std::min(a.y, b2.y), hi_ = std::max(a.y, b2.y);
                if (yy < lo_ - 0.01f || yy > hi_ + 0.01f) continue;
                const float t = hi_ - lo_ < 1e-3f ? 1.0f : (yy - a.y) / (b2.y - a.y);
                hw = std::max(hw, a.x + (b2.x - a.x) * std::clamp(t, 0.0f, 1.0f) - cx);
                if (hi_ - lo_ < 1e-3f) hw = std::max(hw, std::max(a.x, b2.x) - cx);
            }
            return hw;
        };
        (void)xl; (void)xr;
        for (int i = 0; i < n; ++i) {
            const float y0 = ytop + (ybot - ytop) * i / n, y1 = ytop + (ybot - ytop) * (i + 1) / n;
            const float h0 = half_at(y0), h1 = half_at(y1), t0 = (ybot - y0) / std::max(1.0f, ybot - ytop);
            const ImU32 c = mix_col(coat_at(1.0f - 0.92f * t0), IM_COL32(214, 222, 232, 255), 0.16f);
            const ImVec2 q[4] = {{cx - h0, y0}, {cx + h0, y0}, {cx + h1, y1}, {cx - h1, y1}};
            if (std::max(h0, h1) > 0.3f) dl->AddConvexPolyFilled(q, 4, c);
        }
    }
    {
        const float x0 = X(-R), x1 = X(R), y0 = Y(lc), y1 = Y(0);
        dl->PushClipRect({x0, y0}, {x1 + 1, y1 + 1}, true);
        dl->AddRectFilledMultiColor({x0, y0}, {X(0), y1}, IM_COL32(0, 0, 0, 70), IM_COL32(255, 255, 255, 30), IM_COL32(255, 255, 255, 30), IM_COL32(0, 0, 0, 70));
        const ImU32 fl = K ? IM_COL32(20, 26, 48, 190) : IM_COL32(70, 76, 88, 200);
        if (g.shape == "corn") {
            const float step = std::max(4.0f * sc, (float)(g.dc * k * 0.35));
            for (float d = -(x1 - x0) - (y1 - y0); d < (x1 - x0) + (y1 - y0); d += step) {
                dl->AddLine({x0 + d, y1}, {x0 + d + (y1 - y0), y0}, fl, 1.0f * sc);
                dl->AddLine({x1 - d, y1}, {x1 - d - (y1 - y0), y0}, fl, 1.0f * sc);
            }
        } else if (g.type == "thread_mill" && !std::isnan(g.pitch) && g.pitch > 0) {
            for (double z = g.pitch / 2; z < lc; z += g.pitch) dl->AddLine({x0, Y(z)}, {x1, Y(z)}, fl, 1.5f * sc);
        } else if (!v) {
            const float step = std::max(6.0f * sc, (float)(g.dc * k * 0.9));
            for (float d = -(y1 - y0); d < (x1 - x0) + (y1 - y0); d += step) dl->AddLine({x0 + d, y1}, {x0 + d + (y1 - y0) * 0.55f, y0}, fl, 1.6f * sc);
        }
        dl->PopClipRect();
    }
    dl->AddPolyline(poly.data(), (int)poly.size(), edge, ImDrawFlags_Closed, 1.2f * sc);
    // stop collar and collet nut: solid when measured, dashed + "not measured" otherwise (the guard treats them as UNCHECKED)
    const bool collar_known = so_known && !std::isnan(g.collar_d);
    const ImVec2 ca{X(-cd / 2), Y(so + ch)}, cb{X(cd / 2), Y(so)};
    if (collar_known) { dl->AddRectFilled(ca, cb, collar_c, 1.5f * sc); dl->AddRect(ca, cb, edge, 1.5f * sc, 0, 1.0f * sc); }
    else dashed_rect(dl, ca, cb, so_known ? collar_c : unk, 1.3f * sc, 4 * sc);
    const bool nut_known = so_known && !std::isnan(g.nut_d);
    const ImVec2 na{X(-nd / 2), Y(so + ch + nh)}, nb{X(nd / 2), Y(so + ch)};
    if (nut_known) { dl->AddRectFilled(na, nb, nut_c, 2 * sc); dl->AddRect(na, nb, edge, 2 * sc, 0, 1.0f * sc); }
    else dashed_rect(dl, na, nb, unk, 1.3f * sc, 4 * sc);
    if (!hl.empty()) {  // the measuring form: one big dimension in the accent colour
        const ImU32 ac = K ? kerf().link : LT ? IM_COL32(190, 80, 0, 255) : IM_COL32(255, 140, 40, 255);
        auto big = [&](ImVec2 a, ImVec2 b2, const char* t, ImVec2 at, int align) {
            dl->AddLine(a, b2, ac, 2.6f * sc);
            dim_arrow(dl, a, b2, ac, sc * 1.6f);
            const ImVec2 ts = ImGui::CalcTextSize(t);
            const float x = align < 0 ? at.x - ts.x - 6 * sc : align > 0 ? at.x + 6 * sc : at.x - ts.x / 2;
            dl->AddRectFilled({x - 3 * sc, at.y - ts.y / 2 - 2}, {x + ts.x + 3 * sc, at.y + ts.y / 2 + 2}, LT ? IM_COL32(255, 255, 255, 235) : IM_COL32(25, 26, 30, 230), 3 * sc);
            dl->AddText({x, at.y - ts.y / 2}, ac, t);
        };
        const float xr = X(rmax) + 20 * sc;
        if (hl == "dc") big({X(-R), Y(0) + 14 * sc}, {X(R), Y(0) + 14 * sc}, v ? "tip width" : "cutting diameter", {X(0), Y(0) + 30 * sc}, 0);
        else if (hl == "lc") big({xr, Y(0)}, {xr, Y(lc)}, "flute length", {xr, Y(lc / 2)}, 1);
        else if (hl == "ds") {
            const double z = std::min(so - 1.5, std::max(ls + 1.5, (ls + so) / 2));
            big({X(-rs), Y(z)}, {X(rs), Y(z)}, "shank diameter", {X(-rmax) - 10 * sc, Y(z)}, -1);
        } else if (hl == "so") big({xr, Y(0)}, {xr, Y(so)}, "stick-out: tip to collar underside", {xr, Y(so / 2)}, 1);
        else if (hl == "collar_d") big({X(-cd / 2), Y(so + ch / 2)}, {X(cd / 2), Y(so + ch / 2)}, "collar diameter", {X(-rmax) - 10 * sc, Y(so + ch / 2)}, -1);
        else if (hl == "collar_h") big({X(cd / 2) + 10 * sc, Y(so)}, {X(cd / 2) + 10 * sc, Y(so + ch)}, "collar height", {X(cd / 2) + 14 * sc, Y(so + ch / 2)}, 1);
        else if (hl == "nut_d") big({X(-nd / 2), Y(so + ch + nh / 2)}, {X(nd / 2), Y(so + ch + nh / 2)}, "collet nut diameter", {X(-rmax) - 10 * sc, Y(so + ch + nh / 2)}, -1);
        else if (hl == "nut_h") big({X(nd / 2) + 10 * sc, Y(so + ch)}, {X(nd / 2) + 10 * sc, Y(so + ch + nh)}, "collet nut height", {X(nd / 2) + 14 * sc, Y(so + ch + nh / 2)}, 1);
    }
    if (!callouts) return;

    // ---- callouts: DS, LS, LC, DC (Makera's names) + SO, angle, tip, corner R, collar, nut (ours)
    char b[96];
    auto label = [&](ImVec2 p, const char* t, ImU32 c, int align) {  // align -1 left of p, 0 centred, 1 right of p
        const ImVec2 ts = ImGui::CalcTextSize(t);
        const float x = align < 0 ? p.x - ts.x - 4 * sc : align > 0 ? p.x + 4 * sc : p.x - ts.x / 2;
        dl->AddRectFilled({x - 2 * sc, p.y - ts.y / 2 - 1}, {x + ts.x + 2 * sc, p.y + ts.y / 2 + 1}, LT ? IM_COL32(255, 255, 255, 215) : IM_COL32(25, 26, 30, 200), 3 * sc);
        dl->AddText({x, p.y - ts.y / 2}, c, t);
    };
    const ImU32 ext = IM_COL32(150, 150, 160, 160);
    // DS across the shank, just under the collar
    {
        const double z = std::min(so - 1.5, std::max(ls + 1.5, (ls + so) / 2));
        dim_arrow(dl, {X(-rs) - 1, Y(z)}, {X(rs) + 1, Y(z)}, dim, sc);
        std::snprintf(b, sizeof b, "DS %s", fmt_mm(g.ds).c_str());
        label({X(-rmax) - 24 * sc, Y(z)}, b, dim, -1);
        dl->AddLine({X(-rmax) - 24 * sc, Y(z)}, {X(-rs), Y(z)}, ext, 1.0f);
    }
    // DC under the tip
    {
        const float y = Y(0) + 16 * sc;
        dl->AddLine({X(-R), Y(0)}, {X(-R), y + 4 * sc}, ext, 1.0f);
        dl->AddLine({X(R), Y(0)}, {X(R), y + 4 * sc}, ext, 1.0f);
        dim_arrow(dl, {X(-R), y}, {X(R), y}, dim, sc);
        std::snprintf(b, sizeof b, "DC %s", fmt_mm(g.dc).c_str());
        label({X(0), y + 16 * sc}, b, dim, 0);
    }
    // LC on the right, LS on the left, SO further right
    {
        const float xr = X(rmax) + 18 * sc;
        dl->AddLine({X(R), Y(lc)}, {xr + 4 * sc, Y(lc)}, ext, 1.0f);
        dl->AddLine({X(R), Y(0)}, {X(rmax) + 66 * sc, Y(0)}, ext, 1.0f);
        dim_arrow(dl, {xr, Y(0)}, {xr, Y(lc)}, dim, sc);
        std::snprintf(b, sizeof b, "LC %s", fmt_mm(g.lc).c_str());
        label({xr, Y(lc / 2)}, b, dim, 1);
        const float xl = X(-rmax) - 18 * sc;
        dl->AddLine({X(-rs), Y(ls)}, {xl - 4 * sc, Y(ls)}, ext, 1.0f);
        dl->AddLine({X(-R), Y(0)}, {xl - 4 * sc, Y(0)}, ext, 1.0f);
        dim_arrow(dl, {xl, Y(0)}, {xl, Y(ls)}, dim, sc, std::isnan(g0.ls));
        std::snprintf(b, sizeof b, "LS %s", std::isnan(g0.ls) ? "?" : fmt_mm(g0.ls).c_str());
        label({xl, Y(ls / 2)}, b, dim, -1);
        const float xs = X(rmax) + 62 * sc;
        dl->AddLine({X(cd / 2), Y(so)}, {xs + 4 * sc, Y(so)}, ext, 1.0f);
        dim_arrow(dl, {xs, Y(0)}, {xs, Y(so)}, so_known ? (LT ? IM_COL32(0, 100, 160, 255) : IM_COL32(120, 220, 255, 255)) : unk, sc, !so_known);
        std::snprintf(b, sizeof b, so_known ? "SO %s" : "SO ~ LS (assumed)", fmt_mm(g.so).c_str());
        label({xs, Y(so / 2)}, b, so_known ? (LT ? IM_COL32(0, 100, 160, 255) : IM_COL32(120, 220, 255, 255)) : unk, 1);
    }
    // angle, tip, corner radius, pitch
    if (v && half > 0) {
        std::snprintf(b, sizeof b, "%.0f\xC2\xB0", g.angle);
        const float r = 22 * sc;
        const ImVec2 apex{X(0), Y(-rtip / std::tan(half))};
        for (int s = -1; s <= 1; s += 2) dl->AddLine(apex, {apex.x + s * r * (float)std::sin(half), apex.y - r * (float)std::cos(half)}, ext, 1.0f);
        dl->PathArcTo(apex, r * 0.8f, (float)(-M_PI / 2 - half), (float)(-M_PI / 2 + half), 12);
        dl->PathStroke(dim, 0, 1.2f * sc);
        label({X(0), apex.y - r - 8 * sc}, b, dim, 0);
        std::snprintf(b, sizeof b, "tip %s", fmt_mm(g.tip).c_str());
        label({X(-R) - 6 * sc, Y(0) - 2 * sc}, b, dim, -1);
    }
    if (g.type == "bull" || g.type == "ball") {
        std::snprintf(b, sizeof b, "R%s", fmt_mm(g.type == "ball" ? R : g.corner).c_str());
        label({X(R) + 4 * sc, Y(std::min(lc, R) * 0.5)}, b, dim, 1);
    }
    if (g.type == "tapered_ball") label({X(R) + 4 * sc, Y(lc * 0.6)}, std::isnan(g.taper) ? "taper not measured" : (fmt_mm(g.taper) + "\xC2\xB0 taper").c_str(), std::isnan(g.taper) ? unk : dim, 1);
    if (g.type == "thread_mill") label({X(R) + 4 * sc, Y(lc * 0.7)}, std::isnan(g.pitch) ? "pitch ?" : ("pitch " + fmt_mm(g.pitch)).c_str(), dim, 1);
    if (g.type == "drill") label({X(R) + 4 * sc, Y(R * 0.3)}, std::isnan(g.point) ? "118\xC2\xB0 point (assumed)" : (fmt_mm(g.point) + "\xC2\xB0 point").c_str(), std::isnan(g.point) ? unk : dim, 1);
    // collar and nut labels
    if (collar_known) std::snprintf(b, sizeof b, "collar \xC3\x98%s x %s", fmt_mm(g.collar_d).c_str(), fmt_mm(g.collar_h).c_str());
    else std::snprintf(b, sizeof b, "collar not measured");
    label({X(std::max(cd, nd) / 2) + 6 * sc, Y(so + ch / 2)}, b, collar_known ? (LT ? IM_COL32(110, 30, 170, 255) : IM_COL32(205, 150, 255, 255)) : unk, 1);
    if (nut_known) std::snprintf(b, sizeof b, "collet nut \xC3\x98%s x %s", fmt_mm(g.nut_d).c_str(), fmt_mm(g.nut_h).c_str());
    else std::snprintf(b, sizeof b, "collet nut not measured");
    label({X(nd / 2) + 6 * sc, Y(so + ch + nh * 0.75)}, b, nut_known ? (LT ? IM_COL32(160, 70, 0, 255) : IM_COL32(255, 175, 100, 255)) : unk, 1);
}

// ---- 3D spin view: the same tool assembly the simulator draws, in its own framebuffer ---------------------
struct ToolLibraryUi::Spin {
    GLuint fbo = 0, tex = 0, rbo = 0;
    int w = 0, h = 0;
    Renderer r;
    KerfGL k;
    bool inited = false;
    MeshBuffer mesh;
    std::string key;
    float height = 30, radius = 5, angle = 0;
    ~Spin() {
        mesh.release();
        if (fbo) glDeleteFramebuffers(1, &fbo);
        if (tex) glDeleteTextures(1, &tex);
        if (rbo) glDeleteRenderbuffers(1, &rbo);
    }
    void ensure(int W, int H) {
        if (!inited) { r.init(); k.init(); inited = true; }
        if (W == w && H == h && fbo) return;
        w = W; h = H;
        if (!fbo) { glGenFramebuffers(1, &fbo); glGenTextures(1, &tex); glGenRenderbuffers(1, &rbo); }
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glBindRenderbuffer(GL_RENDERBUFFER, rbo);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rbo);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }
    // revolve the tool's profile (cutting part, shank, collar, nut) like the simulator's tool
    void build(const z1::Tool& t) {
        mesh.release();
        struct Pt { float r, h; Vec3 c; };
        const Vec3 cut{0.78f, 0.80f, 0.84f}, shank{0.62f, 0.64f, 0.68f}, collar{0.62f, 0.30f, 0.85f}, nut{0.95f, 0.55f, 0.20f};
        std::vector<Pt> p;
        const float fl = (float)std::max(t.flute, t.cut_h(t.r_cut) + 0.1);
        const bool K = look_new();
        auto coated = [&](float h) {
            if (!K) return cut;
            const ImVec4 c = ImGui::ColorConvertU32ToFloat4(coat_at(1.0f - 0.92f * std::clamp(h / std::max(0.5f, fl), 0.0f, 1.0f)));
            return Vec3{c.x * 0.80f + 0.18f, c.y * 0.80f + 0.18f, c.z * 0.80f + 0.18f};
        };
        for (int i = 0; i <= 12; ++i) {
            const float rr = (float)(t.r_cut * i / 12);
            p.push_back({rr, (float)t.cut_h(rr), coated((float)t.cut_h(rr))});
        }
        if (const float h0 = (float)t.cut_h(t.r_cut); K)
            for (int i = 1; i < 12; ++i) p.push_back({(float)t.r_cut, h0 + (fl - h0) * i / 12, coated(h0 + (fl - h0) * i / 12)});
        const size_t n_cut = p.size();
        p.push_back({(float)t.r_cut, fl, coated(fl)});
        p.push_back({(float)t.shank_r, fl, shank});
        const float so = std::isnan(t.stickout) ? fl + 12.0f : (float)t.stickout;
        p.push_back({(float)t.shank_r, so, shank});
        float top = so;
        if (!std::isnan(t.stickout)) {
            const float cr = std::isnan(t.collar_r) ? (float)t.shank_r : (float)t.collar_r, chh = std::isnan(t.collar_h) ? 3.0f : (float)t.collar_h;
            p.push_back({cr, so, collar});
            p.push_back({cr, so + chh, collar});
            top = so + chh;
            if (!std::isnan(t.nut_r) && !std::isnan(t.nut_bottom)) {
                const float nh = std::isnan(t.nut_h) ? 8.0f : (float)t.nut_h;
                p.push_back({(float)t.nut_r, (float)t.nut_bottom, nut});
                p.push_back({(float)t.nut_r, (float)t.nut_bottom + nh, nut});
                top = (float)t.nut_bottom + nh;
            }
        }
        std::vector<float> vtx;
        std::vector<uint32_t> idx;
        const int seg = 40;
        for (size_t k = 0; k + 1 < p.size(); ++k) {
            const Pt &a = p[k], &b = p[k + 1];
            const float dr = b.r - a.r, dh = b.h - a.h, ln = std::sqrt(dr * dr + dh * dh);
            if (ln < 1e-6f) continue;
            const float nr = dh / ln, nz = -dr / ln;
            const uint32_t base = (uint32_t)(vtx.size() / 9);
            for (int s = 0; s <= seg; ++s) {
                const float ang = 2.0f * 3.14159265f * s / seg, c = std::cos(ang), sn = std::sin(ang);
                for (const Pt* q : {&a, &b}) {
                    const Vec3 cc = K && k < n_cut ? q->c : b.c;  // the coating runs on without steps
                    vtx.insert(vtx.end(), {q->r * c, q->r * sn, q->h, nr * c, nr * sn, nz, cc.x, cc.y, cc.z});
                }
            }
            for (int s = 0; s < seg; ++s) {
                const uint32_t i0 = base + 2 * s;
                idx.insert(idx.end(), {i0, i0 + 2, i0 + 3, i0, i0 + 3, i0 + 1});
            }
        }
        mesh.upload(vtx, idx);
        height = std::max(5.0f, top);
        radius = 0;
        for (auto& q : p) radius = std::max(radius, q.r);
    }
    void render(float dt) {
        angle += dt * 0.9f;
        GLint vp[4];
        glGetIntegerv(GL_VIEWPORT, vp);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glViewport(0, 0, w, h);
        glClearColor(pal().lib_view_bg[0], pal().lib_view_bg[1], pal().lib_view_bg[2], 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        const Vec3 target{0, 0, height / 2};
        const float dist = std::max(height, radius * 4) * 1.6f;
        const Vec3 eye{target.x + dist * std::cos(angle) * 0.95f, target.y + dist * std::sin(angle) * 0.95f, target.z + dist * 0.3f};
        const Mat4 m = Mat4::perspective(0.6f, (float)w / h, 0.5f, dist * 10) * Mat4::look_at(eye, target, {0, 0, 1});
        if (look_new() && k.ok()) {
            const Kerf& kf = kerf();
            const ImVec4 a = ImGui::ColorConvertU32ToFloat4(kf.view0), b = ImGui::ColorConvertU32ToFloat4(kf.view1);
            k.backdrop(&a.x, &b.x);
            OrbitCamera oc;  // the same eye as `m`: the light and the shine depend on it
            oc.target = target;
            oc.yaw = angle;
            oc.pitch = std::atan2(0.3f, 0.95f);
            oc.distance = dist * std::hypot(0.95f, 0.3f);
            KerfGL::Solid S;
            S.vp = m;
            S.cam = &oc;
            S.surface = Surface::Steel;
            S.light = pal().light;
            k.begin(S);
        } else
        r.begin_lit(m, normalize(eye - target + Vec3{0, 0, dist}), 1.0f);
        mesh.draw();
        glDisable(GL_DEPTH_TEST);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(vp[0], vp[1], vp[2], vp[3]);
    }
};

// ---- the window ---------------------------------------------------------------------------------------------
ToolLibraryUi::ToolLibraryUi(AppState& st) : s(st) {}
ToolLibraryUi::~ToolLibraryUi() = default;

void ToolLibraryUi::open(int op_index) {
    m_open = true;
    m_focus = true;
    m_op = op_index;
    m_only_fitting = op_index >= 0;
    if (op_index >= 0 && op_index < (int)s.ops.size() && s.ops[op_index].tool >= 0) {
        m_sel_id = s.tools[s.ops[op_index].tool].id;
        m_group = {"*all"};
        m_scroll_to_sel = true;
    } else if (m_group.empty()) m_group = {"*all"};
}

int ToolLibraryUi::selected() const { return s.find_tool(m_sel_id); }

std::vector<std::string> ToolLibraryUi::group_of(int i) const {
    if (i < 0 || i >= (int)s.tools.size()) return {};
    const auto& t = s.tools[i];
    if (!t.group.empty()) return t.group;
    if (t.user) return {"Custom Tools"};
    if (t.own_entry) return {"Burin bits"};
    return {"Ungrouped"};
}

bool ToolLibraryUi::is_user_group(const std::vector<std::string>& g) const { return !g.empty() && g[0] == "Custom Tools"; }

z1::Json& ToolLibraryUi::user_tools() {
    for (auto& kv : s.user_lib.obj)
        if (kv.first == "tools") return kv.second;
    z1::Json a;
    a.t = z1::Json::T::Arr;
    return *z1::json_set(s.user_lib, "tools", a);
}
z1::Json* ToolLibraryUi::user_entry(const std::string& id) {
    for (auto& e : user_tools().arr)
        if (js(e, "id") == id) return &e;
    return nullptr;
}
z1::Json ToolLibraryUi::editable_copy(int i) {
    const z1::Json* e = s.tool_entry(i);
    z1::Json c = e ? *e : z1::Json{};
    if (c.t != z1::Json::T::Obj) { c = z1::Json{}; c.t = z1::Json::T::Obj; }
    // a measured entry has no presets of its own: carry its Makera twin's, so feed edits have a table to start from
    if (!c.get("presets") && s.raw_makera.t == z1::Json::T::Obj)
        if (const z1::Json* arr = s.raw_makera.get("tools"))
            for (auto& m : arr->arr)
                if (!js(c, "makera_id").empty() && js(m, "makera_id") == js(c, "makera_id"))
                    if (const z1::Json* ps = m.get("presets")) z1::json_set(c, "presets", *ps);
    // measured data of the twin (stick-out, collar, holder) is kept on a copy of a Makera bit
    if (!js(c, "makera_id").empty() && std::isnan(jn(&c, "stickout")))
        if (const z1::Json* arr = s.raw_measured.get("tools"))
            for (auto& m : arr->arr)
                if (js(m, "makera_id") == js(c, "makera_id")) {
                    for (const char* k : {"stickout", "stickout_example", "collar", "holder"})
                        if (const z1::Json* v = m.get(k)) z1::json_set(c, k, *v);
                }
    if (!c.get("group") || c.get("group")->t != z1::Json::T::Arr) {
        z1::Json g;
        g.t = z1::Json::T::Arr;
        for (auto& p : group_of(i)) g.arr.push_back(z1::json_str(p));
        z1::json_set(c, "group", g);
    }
    z1::json_set(c, "user", z1::json_bool(true));
    return c;
}
void ToolLibraryUi::put_user_entry(const z1::Json& e) {
    const std::string id = js(e, "id");
    if (z1::Json* u = user_entry(id)) *u = e;
    else user_tools().arr.push_back(e);
}
void ToolLibraryUi::commit(const std::string& label) {
    ++s.user_lib_version;
    s.rebuild_tools();
    std::string err;
    if (!s.save_user_lib(err)) message = "Tool library not saved: " + err;
    undo_label = label;
}
std::string ToolLibraryUi::new_id() const {
    static int n = 0;
    const auto t = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    return "user_" + std::to_string(t) + "_" + std::to_string(++n);
}
static z1::Json& list_of(z1::Json& lib, const char* key) {
    for (auto& kv : lib.obj)
        if (kv.first == key) return kv.second;
    z1::Json a;
    a.t = z1::Json::T::Arr;
    return *z1::json_set(lib, key, a);
}
void ToolLibraryUi::touch_recent(const std::string& id) {
    auto& r = list_of(s.user_lib, "recent").arr;
    r.erase(std::remove_if(r.begin(), r.end(), [&](const z1::Json& v) { return v.str == id; }), r.end());
    r.insert(r.begin(), z1::json_str(id));
    if (r.size() > 12) r.resize(12);
    std::string err;
    s.save_user_lib(err);  // not an undo step (it only orders the Recent list)
}
bool ToolLibraryUi::is_favorite(const std::string& id) const {
    if (const z1::Json* f = s.user_lib.get("favorites"))
        for (auto& v : f->arr)
            if (v.str == id) return true;
    return false;
}
void ToolLibraryUi::toggle_favorite(const std::string& id) {
    auto& f = list_of(s.user_lib, "favorites").arr;
    auto it = std::find_if(f.begin(), f.end(), [&](const z1::Json& v) { return v.str == id; });
    if (it != f.end()) f.erase(it);
    else f.push_back(z1::json_str(id));
    std::string err;
    s.save_user_lib(err);
}

bool ToolLibraryUi::is_owned(int i) const { return i >= 0 && i < (int)s.tools.size() && s.tools[i].owned; }

void ToolLibraryUi::toggle_owned(int i) {
    if (i < 0 || i >= (int)s.tools.size()) return;
    const std::string id = s.tools[i].id, nm = s.tools[i].name;
    const bool on = !s.tools[i].owned;
    auto& arr = list_of(s.user_lib, "owned").arr;
    arr.erase(std::remove_if(arr.begin(), arr.end(), [&](const z1::Json& v) { return v.str == id; }), arr.end());
    if (on) arr.push_back(z1::json_str(id));
    commit((on ? "Mark owned: " : "Not owned: ") + nm);
    message = on ? nm + " marked as yours: recommendations use it." : nm + " is no longer marked as yours.";
}

std::vector<int> ToolLibraryUi::visible_tools() {
    std::vector<int> r;
    std::vector<std::string> rec, fav;
    if (const z1::Json* a = s.user_lib.get("recent")) for (auto& v : a->arr) rec.push_back(v.str);
    if (const z1::Json* a = s.user_lib.get("favorites")) for (auto& v : a->arr) fav.push_back(v.str);
    const bool picking = m_op >= 0 && m_op < (int)s.ops.size();
    for (int i = 0; i < (int)s.tools.size(); ++i) {
        const auto& t = s.tools[i];
        if (!m_group.empty()) {
            if (m_group[0] == "*owned") { if (!t.owned) continue; }
            else if (m_group[0] == "*recent") { if (std::find(rec.begin(), rec.end(), t.id) == rec.end()) continue; }
            else if (m_group[0] == "*fav") { if (std::find(fav.begin(), fav.end(), t.id) == fav.end()) continue; }
            else if (m_group[0] != "*all") {
                const auto g = group_of(i);
                if (g.size() < m_group.size() || !std::equal(m_group.begin(), m_group.end(), g.begin())) continue;
            }
        }
        if (picking && m_only_fitting && !s.tool_fits(s.ops[m_op], i)) continue;
        if (m_only_owned && !t.owned) continue;
        if (!m_search.empty() && !icontains(t.name, m_search) && !icontains(t.type, m_search) && !icontains(path_text(group_of(i)), m_search)) continue;
        r.push_back(i);
    }
    if (!m_group.empty() && m_group[0] == "*recent")  // most recent first
        std::sort(r.begin(), r.end(), [&](int a, int b) {
            return std::find(rec.begin(), rec.end(), s.tools[a].id) < std::find(rec.begin(), rec.end(), s.tools[b].id);
        });
    if (m_sort_col >= 0) {
        auto key = [&](int i) -> std::string {
            const auto& t = s.tools[i];
            char b[64];
            switch (m_sort_col) {
                case 0: return t.name;
                case 1: std::snprintf(b, sizeof b, "%06d", t.number); return b;
                case 2: return t.type;
                case 3: std::snprintf(b, sizeof b, "%012.4f", t.diameter); return b;
                case 4: return path_text(group_of(i));
                case 5: std::snprintf(b, sizeof b, "%04d", t.atc_slot); return b;
                case 6: return std::isnan(t.stickout) ? "0" : "1";
                case 7: return t.owned ? "1" : "0";
            }
            return t.name;
        };
        std::stable_sort(r.begin(), r.end(), [&](int a, int b) { return m_sort_asc ? key(a) < key(b) : key(b) < key(a); });
    }
    return r;
}

void ToolLibraryUi::tree(float sc) {
    ImGui::TextDisabled("Tool group");
    // group paths: Makera's (in its order), then ours
    std::vector<std::vector<std::string>> paths;
    std::map<std::string, int> count;  // path text -> tools
    if (const z1::Json* gs = s.raw_makera.get("groups"))
        for (auto& g : gs->arr)
            if (const z1::Json* p = g.get("path")) {
                std::vector<std::string> v;
                for (auto& x : p->arr) v.push_back(x.str);
                paths.push_back(v);
            }
    auto add_path = [&](const std::vector<std::string>& g) {
        for (size_t n = 1; n <= g.size(); ++n) {
            std::vector<std::string> pre(g.begin(), g.begin() + n);
            if (std::find(paths.begin(), paths.end(), pre) == paths.end()) paths.push_back(pre);
        }
    };
    for (int i = 0; i < (int)s.tools.size(); ++i) {
        const auto g = group_of(i);
        add_path(g);
        for (size_t n = 1; n <= g.size(); ++n) count[path_text(std::vector<std::string>(g.begin(), g.begin() + n))]++;
    }
    add_path({"Custom Tools"});
    if (const z1::Json* ug = s.user_lib.get("groups"))
        for (auto& g : ug->arr) {
            std::vector<std::string> v;
            for (auto& x : g.arr) v.push_back(x.str);
            if (!v.empty()) add_path(v);
        }
    // top-level order: Makera's groups first, Custom Tools last
    std::vector<std::string> tops;
    for (auto& p : paths)
        if (p.size() == 1 && std::find(tops.begin(), tops.end(), p[0]) == tops.end() && p[0] != "Custom Tools") tops.push_back(p[0]);
    tops.push_back("Custom Tools");
    auto sel_row = [&](const char* label, const std::vector<std::string>& g, int n, bool leaf, int depth) {
        ImGui::PushID(path_text(g).c_str());
        ImGuiTreeNodeFlags fl = ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_OpenOnArrow | (m_group == g ? ImGuiTreeNodeFlags_Selected : 0);
        if (leaf) fl |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
        else fl |= ImGuiTreeNodeFlags_DefaultOpen;
        char b[160];
        std::snprintf(b, sizeof b, "%s  (%d)", label, n);
        const bool open = ImGui::TreeNodeEx("##g", fl, "%s", b);
        if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen()) m_group = g;
        ImGui::PopID();
        (void)depth;
        return open && !leaf;
    };
    std::vector<std::string> rec, fav;
    if (const z1::Json* a = s.user_lib.get("recent")) for (auto& v : a->arr) rec.push_back(v.str);
    if (const z1::Json* a = s.user_lib.get("favorites")) for (auto& v : a->arr) fav.push_back(v.str);
    auto special = [&](const char* label, const char* key, int n) {
        const std::vector<std::string> g{key};
        if (ImGui::Selectable((std::string(label) + "  (" + std::to_string(n) + ")").c_str(), m_group == g)) m_group = g;
        dev_rect(std::string("lib_") + (key + 1));
    };
    {
        int own = 0;
        for (auto& t : s.tools) own += t.owned;
        special("My bits", "*owned", own);  // at the top of the tree
        tip("The bits you own (ticked Owned, or measured). Recommendations come from these.");
    }
    special("Recent", "*recent", (int)rec.size());
    special("Favorites", "*fav", (int)fav.size());
    special("All tools", "*all", (int)s.tools.size());
    ImGui::Separator();
    for (auto& top : tops) {
        std::vector<std::string> kids;
        for (auto& p : paths)
            if (p.size() == 2 && p[0] == top && std::find(kids.begin(), kids.end(), p[1]) == kids.end()) kids.push_back(p[1]);
        if (sel_row(top.c_str(), {top}, count[top], kids.empty(), 0)) {
            for (auto& k : kids) sel_row(k.c_str(), {top, k}, count[top + " / " + k], true, 1);
            ImGui::TreePop();
        }
    }
}

void ToolLibraryUi::toolbar(float sc) {
    const int i = selected();
    const bool picking = m_op >= 0;
    (void)picking;
    auto btn = [&](const char* id, Icon ic, const char* label, const char* tt, bool enabled) {
        ImGui::BeginDisabled(!enabled);
        const bool r = ImGui::Button((std::string("      ") + label + id).c_str(), {0, 0});
        const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        draw_icon(ImGui::GetWindowDrawList(), ic, {a.x + 14 * sc, (a.y + b.y) / 2}, ImGui::GetTextLineHeight() * 0.9f,
                  ImGui::GetColorU32(enabled ? ImGuiCol_Text : ImGuiCol_TextDisabled));
        dev_rect(std::string("lib_") + (id + 2));  // lib_add, lib_edit, lib_dup, ...
        ImGui::EndDisabled();
        if (enabled) tip(tt);
        else why_off(true, label, std::string(label) + " is off: select a bit in the table first" +
                                      (std::string(label) == "Paste" ? " (or copy one)." : "."));
        ImGui::SameLine();
        return r && enabled;
    };
    if (btn("##add", Icon::Plus, "Add", "Add your own tool (in the selected group of yours, else Custom Tools).", true)) {
        m_edit = z1::Json{};
        m_edit.t = z1::Json::T::Obj;
        z1::json_set(m_edit, "id", z1::json_str(new_id()));
        z1::json_set(m_edit, "name", z1::json_str("My 3.175 mm flat end mill"));
        z1::json_set(m_edit, "type", z1::json_str("flat"));
        z1::json_set(m_edit, "tip_diameter", z1::json_num(3.175));
        z1::json_set(m_edit, "shank_diameter", z1::json_num(3.175));
        z1::json_set(m_edit, "cutting_length", z1::json_num(12));
        z1::json_set(m_edit, "shoulder_length", z1::json_num(15));
        z1::Json g;
        g.t = z1::Json::T::Arr;
        for (auto& p : (is_user_group(m_group) ? m_group : std::vector<std::string>{"Custom Tools"})) g.arr.push_back(z1::json_str(p));
        z1::json_set(m_edit, "group", g);
        z1::json_set(m_edit, "user", z1::json_bool(true));
        m_edit_new = true;
        m_edit_open = true;
    }
    if (btn("##edit", Icon::Pencil, "Edit", "Edit the selected tool; the change is saved in your own library (Makera's file is never changed).", i >= 0)) {
        m_edit = editable_copy(i);
        m_edit_src_id = s.tools[i].id;
        m_edit_new = false;
        m_edit_open = true;
    }
    if (btn("##dup", Icon::Duplicate, "Duplicate", "Make a copy of the selected tool in the same group.", i >= 0)) {
        z1::Json c = editable_copy(i);
        const std::string nm = js(c, "name") + " (copy)";
        z1::json_set(c, "id", z1::json_str(new_id()));
        z1::json_set(c, "name", z1::json_str(nm));
        put_user_entry(c);
        m_sel_id = js(c, "id");
        commit("Duplicate tool " + js(c, "name"));
    }
    if (btn("##copy", Icon::Copy, "Copy", "Copy the selected tool (Paste puts it in the selected group).", i >= 0)) {
        m_clip = z1::json_dump(editable_copy(i), -1);
        ImGui::SetClipboardText(m_clip.c_str());
        message = "Copied " + s.tools[i].name + ".";
    }
    if (btn("##paste", Icon::Paste, "Paste", "Paste the copied tool into the selected group.", !m_clip.empty())) {
        try {
            z1::Json c = z1::parse_json(m_clip);
            z1::json_set(c, "id", z1::json_str(new_id()));
            if (s.find_tool(js(c, "id")) >= 0 || true) z1::json_set(c, "name", z1::json_str(js(c, "name") + " (pasted)"));
            if (!m_group.empty() && m_group[0][0] != '*') {
                z1::Json g;
                g.t = z1::Json::T::Arr;
                for (auto& p : m_group) g.arr.push_back(z1::json_str(p));
                z1::json_set(c, "group", g);
            }
            z1::json_set(c, "user", z1::json_bool(true));
            put_user_entry(c);
            m_sel_id = js(c, "id");
            commit("Paste tool " + js(c, "name"));
        } catch (...) {
            message = "Nothing usable to paste.";
        }
    }
    if (btn("##del", Icon::Trash, "Delete", "Delete the selected tool (asks first if a toolpath uses it). Undo brings it back.", i >= 0)) {
        if (tool_in_use && tool_in_use(s.tools[i].id)) m_del_open = true;
        else {
            const std::string id = s.tools[i].id, nm = s.tools[i].name;
            // a tool of ours goes away; a Makera / measured bit is hidden (its file stays as it is)
            auto& arr = user_tools().arr;
            arr.erase(std::remove_if(arr.begin(), arr.end(), [&](const z1::Json& e) { return js(e, "id") == id; }), arr.end());
            bool raw = false;
            for (const z1::Json* lib : {&s.raw_makera, &s.raw_measured})
                if (const z1::Json* a = lib->get("tools"))
                    for (auto& e : a->arr) raw |= js(e, "id") == id;
            if (raw) list_of(s.user_lib, "hidden").arr.push_back(z1::json_str(id));
            m_sel_id.clear();
            commit("Delete tool " + nm);
        }
    }
    ImGui::NewLine();
}

void ToolLibraryUi::table(float sc, float h) {
    const std::vector<int> rows = visible_tools();
    const bool picking = m_op >= 0 && m_op < (int)s.ops.size();
    const ImGuiTableFlags fl = ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Sortable |
                               ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchProp;
    if (!ImGui::BeginTable("##tools", 9, fl, {-1, h})) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch, 3.2f);
    ImGui::TableSetupColumn("Number", ImGuiTableColumnFlags_WidthStretch, 0.7f);
    ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthStretch, 1.0f);
    ImGui::TableSetupColumn("Diameter (DC)", ImGuiTableColumnFlags_WidthStretch, 1.0f);
    ImGui::TableSetupColumn("Tool group", ImGuiTableColumnFlags_WidthStretch, 1.8f);
    ImGui::TableSetupColumn("ATC slot", ImGuiTableColumnFlags_WidthStretch, 0.7f);
    ImGui::TableSetupColumn("Measured?", ImGuiTableColumnFlags_WidthStretch, 0.8f);
    ImGui::TableSetupColumn("Owned", ImGuiTableColumnFlags_WidthStretch, 0.6f);
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_NoSort, 22 * sc);
    ImGui::TableHeadersRow();
    if (ImGuiTableSortSpecs* ss = ImGui::TableGetSortSpecs())
        if (ss->SpecsDirty && ss->SpecsCount > 0) {
            m_sort_col = ss->Specs[0].ColumnIndex;
            m_sort_asc = ss->Specs[0].SortDirection == ImGuiSortDirection_Ascending;
            ss->SpecsDirty = false;
        }
    ImGuiListClipper clip;
    clip.Begin((int)rows.size());
    if (m_scroll_to_sel)
        for (int ri = 0; ri < (int)rows.size(); ++ri)
            if (s.tools[rows[ri]].id == m_sel_id) clip.IncludeItemByIndex(ri);
    while (clip.Step())
        for (int ri = clip.DisplayStart; ri < clip.DisplayEnd; ++ri) {
            const int i = rows[ri];
            const auto& t = s.tools[i];
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::PushID(t.id.c_str());
            const std::string warn = picking && reach ? reach(m_op, i) : std::string();
            if (!warn.empty()) {
                icon_inline(Icon::Warn, ImGui::GetColorU32(kWarn));
            }
            if (m_scroll_to_sel && m_sel_id == t.id) { ImGui::SetScrollHereY(0.3f); m_scroll_to_sel = false; }
            if (ImGui::Selectable(t.name.c_str(), m_sel_id == t.id, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick | ImGuiSelectableFlags_AllowOverlap)) {
                m_sel_id = t.id;
                if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && picking) select_for_op(i);
            }
            if (ri == clip.DisplayStart && ri == 0) dev_rect("lib_row0");
            if (!warn.empty()) tip(warn.c_str());
            ImGui::TableNextColumn();
            if (t.number > 0) ImGui::Text("%d", t.number);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(type_label(t.type, ""));
            ImGui::TableNextColumn();
            ImGui::Text("%.4g", t.diameter);
            ImGui::TableNextColumn();
            const auto g = group_of(i);
            ImGui::TextUnformatted(g.empty() ? "" : g.back().c_str());
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", path_text(g).c_str());
            ImGui::TableNextColumn();
            if (t.atc_slot > 0) ImGui::Text("%d", t.atc_slot);
            else ImGui::TextDisabled("-");
            ImGui::TableNextColumn();
            if (!std::isnan(t.stickout)) icon_inline(Icon::Check, ImGui::GetColorU32(kOk));
            else ImGui::TextDisabled("no");
            ImGui::TableNextColumn();
            {
                bool own = t.owned;
                const bool implied = t.measured && !own;  // never true: measured counts as owned
                (void)implied;
                ImGui::BeginDisabled(t.measured);
                if (ImGui::Checkbox("##own", &own)) toggle_owned(i);
                ImGui::EndDisabled();
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    ImGui::SetTooltip("%s", t.measured ? "Measured bits count as yours." : "Tick the bits you own: recommendations come from these.");
                if (ri < 40) dev_rect("own_" + t.id);
            }
            ImGui::TableNextColumn();
            const bool fav = is_favorite(t.id);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0, 0, 0, 0});
            if (icon_button("##fav", fav ? Icon::StarOn : Icon::Star, fav ? "Remove from Favorites" : "Add to Favorites", false, 20 * sc)) toggle_favorite(t.id);
            ImGui::PopStyleColor();
            ImGui::PopID();
        }
    ImGui::EndTable();
}

void ToolLibraryUi::feeds(float sc, float h) {
    const int i = selected();
    ImGui::TextDisabled("Tool properties: feeds per material%s", i >= 0 ? "" : " (select a tool)");
    if (i < 0) return;
    z1::Json c = editable_copy(i);  // the presets (a measured bit shows its Makera twin's)
    const z1::Json* ps = c.get("presets");
    ImGui::SameLine();
    // copy feeds from another tool
    ImGui::SetNextItemWidth(200 * sc);
    if (ImGui::BeginCombo("##copyfrom", "Copy feeds from...", ImGuiComboFlags_HeightLarge)) {
        static std::string f;
        if (ImGui::IsWindowAppearing()) f.clear();
        ImGui::InputTextWithHint("##cff", "search", &f);
        for (int k = 0; k < (int)s.tools.size(); ++k) {
            if (k == i || !icontains(s.tools[k].name, f)) continue;
            if (ImGui::Selectable((s.tools[k].name + "##cf" + s.tools[k].id).c_str())) {
                z1::Json src = editable_copy(k);
                if (const z1::Json* sp = src.get("presets")) {
                    z1::json_set(c, "presets", *sp);
                    put_user_entry(c);
                    commit("Copy feeds to " + s.tools[i].name);
                    message = "Feeds copied from " + s.tools[k].name + ".";
                }
            }
        }
        ImGui::EndCombo();
    }
    tip("Take every material's feeds from another tool.");
    const ImGuiTableFlags fl = ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchSame;
    if (!ImGui::BeginTable("##feeds", 6, fl, {-1, h})) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    for (const char* hd : {"Material", "Spindle speed", "Feed rate", "Plunge rate", "Stepdown", "Stepover"}) ImGui::TableSetupColumn(hd);
    ImGui::TableHeadersRow();
    bool changed = false;
    z1::Json presets = ps ? *ps : z1::Json{};
    if (presets.t != z1::Json::T::Obj) { presets = z1::Json{}; presets.t = z1::Json::T::Obj; }
    const std::string cur = s.materials[std::max(0, s.material)];
    std::vector<std::string> order{cur};  // the stock material first (it is the row the toolpath uses)
    for (auto& m : s.materials) if (m != cur) order.push_back(m);
    for (auto& m : order) {
        ImGui::TableNextRow();
        const bool here = m == cur;
        if (here) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, look_new() ? (kerf().maple & 0x00FFFFFF) | (pal().light ? 0x66000000 : 0x2E000000)
                                                                              : ImGui::GetColorU32(ImVec4{0.93f, 0.42f, 0.13f, 0.35f}));
        ImGui::TableNextColumn();
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(m.c_str());
        if (here) { ImGui::SameLine(); ImGui::TextColored(look_new() ? ImGui::ColorConvertU32ToFloat4(kerf().link) : kAccentHi, "(stock)"); }
        z1::Json* p = nullptr;
        for (auto& kv : presets.obj) if (kv.first == m) p = &kv.second;
        static const char* keys[5] = {"rpm", "feed", "plunge_feed", "stepdown", "stepover"};
        for (int k = 0; k < 5; ++k) {
            ImGui::TableNextColumn();
            double v = p ? jn(p, keys[k]) : NAN;
            double ed = std::isnan(v) ? 0 : v;
            ImGui::PushID((m + keys[k]).c_str());
            ImGui::SetNextItemWidth(-1);
            ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4{0, 0, 0, 0});
            number_field("##v", &ed, k < 3 ? "%.0f" : "%.3g");
            ImGui::PopStyleColor();
            if (ImGui::IsItemDeactivatedAfterEdit() && ed != v) {
                if (!p) { z1::Json o; o.t = z1::Json::T::Obj; p = z1::json_set(presets, m, o); }
                z1::json_set(*p, keys[k], z1::json_num(ed));
                changed = true;
            }
            ImGui::PopID();
        }
    }
    ImGui::EndTable();
    if (changed) {
        z1::json_set(c, "presets", presets);
        put_user_entry(c);
        commit("Edit feeds of " + s.tools[i].name);
    }
}

void ToolLibraryUi::info(float sc) {
    const int i = selected();
    ImGui::TextDisabled("Tool information");
    if (i < 0) { hint("Select a tool."); return; }
    const z1::Json* e = s.tool_entry(i);
    if (!e) return;
    const ToolGeom g = tool_geom(*e, group_of(i));
    const float w = ImGui::GetContentRegionAvail().x, h = 360 * sc;
    ImGui::Checkbox("3D", &m_spin);
    tip("Show the tool assembly in 3D (the same model the simulator uses).");
    ImGui::SameLine();
    if (ImGui::SmallButton("Measure this bit...")) open_measure(i);
    dev_rect("measure_bit");
    tip("Enter the caliper numbers one at a time (with a drawing of each): the bit becomes Measured and Owned, the guard checks its "
        "collar and nut, and recommendations update.");
    if (!m_spin) {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("##drawing", {w, h});
        ImDrawList* dl = ImGui::GetWindowDrawList();
        drawing_paper(dl, p, {p.x + w, p.y + h}, sc);
        draw_tool_profile(dl, p, {w, h}, g, sc, true);
    } else {
        if (!m_spin3d) m_spin3d = std::make_unique<Spin>();
        bool ok = true;
        const std::string key = s.tools[i].id + (look_new() ? "|new|" : "|classic|") + z1::json_dump(*e, -1);
        if (m_spin3d->key != key) {
            m_spin3d->key = key;
            try {
                z1::Tool t = z1::tool_from_library(s.base, s.tools[i].id, 1);
                m_spin3d->build(t);
            } catch (const std::exception&) {
                m_spin3d->mesh.release();
            }
        }
        ok = !m_spin3d->mesh.empty();
        if (ok) {
            m_spin3d->ensure((int)w, (int)h);
            m_spin3d->render(ImGui::GetIO().DeltaTime);
            ImGui::Image((ImTextureID)(intptr_t)m_spin3d->tex, {w, h}, {0, 1}, {1, 0});
        } else {
            ImGui::Dummy({w, h * 0.3f});
            hint("No 3D view: the CAM cannot build this tool type yet (thread mill, tapered ball, bull nose).");
        }
    }
    const auto& t = s.tools[i];
    if (ImGui::BeginTable("##props", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY, {-1, -ImGui::GetFrameHeightWithSpacing() * 2.6f})) {
        ImGui::TableSetupColumn("k", ImGuiTableColumnFlags_WidthFixed, 170 * sc);
        ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
        auto row = [&](const char* k, const std::string& v) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(k);
            ImGui::TableNextColumn();
            ImGui::TextWrapped("%s", v.c_str());
        };
        row("Name", t.name);
        row("Number", t.number > 0 ? std::to_string(t.number) : "-");
        row("Type", type_label(g.type, g.shape));
        row("Handle diameter (DS)", fmt_mm(g.ds));
        row("Shoulder length (LS)", fmt_mm(g.ls));
        row("Flute length (LC)", fmt_mm(g.lc));
        row("Cutting diameter (DC)", fmt_mm(g.dc));
        if (!std::isnan(g.tip)) row("Tip diameter", fmt_mm(g.tip));
        if (!std::isnan(g.angle) && g.type != "thread_mill") row("Included angle", fmt_mm(g.angle) + " deg");
        if (g.type == "bull") row("Corner radius", fmt_mm(g.corner));
        if (g.type == "tapered_ball") row("Taper angle", std::isnan(g.taper) ? "not measured" : fmt_mm(g.taper) + " deg");
        if (g.type == "thread_mill") row("Pitch", fmt_mm(g.pitch));
        if (g.type == "drill") row("Point angle", std::isnan(g.point) ? "118 deg (assumed)" : fmt_mm(g.point) + " deg");
        // the tool-length sensor sets each bit's Z; the stick-out only matters for the collar on deep cuts
        row("Stick-out below the collar (SO)", std::isnan(g.so) ? (std::isnan(g.ls) ? std::string("not measured") : "assumed = shoulder length, " + fmt_mm(g.ls))
                                                                : fmt_mm(g.so) + (jbool(e, "stickout_example") ? " (an example: check yours)" : ""));
        row("Collar diameter / height", std::isnan(g.collar_d) ? "not measured" : fmt_mm(g.collar_d) + " / " + fmt_mm(g.collar_h));
        row("Collet nut diameter / height", std::isnan(g.nut_d) ? "not measured" : fmt_mm(g.nut_d) + " / " + fmt_mm(g.nut_h));
        row("ATC slot", t.atc_slot > 0 ? std::to_string(t.atc_slot) + " (label; the Z1 has no tool changer)" : "-");
        row("Metal duty", t.metal ? "yes" : "no");
        row("Owned", t.owned ? (t.measured ? "yes (measured)" : "yes") : "no (tick Owned in the table)");
        row("Source", t.user ? (s.find_tool(t.id) >= 0 && js(*e, "makera_id").empty() ? "yours" : "edited by you") : t.own_entry ? "Burin's list (data/tool_library.json)" : "Makera (imported at runtime)");
        if (m_op >= 0 && reach) {
            const std::string w2 = reach(m_op, i);
            row("Reach for this toolpath", w2.empty() ? "ok" : w2);
        }
        ImGui::EndTable();
    }
}

void ToolLibraryUi::select_for_op(int i) {
    if (m_op < 0 || m_op >= (int)s.ops.size() || i < 0) return;
    OpUI& op = s.ops[m_op];
    const bool same = op.tool == i;
    op.tool = i;
    op.auto_bit = false;  // your choice: no longer follows the recommendation
    const bool preset = s.apply_preset(op);
    const std::string id = s.tools[i].id, nm = s.tools[i].name;
    undo_label = (same ? "Apply feeds to " : "Change bit of ") + op.name;
    picked_op = m_op;
    touch_recent(id);  // may rebuild nothing; indices stay
    message = nm + " for " + op.name + (preset ? ": feeds from the " + s.materials[std::max(0, s.material)] + " row." : ": no feeds for this material, set them by hand.");
    if (reach) {
        const std::string w = reach(m_op, s.find_tool(id));
        if (!w.empty()) message += " " + w;
    }
    m_open = false;
}

void ToolLibraryUi::edit_form(float sc) {
    if (m_edit_open) { ImGui::OpenPopup("Tool###toolform"); m_edit_open = false; }
    ImGui::SetNextWindowSize({980 * sc, 0});
    if (!ImGui::BeginPopupModal("Tool###toolform", nullptr, ImGuiWindowFlags_NoSavedSettings)) return;
    kerf_window();
    z1::Json& e = m_edit;
    auto num = [&](const char* key, const char* label, const char* tt, double def = NAN) {
        double v = jn(&e, key);
        if (std::isnan(v) && !std::isnan(def)) {  // a shown default is a real value of the tool (validation sees it)
            z1::json_set(e, key, z1::json_num(def));
            v = def;
        }
        bool known = !std::isnan(v);
        double ed = known ? v : 0;
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(label);
        ImGui::SameLine(250 * sc);
        ImGui::SetNextItemWidth(120 * sc);
        if (number_field((std::string("##") + key).c_str(), &ed, "%.4g")) z1::json_set(e, key, z1::json_num(ed));
        tip(tt);
    };
    auto sub_num = [&](const char* obj, const char* key, const char* label, const char* tt) {
        z1::Json* o = nullptr;
        for (auto& kv : e.obj) if (kv.first == obj) o = &kv.second;
        double v = o ? jn(o, key) : NAN;
        bool known = !std::isnan(v);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(label);
        ImGui::SameLine(250 * sc);
        if (ImGui::Checkbox((std::string("measured##") + obj + key).c_str(), &known)) {
            if (!o) { z1::Json n; n.t = z1::Json::T::Obj; o = z1::json_set(e, obj, n); }
            z1::json_set(*o, key, known ? z1::json_num(0) : z1::Json{});
        }
        tip("Untick = not measured: the guard treats that part as UNCHECKED.");
        if (known) {
            ImGui::SameLine();
            double ed = v;
            ImGui::SetNextItemWidth(100 * sc);
            if (number_field((std::string("##") + obj + key).c_str(), &ed, "%.4g")) {
                if (!o) { z1::Json n; n.t = z1::Json::T::Obj; o = z1::json_set(e, obj, n); }
                z1::json_set(*o, key, z1::json_num(ed));
            }
            tip(tt);
        }
    };
    ImGui::BeginChild("##fields", {560 * sc, 560 * sc});
    {
        std::string name = js(e, "name");
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Name");
        ImGui::SameLine(250 * sc);
        ImGui::SetNextItemWidth(-1);
        if (ImGui::InputText("##name", &name)) z1::json_set(e, "name", z1::json_str(name));
        tip("The tool's name in the library.");
        static const char* kTypes[] = {"flat", "corn", "ball", "bull", "vbit", "chamfer", "tapered_ball", "drill", "thread_mill"};
        static const char* kLabels[] = {"Flat end", "Corn / burr", "Ball nose", "Bull nose (corner radius)", "V-bit", "Chamfer", "Tapered ball", "Drill", "Thread mill"};
        std::string ty = js(e, "type");
        if (ty == "flat" && js(e, "shape") == "corn") ty = "corn";
        int ti = 0;
        for (int k = 0; k < 9; ++k) if (ty == kTypes[k]) ti = k;
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Type");
        ImGui::SameLine(250 * sc);
        ImGui::SetNextItemWidth(-1);
        if (ImGui::Combo("##type", &ti, kLabels, 9)) {
            const std::string nt = kTypes[ti];
            z1::json_set(e, "type", z1::json_str(nt == "corn" ? "flat" : nt));
            z1::json_set(e, "shape", nt == "corn" ? z1::json_str("corn") : z1::Json{});
            ty = nt;
        }
        tip("The cutter shape; only that type's fields are shown.");
        if (ty == "bull" || ty == "tapered_ball" || ty == "thread_mill")
            ImGui::TextColored(kWarn, "Library and drawing only: the CAM cannot cut with this type yet.");
        num("number", "Number", "Makera's tool number (optional).");
        num("shank_diameter", "Handle diameter (DS)", "Shank diameter, in mm.", 3.175);
        num("shoulder_length", "Shoulder length (LS)", "From the tip to where the shank reaches full diameter, in mm.");
        num("cutting_length", "Flute length (LC)", "Cutting length from the tip, in mm.", 10);
        if (ty == "vbit" || ty == "chamfer") {
            num("tip_diameter", "Tip diameter", "Flat at the very tip (0 = sharp), in mm.", 0.2);
            num("included_angle_deg", "Included angle (deg)", "Full angle of the V.", 30);
            num("max_diameter", "Cutting diameter (DC)", "Widest cutting diameter, in mm.", 3.175);
        } else if (ty == "tapered_ball") {
            num("tip_diameter", "Ball diameter at the tip", "Ball diameter, in mm.", 0.5);
            num("taper_angle_deg", "Taper angle (deg)", "Taper of the sides (Makera's library does not give it).", 5);
            num("max_diameter", "Cutting diameter (DC)", "Widest cutting diameter, in mm.", 3.175);
        } else {
            num("tip_diameter", "Cutting diameter (DC)", "Cutting diameter, in mm.", 3.175);
            if (ty == "bull") num("corner_radius", "Corner radius", "Radius of the rounded corners, in mm.", 0.5);
            if (ty == "drill") num("included_angle_deg", "Point angle (deg)", "Drill point angle (118 if not given).", 118);
            if (ty == "thread_mill") {
                z1::Json* th = nullptr;
                for (auto& kv : e.obj) if (kv.first == "thread") th = &kv.second;
                double p = th ? jn(th, "pitch") : NAN;
                double ed = std::isnan(p) ? 1 : p;
                ImGui::AlignTextToFramePadding();
                ImGui::TextUnformatted("Pitch");
                ImGui::SameLine(250 * sc);
                ImGui::SetNextItemWidth(120 * sc);
                if (number_field("##pitch", &ed, "%.4g")) {
                    if (!th) { z1::Json n; n.t = z1::Json::T::Obj; th = z1::json_set(e, "thread", n); }
                    z1::json_set(*th, "pitch", z1::json_num(ed));
                }
                tip("Thread pitch, in mm.");
            }
        }
        ImGui::Separator();
        ImGui::TextDisabled("Measured on your machine (Makera's library has none of these)");
        {
            double so = jn(&e, "stickout");
            bool known = !std::isnan(so);
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted("Stick-out below the collar (SO)");
            ImGui::SameLine(250 * sc);
            if (ImGui::Checkbox("measured##so", &known)) z1::json_set(e, "stickout", known ? z1::json_num(std::max(0.0, jn(&e, "cutting_length") + 5)) : z1::Json{});
            tip("Untick = not measured: the shoulder length (LS) is assumed for the collar warning. The tool-length sensor sets the bit's Z "
                "either way.");
            if (known) {
                ImGui::SameLine();
                double ed = jn(&e, "stickout");
                ImGui::SetNextItemWidth(100 * sc);
                if (number_field("##so", &ed, "%.4g")) {
                    z1::json_set(e, "stickout", z1::json_num(ed));
                    z1::json_set(e, "stickout_example", z1::json_bool(false));
                }
                tip("Tip to the underside of the stop collar, in mm (caliper).");
            }
        }
        sub_num("collar", "diameter", "Collar diameter", "Stop collar outside diameter, in mm.");
        sub_num("collar", "height", "Collar height", "Stop collar height, in mm.");
        sub_num("holder", "collet_nut_diameter", "Collet nut diameter", "Collet nut outside diameter, in mm.");
        sub_num("holder", "collet_nut_height", "Collet nut height", "Collet nut height, in mm.");
        num("atc_slot", "ATC slot", "A slot label only: the Z1 changes tools by hand and T numbers follow the job.");
        bool metal = e.get("metal") && e.get("metal")->t == z1::Json::T::Bool && e.get("metal")->b;
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Metal duty");
        ImGui::SameLine(250 * sc);
        if (ImGui::Checkbox("##metal", &metal)) z1::json_set(e, "metal", z1::json_bool(metal));
        tip("Recommended for metals.");
    }
    ImGui::EndChild();
    ImGui::SameLine();
    // live drawing + validation
    ImGui::BeginGroup();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float dw = ImGui::GetContentRegionAvail().x, dh = 460 * sc;
    ImGui::Dummy({dw, dh});
    ImDrawList* dl = ImGui::GetWindowDrawList();
    drawing_paper(dl, p, {p.x + dw, p.y + dh}, sc);
    std::vector<std::string> grp;
    if (const z1::Json* g = e.get("group")) for (auto& x : g->arr) grp.push_back(x.str);
    const ToolGeom g = tool_geom(e, grp);
    draw_tool_profile(dl, p, {dw, dh}, g, sc, true);
    std::vector<std::string> errs, warns;
    if (js(e, "name").empty()) errs.push_back("Give the tool a name.");
    if (!(g.ds > 0)) errs.push_back("Handle diameter DS must be > 0.");
    if (!(g.lc > 0)) errs.push_back("Flute length LC must be > 0.");
    if (!std::isnan(g.ls) && g.ls > 0 && g.lc > g.ls + 1e-9) errs.push_back("Flute length LC must not be longer than the shoulder length LS.");
    if (!(g.dc > 0)) errs.push_back("Cutting diameter DC must be > 0.");
    if (!std::isnan(g.tip) && g.tip >= g.dc) errs.push_back("Tip diameter must be smaller than DC.");
    if ((g.type == "vbit" || g.type == "chamfer") && !(g.angle > 0 && g.angle < 180)) errs.push_back("Included angle must be between 0 and 180 degrees.");
    if (g.type == "bull" && !(g.corner > 0 && g.corner <= g.dc / 2)) errs.push_back("Corner radius must be > 0 and at most DC / 2.");
    if (!std::isnan(g.so) && g.so < g.lc) warns.push_back("Stick-out is shorter than the flute: the collar sits on the flutes.");
    for (auto& er : errs) ImGui::TextColored(kBad, "%s", er.c_str());
    for (auto& w : warns) ImGui::TextColored(kWarn, "%s", w.c_str());
    ImGui::EndGroup();
    ImGui::Separator();
    ImGui::BeginDisabled(!errs.empty());
    const bool save_click = accent_button("Save", {140 * sc, 0});
    why_off(!errs.empty(), "Save tool", errs.empty() ? std::string() : "Save is off: " + errs[0]);
    if (save_click) {
        const std::string nm = js(e, "name");
        put_user_entry(e);
        m_sel_id = js(e, "id");
        commit((m_edit_new ? "Add tool " : "Edit tool ") + nm);
        message = (m_edit_new ? "Added " : "Saved ") + nm + " in your tool library.";
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndDisabled();
    tip("Saved to your own library file; Makera's library is never changed.");
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {120 * sc, 0}) || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

void ToolLibraryUi::prompts(float sc) {
    if (m_del_open) { ImGui::OpenPopup("Delete tool?"); m_del_open = false; }
    if (ImGui::BeginPopupModal("Delete tool?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        kerf_window();
        const int i = selected();
        if (i < 0) { ImGui::CloseCurrentPopup(); ImGui::EndPopup(); return; }
        ImGui::TextWrapped("%s is used by:", s.tools[i].name.c_str());
        if (ops_using)
            for (auto& o : ops_using(s.tools[i].id)) ImGui::BulletText("%s", o.c_str());
        hint("Those toolpaths lose their bit. Undo (Ctrl+Z) brings it back.");
        if (accent_button("Delete it", {140 * sc, 0})) {
            const std::string id = s.tools[i].id, nm = s.tools[i].name;
            auto& arr = user_tools().arr;
            arr.erase(std::remove_if(arr.begin(), arr.end(), [&](const z1::Json& e) { return js(e, "id") == id; }), arr.end());
            bool raw = false;
            for (const z1::Json* lib : {&s.raw_makera, &s.raw_measured})
                if (const z1::Json* a = lib->get("tools"))
                    for (auto& e : a->arr) raw |= js(e, "id") == id;
            if (raw) list_of(s.user_lib, "hidden").arr.push_back(z1::json_str(id));
            m_sel_id.clear();
            commit("Delete tool " + nm);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", {120 * sc, 0})) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (m_group_name_open) { ImGui::OpenPopup("Group name"); m_group_name_open = false; }
    if (ImGui::BeginPopupModal("Group name", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        kerf_window();
        if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
        const bool enter = ImGui::InputText("##gn", &m_group_name, ImGuiInputTextFlags_EnterReturnsTrue);
        if ((ImGui::Button("OK", {100 * sc, 0}) || enter) && !m_group_name.empty()) {
            std::vector<std::string> np = {"Custom Tools", m_group_name};
            z1::Json g;
            g.t = z1::Json::T::Arr;
            for (auto& p : np) g.arr.push_back(z1::json_str(p));
            list_of(s.user_lib, "groups").arr.push_back(g);
            if (m_group_mode == 2) {  // duplicate: copy every tool of the selected group
                const auto src = m_group;
                for (int i = 0; i < (int)s.tools.size(); ++i) {
                    const auto gi = group_of(i);
                    if (gi.size() < src.size() || !std::equal(src.begin(), src.end(), gi.begin())) continue;
                    z1::Json c = editable_copy(i);
                    z1::json_set(c, "id", z1::json_str(new_id()));
                    z1::json_set(c, "group", g);
                    user_tools().arr.push_back(c);
                }
            }
            m_group = np;
            commit(m_group_mode == 2 ? "Duplicate group" : "Add group " + m_group_name);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", {100 * sc, 0})) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (m_group_del_open) { ImGui::OpenPopup("Delete group?"); m_group_del_open = false; }
    if (ImGui::BeginPopupModal("Delete group?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        kerf_window();
        int n = 0;
        for (int i = 0; i < (int)s.tools.size(); ++i) {
            const auto gi = group_of(i);
            n += gi.size() >= m_group.size() && std::equal(m_group.begin(), m_group.end(), gi.begin());
        }
        ImGui::TextWrapped("Delete the group \"%s\" and its %d tool(s) of yours?", path_text(m_group).c_str(), n);
        if (accent_button("Delete group", {160 * sc, 0})) {
            const auto gp = m_group;
            auto& arr = user_tools().arr;
            arr.erase(std::remove_if(arr.begin(), arr.end(),
                                     [&](const z1::Json& e) {
                                         std::vector<std::string> g;
                                         if (const z1::Json* x = e.get("group")) for (auto& y : x->arr) g.push_back(y.str);
                                         return g.size() >= gp.size() && std::equal(gp.begin(), gp.end(), g.begin());
                                     }),
                      arr.end());
            auto& gl = list_of(s.user_lib, "groups").arr;
            gl.erase(std::remove_if(gl.begin(), gl.end(),
                                    [&](const z1::Json& g) {
                                        std::vector<std::string> v;
                                        for (auto& y : g.arr) v.push_back(y.str);
                                        return v == gp;
                                    }),
                     gl.end());
            m_group = {"Custom Tools"};
            commit("Delete group " + path_text(gp));
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", {120 * sc, 0})) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}

void ToolLibraryUi::draw(float W, float H, float sc) {
    if (!m_open) return;
    const bool picking = m_op >= 0 && m_op < (int)s.ops.size();
    ImGui::SetNextWindowSize({std::min(W - 40 * sc, 1560 * sc), std::min(H - 60 * sc, 900 * sc)}, ImGuiCond_Appearing);
    ImGui::SetNextWindowPos({W / 2, H / 2}, ImGuiCond_Appearing, {0.5f, 0.5f});
    if (m_focus) { ImGui::SetNextWindowFocus(); m_focus = false; }
    const std::string title = picking ? "Tool library: choose a bit for " + s.ops[m_op].name + "###toollib" : std::string("Tool library###toollib");
    bool open = true;
    ImGui::Begin(title.c_str(), &open, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);
    kerf_window();
    if (!open || ImGui::IsKeyPressed(ImGuiKey_Escape) && ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) && !ImGui::IsAnyItemActive() &&
                     !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId)) {
        m_open = false;
        ImGui::End();
        return;
    }
    const float left = 280 * sc, right = 430 * sc, sp = ImGui::GetStyle().ItemSpacing.x;
    const float mid = ImGui::GetContentRegionAvail().x - left - right - 2 * sp;
    const float full_h = ImGui::GetContentRegionAvail().y;
    // left: groups
    ImGui::BeginChild("##left", {left, full_h}, ImGuiChildFlags_Borders);
    ImGui::BeginChild("##tree", {0, -ImGui::GetFrameHeightWithSpacing() - 4 * sc});
    tree(sc);
    ImGui::EndChild();
    {
        const bool ug = is_user_group(m_group) && m_group.size() > 1;
        if (icon_button("##gadd", Icon::Group, "Add a group of your own (under Custom Tools).")) { m_group_mode = 1; m_group_name = "My tools"; m_group_name_open = true; }
        ImGui::SameLine();
        ImGui::BeginDisabled(m_group.empty() || m_group[0][0] == '*');
        const bool gdup = icon_button("##gdup", Icon::Duplicate, "Duplicate the selected group: a group of yours with copies of its tools.");
        why_off(m_group.empty() || m_group[0][0] == '*', "Duplicate group", "Duplicate is off: select one of the groups on the left first.");
        if (gdup) {
            m_group_mode = 2;
            m_group_name = (m_group.empty() ? std::string("Group") : m_group.back()) + " copy";
            m_group_name_open = true;
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!ug);
        if (icon_button("##gdel", Icon::Trash, "Delete a group of yours (Makera's groups come from the import and stay).")) m_group_del_open = true;
        why_off(!ug, "Delete group", "Delete is off: only groups of yours can be deleted (select one under Custom Tools).");
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (icon_button("##gimp", Icon::Import, "Import tools from a JSON file (exported here) into Custom Tools.")) {
            const std::string f = file_dialog(false, L"Tool list (*.json)\0*.json\0", "", L"json");
            if (!f.empty()) {
                try {
                    z1::Json in = z1::load_json_file(f);
                    int n = 0;
                    if (const z1::Json* arr = in.get("tools"))
                        for (auto e : arr->arr) {
                            z1::json_set(e, "id", z1::json_str(new_id()));
                            z1::Json g;
                            g.t = z1::Json::T::Arr;
                            g.arr = {z1::json_str("Custom Tools"), z1::json_str("Imported")};
                            z1::json_set(e, "group", g);
                            z1::json_set(e, "user", z1::json_bool(true));
                            user_tools().arr.push_back(e);
                            ++n;
                        }
                    commit("Import " + std::to_string(n) + " tools");
                    message = "Imported " + std::to_string(n) + " tool(s) into Custom Tools / Imported.";
                } catch (const std::exception& ex) {
                    message = std::string("Import failed: ") + ex.what();
                }
            }
        }
        ImGui::SameLine();
        if (icon_button("##gexp", Icon::Export, "Export the tools shown to a JSON file.")) {
            const std::string f = file_dialog(true, L"Tool list (*.json)\0*.json\0", "tools.json", L"json");
            if (!f.empty()) {
                z1::Json out;
                out.t = z1::Json::T::Obj;
                z1::Json arr;
                arr.t = z1::Json::T::Arr;
                for (int i : visible_tools()) arr.arr.push_back(editable_copy(i));
                z1::json_set(out, "tools", arr);
                std::ofstream(f, std::ios::binary) << z1::json_dump(out);
                message = "Exported " + std::to_string(arr.arr.size()) + " tool(s) to " + f;
            }
        }
    }
    ImGui::EndChild();
    ImGui::SameLine();
    // middle: toolbar, search, table, feeds
    ImGui::BeginChild("##mid", {mid, full_h});
    toolbar(sc);
    ImGui::SetNextItemWidth(picking ? mid * 0.55f : -1);
    ImGui::InputTextWithHint("##search", "search: name, type, group...", &m_search);
    dev_rect("lib_search");
    tip("Filter the table by name, type or group.");
    if (picking) {
        ImGui::SameLine();
        ImGui::Checkbox("Only bits for this toolpath", &m_only_fitting);
        tip("Show only the tool types this toolpath can use.");
    }
    ImGui::SameLine();
    ImGui::Checkbox("Owned only", &m_only_owned);
    dev_rect("owned_only");
    tip("Show only the bits you own (ticked Owned, or measured).");
    if (picking) recommended(sc);
    const float th = (ImGui::GetContentRegionAvail().y) * 0.56f;
    table(sc, th);
    feeds(sc, ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() - 6 * sc);
    ImGui::EndChild();
    ImGui::SameLine();
    // right: information, Select / Close
    ImGui::BeginChild("##right", {right, full_h}, ImGuiChildFlags_Borders);
    info(sc);
    {
        const int i = selected();
        const float bw = 150 * sc;
        ImGui::SetCursorPosX(ImGui::GetContentRegionAvail().x - 2 * bw - sp + ImGui::GetCursorPosX());
        ImGui::BeginDisabled(!picking || i < 0);
        if (accent_button("Select", {bw, 34 * sc})) select_for_op(i);
        ImGui::EndDisabled();
        tip(picking ? "Use this bit for the toolpath (its feeds for the stock material are applied). Double-click a row does the same."
                    : "Open the library from a toolpath's Tool field to choose a bit.");
        ImGui::SameLine();
        if (ImGui::Button("Close", {bw, 34 * sc})) m_open = false;
        dev_rect("lib_close");
    }
    ImGui::EndChild();
    edit_form(sc);
    prompts(sc);
    measure_form(sc);
    ImGui::End();
}

// ---- the picker's Recommended section ----------------------------------------------------
void ToolLibraryUi::use_pick(const std::string& id, const z1::RecPick& p) {
    if (m_op < 0 || m_op >= (int)s.ops.size()) return;
    OpUI& op = s.ops[m_op];
    s.apply_pick(op, id, p);
    op.auto_bit = false;
    undo_label = "Recommended bit for " + op.name;
    picked_op = m_op;
    const int t = s.find_tool(id);
    message = (t >= 0 ? s.tools[t].name : id) + " for " + op.name + ": " + p.reason;
    touch_recent(id);
    m_open = false;
}

void ToolLibraryUi::recommended(float sc) {
    auto rv = s.recommendation(m_op);
    const OpUI& op = s.ops[m_op];
    static const char* kQ[] = {"Draft", "Normal", "Fine"};
    const bool K = look_new();
    ImGui::PushStyleColor(ImGuiCol_ChildBg, K ? ImGui::GetStyleColorVec4(ImGuiCol_ChildBg) : pal().light ? ImVec4{0.87f, 0.94f, 0.88f, 1} : ImVec4{0.13f, 0.17f, 0.14f, 1});
    ImGui::BeginChild("##recsec", {-1, ImGui::GetTextLineHeightWithSpacing() * 9.5f}, ImGuiChildFlags_Borders);
    if (K) {
        icon_inline(Icon::StarOn, ImGui::GetColorU32(kOk));
        font_text(g_slab, "Recommended");
    } else
    ImGui::TextColored(kOk, "Recommended");
    ImGui::SameLine();
    ImGui::TextDisabled("for %s, %s, %s quality", op.name.c_str(), s.materials[std::max(0, s.material)].c_str(), kQ[std::clamp(op.quality, 0, 2)]);
    if (!rv) {
        ImGui::TextDisabled("Working out the recommended bits...");
    } else {
        const auto& r = rv->r;
        if (!r.feature.empty()) hint("Relief: %s.", r.feature.c_str());
        if (r.none_marked) {
            ImGui::TextColored(kWarn, "Mark the bits you own for better recommendations.");
            ImGui::SameLine();
            hint("(tick Owned in the table; these come from the whole library)");
        }
        auto rows = [&](const std::vector<z1::RecPick>& picks, const std::vector<std::string>& ids, bool owned) {
            for (size_t j = 0; j < picks.size(); ++j) {
                const int t = s.find_tool(ids[j]);
                if (t < 0) continue;
                ImGui::PushID((std::string(owned ? "o" : "l") + std::to_string(j)).c_str());
                if (K && j == 0 && owned) {  // the one to take: the maple board of this window
                    ImGui::PushStyleColor(ImGuiCol_Button, kAccent);
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, kAccentHi);
                    ImGui::PushStyleColor(ImGuiCol_ButtonActive, kAccentLo);
                    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(pal().on_accent));
                }
                const bool use = ImGui::SmallButton("Use");
                if (K && j == 0 && owned) ImGui::PopStyleColor(4);
                if (use) use_pick(ids[j], picks[j]);
                dev_rect(std::string(owned ? "rec_use_" : "rec_lib_") + std::to_string(j));
                tip("Use this bit with its feeds for the stock material.");
                ImGui::SameLine();
                if (ImGui::Selectable((s.tools[t].name + (owned ? "" : "  (not owned)")).c_str(), m_sel_id == ids[j]))
                    m_sel_id = ids[j], m_scroll_to_sel = true;
                ImGui::Indent(ImGui::GetFrameHeight() * 1.6f);
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
                ImGui::TextWrapped("%s", picks[j].reason.c_str());
                ImGui::PopStyleColor();
                ImGui::Unindent(ImGui::GetFrameHeight() * 1.6f);
                ImGui::PopID();
            }
        };
        rows(r.picks, rv->pick_ids, !r.none_marked);
        if (!r.none_reason.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
            ImGui::TextWrapped("%s", r.none_reason.c_str());
            ImGui::PopStyleColor();
            dev_rect("rec_none");
        }
        if (!r.library.empty()) {
            ImGui::TextDisabled("From the library (what to buy):");
            rows(r.library, rv->lib_ids, false);
        }
        if (r.picks.empty() && r.library.empty() && r.none_reason.empty()) hint("No bit in the library fits this toolpath.");
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

// ---- Measure this bit -------------------------------------------------------------------
namespace {
struct MeasStep {
    const char* hl;      // drawing highlight
    const char* label;   // field
    const char* how;     // what to do
    bool optional;       // may be skipped (stays "not measured")
};
const MeasStep kMeas[8] = {
    {"dc", "Cutting diameter", "Caliper jaws across the cutting tip (for a V-bit: the width of the flat tip).", false},
    {"lc", "Flute length", "From the tip up to where the flutes end.", false},
    {"ds", "Shank diameter", "Caliper jaws across the smooth shank.", false},
    {"so", "Stick-out", "With the bit in the collet as you run it: from the tip to the UNDERSIDE of the stop collar (or of the collet "
                        "nut if there is no collar). Depth rod of the caliper.", false},
    {"collar_d", "Collar diameter", "Across the stop collar.", true},
    {"collar_h", "Collar height", "Top to bottom of the stop collar.", true},
    {"nut_d", "Collet nut diameter", "Across the collet nut, at its widest.", true},
    {"nut_h", "Collet nut height", "From the nut's underside to where it meets the spindle.", true},
};
}  // namespace

void ToolLibraryUi::open_measure(int i) {
    if (i < 0) return;
    m_meas = editable_copy(i);
    m_meas_id = s.tools[i].id;
    m_meas_step = 0;
    m_meas_focus = -1;
    const z1::Json* c = m_meas.get("collar");
    const z1::Json* h = m_meas.get("holder");
    m_meas_val[0] = jn(&m_meas, "tip_diameter");
    m_meas_val[1] = jn(&m_meas, "cutting_length");
    m_meas_val[2] = jn(&m_meas, "shank_diameter");
    m_meas_val[3] = jn(&m_meas, "stickout");
    m_meas_val[4] = c ? jn(c, "diameter") : NAN;
    m_meas_val[5] = c ? jn(c, "height") : NAN;
    m_meas_val[6] = h ? jn(h, "collet_nut_diameter") : NAN;
    m_meas_val[7] = h ? jn(h, "collet_nut_height") : NAN;
    m_meas_open = true;
}

void ToolLibraryUi::measure_form(float sc) {
    if (m_meas_open && !ImGui::IsPopupOpen("Measure this bit###measure")) ImGui::OpenPopup("Measure this bit###measure");
    ImGui::SetNextWindowSize({760 * sc, 0});
    if (!ImGui::BeginPopupModal("Measure this bit###measure", nullptr, ImGuiWindowFlags_NoSavedSettings)) return;
    kerf_window();
    const MeasStep& st = kMeas[m_meas_step];
    ImGui::TextDisabled("%s", js(m_meas, "name").c_str());
    ImGui::Text("Step %d of 8: %s%s", m_meas_step + 1, st.label, st.optional ? "  (optional)" : "");
    ImGui::TextWrapped("%s", st.how);
    // the drawing: this bit's profile with the dimension to measure highlighted
    ToolGeom g = tool_geom(m_meas, {});
    double* v = &m_meas_val[m_meas_step];
    const double shown[8] = {m_meas_val[0], m_meas_val[1], m_meas_val[2], m_meas_val[3], m_meas_val[4], m_meas_val[5], m_meas_val[6], m_meas_val[7]};
    if (!std::isnan(shown[0])) { if (g.type == "vbit" || g.type == "chamfer") g.tip = shown[0]; else g.dc = shown[0]; }
    if (!std::isnan(shown[1])) g.lc = shown[1];
    if (!std::isnan(shown[2])) g.ds = shown[2];
    if (!std::isnan(shown[3])) g.so = shown[3];
    if (!std::isnan(shown[4])) g.collar_d = shown[4];
    if (!std::isnan(shown[5])) g.collar_h = shown[5];
    if (!std::isnan(shown[6])) g.nut_d = shown[6];
    if (!std::isnan(shown[7])) g.nut_h = shown[7];
    const float w = ImGui::GetContentRegionAvail().x, h = 330 * sc;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::Dummy({w, h});
    ImDrawList* dl = ImGui::GetWindowDrawList();
    drawing_paper(dl, p, {p.x + w, p.y + h}, sc);
    draw_tool_profile(dl, {p.x + w * 0.15f, p.y}, {w * 0.7f, h}, g, sc, false, st.hl);
    // the number
    row_label((std::string(st.label) + " mm").c_str());
    double val = std::isnan(*v) ? 0 : *v;
    if (m_meas_focus != m_meas_step) { ImGui::SetKeyboardFocusHere(); m_meas_focus = m_meas_step; }
    if (number_field("##measval", &val, "%.3f", num_unit("mm"))) *v = val > 0 ? val : NAN;
    dev_rect("meas_value");
    tip("Caliper reading in mm. Leave 0 (or Skip) for an optional part you cannot measure: it stays UNCHECKED.");
    const bool have = !std::isnan(*v) && *v > 0;
    // sanity: the stick-out must be longer than the flute
    std::string err;
    if (m_meas_step == 3 && have && !std::isnan(m_meas_val[1]) && *v < m_meas_val[1]) err = "The stick-out is shorter than the flute length: check the numbers.";
    if (!err.empty()) ImGui::TextColored(kWarn, "%s", err.c_str());
    ImGui::Separator();
    const float bw = 120 * sc;
    ImGui::BeginDisabled(m_meas_step == 0);
    if (ImGui::Button("< Back", {bw, 0})) --m_meas_step;
    why_off(m_meas_step == 0, "meas_back", "Back is off: this is the first step.");
    ImGui::EndDisabled();
    dev_rect("meas_back");
    ImGui::SameLine();
    if (st.optional) {
        if (ImGui::Button("Skip", {bw, 0})) {
            *v = NAN;
            if (m_meas_step < 7) ++m_meas_step;
        }
        dev_rect("meas_skip");
        tip("Leave this part not measured (optional: the shoulder length stands in for the stick-out).");
        ImGui::SameLine();
    }
    const bool last = m_meas_step == 7;
    ImGui::BeginDisabled(!st.optional && !have);
    const bool meas_next = accent_button(last ? "Save" : "Next >", {bw, 0});
    why_off(!st.optional && !have, "meas_next", "Off: type the number first (this one is needed).");
    if (meas_next || (ImGui::IsKeyPressed(ImGuiKey_Enter) && (st.optional || have))) {
        if (!last) ++m_meas_step;
        else {
            // save: a user entry with the measured numbers, marked Measured and Owned
            z1::Json& e = m_meas;
            auto setn = [&](z1::Json& o, const char* k, double x) { z1::json_set(o, k, jnum_or_null(x)); };
            setn(e, "tip_diameter", m_meas_val[0]);
            setn(e, "cutting_length", m_meas_val[1]);
            setn(e, "shank_diameter", m_meas_val[2]);
            setn(e, "stickout", m_meas_val[3]);
            z1::json_set(e, "stickout_example", z1::json_bool(false));
            z1::Json col;
            col.t = z1::Json::T::Obj;
            setn(col, "diameter", m_meas_val[4]);
            setn(col, "height", m_meas_val[5]);
            z1::json_set(e, "collar", col);
            z1::Json hol;
            hol.t = z1::Json::T::Obj;
            setn(hol, "collet_nut_diameter", m_meas_val[6]);
            setn(hol, "collet_nut_height", m_meas_val[7]);
            z1::json_set(e, "holder", hol);
            const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
            char d[40];
            std::strftime(d, sizeof d, "%Y-%m-%d", std::localtime(&now));
            z1::json_set(e, "stickout_source", z1::json_str(std::string("caliper, Burin measuring form, ") + d));
            z1::json_set(e, "measured", z1::json_bool(true));
            put_user_entry(e);
            auto& own = list_of(s.user_lib, "owned").arr;
            own.erase(std::remove_if(own.begin(), own.end(), [&](const z1::Json& x) { return x.str == m_meas_id; }), own.end());
            own.push_back(z1::json_str(m_meas_id));
            m_sel_id = m_meas_id;
            commit("Measure " + js(e, "name"));
            message = js(e, "name") + ": measured and marked as yours. The guard now checks its collar" +
                      (std::isnan(m_meas_val[6]) ? " (collet nut not measured: UNCHECKED)." : " and collet nut.");
            m_meas_open = false;
            ImGui::CloseCurrentPopup();
        }
    }
    ImGui::EndDisabled();
    dev_rect(last ? "meas_save" : "meas_next");
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {bw, 0}) || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
        m_meas_open = false;
        ImGui::CloseCurrentPopup();
    }
    dev_rect("meas_cancel");
    ImGui::EndPopup();
}

void ToolLibraryUi::dev_dump() {
    static const bool on = std::getenv("BURIN_DUMP_UI") != nullptr;
    if (!on || !m_open || ImGui::GetFrameCount() % 10 != 5) return;
    std::map<std::string, int> per;
    for (int i = 0; i < (int)s.tools.size(); ++i) per[path_text(group_of(i))]++;
    std::string line = "[lib] open=1 op=" + std::to_string(m_op) + " tools=" + std::to_string(s.tools.size()) + " shown=" + std::to_string(visible_tools().size()) +
                       " owned=" + std::to_string(s.owned_count()) + " meas_step=" + std::to_string(m_meas_open ? m_meas_step + 1 : 0) +
                       " materials=" + std::to_string(s.materials.size()) + " group=\"" + path_text(m_group) + "\" sel=\"" + m_sel_id + "\"";
    for (auto& kv : per) line += " g=\"" + kv.first + ":" + std::to_string(kv.second) + "\"";
    const auto vis = visible_tools();
    if (!vis.empty()) line += " first=\"" + s.tools[vis[0]].id + "\"";
    const int i = selected();
    if (i >= 0) {
        line += " seltype=" + s.tools[i].type + " selmeasured=" + (std::isnan(s.tools[i].stickout) ? "0" : "1") + " selowned=" + (s.tools[i].owned ? "1" : "0");
        const z1::Json c = editable_copy(i);
        if (const z1::Json* ps = c.get("presets"))
            if (const z1::Json* p = ps->get(s.materials[std::max(0, s.material)])) {
                char b[160];
                std::snprintf(b, sizeof b, " feeds=%g,%g,%g", jn(p, "rpm"), jn(p, "feed"), jn(p, "plunge_feed"));
                line += b;
            }
        line += " selname=\"" + s.tools[i].name + "\"";
        if (m_op >= 0 && reach) line += " reach=\"" + reach(m_op, i) + "\"";
    }
    if (m_op >= 0 && m_op < (int)s.ops.size()) {
        auto rv = s.recommendation(m_op);
        if (!rv) line += " rec=busy";
        else {
            line += " rec_n=" + std::to_string(rv->r.picks.size()) + " rec_lib=" + std::to_string(rv->r.library.size());
            for (size_t j = 0; j < rv->pick_ids.size(); ++j) line += " rec" + std::to_string(j) + "=\"" + rv->pick_ids[j] + "\"";
            if (!rv->r.none_reason.empty()) line += " rec_none=\"" + rv->r.none_reason + "\"";
        }
    }
    std::fprintf(stderr, "%s\n", line.c_str());
    std::fflush(stderr);
}

}  // namespace z1app
