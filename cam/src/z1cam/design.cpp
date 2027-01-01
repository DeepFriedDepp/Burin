#include "z1cam/design.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cctype>
#include <cstring>
#include <stdexcept>

#if defined(_MSC_VER)
#pragma warning(push, 0)
#endif
#define NANOSVG_IMPLEMENTATION
#include "nanosvg/nanosvg.h"
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace z1 {

namespace {

// adaptive cubic flattening (de Casteljau split until flat within tol)
void flatten_cubic(Path2& out, double x0, double y0, double x1, double y1, double x2, double y2, double x3, double y3, double tol,
                   int depth) {
    double dx = x3 - x0, dy = y3 - y0;
    double d1 = std::fabs((x1 - x3) * dy - (y1 - y3) * dx), d2 = std::fabs((x2 - x3) * dy - (y2 - y3) * dx);
    double len2 = dx * dx + dy * dy;
    bool flat = len2 < 1e-18 ? (std::hypot(x1 - x0, y1 - y0) + std::hypot(x2 - x0, y2 - y0) <= tol)
                              : ((d1 + d2) * (d1 + d2) <= tol * tol * len2);
    if (flat || depth > 18) {
        out.push_back(P2(x3, y3));
        return;
    }
    double x01 = (x0 + x1) / 2, y01 = (y0 + y1) / 2, x12 = (x1 + x2) / 2, y12 = (y1 + y2) / 2, x23 = (x2 + x3) / 2, y23 = (y2 + y3) / 2;
    double xa = (x01 + x12) / 2, ya = (y01 + y12) / 2, xb = (x12 + x23) / 2, yb = (y12 + y23) / 2;
    double xm = (xa + xb) / 2, ym = (ya + yb) / 2;
    flatten_cubic(out, x0, y0, x01, y01, xa, ya, xm, ym, tol, depth + 1);
    flatten_cubic(out, xm, ym, xb, yb, x23, y23, x3, y3, tol, depth + 1);
}

void bbox_of(Shape2& s) {
    s.x0 = s.y0 = 1e300;
    s.x1 = s.y1 = -1e300;
    auto add = [&](const std::vector<Path2>& v) {
        for (auto& p : v)
            for (auto& q : p) {
                s.x0 = std::min(s.x0, q.x()); s.x1 = std::max(s.x1, q.x());
                s.y0 = std::min(s.y0, q.y()); s.y1 = std::max(s.y1, q.y());
            }
    };
    add(s.rings);
    add(s.lines);
}

void detect_circle(Shape2& s) {
    if (s.rings.size() != 1 || !s.lines.empty()) return;
    const Path2& r = s.rings[0];
    if (r.size() < 9) return;
    double cx = 0, cy = 0;
    for (size_t i = 0; i + 1 < r.size(); ++i) { cx += r[i].x(); cy += r[i].y(); }
    cx /= (double)(r.size() - 1);
    cy /= (double)(r.size() - 1);
    double rmin = 1e300, rmax = 0;
    for (auto& q : r) {
        double d = std::hypot(q.x() - cx, q.y() - cy);
        rmin = std::min(rmin, d);
        rmax = std::max(rmax, d);
    }
    if (rmax - rmin <= std::max(0.02, 0.005 * rmax)) {
        s.circle = true;
        s.cx = cx; s.cy = cy; s.r = (rmin + rmax) / 2;
    }
}

}  // namespace

Design load_svg(const std::string& path, double tol) {
    NSVGimage* img = nsvgParseFromFile(path.c_str(), "mm", 96.0f);
    if (!img) throw std::runtime_error("cannot read SVG '" + path + "'");
    Design d;
    d.path = path;
    // this nanosvg converts the points to mm but leaves the document width / height in px (96 dpi):
    // convert them too, or the Y flip ("origin" placement) is off by the px/mm factor
    const double px2mm = 25.4 / 96.0;
    d.width = img->width * px2mm;
    d.height = img->height * px2mm;
    const double H = d.height;
    int n = 0;
    for (NSVGshape* sh = img->shapes; sh; sh = sh->next) {
        if (!(sh->flags & NSVG_FLAGS_VISIBLE)) continue;
        Shape2 s;
        s.id = ++n;
        s.name = sh->id[0] ? std::string(sh->id) : "shape " + std::to_string(n);
        for (NSVGpath* p = sh->paths; p; p = p->next) {
            if (p->npts < 2) continue;
            Path2 poly;
            poly.push_back(P2(p->pts[0], H - p->pts[1]));
            for (int i = 0; i + 3 < p->npts; i += 3) {
                const float* c = &p->pts[i * 2];
                flatten_cubic(poly, c[0], H - c[1], c[2], H - c[3], c[4], H - c[5], c[6], H - c[7], tol, 0);
            }
            // drop consecutive duplicates
            Path2 clean;
            for (auto& q : poly)
                if (clean.empty() || std::hypot(q.x() - clean.back().x(), q.y() - clean.back().y()) > 1e-6) clean.push_back(q);
            if (clean.size() < 2) continue;
            bool closes = std::hypot(clean.front().x() - clean.back().x(), clean.front().y() - clean.back().y()) < 1e-3;
            if (p->closed || closes) {
                if (!closes) clean.push_back(clean.front());
                else clean.back() = clean.front();
                if (clean.size() >= 4) s.rings.push_back(std::move(clean));
            } else {
                s.lines.push_back(std::move(clean));
            }
        }
        if (s.rings.empty() && s.lines.empty()) { --n; continue; }
        d.shapes.push_back(std::move(s));
    }
    nsvgDelete(img);
    if (d.shapes.empty()) throw std::runtime_error("SVG '" + path + "' has no visible shapes");
    d.notes.push_back("SVG fill rule taken as even-odd (nested closed paths become holes); text must be converted to paths");
    return finish_design(std::move(d));
}

Design finish_design(Design d) {
    for (auto& s : d.shapes) {
        s.region = region_from_rings(s.rings);
        if (!s.rings.empty() && s.region.empty()) d.notes.push_back(s.name + ": closed paths enclose no area");
        bbox_of(s);
        if (!s.circle) detect_circle(s);
    }
    d.x0 = d.y0 = 1e300;
    d.x1 = d.y1 = -1e300;
    for (auto& s : d.shapes) {
        d.x0 = std::min(d.x0, s.x0); d.y0 = std::min(d.y0, s.y0);
        d.x1 = std::max(d.x1, s.x1); d.y1 = std::max(d.y1, s.y1);
    }
    if (d.width <= 0) d.width = d.x1 - d.x0;
    if (d.height <= 0) d.height = d.y1 - d.y0;
    return d;
}

Design load_design(const std::string& path) {
    std::string ext;
    auto dot = path.find_last_of('.');
    if (dot != std::string::npos)
        for (char c : path.substr(dot + 1)) ext += (char)std::tolower((unsigned char)c);
    if (ext == "dxf") return load_dxf(path);
    return load_svg(path);
}

void place_design(Design& d, double L, double W, const std::string& placement) {
    double tx = 0, ty = 0;
    if (placement == "origin") {
        tx = 0; ty = 0;  // document bottom-left already at (0, 0) after the Y flip
    } else {
        tx = L / 2 - (d.x0 + d.x1) / 2;
        ty = W / 2 - (d.y0 + d.y1) / 2;
    }
    auto mv = [&](Path2& p) { for (auto& q : p) q = P2(q.x() + tx, q.y() + ty); };
    for (auto& s : d.shapes) {
        for (auto& r : s.rings) mv(r);
        for (auto& l : s.lines) mv(l);
        MPoly moved;
        bg::transform(s.region, moved, bg::strategy::transform::translate_transformer<double, 2, 2>(tx, ty));
        s.region = std::move(moved);
        s.cx += tx; s.cy += ty;
        s.x0 += tx; s.x1 += tx; s.y0 += ty; s.y1 += ty;
    }
    d.x0 += tx; d.x1 += tx; d.y0 += ty; d.y1 += ty;
    d.dx = tx; d.dy = ty;
}

const Shape2* find_shape(const Design& d, int id) {
    for (auto& s : d.shapes)
        if (s.id == id) return &s;
    return nullptr;
}

}  // namespace z1
