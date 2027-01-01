// Minimal ASCII DXF reader for 2D designs: LINE, ARC, CIRCLE, LWPOLYLINE (with bulges),
// POLYLINE/VERTEX, SPLINE (NURBS, control points + knots + weights) and ELLIPSE, in model space.
// Segments are chained end to end (within 0.01 mm) into closed loops and open lines.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

#include "z1cam/design.hpp"

namespace z1 {



namespace {

struct Pair { int code; std::string val; };

std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

std::vector<Pair> read_pairs(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot read DXF '" + path + "'");
    std::vector<Pair> out;
    std::string c, v;
    while (std::getline(f, c) && std::getline(f, v)) {
        c = trim(c);
        if (c.empty()) continue;
        char* end = nullptr;
        long code = std::strtol(c.c_str(), &end, 10);
        if (end == c.c_str()) throw std::runtime_error("DXF '" + path + "': not an ASCII DXF (binary DXF is not supported)");
        out.push_back({(int)code, trim(v)});
    }
    return out;
}

double num(const std::string& s) { return std::atof(s.c_str()); }

// arc from angle a0 to a1 (radians, counter-clockwise), flattened within tol
void arc_pts(Path2& out, double cx, double cy, double r, double a0, double a1, double tol, bool include_first) {
    while (a1 < a0) a1 += 2 * M_PI;
    double step = r > tol ? 2 * std::acos(std::max(-1.0, 1 - tol / r)) : M_PI / 4;
    int n = std::max(1, (int)std::ceil((a1 - a0) / std::max(step, 1e-4)));
    for (int i = include_first ? 0 : 1; i <= n; ++i) {
        double a = a0 + (a1 - a0) * i / n;
        out.push_back(P2(cx + r * std::cos(a), cy + r * std::sin(a)));
    }
}

// polyline vertex with bulge to the next one
void bulge_seg(Path2& out, P2 a, P2 b, double bulge, double tol) {
    if (std::fabs(bulge) < 1e-9) { out.push_back(b); return; }
    double dx = b.x() - a.x(), dy = b.y() - a.y(), c = std::hypot(dx, dy);
    if (c < 1e-12) return;
    double theta = 4 * std::atan(bulge);                // included angle (signed, ccw positive)
    double r = c / (2 * std::sin(std::fabs(theta) / 2));
    double h = r * std::cos(theta / 2);                 // centre distance from the chord midpoint
    double mx = (a.x() + b.x()) / 2, my = (a.y() + b.y()) / 2;
    double nx = -dy / c, ny = dx / c;                    // left normal of a->b
    double s = bulge > 0 ? 1 : -1;
    double cx = mx + s * nx * h, cy = my + s * ny * h;
    double a0 = std::atan2(a.y() - cy, a.x() - cx), a1 = std::atan2(b.y() - cy, b.x() - cx);
    Path2 tmp;
    if (bulge > 0) arc_pts(tmp, cx, cy, std::fabs(r), a0, a1, tol, false);
    else {
        arc_pts(tmp, cx, cy, std::fabs(r), a1, a0, tol, true);
        std::reverse(tmp.begin(), tmp.end());
        tmp.erase(tmp.begin());
    }
    for (auto& q : tmp) out.push_back(q);
    out.back() = b;
}

// NURBS point by de Boor
P2 nurbs_at(int p, const std::vector<double>& U, const std::vector<P2>& C, const std::vector<double>& w, double u) {
    int n = (int)C.size() - 1;
    int k = p;
    while (k < n && U[k + 1] <= u) ++k;
    std::vector<double> X(p + 1), Y(p + 1), W(p + 1);
    for (int j = 0; j <= p; ++j) {
        int i = k - p + j;
        double wi = w.empty() ? 1.0 : w[i];
        X[j] = C[i].x() * wi; Y[j] = C[i].y() * wi; W[j] = wi;
    }
    for (int r = 1; r <= p; ++r)
        for (int j = p; j >= r; --j) {
            int i = k - p + j;
            double den = U[i + p - r + 1] - U[i];
            double a = den > 0 ? (u - U[i]) / den : 0;
            X[j] = (1 - a) * X[j - 1] + a * X[j];
            Y[j] = (1 - a) * Y[j - 1] + a * Y[j];
            W[j] = (1 - a) * W[j - 1] + a * W[j];
        }
    return P2(X[p] / W[p], Y[p] / W[p]);
}

struct Piece { Path2 pts; bool closed = false; bool circle = false; double cx = 0, cy = 0, r = 0; std::string layer; };

}  // namespace

Design load_dxf(const std::string& path, double tol) {
    auto pr = read_pairs(path);
    double unit = 1.0;
    std::string unit_note = "DXF units: mm";
    // header: $INSUNITS
    for (size_t i = 0; i + 1 < pr.size(); ++i)
        if (pr[i].code == 9 && pr[i].val == "$INSUNITS" && pr[i + 1].code == 70) {
            int u = std::atoi(pr[i + 1].val.c_str());
            if (u == 1) { unit = 25.4; unit_note = "DXF units: inches (converted to mm)"; }
            else if (u == 2) { unit = 304.8; unit_note = "DXF units: feet (converted to mm)"; }
            else if (u == 5) { unit = 10; unit_note = "DXF units: cm (converted to mm)"; }
            else if (u == 6) { unit = 1000; unit_note = "DXF units: m (converted to mm)"; }
            else if (u == 4) { unit = 1; }
            else unit_note = "DXF units not set ($INSUNITS " + std::to_string(u) + "): taken as mm";
        }
    // ENTITIES section
    size_t i = 0, end = pr.size();
    for (; i + 1 < pr.size(); ++i)
        if (pr[i].code == 0 && pr[i].val == "SECTION" && pr[i + 1].code == 2 && pr[i + 1].val == "ENTITIES") { i += 2; break; }
    if (i + 1 >= pr.size()) throw std::runtime_error("DXF '" + path + "' has no ENTITIES section");
    for (size_t k = i; k < pr.size(); ++k)
        if (pr[k].code == 0 && pr[k].val == "ENDSEC") { end = k; break; }

    std::vector<Piece> pieces;
    std::vector<std::string> skipped;
    size_t k = i;
    while (k < end) {
        if (pr[k].code != 0) { ++k; continue; }
        const std::string type = pr[k].val;
        size_t e = k + 1;
        while (e < end && pr[e].code != 0) ++e;
        std::vector<Pair> g(pr.begin() + k + 1, pr.begin() + e);
        auto get = [&](int code, double d) { for (auto& p : g) if (p.code == code) return num(p.val); return d; };
        std::string layer;
        for (auto& p : g) if (p.code == 8) layer = p.val;
        Piece pc;
        pc.layer = layer;
        if (type == "LINE") {
            pc.pts = {P2(get(10, 0), get(20, 0)), P2(get(11, 0), get(21, 0))};
            pieces.push_back(pc);
        } else if (type == "CIRCLE") {
            double cx = get(10, 0), cy = get(20, 0), r = get(40, 0);
            arc_pts(pc.pts, cx, cy, r, 0, 2 * M_PI, tol / unit, true);
            pc.pts.back() = pc.pts.front();
            pc.closed = true; pc.circle = true; pc.cx = cx; pc.cy = cy; pc.r = r;
            pieces.push_back(pc);
        } else if (type == "ARC") {
            double a0 = get(50, 0) * M_PI / 180, a1 = get(51, 360) * M_PI / 180;
            arc_pts(pc.pts, get(10, 0), get(20, 0), get(40, 0), a0, a1, tol / unit, true);
            pieces.push_back(pc);
        } else if (type == "LWPOLYLINE") {
            std::vector<P2> v;
            std::vector<double> bulge;
            int flags = 0;
            for (auto& p : g) {
                if (p.code == 70) flags = std::atoi(p.val.c_str());
                else if (p.code == 10) { v.push_back(P2(num(p.val), 0)); bulge.push_back(0); }
                else if (p.code == 20 && !v.empty()) v.back() = P2(v.back().x(), num(p.val));
                else if (p.code == 42 && !bulge.empty()) bulge.back() = num(p.val);
            }
            if (v.size() >= 2) {
                bool closed = flags & 1;
                pc.pts.push_back(v[0]);
                for (size_t j = 1; j < v.size(); ++j) bulge_seg(pc.pts, v[j - 1], v[j], bulge[j - 1], tol / unit);
                if (closed) bulge_seg(pc.pts, v.back(), v[0], bulge.back(), tol / unit);
                pc.closed = closed;
                pieces.push_back(pc);
            }
        } else if (type == "POLYLINE") {
            int flags = (int)get(70, 0);
            std::vector<P2> v;
            std::vector<double> bulge;
            size_t q = e;
            while (q < end && !(pr[q].code == 0 && pr[q].val == "SEQEND")) {
                if (pr[q].code == 0 && pr[q].val == "VERTEX") {
                    size_t r = q + 1;
                    double x = 0, y = 0, b = 0;
                    while (r < end && pr[r].code != 0) {
                        if (pr[r].code == 10) x = num(pr[r].val);
                        else if (pr[r].code == 20) y = num(pr[r].val);
                        else if (pr[r].code == 42) b = num(pr[r].val);
                        ++r;
                    }
                    v.push_back(P2(x, y));
                    bulge.push_back(b);
                    q = r;
                } else ++q;
            }
            e = q < end ? q + 1 : end;
            if (flags & (8 | 16 | 64)) skipped.push_back("3D POLYLINE / mesh");
            else if (v.size() >= 2) {
                bool closed = flags & 1;
                pc.pts.push_back(v[0]);
                for (size_t j = 1; j < v.size(); ++j) bulge_seg(pc.pts, v[j - 1], v[j], bulge[j - 1], tol / unit);
                if (closed) bulge_seg(pc.pts, v.back(), v[0], bulge.back(), tol / unit);
                pc.closed = closed;
                pieces.push_back(pc);
            }
        } else if (type == "SPLINE") {
            int flags = (int)get(70, 0), deg = (int)get(71, 3);
            std::vector<double> U, w;
            std::vector<P2> C, F;
            for (auto& p : g) {
                if (p.code == 40) U.push_back(num(p.val));
                else if (p.code == 41) w.push_back(num(p.val));
                else if (p.code == 10) C.push_back(P2(num(p.val), 0));
                else if (p.code == 20 && !C.empty()) C.back() = P2(C.back().x(), num(p.val));
                else if (p.code == 11) F.push_back(P2(num(p.val), 0));
                else if (p.code == 21 && !F.empty()) F.back() = P2(F.back().x(), num(p.val));
            }
            if (!C.empty() && U.size() == C.size() + deg + 1 && deg >= 1) {
                if (w.size() != C.size()) w.clear();
                const double u0 = U[deg], u1 = U[C.size()];
                // adaptive enough: dense uniform sampling, then drop collinear points within tol
                int n = std::max(64, (int)C.size() * 32);
                Path2 raw;
                for (int j = 0; j <= n; ++j) raw.push_back(nurbs_at(deg, U, C, w, u0 + (u1 - u0) * j / n));
                pc.pts.push_back(raw.front());
                for (size_t j = 1; j + 1 < raw.size(); ++j) {
                    const P2& a = pc.pts.back();
                    const P2& c = raw[j + 1];
                    double dx = c.x() - a.x(), dy = c.y() - a.y(), L = std::hypot(dx, dy);
                    double dist = L > 0 ? std::fabs((raw[j].x() - a.x()) * dy - (raw[j].y() - a.y()) * dx) / L : 0;
                    if (dist > tol / unit / 4) pc.pts.push_back(raw[j]);
                }
                pc.pts.push_back(raw.back());
                pc.closed = (flags & 1) != 0;
                pieces.push_back(pc);
            } else if (F.size() >= 2) {
                pc.pts = F;  // fit points only: straight segments between them
                pc.closed = (flags & 1) != 0;
                pieces.push_back(pc);
                skipped.push_back("SPLINE given by fit points only (joined with straight segments)");
            } else {
                skipped.push_back("SPLINE without usable data");
            }
        } else if (type == "ELLIPSE") {
            double cx = get(10, 0), cy = get(20, 0), mx = get(11, 1), my = get(21, 0), ratio = get(40, 1);
            double t0 = get(41, 0), t1 = get(42, 2 * M_PI);
            while (t1 < t0) t1 += 2 * M_PI;
            double a = std::hypot(mx, my), rot = std::atan2(my, mx);
            int n = std::max(32, (int)std::ceil((t1 - t0) / (2 * std::acos(std::max(-1.0, 1 - tol / unit / std::max(a, 1e-9))))));
            for (int j = 0; j <= n; ++j) {
                double t = t0 + (t1 - t0) * j / n;
                double ex = a * std::cos(t), ey = a * ratio * std::sin(t);
                pc.pts.push_back(P2(cx + ex * std::cos(rot) - ey * std::sin(rot), cy + ex * std::sin(rot) + ey * std::cos(rot)));
            }
            pc.closed = std::fabs(t1 - t0 - 2 * M_PI) < 1e-6;
            pieces.push_back(pc);
        } else if (type == "INSERT") {
            skipped.push_back("block references (INSERT): explode blocks before export");
        } else if (type == "TEXT" || type == "MTEXT") {
            skipped.push_back("text: convert to outlines before export");
        } else if (type == "HATCH" || type == "DIMENSION" || type == "POINT" || type == "SOLID" || type == "VIEWPORT") {
            // not geometry to cut
        } else if (type != "SEQEND" && type != "VERTEX") {
            skipped.push_back(type);
        }
        k = e;
    }
    // units
    for (auto& p : pieces) {
        for (auto& q : p.pts) q = P2(q.x() * unit, q.y() * unit);
        p.cx *= unit; p.cy *= unit; p.r *= unit;
    }
    // chain open pieces end to end
    const double jt = 0.01;
    auto close_to = [&](const P2& a, const P2& b) { return std::hypot(a.x() - b.x(), a.y() - b.y()) <= jt; };
    std::vector<Piece> open, done;
    for (auto& p : pieces) {
        if (p.pts.size() < 2) continue;
        if (p.closed) {
            if (!close_to(p.pts.front(), p.pts.back())) p.pts.push_back(p.pts.front());
            p.pts.back() = p.pts.front();
            done.push_back(p);
        } else if (close_to(p.pts.front(), p.pts.back()) && p.pts.size() > 3) {
            p.pts.back() = p.pts.front();
            p.closed = true;
            done.push_back(p);
        } else {
            open.push_back(p);
        }
    }
    std::vector<bool> used(open.size(), false);
    for (size_t a = 0; a < open.size(); ++a) {
        if (used[a]) continue;
        used[a] = true;
        Path2 chain = open[a].pts;
        bool grew = true;
        while (grew) {
            grew = false;
            for (size_t b = 0; b < open.size(); ++b) {
                if (used[b]) continue;
                const Path2& q = open[b].pts;
                if (close_to(chain.back(), q.front())) { chain.insert(chain.end(), q.begin() + 1, q.end()); }
                else if (close_to(chain.back(), q.back())) { chain.insert(chain.end(), q.rbegin() + 1, q.rend()); }
                else if (close_to(chain.front(), q.back())) { chain.insert(chain.begin(), q.begin(), q.end() - 1); }
                else if (close_to(chain.front(), q.front())) { Path2 r(q.rbegin(), q.rend() - 1); chain.insert(chain.begin(), r.begin(), r.end()); }
                else continue;
                used[b] = true;
                grew = true;
            }
        }
        Piece pc;
        pc.layer = open[a].layer;
        pc.pts = chain;
        if (chain.size() > 3 && close_to(chain.front(), chain.back())) {
            pc.pts.back() = pc.pts.front();
            pc.closed = true;
        }
        done.push_back(pc);
    }
    Design d;
    d.path = path;
    int n = 0;
    for (auto& p : done) {
        Shape2 s;
        s.id = ++n;
        s.name = (p.layer.empty() ? std::string("shape") : p.layer) + " " + std::to_string(n);
        if (p.closed) s.rings.push_back(p.pts);
        else s.lines.push_back(p.pts);
        if (p.circle) { s.circle = true; s.cx = p.cx; s.cy = p.cy; s.r = p.r; }
        d.shapes.push_back(std::move(s));
    }
    if (d.shapes.empty()) throw std::runtime_error("DXF '" + path + "' has no 2D geometry");
    d.notes.push_back(unit_note);
    if (!skipped.empty()) {
        std::sort(skipped.begin(), skipped.end());
        skipped.erase(std::unique(skipped.begin(), skipped.end()), skipped.end());
        std::string s = "DXF entities not used: ";
        for (size_t j = 0; j < skipped.size(); ++j) s += (j ? ", " : "") + skipped[j];
        d.notes.push_back(s);
    }
    return finish_design(std::move(d));
}

}  // namespace z1
