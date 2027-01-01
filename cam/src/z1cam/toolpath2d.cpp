#include "z1cam/toolpath2d.hpp"
#include "z1cam/thread.hpp"


#include <algorithm>
#include <cmath>
#include <cstdio>

#include "z1cam/cancel.hpp"
#include "z1cam/cutout.hpp"
#include "z1cam/post.hpp"

namespace z1 {

namespace {

constexpr double kHop = 1.0;  // short retract above the stock top for links inside one op (mm)

// closed ring starting at its vertex nearest to (x, y)
Path2 start_near(const Path2& ring, double x, double y) {
    if (ring.size() < 3) return ring;
    size_t n = ring.size() - 1, best = 0;
    double bd = 1e300;
    for (size_t i = 0; i < n; ++i) {
        double d = std::hypot(ring[i].x() - x, ring[i].y() - y);
        if (d < bd) { bd = d; best = i; }
    }
    Path2 out;
    for (size_t k = 0; k < n; ++k) out.push_back(ring[(best + k) % n]);
    out.push_back(out.front());
    return out;
}

// Climb milling with an M3 (clockwise) spindle keeps the finished wall on the right of the travel.
// Boost rings: outer clockwise, holes counter-clockwise, i.e. the region on the right. For an
// outside contour the wall (part) is the region -> keep; for inside / pocket the wall is outside
// the region -> reverse. Conventional milling is the opposite.
void orient(std::vector<Path2>& rings, bool wall_is_region, bool climb) {
    if (wall_is_region != climb)
        for (auto& r : rings) std::reverse(r.begin(), r.end());
}

std::vector<double> levels_for(double depth, double stepdown) {
    std::vector<double> z;
    int n = std::max(1, (int)std::ceil(depth / stepdown - 1e-9));
    for (int k = 1; k <= n; ++k) z.push_back(-std::min(depth, k * stepdown));
    return z;
}

double ceil01(double z) { return std::ceil(z * 100.0 - 1e-6) / 100.0; }  // round up to the 0.01 mm output grid

struct Emit {
    const Job& job;
    OpPath& P;
    double feed, plunge;
    bool started = false;
    double x = 0, y = 0, z = 0;
    void pt(int motion, double nx, double ny, double nz, double f) {
        if (started && nx == x && ny == y && nz == z) return;
        P.pts.push_back({nx, ny, nz, motion, f});
        x = nx; y = ny; z = nz;
        P.zmin = std::min(P.zmin, nz);
    }
    // to (nx, ny) at height `h` above the stock (start height by default), ready to plunge
    void go_to(double nx, double ny, double h = NAN) {
        if (std::isnan(h)) h = job.start_z;
        if (!started) {
            started = true;
            P.start_x = nx; P.start_y = ny;
            x = nx; y = ny; z = job.start_z;
            return;
        }
        if (z < h) pt(0, x, y, h, 0);
        pt(0, nx, ny, std::max(h, z), 0);
    }
    void down(double nz) { pt(1, x, y, nz, plunge); }
    void up(double nz) { pt(1, x, y, nz, feed); }
    void cut(double nx, double ny, double nz) { pt(1, nx, ny, nz, feed); }
    void retract() { if (started && z < job.start_z) pt(0, x, y, job.start_z, 0); }
};

// A closed ring with arc-length positions, walked with an optional ramp and tabs.
struct RingWalk {
    const Path2& ring;
    std::vector<double> cum;  // arc length at each vertex
    double L = 0;
    explicit RingWalk(const Path2& r) : ring(r) {
        cum.push_back(0);
        for (size_t i = 1; i < r.size(); ++i) cum.push_back(cum.back() + std::hypot(r[i].x() - r[i - 1].x(), r[i].y() - r[i - 1].y()));
        L = cum.back();
    }
    P2 at(double s) const {
        s = std::fmod(s, L);
        if (s < 0) s += L;
        size_t i = std::upper_bound(cum.begin(), cum.end(), s) - cum.begin();
        i = std::clamp<size_t>(i, 1, ring.size() - 1);
        double seg = cum[i] - cum[i - 1], t = seg > 0 ? (s - cum[i - 1]) / seg : 0;
        return P2(ring[i - 1].x() + (ring[i].x() - ring[i - 1].x()) * t, ring[i - 1].y() + (ring[i].y() - ring[i - 1].y()) * t);
    }
    // Walk from arc position s0 for `len` (wrapping). Height descends from z_from at `slope`
    // (dz per mm of path) until z_to, then stays; over tab spans it is raised to tab_top.
    void walk(Emit& E, double s0, double len, double z_from, double z_to, double slope,
              const std::vector<std::pair<double, double>>& spans_in, double tab_top) const {
        // tabs only matter when this walk goes below their top (no extra points on upper levels)
        static const std::vector<std::pair<double, double>> kNone;
        const auto& spans = z_to < tab_top ? spans_in : kNone;
        auto zlin = [&](double s) { return slope > 0 ? std::max(z_to, z_from - (s - s0) * slope) : z_to; };
        auto in_span = [&](double s) {
            double m = std::fmod(s, L);
            if (m < 0) m += L;
            for (auto& sp : spans)
                if (m > sp.first && m < sp.second) return true;
            return false;
        };
        auto zeff = [&](double s, bool span) { double z = zlin(s); return span ? std::max(z, tab_top) : z; };
        std::vector<double> br{s0, s0 + len};
        const int laps = (int)std::ceil((s0 + len) / L) + 1;
        for (int k = (int)std::floor(s0 / L) - 1; k <= laps; ++k) {
            for (double c : cum) br.push_back(c + k * L);
            for (auto& sp : spans) { br.push_back(sp.first + k * L); br.push_back(sp.second + k * L); }
        }
        if (slope > 0) {
            br.push_back(s0 + (z_from - z_to) / slope);
            if (!spans.empty() && tab_top < z_from && tab_top > z_to) br.push_back(s0 + (z_from - tab_top) / slope);
        }
        std::sort(br.begin(), br.end());
        std::vector<double> b2;
        for (double b : br)
            if (b >= s0 - 1e-9 && b <= s0 + len + 1e-9 && (b2.empty() || b - b2.back() > 1e-7)) b2.push_back(b);
        for (size_t k = 1; k < b2.size(); ++k) {
            const double a = b2[k - 1], b = b2[k];
            const bool span = !spans.empty() && in_span((a + b) / 2);
            const double za = zeff(a, span), zb = zeff(b, span);
            if (za > E.z + 1e-9) E.up(za);
            else if (za < E.z - 1e-9) E.down(za);
            P2 q = at(b);
            E.cut(q.x(), q.y(), zb);
        }
    }
};

std::string list_names(const std::vector<std::string>& v) {
    std::string s;
    for (size_t i = 0; i < v.size() && i < 12; ++i) s += (i ? ", " : "") + v[i];
    if (v.size() > 12) s += " ... (" + std::to_string(v.size()) + " in all)";
    return s;
}

// even-odd combination of the selected shapes' regions
MPoly combine(const std::vector<const Shape2*>& shapes) {
    MPoly out;
    for (auto* s : shapes) {
        if (s->region.empty()) continue;
        if (out.empty()) { out = s->region; continue; }
        MPoly x;
        bg::sym_difference(out, s->region, x);
        out = std::move(x);
    }
    return out;
}

// cut one closed ring through all levels, with ramps and tabs
void ring_levels(Emit& E, const Path2& ring, const std::vector<double>& lv, double slope, const std::vector<std::pair<double, double>>& spans,
                 double tab_top) {
    RingWalk W(ring);
    E.go_to(ring[0].x(), ring[0].y());
    double s = 0, zprev = 0;
    if (slope > 0) E.down(0.0);
    for (double z : lv) {
        if (slope > 0) {
            const double ramp = (zprev - z) / slope;
            W.walk(E, s, ramp + W.L, zprev, z, slope, spans, tab_top);
            s += ramp + W.L;
        } else {
            E.down(z);
            W.walk(E, 0, W.L, z, z, 0, spans, tab_top);
        }
        zprev = z;
    }
    E.retract();
}

}  // namespace

OpPath make_2d(const Job& job, const Operation& op, const Tool& tool, const Design& d, std::vector<Allowed2D>* allowed) {
    OpPath P;
    P.op = op;
    P.tool = tool;
    P.zmin = 0;
    const bool vbit = tool.kind == ToolKind::VBit && !tool.is_drill;
    if ((tool.thread_d > 0) != (op.type == OpType::Thread))
        throw RefusedError(op.name + " REFUSED: " + (op.type == OpType::Thread ? "a thread needs a thread mill. Choose one for this toolpath" : "a thread mill only cuts threads. Choose another bit"));
    if ((op.type == OpType::Chamfer || op.type == OpType::VCarve) && !vbit)
        throw RefusedError(op.name + " REFUSED: " + (op.type == OpType::Chamfer ? "chamfering" : "V-carving") + " needs a V-bit or chamfer bit");
    if (op.type != OpType::Chamfer && op.type != OpType::VCarve && !(op.depth > 0)) throw RefusedError(op.name + " REFUSED: depth must be > 0");
    if (op.depth > job.H + 1e-9)
        throw RefusedError(op.name + " REFUSED: depth " + std::to_string(op.depth) + " mm is below the stock bottom (stock " +
                           std::to_string(job.H) + " mm): it would cut the spoilboard");

    // ---- shapes
    std::vector<const Shape2*> shapes;
    if (op.shapes.empty()) {
        for (auto& s : d.shapes) shapes.push_back(&s);
    } else {
        std::vector<std::string> missing;
        for (int id : op.shapes) {
            const Shape2* s = find_shape(d, id);
            if (s) shapes.push_back(s);
            else missing.push_back("#" + std::to_string(id));
        }
        if (!missing.empty()) throw RefusedError(op.name + " REFUSED: shapes not in the design: " + list_names(missing));
    }
    Emit E{job, P, op.feed, op.plunge_feed};
    std::vector<Allowed2D> A;
    auto allow = [&](MPoly r, double depth) { A.push_back({std::move(r), depth, op.name}); };
    const double slope = op.ramp_angle > 0 ? std::tan(op.ramp_angle * M_PI / 180.0) : 0;
    if (op.ramp_angle > 0) P.notes.push_back("ramped entry at " + std::to_string((int)std::lround(op.ramp_angle)) + " deg along the path");

    if (op.type == OpType::Drill) {
        std::vector<std::string> bad;
        std::vector<const Shape2*> holes;
        for (auto* s : shapes) {
            if (s->circle) holes.push_back(s);
            else if (!op.shapes.empty()) bad.push_back(s->name);
        }
        if (!bad.empty()) throw RefusedError(op.name + " REFUSED: drilling needs circles; not circles: " + list_names(bad));
        if (holes.empty()) throw RefusedError(op.name + " REFUSED: no circles to drill in the design");
        std::vector<std::string> sizes;
        for (auto* h : holes)
            if (std::fabs(2 * h->r - 2 * tool.r_cut) > 0.2) {
                char b[160];
                std::snprintf(b, sizeof b, "%s (circle %.2f mm, tool %.2f mm)", h->name.c_str(), 2 * h->r, 2 * tool.r_cut);
                sizes.push_back(b);
            }
        if (!sizes.empty()) P.notes.push_back("hole size differs from the tool by more than 0.2 mm: " + list_names(sizes));
        std::vector<bool> done(holes.size(), false);
        MPoly reg;
        for (size_t n = 0; n < holes.size(); ++n) {
            size_t best = 0;
            double bd = 1e300;
            for (size_t i = 0; i < holes.size(); ++i)
                if (!done[i]) {
                    double dd = std::hypot(holes[i]->cx - E.x, holes[i]->cy - E.y);
                    if (dd < bd) { bd = dd; best = i; }
                }
            done[best] = true;
            const Shape2* h = holes[best];
            E.go_to(h->cx, h->cy);
            if (op.peck > 0 && op.peck < op.depth) {
                double reached = 0;
                while (reached < op.depth - 1e-9) {
                    double next = std::min(op.depth, reached + op.peck);
                    if (reached > 0) E.down(std::min(0.0, -reached + 0.2));  // back near the bottom
                    E.down(-next);
                    reached = next;
                    if (reached < op.depth - 1e-9) E.pt(0, E.x, E.y, kHop, 0);  // clear chips above the stock
                }
            } else {
                E.down(-op.depth);
            }
            E.retract();
            reg = unite(reg, offset(h->region, 0.05));
            ++P.rows;
        }
        P.levels = 1;
        allow(reg, op.depth);
    } else if (op.type == OpType::Thread) {
        const std::string what = thread_name(tool);
        std::vector<std::string> bad;
        std::vector<const Shape2*> holes;
        for (auto* s : shapes) {
            char b[120];
            if (!s->circle) {
                if (!op.shapes.empty()) bad.push_back(s->name + " (not a circle)");
            } else if (std::fabs(2 * s->r - tool.thread_drill) > kThreadHoleTol && std::fabs(2 * s->r - tool.thread_d) > kThreadHoleTol) {
                std::snprintf(b, sizeof b, "%s (%.2f mm)", s->name.c_str(), 2 * s->r);
                if (!op.shapes.empty()) bad.push_back(b);
            } else holes.push_back(s);
        }
        if (!bad.empty()) throw RefusedError(op.name + " REFUSED: " + what + " goes into circles of " + fmt2(tool.thread_drill) + " mm (the hole) or " + fmt2(tool.thread_d) +
                                             " mm (the screw). Not suitable: " + list_names(bad));
        if (holes.empty()) throw RefusedError(op.name + " REFUSED: the design has no circles for " + what);
        if (op.depth > tool.flute + 1e-9)
            throw RefusedError(op.name + " REFUSED: " + fmt2(op.depth) + " mm deep, but this thread mill reaches " + fmt2(tool.flute) + " mm");
        const double p = tool.thread_pitch, R1 = (tool.thread_d + op.thread_fit) / 2 - tool.R, R0 = std::max(0.0, tool.thread_drill / 2 - tool.R);
        if (!(R1 > R0)) throw RefusedError(op.name + " REFUSED: this thread mill is too wide for " + what);
        // the preset's feed is taken as the speed of the teeth on the wall; the middle of the mill goes slower by this ratio
        E.feed = op.feed * R1 / (R1 + tool.R);
        MPoly reg;
        std::vector<bool> done(holes.size(), false);
        const int kSteps = 32;  // per turn
        for (size_t n = 0; n < holes.size(); ++n) {
            size_t best = 0;
            double bd = 1e300;
            for (size_t i = 0; i < holes.size(); ++i)
                if (const double dd = std::hypot(holes[i]->cx - E.x, holes[i]->cy - E.y); !done[i] && dd < bd) { bd = dd; best = i; }
            done[best] = true;
            const Shape2* h = holes[best];
            const double cx = std::round(h->cx * 100) / 100, cy = std::round(h->cy * 100) / 100;
            E.go_to(cx, cy);
            for (int k = 1; k <= op.passes; ++k) {
                const double R = R0 + (R1 - R0) * std::sqrt((double)k / op.passes), z0 = -op.depth;
                E.down(z0);
                for (int i = 1; i <= kSteps / 4; ++i) {  // half a small circle from the middle to the wall: a quarter turn, a quarter pitch
                    const double a = -M_PI / 2 * (1 - (double)i / (kSteps / 4)), r = R * std::cos(a);
                    E.cut(cx + r * std::cos(a), cy + r * std::sin(a), z0 + p / 4 * i / (kSteps / 4));
                }
                const int turns = (int)std::ceil((op.depth + p / 2) / p * kSteps);
                double a = 0, z = z0 + p / 4;
                for (int i = 1; z < p / 2 && i <= turns; ++i) {
                    a = 2 * M_PI * i / kSteps;
                    z = z0 + p / 4 + p * i / kSteps;
                    E.cut(cx + R * std::cos(a), cy + R * std::sin(a), z);
                }
                for (int i = 1; i <= kSteps / 4; ++i) {  // and back to the middle, above the stock
                    const double b = M_PI / 2 * i / (kSteps / 4), r = R * std::cos(b);
                    E.cut(cx + r * std::cos(a + b), cy + r * std::sin(a + b), z + p / 4 * i / (kSteps / 4));
                }
            }
            E.retract();
            reg = unite(reg, offset(h->region, (tool.thread_d + op.thread_fit) / 2 - h->r + 0.02));
            ++P.rows;
        }
        P.levels = op.passes;
        P.notes.push_back(what + " in " + std::to_string(holes.size()) + " hole(s), " + fmt2(op.depth) + " mm deep; the mill's middle moves at " + fmt2(E.feed) + " mm/min");
        allow(reg, op.depth);
    } else if (op.type == OpType::Contour && op.side != Side::On) {
        std::vector<std::string> skipped;
        for (auto* s : shapes)
            if (s->region.empty() && !op.shapes.empty()) skipped.push_back(s->name);
        if (!skipped.empty()) throw RefusedError(op.name + " REFUSED: open paths have no inside or outside: " + list_names(skipped) +
                                                 " (use Engrave or Contour on the line)");
        MPoly region = combine(shapes);
        if (region.empty()) throw RefusedError(op.name + " REFUSED: the design has no closed shapes");
        const double Rd = tool.radius_at_height(op.depth);
        const auto lv = levels_for(op.depth, op.stepdown);
        P.levels = (int)lv.size();
        const bool outside = op.side == Side::Outside;
        MPoly centre = offset(region, outside ? Rd : -Rd);
        if (centre.empty()) throw RefusedError(op.name + " REFUSED: the tool (diameter " + std::to_string(2 * Rd) + " mm) does not fit inside the shapes");
        if (outside) {
            size_t holes_in = 0, holes_out = 0;
            for (auto& p : region) holes_in += p.inners().size();
            for (auto& p : centre) holes_out += p.inners().size();
            if (holes_out < holes_in) P.notes.push_back(std::to_string(holes_in - holes_out) + " inner hole(s) too small for the tool: not cut");
        } else if (centre.size() < region.size()) {
            P.notes.push_back("parts of the shapes are too narrow for the tool: not cut");
        }
        std::vector<Path2> rings = boundary_rings(centre);
        orient(rings, outside, op.climb);
        const double tab_top = -(op.depth - op.tab_height);
        const bool tabs_ok = op.tabs > 0 && op.tab_height > 0 && op.tab_height < op.depth;
        if (op.tabs > 0 && !tabs_ok) P.notes.push_back("tabs ignored: tab height must be between 0 and the depth");
        std::vector<bool> done(rings.size(), false);
        for (size_t n = 0; n < rings.size(); ++n) {
            throw_if_cancelled();
            size_t best = 0;
            double bd = 1e300;
            for (size_t i = 0; i < rings.size(); ++i)
                if (!done[i])
                    for (auto& q : rings[i]) {
                        double dd = std::hypot(q.x() - E.x, q.y() - E.y);
                        if (dd < bd) { bd = dd; best = i; }
                    }
            done[best] = true;
            Path2 ring = start_near(rings[best], E.x, E.y);
            std::vector<std::pair<double, double>> spans;
            const double Lr = path_length(ring);
            if (tabs_ok) {
                const double half = (op.tab_width + 2 * Rd) / 2;
                if (2 * half * op.tabs > 0.6 * Lr) P.notes.push_back("a path is too short for " + std::to_string(op.tabs) + " tabs: no tabs on it");
                else
                    for (int t = 0; t < op.tabs; ++t) {
                        double c = (t + 0.5) * Lr / op.tabs;
                        spans.push_back({c - half, c + half});
                        const RingWalk W(ring);
                        const P2 q = W.at(c), a = W.at(c - 1), b = W.at(c + 1);
                        const double l = std::max(1e-9, std::hypot(b.x() - a.x(), b.y() - a.y()));
                        TabSpot ts;  // for the picture only: the cut itself is unchanged
                        ts.x = q.x(); ts.y = q.y(); ts.tx = (b.x() - a.x()) / l; ts.ty = (b.y() - a.y()) / l;
                        ts.width = op.tab_width; ts.height = op.tab_height + (job.H - op.depth); ts.kerf = 2 * Rd; ts.s = c;
                        P.tabs.push_back(ts);
                    }
            }
            ring_levels(E, ring, lv, slope, spans, tab_top);
            ++P.rows;
        }
        allow(outside ? subtract(offset(region, 2 * Rd + 0.1), region) : region, op.depth);
    } else if (op.type == OpType::Pocket) {
        MPoly region = combine(shapes);
        if (region.empty()) throw RefusedError(op.name + " REFUSED: no closed shapes to pocket");
        const double Rd = tool.radius_at_height(op.depth);
        const auto lv = levels_for(op.depth, op.stepdown);
        P.levels = (int)lv.size();
        const MPoly c0 = offset(region, -Rd);
        if (c0.empty()) throw RefusedError(op.name + " REFUSED: the tool (diameter " + std::to_string(2 * Rd) + " mm) does not fit inside the shapes");
        if (op.stepover > 1.8 * Rd) P.notes.push_back("stepover above 90 % of the tool diameter: material may remain between passes");
        std::vector<std::vector<Path2>> by_k;  // rings per offset index, k = 0 is the wall
        for (int k = 0; k < 100000; ++k) {
            MPoly ck = k == 0 ? c0 : offset(c0, -k * op.stepover);
            if (ck.empty()) break;
            auto rs = boundary_rings(ck);
            orient(rs, false, op.climb);
            by_k.push_back(std::move(rs));
        }
        P.stepover_used = op.stepover;
        double zprev = 0;
        for (double z : lv) {
            throw_if_cancelled();
            bool at_depth = false;
            for (int k = (int)by_k.size() - 1; k >= 0; --k) {
                std::vector<bool> done(by_k[k].size(), false);
                for (size_t n = 0; n < by_k[k].size(); ++n) {
                    size_t best = 0;
                    double bd = 1e300;
                    for (size_t i = 0; i < by_k[k].size(); ++i)
                        if (!done[i])
                            for (auto& q : by_k[k][i]) {
                                double dd = std::hypot(q.x() - E.x, q.y() - E.y);
                                if (dd < bd) { bd = dd; best = i; }
                            }
                    done[best] = true;
                    Path2 ring = start_near(by_k[k][best], E.x, E.y);
                    RingWalk W(ring);
                    Line link{P2(E.x, E.y), ring[0]};
                    if (at_depth && bg::covered_by(link, c0)) {
                        E.cut(ring[0].x(), ring[0].y(), z);
                        W.walk(E, 0, W.L, z, z, 0, {}, 0);
                    } else {
                        E.go_to(ring[0].x(), ring[0].y(), at_depth ? kHop : NAN);
                        if (slope > 0) {
                            E.down(zprev);
                            W.walk(E, 0, (zprev - z) / slope + W.L, zprev, z, slope, {}, 0);
                        } else {
                            E.down(z);
                            W.walk(E, 0, W.L, z, z, 0, {}, 0);
                        }
                        at_depth = true;
                    }
                    ++P.rows;
                }
            }
            E.retract();
            zprev = z;
        }
        allow(region, op.depth);
    } else if (op.type == OpType::Chamfer) {
        // V-bit with its tip flat just on the edge line: the cone cuts `width` into the part at the top
        MPoly region = combine(shapes);
        if (region.empty()) throw RefusedError(op.name + " REFUSED: no closed shapes to chamfer");
        const double w = op.chamfer_width, depth = w / tool.tan_ha, rtop = tool.rt + w;
        if (rtop > tool.r_cut + 1e-9 || depth > tool.flute + 1e-9) {
            char b[200];
            std::snprintf(b, sizeof b, " REFUSED: a %.2f mm chamfer needs the bit %.2f mm wide at %.2f mm depth; this bit is %.2f mm wide", w, 2 * rtop, depth,
                          2 * tool.r_cut);
            throw RefusedError(op.name + b);
        }
        if (depth > job.H + 1e-9) throw RefusedError(op.name + " REFUSED: the chamfer would be deeper than the stock");
        const bool outside = op.side != Side::Inside;
        MPoly centre = tool.rt > 1e-9 ? offset(region, outside ? tool.rt : -tool.rt) : region;
        if (centre.empty()) throw RefusedError(op.name + " REFUSED: the bit's tip does not fit inside the shapes");
        std::vector<Path2> rings = boundary_rings(centre);
        orient(rings, outside, op.climb);
        const auto lv = levels_for(depth, op.stepdown > 0 ? op.stepdown : depth);
        P.levels = (int)lv.size();
        for (auto& r0 : rings) {
            throw_if_cancelled();
            Path2 ring = start_near(r0, E.x, E.y);
            ring_levels(E, ring, lv, 0, {}, 0);
            ++P.rows;
        }
        char b[120];
        std::snprintf(b, sizeof b, "chamfer %.2f mm wide, %.3f mm deep", w, depth);
        P.notes.push_back(b);
        // allowed: the waste side to full depth; into the part a staircase following the 45-ish slope
        const int N = 10;
        if (outside) allow(subtract(offset(region, tool.rt + rtop + 0.1), region), depth);
        else allow(region, depth);
        for (int k = 0; k < N; ++k) {
            double t = (k + 1) * w / N;
            MPoly band = outside ? subtract(region, offset(region, -t)) : subtract(offset(region, t), region);
            allow(band, (w - k * w / N) / tool.tan_ha);
        }
    } else if (op.type == OpType::VCarve) {
        MPoly region = combine(shapes);
        if (region.empty()) throw RefusedError(op.name + " REFUSED: no closed shapes to carve");
        const double dmax = op.depth > 0 ? op.depth : std::min(job.H, tool.flute);
        const double so = op.stepover > 0 ? op.stepover : std::min(0.1, std::max(0.02, 1.8 * tool.rt));
        const double step = 0.05;
        RegionIndex ri(region, 2.0);
        const double rmax = tool.rt + dmax * tool.tan_ha;
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (auto& r : boundary_rings(region))
            for (auto& q : r) { x0 = std::min(x0, q.x()); x1 = std::max(x1, q.x()); y0 = std::min(y0, q.y()); y1 = std::max(y1, q.y()); }
        const int rows = (int)std::floor((y1 - y0) / so);
        bool fwd = true;
        for (int k = 0; k <= rows; ++k) {
            throw_if_cancelled();
            const double y = y0 + so / 2 + k * so;
            if (y >= y1) break;
            const int nx = (int)std::ceil((x1 - x0) / step);
            // samples: depth from the distance to the edge (cone just touching it at the stock top)
            std::vector<std::pair<double, double>> pts;  // (x, z), z < 0 where cutting
            for (int i = 0; i <= nx; ++i) {
                double x = x0 + i * step;
                double z = 0;
                if (ri.inside(x, y)) {
                    double D = ri.boundary_dist(x, y, rmax);
                    z = D > tool.rt ? -std::min(dmax, (D - tool.rt) / tool.tan_ha) : 0;
                }
                pts.push_back({x, ceil01(z)});
            }
            if (!fwd) std::reverse(pts.begin(), pts.end());
            fwd = !fwd;
            // segments of cutting samples, simplified (never deeper than a sample by more than 0.0005)
            size_t i = 0;
            while (i < pts.size()) {
                while (i < pts.size() && pts[i].second >= -0.004) ++i;
                size_t j = i;
                while (j < pts.size() && pts[j].second < -0.004) ++j;
                if (j > i) {
                    std::vector<size_t> keep{i};
                    size_t a = i;
                    for (size_t b = i + 1; b < j; ++b) {
                        // can we go straight from a to b+1?
                        size_t c = b + 1;
                        if (c >= j) break;
                        bool ok = true;
                        for (size_t m = a + 1; m < c && ok; ++m) {
                            double t = (pts[m].first - pts[a].first) / (pts[c].first - pts[a].first);
                            double zc = pts[a].second + t * (pts[c].second - pts[a].second);
                            if (zc < pts[m].second - 0.0005 || zc > pts[m].second + 0.003) ok = false;
                        }
                        if (!ok) { keep.push_back(b); a = b; }
                    }
                    keep.push_back(j - 1);
                    E.go_to(pts[i].first, y, P.pts.empty() ? NAN : kHop);
                    E.down(pts[i].second);
                    for (size_t q = 1; q < keep.size(); ++q) E.cut(pts[keep[q]].first, y, pts[keep[q]].second);
                    E.pt(0, E.x, E.y, kHop, 0);
                    ++P.rows;
                }
                i = j;
            }
        }
        E.retract();
        if (P.pts.empty()) throw RefusedError(op.name + " REFUSED: the shapes are narrower than the bit's tip: nothing to carve");
        P.stepover_used = so;
        P.levels = 1;
        char b[160];
        std::snprintf(b, sizeof b, "raster V-carve, rows %.3f mm apart along X, deepest %.3f mm%s", so, -P.zmin,
                      op.depth > 0 ? " (depth limit: wide areas get a flat bottom)" : "");
        P.notes.push_back(b);
        allow(region, std::max(-P.zmin, 0.0));
    } else {  // engrave / contour on the line
        std::vector<Path2> rings, lines;
        for (auto* s : shapes) {
            for (auto& r : s->rings) rings.push_back(r);
            for (auto& l : s->lines) lines.push_back(l);
        }
        if (rings.empty() && lines.empty()) throw RefusedError(op.name + " REFUSED: nothing to engrave");
        const double Rd = tool.radius_at_height(op.depth);
        const auto lv = levels_for(op.depth, op.stepdown);
        P.levels = (int)lv.size();
        MLine ml;
        for (auto& r : rings) ml.push_back(Line(r.begin(), r.end()));
        for (auto& l : lines) ml.push_back(Line(l.begin(), l.end()));
        for (auto& r : rings) {
            throw_if_cancelled();
            Path2 ring = start_near(r, E.x, E.y);
            ring_levels(E, ring, lv, 0, {}, 0);
            ++P.rows;
        }
        for (auto& l0 : lines) {
            throw_if_cancelled();
            Path2 l = l0;
            if (std::hypot(l.back().x() - E.x, l.back().y() - E.y) < std::hypot(l.front().x() - E.x, l.front().y() - E.y))
                std::reverse(l.begin(), l.end());
            E.go_to(l[0].x(), l[0].y());
            for (double z : lv) {
                E.down(z);
                for (size_t i = 1; i < l.size(); ++i) E.cut(l[i].x(), l[i].y(), z);
                std::reverse(l.begin(), l.end());  // next level runs back
            }
            E.retract();
            ++P.rows;
        }
        allow(buffer_lines(ml, Rd + 0.1), op.depth);
    }
    if (P.pts.empty()) throw RefusedError(op.name + " REFUSED: produced no toolpath");
    E.retract();
    if (allowed) *allowed = std::move(A);
    return P;
}

OpPath make_cutout(const Job& job, const Operation& op, const Tool& tool, const Mesh& m, const MeshIndex& idx, std::vector<Allowed2D>* allowed, double band,
                   double band_wanted) {
    OpPath P;
    P.op = op;
    // the second side of a two-sided part: through the web only, and as far into the air below it as job.sp.over
    const bool web = job.sp.through > 0;
    const double H = web ? job.sp.through : job.H, over = web ? job.sp.over : 0;
    P.op.depth = H + over;
    P.tool = tool;
    P.zmin = 0;
    char b[600];
    const std::string no = op.name + " REFUSED: ";
    const double d = 2 * tool.R;
    if (tool.kind != ToolKind::Flat || tool.is_drill) throw RefusedError(no + "cutting a part out needs a flat end mill. Choose one for this toolpath.");
    if (tool.flute + 1e-9 < H) {
        std::snprintf(b, sizeof b, "the bit is too short to cut through: it cuts %s mm deep and the stock is %s mm thick. Choose a flat bit with at least %s mm of "
                      "cutting length, or use thinner stock.", fmt2(tool.flute).c_str(), fmt2(H).c_str(), fmt2(H).c_str());
        throw RefusedError(no + b);
    }
    if (op.tabs == 1) throw RefusedError(no + "one tab lets the part swing into the bit. Use at least 2 tabs, or 0 for automatic.");
    if (op.tab_height >= H + over) throw RefusedError(no + "the tabs are as thick as the stock. Make them thinner than " + fmt2(H) + " mm, or 0 for automatic.");
    int holes = 0;
    const MPoly outline = model_outline(m, idx, &holes);
    if (outline.empty()) throw RefusedError(no + "the model has no outline seen from above");
    const double Rc = tool.R + kOutlineGap;
    // ---- the frame of stock around the cut
    {
        const MPoly kerf = offset(outline, std::max(band, Rc + tool.R));
        bg::model::box<P2> kb;
        bg::envelope(kerf, kb);
        double loss[4];
        handcut_loss(job, loss);
        const double w[4] = {kb.min_corner().x() - loss[0], kb.min_corner().y() - loss[1], job.L - kb.max_corner().x() - loss[2], job.W - kb.max_corner().y() - loss[3]};
        static const char* const nm[4] = {"left", "front", "right", "back"};
        int worst = 0;
        for (int k = 1; k < 4; ++k)
            if (w[k] < w[worst]) worst = k;
        P.frame_width = w[worst];
        if (w[worst] < op.frame_min - 1e-6) {
            bg::model::box<P2> ob;
            bg::envelope(outline, ob);
            const double lx = loss[0] + loss[2], ly = loss[1] + loss[3];
            const double nx = std::ceil(ob.max_corner().x() - ob.min_corner().x() + 2 * cutout_border(std::max(d, band_wanted), op.frame_min, lx));
            const double ny = std::ceil(ob.max_corner().y() - ob.min_corner().y() + 2 * cutout_border(std::max(d, band_wanted), op.frame_min, ly));
            std::string have = w[worst] <= 0 ? "no stock would be left" : "only " + fmt2(w[worst]) + " mm of stock would be left";
            std::snprintf(b, sizeof b, "%s on the %s side to hold the part (%s mm wanted%s). Use stock of at least %s x %s mm with the model in the middle "
                          "(step 1, Fit to model), or a thinner bit.", have.c_str(), nm[worst], fmt2(op.frame_min).c_str(),
                          loss[worst] > 0 ? (", after a board cut " + fmt2(loss[worst]) + " mm short").c_str() : "", fmt2(nx).c_str(), fmt2(ny).c_str());
            throw RefusedError(no + b);
        }
    }
    const MPoly centre = offset(outline, Rc);
    std::vector<Path2> rings;  // outer rings only: an opening the offset closes or leaves inside is not cut
    for (auto& r : boundary_rings(centre)) {
        MPoly one = region_from_rings({r});
        bool inner = false;
        for (auto& p : centre)
            for (auto& h : p.inners())
                if (h.size() == r.size() && bg::equals(h.front(), r.front())) inner = true;
        if (!inner) rings.push_back(r);
    }
    orient(rings, true, op.climb);
    const auto lv = levels_for(H + over, op.stepdown);
    P.levels = (int)lv.size();
    const double slope = op.ramp_angle > 0 ? std::tan(op.ramp_angle * M_PI / 180.0) : 0;
    Emit E{job, P, op.feed, op.plunge_feed};
    std::vector<bool> done(rings.size(), false);
    double tab_h = 0;
    for (size_t n = 0; n < rings.size(); ++n) {
        throw_if_cancelled();
        size_t best = 0;
        double bd = 1e300;
        for (size_t i = 0; i < rings.size(); ++i)
            if (!done[i])
                for (auto& q : rings[i]) {
                    const double dd = std::hypot(q.x() - E.x, q.y() - E.y);
                    if (dd < bd) { bd = dd; best = i; }
                }
        done[best] = true;
        const Path2 ring = start_near(rings[best], E.x, E.y);
        const double Lr = path_length(ring);
        const TabSizes t = auto_tabs({op.tabs, op.tab_width, op.tab_height}, H, Lr, d);
        if (t.count * (t.width + d) > 0.8 * Lr) {
            std::snprintf(b, sizeof b, "%d tabs of %s mm do not fit on an outline %s mm long. Use fewer or narrower tabs, or 0 for automatic.", t.count,
                          fmt2(t.width).c_str(), fmt2(Lr).c_str());
            throw RefusedError(no + b);
        }
        const auto spots = place_tabs(ring, t.count, t.width, t.height, d);
        std::vector<std::pair<double, double>> spans;
        const double half = (t.width + d) / 2;
        for (auto& s : spots) {  // a tab over the ring's start is two spans
            const double a = s.s - half, e = s.s + half;
            spans.push_back({std::max(0.0, a), std::min(Lr, e)});
            if (a < 0) spans.push_back({a + Lr, Lr});
            if (e > Lr) spans.push_back({0, e - Lr});
        }
        tab_h = t.height;
        ring_levels(E, ring, lv, slope, spans, ceil01(-(H - t.height)));
        P.tabs.insert(P.tabs.end(), spots.begin(), spots.end());
        ++P.rows;
    }
    double bend = 0;
    for (auto& s : P.tabs) bend = std::max(bend, s.bend);
    std::snprintf(b, sizeof b, "%zu tabs, %s mm wide and %s mm thick, %s; %s mm of stock stays around the cut", P.tabs.size(),
                  fmt2(P.tabs.empty() ? 0 : P.tabs[0].width).c_str(), fmt2(tab_h).c_str(), web ? "in the web" : "at the bottom", fmt2(P.frame_width).c_str());
    P.notes.push_back(b);
    if (bend > 1.0) P.notes.push_back("the outline has no straight stretch for every tab: some sit on a curve");
    if (band_wanted > 0 && !(band > 0)) {
        std::snprintf(b, sizeof b, "the border is too narrow to clear the edge of the part: a rounded edge stays rough. It needs %s mm on every side", fmt2(cutout_border(
                      std::max(d, band_wanted), op.frame_min, std::max(job.handcut_x ? job.handcut_tol : 0, job.handcut_y ? job.handcut_tol : 0))).c_str());
        P.notes.push_back(b);
    }
    if (holes) P.notes.push_back(std::to_string(holes) + " opening(s) inside the model are not cut through");
    if (allowed) allowed->push_back({subtract(offset(outline, Rc + tool.R + 0.05), outline), H + over, op.name});
    if (P.pts.empty()) throw RefusedError(no + "nothing to cut");
    return P;
}

}  // namespace z1
