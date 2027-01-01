#include "z1cam/twosided.hpp"

#include <algorithm>
#include <cmath>

#include "z1cam/cancel.hpp"
#include "z1cam/cutout.hpp"
#include "z1cam/design.hpp"
#include "z1cam/mesh_index.hpp"
#include "z1cam/export.hpp"
#include "z1cam/pipeline.hpp"

namespace z1 {

namespace {

constexpr double kPi = 3.14159265358979323846;
const char* const kSide[2] = {"first side", "second side"};

std::string g9(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.9f", v);
    return b;
}

Tool pin_tool() {  // a needle: the surface height at a point
    Tool t;
    t.kind = ToolKind::Flat;
    t.R = 0.01;
    t.flute = 1;
    t.finalize();
    return t;
}

const Operation* cutout_of(const Job& job) {
    for (auto& o : job.ops)
        if (o.type == OpType::Cutout) return &o;
    return nullptr;
}

// the part's placement on the first side: its box, centred on the stock and moved by the job's offset
void part_box(const Job& job, const Mesh* raw, double size[3], double skim[2], const double* known = nullptr) {
    if (known) std::copy(known, known + 3, size);
    else {
        Mesh m = raw ? *raw : load_stl(job.model);
        apply_model_transform(m, job.transform);
        m.compute_bounds();
        size[0] = m.bmax.x - m.bmin.x;
        size[1] = m.bmax.y - m.bmin.y;
        size[2] = m.bmax.z - m.bmin.z;
    }
    const double rest = job.H - size[2];
    skim[0] = job.two.top >= 0 ? job.two.top : rest / 2;
    skim[1] = rest - skim[0];
}

double pin_room(const Job& job) { return job.two.pins ? 3 + job.two.pin_d + 0.1 + 2 : 0; }  // board edge, hole, wall to the trench
constexpr double kPinOdd = 2;  // the right / back hole sits this much further in: the board fits on the dowels one way round only

}  // namespace

ModelTransform turned_over(const ModelTransform& t, int turn) {
    // the last step of the transform is a turn about Z: F Rz(a) S = Rz(-a) S F for a half turn F about X or Y
    ModelTransform r = t;
    const double f[3] = {turn == 0 ? 1.0 : -1.0, turn == 0 ? -1.0 : 1.0, -1.0};
    for (int i = 0; i < 3; ++i)
        for (int k = 0; k < 3; ++k) r.orient[3 * i + k] = f[i] * t.orient[3 * i + k];
    r.rotate = -t.rotate;
    if (turn == 0) r.oy = -t.oy;
    else r.ox = -t.ox;
    return r;
}

V3 turn_point(const V3& p, int turn, double L, double W, double H) {
    return turn == 0 ? V3{p.x, W - p.y, -H - p.z} : V3{L - p.x, p.y, -H - p.z};
}

Mesh turned_mesh(const Mesh& m, int turn, double L, double W, double H) {
    Mesh r = m;
    for (auto& v : r.v) v = turn_point(v, turn, L, W, H);
    r.compute_bounds();
    return r;
}

Job side_job(const Job& job, int side, const TwoPlan* plan, const Mesh* raw, const double* known) {
    Job j = job;
    j.kind = "relief3d";
    j.outside_stock_top = true;
    j.name = job.name + (side == 0 ? ", side 1 (top)" : ", side 2 (bottom)");
    j.handcut_tol = 0;  // the board's real size goes into the job: the turn depends on it
    j.ops.clear();
    for (auto& o : job.ops)
        if (o.face == side) j.ops.push_back(o);
    double size[3], skim[2];
    part_box(job, raw, size, skim, known);
    if (side == 1) j.transform = turned_over(job.transform, job.two.turn);
    j.placement = g9((job.L - size[0]) / 2 + j.transform.ox) + "," + g9((job.W - size[1]) / 2 + j.transform.oy) + "," + g9(-(skim[side] + size[2]));
    j.sp.side = side;
    const Operation* cut = cutout_of(job);
    j.sp.frame = cut ? cut->frame_min : 5;
    j.sp.trench_z = plan ? -plan->depth[side] : -1;
    if (plan) {
        j.sp.through = job.H - plan->depth[0];
        j.sp.over = plan->over;
        for (auto& o : j.ops)
            if (o.type == OpType::Cutout) {
                o.tab_height = o.tab_height > 0 ? std::min(o.tab_height, plan->web) : plan->web;
                o.depth = j.sp.through;
            }
    }
    return j;
}

void two_border(const Job& job, double& bx, double& by) {
    const Operation* cut = cutout_of(job);
    const double frame = cut ? cut->frame_min : 5;
    double w = 0;
    if (cut) {
        double d = 3.175;
        try { d = 2 * tool_from_library(job, cut->tool_id, cut->tool_number).R; } catch (...) {}
        w = d + kOutlineGap;
    }
    for (int s = 0; s < 2; ++s) {
        Job j = job;
        j.kind = "relief3d";
        j.outside_stock_top = true;
        j.ops.clear();
        for (auto& o : job.ops)
            if (o.face == s) j.ops.push_back(o);
        j.sp.side = s;
        j.sp.trench_z = -1;
        w = std::max(w, wanted_edge_band(j).width);
    }
    by = std::ceil((w + frame) * 2 - 1e-9) / 2;
    bx = std::ceil((w + std::max(frame, pin_room(job) + (job.two.pins ? kPinOdd : 0))) * 2 - 1e-9) / 2;
}

TwoPlan two_plan(const Job& job, const Mesh* raw) {
    TwoPlan P;
    const double H = job.H;
    double size[3];
    part_box(job, raw, size, P.skim);
    P.mx = size[0]; P.my = size[1]; P.mz = size[2];
    if (P.mz > H + 1e-6)
        throw RefusedError("REFUSED: the part is " + fmt2(P.mz) + " mm high and the stock " + fmt2(H) + " mm thick. Use thicker stock or a smaller part (Fit to model gives " +
                           fmt2(std::ceil(P.mz) + 2) + " mm).");
    if (P.skim[1] < -1e-6)
        throw RefusedError("REFUSED: with " + fmt2(P.skim[0]) + " mm taken off above it, the part sticks out of the back of the stock. At most " + fmt2(H - P.mz) + " mm fits.");
    int n[2] = {0, 0};
    for (auto& o : job.ops) {
        if (o.face != 0 && o.face != 1) throw RefusedError(o.name + " REFUSED: a toolpath belongs to the first or the second side.");
        if (is_2d(o.type) && o.type != OpType::Cutout)
            throw RefusedError(o.name + " REFUSED: toolpaths from a drawing are not made in a two-sided job. Use roughing, finishing and detail toolpaths.");
        if (o.type == OpType::Cutout) {
            if (o.face == 0) throw RefusedError(o.name + " REFUSED: the part is cut out from the second side, when both are carved. Move the cut-out to the second side.");
        } else ++n[o.face];
    }
    for (int s = 0; s < 2; ++s)
        if (!n[s]) throw RefusedError(std::string("REFUSED: the ") + kSide[s] + " has no toolpath. Add roughing and finishing there, or use a 3D Relief job for a part carved from one side.");

    // ---- where the part is widest: there the web of stock between the two trenches must touch it
    const Job a = side_job(job, 0, nullptr, raw);
    const Scene sc = build_scene(a.model, a.L, a.W, a.H, a.placement, false, a.transform, raw);
    const Mesh back = turned_mesh(sc.model, job.two.turn, job.L, job.W, H);
    const MeshIndex up(sc.model, 1.0), lo(back, 1.0);
    auto cu = up.make_ctx(), cl = lo.make_ctx();
    const Tool pin = pin_tool();
    std::vector<std::pair<double, double>> span;  // depths below the first side's top between which the part is solid, just inside its outline
    for (auto& ring : boundary_rings(offset(model_outline(sc.model, up, &P.openings), -0.3))) {
        double left = 0;
        for (size_t i = 1; i < ring.size(); ++i) {
            const double x0 = ring[i - 1].x(), y0 = ring[i - 1].y(), dx = ring[i].x() - x0, dy = ring[i].y() - y0, len = std::hypot(dx, dy);
            for (; left <= len; left += 0.5) {
                const double u = len > 0 ? left / len : 0, x = x0 + dx * u, y = y0 + dy * u;
                const V3 q = turn_point({x, y, 0}, job.two.turn, job.L, job.W, H);
                const double zu = up.drop(x, y, pin, cu), zl = lo.drop(q.x, q.y, pin, cl);
                if (std::isfinite(zu) && std::isfinite(zl)) span.push_back({-zu, H + zl});
            }
            left -= len;
        }
    }
    if (span.empty()) throw RefusedError("REFUSED: the model has no outline seen from above, or it is thinner than 0.6 mm everywhere.");
    P.web = job.two.web > 0 ? job.two.web : std::clamp(std::round(3 * P.mz) / 10, 2.0, 3.0);
    if (P.web < 1) throw RefusedError("REFUSED: a web of " + fmt2(P.web) + " mm is too thin to hold the part while the second side is carved. Use at least 1 mm, or 0 for automatic.");
    const double c0 = 0.5 + P.web / 2, c1 = H - 0.5 - P.web / 2;
    if (c1 < c0) throw RefusedError("REFUSED: the stock is too thin for two sides: a web of " + fmt2(P.web) + " mm must stay in the middle. Use a 3D Relief job, or thicker stock.");
    double best = 1e300, b0 = c0, b1 = c0;
    for (double c = c0; c <= c1 + 1e-9; c += 0.05) {
        double miss = 0;
        for (auto& s : span) miss += c < s.first ? s.first - c : c > s.second ? c - s.second : 0;
        miss /= (double)span.size();
        if (miss < best - 1e-3) { best = miss; b0 = b1 = c; }
        else if (miss < best + 1e-3) b1 = c;
    }
    P.widest = std::round((b0 + b1) * 50) / 100;
    P.depth[0] = std::floor((P.widest - P.web / 2) * 100 + 0.5) / 100;
    P.depth[1] = H - P.web - P.depth[0];
    size_t hit = 0;
    for (auto& s : span) hit += std::min(s.second, P.depth[0] + P.web) - std::max(s.first, P.depth[0]) > std::min(0.5, P.web / 4);
    P.contact = (double)hit / span.size();
    if (P.contact < 0.3)
        throw RefusedError("REFUSED: the part's edge goes up and down too much: one flat web would touch only " + std::to_string((int)std::lround(100 * P.contact)) +
                           " % of its outline. Lay the model so that its widest line is level (step 1, Lay flat), or use a thicker web.");

    // ---- the bits and the border
    double foot = 0;  // a ball or V-bit leaves a corner this high where the trench meets the part
    for (auto& o : job.ops)
        if (o.face == 0 && is_finish(o.type)) foot = std::max(foot, tool_from_library(job, o.tool_id, o.tool_number).r_cut);
    P.over = std::max(0.0, std::min(foot + 0.2, P.depth[0] - 0.2));
    for (int s = 0; s < 2; ++s)
        for (auto& o : job.ops) {
            if (o.face != s) continue;
            const Tool t = tool_from_library(job, o.tool_id, o.tool_number);
            const double need = o.type == OpType::Cutout ? H - P.depth[0] + P.over : P.depth[s];
            if (t.flute + 1e-9 < need)
                throw RefusedError(o.name + " REFUSED: the bit cuts " + fmt2(t.flute) + " mm deep and this side goes " + fmt2(need) + " mm deep beside the part. Use a bit with a longer cutting length, or thinner stock.");
        }
    double bx = 0, by = 0;
    two_border(job, bx, by);
    const double have[4] = {sc.fx0, sc.fy0, job.L - sc.fx1, job.W - sc.fy1};
    static const char* const nm[4] = {"left", "front", "right", "back"};
    int worst = 0;
    double lack = -1e300;
    for (int k = 0; k < 4; ++k) {
        const double d = (k % 2 ? by : bx) - have[k];
        if (d > lack) { lack = d; worst = k; }
    }
    if (lack > 1e-6)
        throw RefusedError("REFUSED: only " + fmt2(have[worst]) + " mm of stock beside the part on the " + nm[worst] + ", " + fmt2(worst % 2 ? by : bx) +
                           " mm needed for the bits, the frame that holds the part" + (job.two.pins ? " and the dowels" : "") + ". Use stock of at least " + fmt2(std::ceil(P.mx + 2 * bx - 1e-9)) + " x " +
                           fmt2(std::ceil(P.my + 2 * by - 1e-9)) + " mm with the part in the middle (step 1, Fit to model).");
    if (job.two.pins) {
        const double e = 3 + (job.two.pin_d + 0.1) / 2;
        P.pin_x[0] = e;
        P.pin_x[1] = job.L - e - (job.two.turn == 0 ? kPinOdd : 0);
        // turned front to back, holes on the middle line stay where they are; turned left to right, the two change places
        P.pin_y[0] = P.pin_y[1] = job.W / 2;
        if (job.two.turn == 1) P.pin_y[0] = P.pin_y[1] = std::floor(job.W / 2) - kPinOdd;
    }
    return P;
}

Job pins_job(const Job& job, const TwoPlan& plan) {
    const Operation* tool = cutout_of(job);
    if (!tool)
        for (auto& o : job.ops)
            if (o.type == OpType::Roughing && !tool) tool = &o;
    if (!tool) throw RefusedError("Dowel holes REFUSED: they are made with the cut-out's bit, and the job has no cut-out.");
    const Tool t = tool_from_library(job, tool->tool_id, 1);
    const double hole = job.two.pin_d + 0.1, deep = job.H + job.two.pin_depth;
    if (!(job.two.pin_depth > 0)) throw RefusedError("Dowel holes REFUSED: they must go into the board under the stock, or the dowels have nothing to stand in.");
    if (t.kind != ToolKind::Flat || t.is_drill) throw RefusedError("Dowel holes REFUSED: they need a flat bit, and the cut-out uses another kind.");
    if (hole < 2 * t.R + 0.2) throw RefusedError("Dowel holes REFUSED: a " + fmt2(job.two.pin_d) + " mm dowel needs a thinner bit than the cut-out's " + fmt2(2 * t.R) + " mm. Use thicker dowels.");
    if (t.flute + 1e-9 < deep)
        throw RefusedError("Dowel holes REFUSED: they are " + fmt2(deep) + " mm deep (the stock and " + fmt2(job.two.pin_depth) + " mm into the board under it) and the cut-out's bit cuts " + fmt2(t.flute) +
                           " mm deep. Use a longer flat bit for the cut-out, or line the board up against its corner.");
    Job j = job;
    j.name = job.name + ", dowel holes";
    j.kind = "cnc2d";
    j.model.clear();
    j.H = deep;
    j.speed = 0;
    j.handcut_tol = 0;
    auto d = std::make_shared<Design>();
    for (int k = 0; k < 2; ++k) {
        Shape2 s;
        s.id = k + 1;
        s.name = k ? "right dowel" : "left dowel";
        Path2 r;
        for (int i = 0; i <= 96; ++i) r.push_back(P2(plan.pin_x[k] + hole / 2 * std::cos(2 * kPi * (i % 96) / 96), plan.pin_y[k] + hole / 2 * std::sin(2 * kPi * (i % 96) / 96)));
        s.rings.push_back(r);
        d->shapes.push_back(s);
    }
    d->width = job.L;
    d->height = job.W;
    auto done = std::make_shared<Design>(finish_design(*d));
    j.design_mem = done;
    j.design = "dowel holes";
    Operation o = *tool;
    o.type = OpType::Pocket;
    o.face = 0;
    o.name = "Dowel holes";
    o.tool_number = 1;
    o.depth = deep;
    o.shapes.clear();
    o.stepover = std::max(0.2, 0.4 * 2 * t.R);
    o.stepdown = std::min(o.stepdown > 0 ? o.stepdown : 1.0, 1.0);
    o.ramp_angle = 3;
    o.tabs = 0;
    o.speed = 0;
    j.ops = {o};
    return j;
}

namespace {

std::shared_ptr<const StockGrid> final_stock(const PipelineResult& R) {
    if (R.guard_ran && R.guard.sim.nx > 0) return std::make_shared<const StockGrid>(stock_grid(R.guard.sim));
    return R.chain.empty() ? nullptr : R.chain.back();
}

// what the first side carved, as the underside of the turned board
std::shared_ptr<const StockGrid> underside(const StockGrid& a, int turn, double L, double W, double H) {
    auto u = std::make_shared<StockGrid>();
    u->res = 0.1;
    u->nx = (int)std::ceil(L / u->res - 1e-9);
    u->ny = (int)std::ceil(W / u->res - 1e-9);
    u->z.resize((size_t)u->nx * u->ny);
    for (int j = 0; j < u->ny; ++j)
        for (int i = 0; i < u->nx; ++i) {
            const V3 q = turn_point({(i + 0.5) * u->res, (j + 0.5) * u->res, 0}, turn, L, W, H);
            u->z[(size_t)j * u->nx + i] = (float)(-H - a.at(q.x, q.y, 0.f));
        }
    return u;
}

}  // namespace

FinishedPart finished_part(const Job& job, const Mesh& m, const StockGrid& a, const StockGrid& b, Mesh* view) {
    FinishedPart F;
    const double L = job.L, W = job.W, H = job.H, c = 0.2;
    const Mesh back = turned_mesh(m, job.two.turn, L, W, H);
    const MeshIndex up(m, 1.0), lo(back, 1.0);
    auto cu = up.make_ctx(), cl = lo.make_ctx();
    const Tool pin = pin_tool();
    const int nx = (int)std::floor(L / c), ny = (int)std::floor(W / c);
    std::vector<float> top((size_t)nx * ny), bot((size_t)nx * ny);
    long long n[2] = {0, 0}, bad = 0;
    double sum[2] = {0, 0};
    F.thin = 1e9;
    V3 at{0, 0, 0};
    for (int j = 0; j < ny; ++j) {
        if ((j & 31) == 0) throw_if_cancelled();
        for (int i = 0; i < nx; ++i) {
            const V3 p{(i + 0.5) * c, (j + 0.5) * c, 0}, q = turn_point(p, job.two.turn, L, W, H);
            const double za = a.at(p.x, p.y, 0.f), zb = b.at(q.x, q.y, 0.f);
            top[(size_t)j * nx + i] = (float)za;
            bot[(size_t)j * nx + i] = (float)(-H - zb);
            if (p.x < m.bmin.x || p.x > m.bmax.x || p.y < m.bmin.y || p.y > m.bmax.y || !up.covered(p.x, p.y, cu)) continue;
            double low[2] = {1e9, 1e9}, mid[2] = {0, 0};  // the model's lowest place within a map cell: steps on steep walls are not cuts
            for (int k = 0; k < 9; ++k) {
                const double ox = (k % 3 - 1) * 0.1, oy = (k / 3 - 1) * 0.1;
                const double h[2] = {up.drop(p.x + ox, p.y + oy, pin, cu), lo.drop(q.x + ox, q.y + oy, pin, cl)};
                for (int s = 0; s < 2; ++s) {
                    low[s] = std::min(low[s], h[s]);  // -infinity beside the model
                    if (k == 4) mid[s] = h[s];
                }
            }
            const double z[2] = {za, zb};
            for (int s = 0; s < 2; ++s) {
                if (std::isfinite(low[s])) {
                    const double d = low[s] - z[s];
                    if (d > F.into) { F.into = d; at = p; }
                    if (d > 0.15) ++bad;
                }
                if (std::isfinite(mid[s])) {
                    const double r = std::max(0.0, z[s] - mid[s]);
                    sum[s] += r;
                    ++n[s];
                    F.left_max[s] = std::max(F.left_max[s], r);
                }
            }
            if (std::isfinite(low[0]) && std::isfinite(low[1]) && low[0] + low[1] + H > 0.5) F.thin = std::min(F.thin, za + H + zb);
        }
    }
    for (int s = 0; s < 2; ++s) F.left_mean[s] = n[s] ? sum[s] / n[s] : 0;
    if (F.thin > 1e8) F.thin = 0;
    F.ran = n[0] > 0;
    char t[400];
    if (bad * c * c > 0.5)
        std::snprintf(t, sizeof t, "the two sides do not make the model: up to %.2f mm is missing near X %.1f Y %.1f (first side's coordinates)", F.into, at.x, at.y);
    else {
        F.into = std::min(F.into, 0.15);
        std::snprintf(t, sizeof t, "both sides together make the model: nothing cut into it, %.2f mm (first side) and %.2f mm (second side) left on it on average", F.left_mean[0], F.left_mean[1]);
    }
    if (bad * c * c > 0.5) F.into = std::max(F.into, 0.16);
    F.line = t;
    if (view) {  // top, underside and the walls between solid and cut-through cells
        Mesh& v = *view;
        const int st = std::max(1, (int)std::lround(std::sqrt((double)nx * ny / 250000.0)));
        const int gx = nx / st, gy = ny / st;
        const double e = c * st;
        auto T = [&](int i, int j) { return top[(size_t)(j * st + st / 2) * nx + i * st + st / 2]; };
        auto B = [&](int i, int j) { return bot[(size_t)(j * st + st / 2) * nx + i * st + st / 2]; };
        auto solid = [&](int i, int j) { return i >= 0 && j >= 0 && i < gx && j < gy && T(i, j) - B(i, j) > 0.05f; };
        std::vector<int> id((size_t)gx * gy, -1);
        for (int j = 0; j < gy; ++j)
            for (int i = 0; i < gx; ++i)
                if (solid(i, j)) {
                    id[(size_t)j * gx + i] = (int)v.v.size();
                    v.v.push_back({(i + 0.5) * e, (j + 0.5) * e, T(i, j)});
                    v.v.push_back({(i + 0.5) * e, (j + 0.5) * e, B(i, j)});
                }
        auto I = [&](int i, int j) { return i >= 0 && j >= 0 && i < gx && j < gy ? id[(size_t)j * gx + i] : -1; };
        for (int j = -1; j < gy; ++j)
            for (int i = -1; i < gx; ++i) {
                const int q[4] = {I(i, j), I(i + 1, j), I(i + 1, j + 1), I(i, j + 1)};
                std::vector<int> s;
                for (int k : q)
                    if (k >= 0) s.push_back(k);
                for (size_t k = 2; k < s.size(); ++k) {
                    v.f.push_back({s[0], s[k - 1], s[k]});
                    v.f.push_back({s[0] + 1, s[k] + 1, s[k - 1] + 1});
                }
                if (s.size() < 2 || s.size() == 4) continue;
                for (int k = 0; k < 4; ++k) {  // the edge facing the open side
                    int x = q[k], y = q[(k + 1) % 4];
                    if (s.size() == 3 && x >= 0 && y < 0) y = q[(k + 2) % 4];
                    else if (s.size() == 3 || x < 0 || y < 0) continue;
                    v.f.push_back({x, x + 1, y + 1});
                    v.f.push_back({x, y + 1, y});
                }
            }
        v.compute_bounds();
    }
    return F;
}

namespace {

std::string sheet(const Job& job, const TwoSidedResult& T, const std::string& base) {
    const TwoPlan& P = T.plan;
    const bool fb = job.two.turn == 0;
    const std::string turn = fb ? "front to back (the left edge stays on the left)" : "left to right (the front edge stays in front)";
    int step = 0;
    auto no = [&]() { return std::to_string(++step) + ". "; };
    std::string s = "# " + job.name + ": two-sided job\n\nResult of the check: **" + T.verdict + "**\n\n";
    s += "Every file has its own setup sheet with bits, origin and checks. This sheet is the order of work.\n\n## Before you start\n\n";
    s += "- **Measure the board with calipers** and put the real numbers in the job. It is made for " + fmt2(job.L) + " x " + fmt2(job.W) + " x " + fmt2(job.H) + " mm.\n";
    s += "- A board that is thicker by some amount makes the part thicker by the same amount" +
         (T.pins ? std::string(".\n") : ". A " + std::string(fb ? "width" : "length") + " that is wrong by some amount shifts the two sides against each other by the same amount.\n");
    if (!T.pins) s += "- The corners must be square: the board stands against the same stops both times, once with its " + std::string(fb ? "front" : "left") + " and once with its " + (fb ? "back" : "right") + " edge.\n";
    s += "- Mark the top face and its " + std::string(fb ? "left" : "front") + " edge with a pencil.\n\n## Order of work\n\n";
    if (T.pins) {
        s += no() + "Lay a flat scrap board of at least " + fmt2(job.two.pin_depth + 3) + " mm under the stock and fix it so that it cannot move until the job is done. Fix the stock on it.\n";
        s += no() + "Set the origin and run `" + base + pins_suffix() + ".nc`. It makes two holes of " + fmt2(job.two.pin_d + 0.1) + " mm at X " + fmt2(P.pin_x[0]) + " and X " + fmt2(P.pin_x[1]) + ", Y " + fmt2(P.pin_y[0]) +
             " (from the stock's front left corner), through the stock and " + fmt2(job.two.pin_depth) + " mm into the scrap board.\n";
    }
    s += no() + "Run `" + base + side_suffix(0) + ".nc`" + (T.pins ? " with the same X and Y origin." : ".") + "\n";
    s += no() + "Take the stock off and clean both faces: a chip under it tilts the part.\n";
    s += no() + "Turn it over **" + turn + "**.\n";
    if (T.pins)
        s += no() + "Put " + fmt2(job.two.pin_d) + " mm dowels through the holes into the scrap board." + (fb ? " The board fits only this way round." : "") + " **Keep the X and Y origin.** Set only Z again, on the face that is now up.\n";
    else s += no() + "Push it into the same corner as before. Set the origin the same way, X, Y and Z, on the face that is now up.\n";
    s += no() + "The middle of the board now hangs free over the carved side. Fill the space or support it (for example with soft wax or folded paper under the part) so that it cannot bend down.\n";
    s += no() + "Run `" + base + side_suffix(1) + ".nc`. Hold the frame, not the part.\n";
    const HoldReport& h = T.side[1]->guard.hold;
    if (h.ran) s += no() + "Take the board off, saw the " + std::to_string(h.tabs) + " tabs through and sand them flush.\n";
    else s += no() + "Take the board off and saw the part out of the web of " + fmt2(P.web) + " mm round it.\n";
    if (P.openings) s += no() + "The part has " + std::to_string(P.openings) + (P.openings == 1 ? " opening" : " openings") + " through it. A skin of about " + fmt2(P.web + 0.5) + " mm stays in there: cut it out by hand.\n";
    s += "\n## What was checked\n\n";
    s += "- Between the two sides a web of " + fmt2(P.web) + " mm stays round the part, " + fmt2(P.depth[0]) + " mm below the first face and " + fmt2(P.depth[1]) + " mm below the second. It touches the part along " +
         std::to_string((int)std::lround(100 * P.contact)) + " % of its outline.\n";
    if (h.ran) s += "- " + h.line + ".\n";
    if (T.finished.ran) s += "- " + T.finished.line + ".\n- Thinnest place of the finished part: " + fmt2(T.finished.thin) + " mm.\n";
    s += "\n## Not checked (UNVERIFIED)\n\n";
    s += "- How exactly the turned board lines up on your machine. Run the job in scrap first and look for a step where the two sides meet.\n";
    s += "- Whether the web bends or shakes while the second side is carved.\n";
    if (T.pins) s += "- The scrap board under the stock lifts everything by its thickness. Whether your bits and clamps still have room above it is not checked for the two carving files.\n";
    return s;
}

}  // namespace

TwoSidedResult run_twosided(const Job& job, int threads, const std::function<void(const std::string&)>& progress, const std::string& base, PipelineCache* caches, bool guard) {
    TwoSidedResult T;
    auto say = [&](const std::string& m) { if (progress) progress(m); };
    auto stop = [&](const std::string& verdict, const std::string& why) {
        T.verdict = verdict;
        T.refusal = why;
        for (int s = 0; s < 2; ++s) {
            if (T.side[s]) continue;
            T.side[s] = std::make_shared<PipelineResult>();
            T.side[s]->verdict = verdict;
            T.side[s]->refusal = why;
            if (!T.jobs[s]) {
                T.jobs[s] = std::make_shared<Job>(job);
                T.jobs[s]->ops.clear();
            }
        }
        return T;
    };
    try {
        const Mesh raw = load_stl(job.model);
        T.plan = two_plan(job, &raw);
        T.planned = true;
        say("two sides: part " + fmt2(T.plan.mx) + " x " + fmt2(T.plan.my) + " x " + fmt2(T.plan.mz) + " mm; web " + fmt2(T.plan.web) + " mm, " + fmt2(T.plan.depth[0]) + " mm below the first face, " +
            fmt2(T.plan.depth[1]) + " mm below the second; it touches " + std::to_string((int)std::lround(100 * T.plan.contact)) + " % of the outline");
        std::string bad;
        if (job.two.pins) {
            T.pin_job = std::make_shared<Job>(pins_job(job, T.plan));
            T.pins = std::make_shared<PipelineResult>(run_pipeline(*T.pin_job, threads, [&](const std::string& m) { say("dowel holes: " + m); }, base + pins_suffix() + ".nc", nullptr, guard));
        }
        for (int s = 0; s < 2; ++s) {
            T.jobs[s] = std::make_shared<Job>(side_job(job, s, &T.plan, &raw));
            Job& j = *T.jobs[s];
            if (s == 1) {
                const auto st = final_stock(*T.side[0]);
                if (!st) return stop(T.side[0]->verdict, "The first side was not calculated: " + T.side[0]->refusal);
                j.sp.under = underside(*st, job.two.turn, job.L, job.W, job.H);
                j.sp.under_key = std::to_string(std::hash<std::string>{}(T.side[0]->gcode)) + "|" + std::to_string(job.two.turn) + "|" + std::to_string(T.side[0]->gcode.size());
            }
            T.side[s] = std::make_shared<PipelineResult>(run_pipeline(j, threads, [&](const std::string& m) { say(std::string(s ? "side 2: " : "side 1: ") + m); }, base + side_suffix(s) + ".nc",
                                                                      caches ? &caches[s] : nullptr, guard));
            if (T.side[s]->verdict == "CANCELLED") return stop("CANCELLED", T.side[s]->refusal);
        }
        const auto a = final_stock(*T.side[0]), b = final_stock(*T.side[1]);
        if (a && b) {
            const Scene sc = build_scene(T.jobs[0]->model, job.L, job.W, job.H, T.jobs[0]->placement, false, T.jobs[0]->transform, &raw);
            T.finished = finished_part(job, sc.model, *a, *b, &T.part);
            say("finished part: " + T.finished.line);
            PipelineResult& R = *T.side[1];
            if (T.finished.into > 0.15 && R.guard_ran) {
                R.guard.violations.push_back({"finished", 0, (sc.fx0 + sc.fx1) / 2, (sc.fy0 + sc.fy1) / 2, 0, T.finished.into, T.finished.line});
                R.verdict = R.guard.verdict = "FAIL";
                R.refusal = text_summary(R.guard, R.guard_options);
            }
        }
        auto worse = [](const std::string& v) { return v == "REFUSED" ? 5 : v == "FAIL" ? 4 : v == "NOT CHECKED" ? 3 : v == "UNCHECKED" ? 2 : v == "PASS" ? 1 : 6; };
        T.verdict = "PASS";
        const PipelineResult* all[3] = {T.pins.get(), T.side[0].get(), T.side[1].get()};
        static const char* const nm[3] = {"Dowel holes", "First side", "Second side"};
        for (int k = 0; k < 3; ++k) {
            if (!all[k]) continue;
            if (worse(all[k]->verdict) > worse(T.verdict)) T.verdict = all[k]->verdict;
            if (worse(all[k]->verdict) > 3) T.refusal += (T.refusal.empty() ? "" : "\n") + std::string(nm[k]) + ": " + all[k]->refusal;
        }
        T.sheet = sheet(job, T, base);
    } catch (const CancelledError&) {
        return stop("CANCELLED", "Calculation cancelled.");
    } catch (const RefusedError& e) {
        return stop("REFUSED", e.what());
    }
    return T;
}

}  // namespace z1
