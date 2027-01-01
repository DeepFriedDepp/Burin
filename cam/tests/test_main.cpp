// Unit tests with closed-form expectations. No framework: each CHECK prints and counts.
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <string>

#include "z1cam/thread.hpp"
#include "z1cam/gcode.hpp"
#include "z1cam/guard.hpp"
#include "z1cam/toolpath2d.hpp"
#include "z1cam/post.hpp"
#include "z1cam/stockplayer.hpp"
#include "z1cam/qr.hpp"
#include <fstream>
#include "z1cam/lint.hpp"
#include "z1cam/mesh_index.hpp"
#include "z1cam/stocksim.hpp"
#include "z1cam/tool.hpp"
#include "z1cam/recommend.hpp"
#include "z1cam/speed.hpp"
#include "z1cam/numtext.hpp"
#include "z1cam/mark.hpp"
#include "z1cam/sheet_html.hpp"
#include "z1cam/rescue.hpp"

using namespace z1;

static int g_fail = 0, g_pass = 0;
#define CHECK_NEAR(a, b, tol, what)                                                                     \
    do {                                                                                                \
        double _a = (a), _b = (b);                                                                      \
        if (std::fabs(_a - _b) <= (tol)) ++g_pass;                                                      \
        else { ++g_fail; std::printf("FAIL %s: got %.9f expected %.9f (line %d)\n", what, _a, _b, __LINE__); } \
    } while (0)
#define CHECK(c, what)                                                         \
    do {                                                                       \
        if (c) ++g_pass;                                                       \
        else { ++g_fail; std::printf("FAIL %s (line %d)\n", what, __LINE__); } \
    } while (0)

static Tool flat(double R, double flute) {
    Tool t; t.kind = ToolKind::Flat; t.R = R; t.flute = flute; t.number = 1; t.finalize(); return t;
}
static Tool ball(double R, double flute) {
    Tool t; t.kind = ToolKind::Ball; t.R = R; t.flute = flute; t.number = 1; t.finalize(); return t;
}
static Tool vbit(double R, double rt, double ha, double flute) {
    Tool t; t.kind = ToolKind::VBit; t.R = R; t.rt = rt; t.half_angle = ha; t.flute = flute; t.number = 1; t.finalize(); return t;
}

// Box top [x0,x1]x[y0,y1] at height h (top face only, plus walls down to 0).
static Mesh box(double x0, double y0, double x1, double y1, double h) {
    Mesh m;
    m.v = {{x0, y0, 0}, {x1, y0, 0}, {x1, y1, 0}, {x0, y1, 0}, {x0, y0, h}, {x1, y0, h}, {x1, y1, h}, {x0, y1, h}};
    m.f = {{4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}, {0, 2, 1}, {0, 3, 2}};
    m.compute_bounds();
    return m;
}
// Tilted plane z = s*x over [0,40]x[0,40], two triangles.
static Mesh slope(double s) {
    Mesh m;
    m.v = {{0, 0, 0}, {40, 0, 40 * s}, {40, 40, 40 * s}, {0, 40, 0}};
    m.f = {{0, 1, 2}, {0, 2, 3}};
    m.compute_bounds();
    return m;
}

static void test_dropcutter() {
    // flat on a flat top
    {
        Mesh m = box(0, 0, 50, 50, 10);
        MeshIndex idx(m);
        auto c = idx.make_ctx();
        Tool f = flat(1.5875, 12);
        CHECK_NEAR(idx.drop(25, 25, f, c), 10.0, 1e-9, "flat on flat top");
        // tool centre outside the box by 1.0 (< R): still rests on the top edge
        CHECK_NEAR(idx.drop(51.0, 25, f, c), 10.0, 1e-9, "flat overhanging edge");
        // centre outside by more than R: touches nothing
        CHECK(idx.drop(52.0, 25, f, c) == -kInf, "flat beyond R sees nothing");
    }
    // V-bit sliding down the top edge of a box (edge test)
    {
        Mesh m = box(0, 0, 50, 50, 10);
        MeshIndex idx(m);
        auto c = idx.make_ctx();
        Tool v = vbit(1.5875, 0.15, 15, 5);
        double t = std::tan(15 * M_PI / 180);
        for (double d : {0.1, 0.3, 0.8, 1.2, 1.45}) {
            double expect = d <= 0.15 ? 10.0 : 10.0 - (d - 0.15) / t;
            CHECK_NEAR(idx.drop(50 + d, 25, v, c), expect, 1e-7, "vbit edge slide");
        }
        CHECK_NEAR(v.r_cut, 0.15 + 5 * t, 1e-12, "vbit cutting radius = tip + flute*tan");
        CHECK(idx.drop(50 + 1.55, 25, v, c) == -kInf, "vbit beyond cutting radius sees nothing (shank is not cutting)");
        // corner: distance is Euclidean
        double dd = 0.6;
        double expect = 10.0 - (dd - 0.15) / t;
        CHECK_NEAR(idx.drop(50 + dd / std::sqrt(2.0), 50 + dd / std::sqrt(2.0), v, c), expect, 1e-7, "vbit at corner vertex");
    }
    // ball and flat on a tilted plane (facet test)
    for (double s : {0.0, 0.2, 0.7, 1.5}) {
        Mesh m = slope(s);
        MeshIndex idx(m);
        auto c = idx.make_ctx();
        Tool b = ball(1.5, 20);
        double x = 20;
        CHECK_NEAR(idx.drop(x, 20, b, c), s * x + 1.5 * (std::sqrt(1 + s * s) - 1), 1e-9, "ball on tilted plane");
        Tool f = flat(1.5, 20);
        CHECK_NEAR(idx.drop(x, 20, f, c), s * (x + 1.5), 1e-9, "flat on tilted plane");
        Tool v = vbit(1.5875, 0.15, 15, 5);
        double t = std::tan(15 * M_PI / 180);
        double expect = (s * t >= 1) ? s * (x + v.r_cut) - (v.r_cut - 0.15) / t : s * (x + 0.15);
        CHECK_NEAR(idx.drop(x, 20, v, c), expect, 1e-9, "vbit on tilted plane");
    }
}

static void test_gcode() {
    const char* src =
        ";@MKR|BEGIN\n;@MKR|TOOL|number=2|id=x|diameter=3.175|flutelength=5\n;@MKR|END\n"
        "G90 G21\nM6 T2\nS1000 M3\nG0 X1 Y2\nG0 Z3\nG1 Z-1 F300\nG1 X5 F1000 ; comment X99\n(X77) G1 Y4\nM5\n";
    GCodeFile g = parse_gcode(src);
    CHECK(g.moves.size() == 5, "move count");
    CHECK(g.moves.back().tool == 2, "M6 before T on same line still loads T2");
    CHECK_NEAR(g.moves[3].b.x, 5, 0, "comment ignored");
    CHECK_NEAR(g.moves[4].b.x, 5, 0, "paren comment ignored");
    CHECK_NEAR(g.moves[4].b.y, 4, 0, "modal Y");
    CHECK(g.moves[3].spindle, "spindle state tracked");
    CHECK_NEAR(g.moves[3].feed, 1000, 0, "feed");
}

static void test_sim() {
    // V-bit (flute 5) plunging 10 mm into uncut 20x20x17 stock: shank 5 mm in material.
    GCodeFile g = parse_gcode(
        ";@MKR|BEGIN\n;@MKR|END\nG90 G21\nT1 M6\nS1000 M3\nG0 X10 Y10\nG0 Z3\nG1 Z-10 F100\nG0 Z15\n");
    Tool v = vbit(1.5875, 0.15, 15, 5);
    SimOptions o;
    SimResult r = simulate(g, {v}, 20, 20, 17, o);
    CHECK(r.collision_samples > 0, "plunge collides");
    CHECK_NEAR(r.max_depth, 5.0, 0.15, "plunge collision depth = depth - flute");
    // the shank is still in the uncut ring while retracting, so the retract IS reported
    CHECK(r.rapid_samples > 0, "retract with shank still in material is reported");
    // plunge within flute length: the cone retracts away from its own cut, nothing reported
    GCodeFile g5 = parse_gcode(";@MKR|BEGIN\n;@MKR|END\nG90 G21\nT1 M6\nS1000 M3\nG0 X10 Y10\nG0 Z3\nG1 Z-4 F100\nG0 Z15\n");
    SimResult r5 = simulate(g5, {v}, 20, 20, 17, o);
    CHECK(r5.collision_samples == 0 && r5.rapid_samples == 0, "plunge within flute and retract are clean");
    // flat 12 mm flute, 3 mm deep: no collision
    GCodeFile g2 = parse_gcode(";@MKR|BEGIN\n;@MKR|END\nG90 G21\nT1 M6\nS1000 M3\nG0 X10 Y10\nG0 Z3\nG1 Z-3 F100\nG1 X15\nG0 Z15\n");
    SimResult r2 = simulate(g2, {flat(1.5875, 12)}, 20, 20, 17, o);
    CHECK(r2.collision_samples == 0 && r2.rapid_samples == 0, "shallow flat cut is clean");
    // collar: stick-out 4 on a flat with 12 mm flute plunging 6 mm -> collar 2 mm into stock
    Tool fc = flat(1.5875, 12);
    fc.stickout = 4;
    fc.collar_r = 4;
    fc.finalize();
    GCodeFile g3 = parse_gcode(";@MKR|BEGIN\n;@MKR|END\nG90 G21\nT1 M6\nS1000 M3\nG0 X10 Y10\nG0 Z3\nG1 Z-6 F100\n");
    SimResult r3 = simulate(g3, {fc}, 20, 20, 17, o);
    CHECK_NEAR(r3.max_depth, 2.0, 0.15, "collar collision depth");
    CHECK(!r3.hits.empty() && r3.hits[0].part == Part::Collar, "collar identified");
    // regression: tool centre outside the stock by more than the grid margin minus its radius
    // (the Makera edge-plunge row): the shank rubbing the stock face must still be seen.
    GCodeFile g6 = parse_gcode(";@MKR|BEGIN\n;@MKR|END\nG90 G21\nT1 M6\nS1000 M3\nG0 X5 Y-1.29\nG0 Z3\nG1 Z-16.5 F100\nG1 X15\n");
    SimResult r6 = simulate(g6, {v}, 20, 20, 17, o);
    CHECK(r6.collision_samples > 0, "edge row outside the stock face: shank rubbing detected");
    CHECK(r6.max_depth > 10.0, "edge row collision depth > 10 mm");
    // rapid into material
    GCodeFile g4 = parse_gcode(";@MKR|BEGIN\n;@MKR|END\nG90 G21\nT1 M6\nS1000 M3\nG0 X10 Y10\nG0 Z-2\n");
    SimResult r4 = simulate(g4, {flat(1.5875, 12)}, 20, 20, 17, o);
    CHECK(r4.rapid_samples > 0, "rapid into stock detected");
}

static void test_lint() {
    std::string ok =
        ";@MKR|BEGIN\n;@MKR|SCHEMA|v=1.0.0\n;@MKR|MACHINE|id=Z1|name=Makera Z1\n;@MKR|STOCK|id=cuboid|length=10|width=10|height=5\n"
        ";@MKR|ORIGIN|id=0|type_name=topFrontLeft|x=-5|y=-5|z=2.5\n;@MKR|CAM|id=z1cam|v=0\n;@MKR|UNIT|value=mm\n;@MKR|MAXFEEDRATE|value=1200\n"
        ";@MKR|TOOL|number=1|id=a|diameter=3.175\n;@MKR|TIME|seconds=1\n;@MKR|END\n\nG90 G21\n;@MKR|TOOLPATH_START|toolpath_number=1\n"
        "T1 M6\nG0 X1 Y1\nS10000 M3\nG0 Z15\nG0 Z3\nG1 Z-1 F300\nG1 X2.25 F1000\nG0 Z15\nM05\nG28\nM02\n";
    auto L = lint_z1(parse_gcode(ok));
    int errs = 0;
    for (auto& i : L) if (i.sev == Sev::Error) { ++errs; std::printf("  unexpected lint: %s %s\n", i.rule.c_str(), i.msg.c_str()); }
    CHECK(errs == 0, "Makera-shaped file lints clean");
    std::string bad = ok;
    bad.replace(bad.find("G1 X2.25 F1000"), 14, "G2 X2.255 I1 F1500");
    auto L2 = lint_z1(parse_gcode(bad));
    bool g2 = false, dec = false, feed = false;
    for (auto& i : L2) {
        if (i.rule == "code.unseen" && i.msg.find("G2") == 0) g2 = true;
        if (i.rule == "number.decimals") dec = true;
        if (i.rule == "feed.cap") feed = true;
    }
    CHECK(g2, "G2 flagged");
    CHECK(dec, "3 decimals flagged");
    CHECK(feed, "feed above MAXFEEDRATE flagged");
}

static void test_keepout() {
    // 40 x 40 x 10 stock; a keep-out (sensor) at bed X45..60 Y0..15 on a 100 x 100 bed.
    auto file = [](const char* moves) {
        return std::string(
                   ";@MKR|BEGIN\n;@MKR|STOCK|id=cuboid|length=40|width=40|height=10\n"
                   ";@MKR|TOOL|number=1|id=a|name=flat|type=flat|handlediameter=3.175|flutelength=12|diameter=3.175\n;@MKR|END\n"
                   "G90 G21\nT1 M6\nS10000 M3\n") + moves;
    };
    auto guard = [&](const char* moves, double sx, double ztop) {
        GuardOptions o;
        o.gcode = "test.nc";
        o.gcode_text = file(moves);
        o.run_sim = false;
        o.use_machine = true;
        o.machine.bed_x = o.machine.bed_y = 100;
        o.machine.clearance = 2;
        KeepOut k;
        k.name = "sensor";
        k.x0 = 45; k.x1 = 60; k.y0 = 0; k.y1 = 15;
        k.z_top = ztop;
        o.machine.keepouts.push_back(k);
        o.stock_x = sx;
        GuardReport r = run_guard(o);
        int n = 0;
        for (auto& v : r.violations) n += v.kind == "keepout";
        return n;
    };
    const char* edge = "G0 X39 Y5\nG0 Z3\nG1 Z-2 F300\nG1 Y10 F1000\nG0 Z15\n";
    CHECK(guard(edge, 0, NAN) == 0, "keep-out: cut 6 mm from the sensor is clear");
    CHECK(guard(edge, 5, NAN) > 0, "keep-out: stock moved 5 mm right, tool within clearance of the sensor");
    CHECK(guard(edge, 5, 5) == 0, "keep-out: known 5 mm sensor height, tool tip 8 mm above the bed is clear");
    CHECK(guard("G0 X39 Y5\nG0 Z3\nG1 Z-9 F300\nG0 Z15\n", 5, 5) > 0, "keep-out: tool tip 1 mm above the bed next to a 5 mm sensor");
    CHECK(guard(edge, 50, NAN) > 0, "keep-out: stock placed on the sensor is refused");
    CHECK(guard("G0 Z15\nG0 X39 Y5\nG0 X60 Y5\n", 0, NAN) > 0, "keep-out: rapid over the sensor (unknown height) is flagged");
}

static void test_2d() {
    // geometry: a 20 x 20 square offset outward by r has area 400 + 80 r + pi r^2
    const double r = 1.5875;
    std::vector<Path2> sq{{P2(0, 0), P2(0, 20), P2(20, 20), P2(20, 0), P2(0, 0)}};
    MPoly region = region_from_rings(sq);
    CHECK_NEAR(area(region), 400, 1e-9, "square region area");
    CHECK_NEAR(area(offset(region, r)), 400 + 80 * r + M_PI * r * r, 0.02, "outward offset area (arcs as chords within 0.002 mm)");
    CHECK_NEAR(area(offset(region, -r)), (20 - 2 * r) * (20 - 2 * r), 1e-6, "inward offset area");
    std::vector<Path2> nested{sq[0], {P2(5, 5), P2(5, 15), P2(15, 15), P2(15, 5), P2(5, 5)}};
    CHECK_NEAR(area(region_from_rings(nested)), 300, 1e-9, "even-odd: inner ring is a hole");
    RegionIndex ri(region);
    CHECK(ri.inside(10, 10) && !ri.inside(25, 10), "region index inside test");
    CHECK_NEAR(ri.boundary_dist(10, 3, 50), 3, 1e-12, "region index boundary distance");

    // SVG -> outside contour: every cut point exactly r from the square, climb = clockwise
    const char* svg = "<svg xmlns='http://www.w3.org/2000/svg' width='20mm' height='20mm' viewBox='0 0 20 20'>"
                      "<rect id='sq' x='0' y='0' width='20' height='20'/><circle id='c' cx='10' cy='10' r='3'/></svg>";
    std::string path = "z1cam_test_2d.svg";
    std::ofstream(path) << svg;
    Design d = load_svg(path);
    CHECK(d.shapes.size() == 2 && d.shapes[1].circle, "svg: square + circle detected");
    CHECK_NEAR(d.shapes[1].r, 3, 0.01, "svg circle radius");
    place_design(d, 30, 30, "centre");
    Job job;
    job.L = 30; job.W = 30; job.H = 6;
    Operation op;
    op.type = OpType::Contour; op.name = "c"; op.side = Side::Outside; op.depth = 3; op.stepdown = 1; op.shapes = {1};
    op.feed = 800; op.plunge_feed = 200;
    Tool t = flat(r, 12);
    std::vector<Allowed2D> A;
    OpPath P = make_2d(job, op, t, d, &A);
    double dmin = 1e9, dmax = 0, turn = 0;
    for (auto& q : P.pts)
        if (q.motion == 1 && q.z < -2.999) {
            double qx = std::fabs(q.x - 15) - 10, qy = std::fabs(q.y - 15) - 10;
            double dist = std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0);
            dmin = std::min(dmin, dist); dmax = std::max(dmax, dist);
        }
    for (size_t i = 1; i < P.pts.size(); ++i)
        if (P.pts[i].z < -2.999 && P.pts[i - 1].z < -2.999) turn += P.pts[i - 1].x * P.pts[i].y - P.pts[i].x * P.pts[i - 1].y;
    CHECK(dmin > r - 0.0021 && dmax < r + 1e-9, "outside contour: centre path r from the square (arc chord tolerance)");
    CHECK(turn < 0, "outside contour climb milling runs clockwise");
    CHECK(P.levels == 3 && P.zmin == -3, "three depth levels down to -3");
    op.side = Side::Inside; op.shapes = {2};
    OpPath Pi = make_2d(job, op, t, d, &A);
    bool all_in = true;
    for (auto& q : Pi.pts)
        if (q.motion == 1 && q.z < 0) all_in &= std::hypot(q.x - 15, q.y - 15) <= 3 - r + 1e-6;
    CHECK(all_in, "inside contour stays r inside the circle");
    op.type = OpType::Drill; op.shapes = {1};
    bool refused = false;
    try { make_2d(job, op, t, d, &A); } catch (const RefusedError&) { refused = true; }
    CHECK(refused, "drilling a square is refused");
    op.type = OpType::Pocket; op.shapes = {2}; op.stepover = 1; op.side = Side::Inside;
    Operation big = op;
    Tool fat = flat(3.5, 12);
    refused = false;
    try { make_2d(job, big, fat, d, &A); } catch (const RefusedError&) { refused = true; }
    CHECK(refused, "pocket with a tool wider than the shape is refused");
    std::remove(path.c_str());

    // guard design check: a 10 x 10 area allowed 2 mm deep
    auto run = [&](const char* moves) {
        GuardOptions o;
        o.gcode = "t.nc";
        o.gcode_text = std::string(";@MKR|BEGIN\n;@MKR|STOCK|id=cuboid|length=30|width=30|height=6\n"
                                   ";@MKR|TOOL|number=1|id=a|name=flat|type=flat|handlediameter=3.175|flutelength=12|diameter=3.175\n"
                                   ";@MKR|END\nG90 G21\nT1 M6\nS10000 M3\n") + moves;
        o.run_sim = false;
        o.design_check = true;
        Allowed2D a;
        a.depth = 2;
        a.region = region_from_rings({{P2(10, 10), P2(10, 20), P2(20, 20), P2(20, 10), P2(10, 10)}});
        o.design_allowed = {a};
        GuardReport rep = run_guard(o);
        double worst = 0;
        for (auto& v : rep.violations) if (v.kind == "design") worst = std::max(worst, v.depth);
        return worst;
    };
    CHECK(run("G0 X15 Y15\nG0 Z3\nG1 Z-2 F200\nG1 X18 F800\nG0 Z3\n") == 0, "design check: cut inside the allowed area passes");
    CHECK_NEAR(run("G0 X11 Y15\nG0 Z3\nG1 Z-1 F200\nG0 Z3\n"), r - 1, 1e-6, "design check: footprint 0.5875 mm past the edge");
    CHECK_NEAR(run("G0 X15 Y15\nG0 Z3\nG1 Z-2.5 F200\nG0 Z3\n"), 0.5, 1e-6, "design check: 0.5 mm deeper than allowed");
}

static void test_2d_round2() {
    // helpers: post one op and guard it against its own allowed areas
    Job job;
    job.L = 40; job.W = 40; job.H = 6;
    auto guard_of = [&](const OpPath& P, const std::vector<Allowed2D>& A) {
        GuardOptions o;
        o.gcode = "t.nc";
        o.gcode_text = post_z1(job, {P}, nullptr);
        o.run_sim = false;
        o.design_check = true;
        o.design_allowed = A;
        GuardReport r = run_guard(o);
        int n = 0;
        for (auto& v : r.violations) n += v.kind == "design" || v.kind == "outside_rect" || v.kind == "below_stock";
        return n;
    };
    Design d;
    {
        Shape2 sq;
        sq.id = 1; sq.name = "square";
        sq.rings = {{P2(10, 10), P2(10, 30), P2(30, 30), P2(30, 10), P2(10, 10)}};
        Shape2 inner;
        inner.id = 2; inner.name = "inner";
        inner.rings = {{P2(15, 15), P2(15, 25), P2(25, 25), P2(25, 15), P2(15, 15)}};
        Shape2 tri;
        tri.id = 3; tri.name = "triangle";
        tri.rings = {{P2(5, 2), P2(20, 8), P2(35, 2), P2(5, 2)}};
        d.shapes = {sq, inner, tri};
        d = finish_design(std::move(d));
    }
    Tool vb = vbit(1.5875, 0.15, 15, 5);
    Tool fl = flat(1.5875, 12);

    // even-odd selection: pocket of square + inner square = a 10 mm wide ring
    Operation pk;
    pk.type = OpType::Pocket; pk.name = "pk"; pk.depth = 1; pk.stepdown = 1; pk.stepover = 1; pk.shapes = {1, 2};
    pk.feed = 800; pk.plunge_feed = 200;
    std::vector<Allowed2D> A;
    OpPath P = make_2d(job, pk, fl, d, &A);
    CHECK_NEAR(area(A[0].region), 400 - 100, 1e-6, "pocket of nested squares = even-odd ring");
    bool island_clear = true;
    for (auto& q : P.pts)
        if (q.z < 0) {
            double qx = std::fabs(q.x - 20) - 5, qy = std::fabs(q.y - 20) - 5;
            double dist = std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0);
            island_clear &= dist >= 1.5875 - 0.0021;  // tool radius, arc chord tolerance
        }
    CHECK(island_clear, "pocket leaves the island standing");
    CHECK(guard_of(P, A) == 0, "pocket ring passes the design check");

    // ramped contour: no descent steeper than the ramp angle (unrounded path)
    Operation ct;
    ct.type = OpType::Contour; ct.name = "ct"; ct.side = Side::Outside; ct.depth = 3; ct.stepdown = 1; ct.shapes = {1};
    ct.ramp_angle = 3; ct.feed = 800; ct.plunge_feed = 200;
    P = make_2d(job, ct, fl, d, &A);
    double steep = 0;
    bool plunge = false;
    for (size_t i = 1; i < P.pts.size(); ++i) {
        const auto &a = P.pts[i - 1], &b = P.pts[i];
        if (b.z < a.z - 1e-9 && b.z < -1e-9) {
            double L = std::hypot(b.x - a.x, b.y - a.y);
            if (L < 1e-9) plunge = true;
            else steep = std::max(steep, (a.z - b.z) / L);
        }
    }
    CHECK(!plunge && steep <= std::tan(3 * M_PI / 180) + 1e-9, "ramped contour: no plunge, never steeper than 3 deg");
    CHECK(guard_of(P, A) == 0, "ramped contour passes the design check");

    // chamfer: 0.5 mm wide, 90 deg bit -> 0.5 mm deep, tip just outside the edge
    Tool ch = vbit(1.5875, 0.05, 45, 1.6);
    Operation cf;
    cf.type = OpType::Chamfer; cf.name = "cf"; cf.side = Side::Outside; cf.chamfer_width = 0.5; cf.stepdown = 1; cf.shapes = {1};
    cf.feed = 600; cf.plunge_feed = 200;
    P = make_2d(job, cf, ch, d, &A);
    CHECK_NEAR(P.zmin, -0.5, 1e-9, "chamfer depth from width and angle");
    CHECK(A.size() == 11, "chamfer: waste side + 10-step staircase");
    CHECK(guard_of(P, A) == 0, "chamfer passes the design check");
    Operation cf2 = cf;
    cf2.chamfer_width = 2.0;
    bool refused = false;
    try { make_2d(job, cf2, ch, d, &A); } catch (const RefusedError&) { refused = true; }
    CHECK(refused, "chamfer wider than the bit is refused");

    // V-carve: cone touches the edges, never crosses them; depth limit respected
    Operation vc;
    vc.type = OpType::VCarve; vc.name = "vc"; vc.depth = 1.0; vc.shapes = {3}; vc.feed = 800; vc.plunge_feed = 300;
    P = make_2d(job, vc, vb, d, &A);
    CHECK(P.zmin >= -1.0 - 1e-9 && P.zmin < -0.5, "v-carve depth within the limit");
    CHECK(guard_of(P, A) == 0, "v-carve passes the design check");
    std::vector<Allowed2D> shrunk = A;
    shrunk[0].region = offset(shrunk[0].region, -0.2);
    CHECK(guard_of(P, shrunk) > 0, "design check catches a carve 0.2 mm outside the allowed area");

    // DXF: LWPOLYLINE with bulges (a 10 mm circle) + LINE/ARC chain (rounded slot) + open LINE
    const char* dxf =
        "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n"
        "0\nLWPOLYLINE\n8\nA\n90\n2\n70\n1\n10\n0\n20\n0\n42\n1\n10\n10\n20\n0\n42\n1\n"
        "0\nLINE\n8\nB\n10\n20\n20\n0\n11\n30\n21\n0\n"
        "0\nARC\n8\nB\n10\n30\n20\n2\n40\n2\n50\n270\n51\n90\n"
        "0\nLINE\n8\nB\n10\n30\n20\n4\n11\n20\n21\n4\n"
        "0\nARC\n8\nB\n10\n20\n20\n2\n40\n2\n50\n90\n51\n270\n"
        "0\nLINE\n8\nC\n10\n0\n20\n20\n11\n10\n21\n20\n"
        "0\nENDSEC\n0\nEOF\n";
    std::string dp = "z1cam_test.dxf";
    std::ofstream(dp) << dxf;
    Design dd = load_design(dp);
    std::remove(dp.c_str());
    CHECK(dd.shapes.size() == 3, "dxf: circle, chained slot, open line");
    if (dd.shapes.size() == 3) {
        CHECK(dd.shapes[0].circle && std::fabs(dd.shapes[0].r - 5) < 0.02, "dxf: bulged polyline is a 10 mm circle");
        CHECK_NEAR(area(dd.shapes[1].region), 10 * 4 + M_PI * 4, 0.1, "dxf: LINE+ARC chain closes into the slot (arcs as chords within 0.01 mm)");
        CHECK(dd.shapes[2].region.empty() && dd.shapes[2].lines.size() == 1, "dxf: open line stays a line");
    }
}

static void test_player() {
    GCodeFile g = parse_gcode(";@MKR|BEGIN\n;@MKR|END\nG90 G21\nT1 M6\nS1000 M3\nG0 X10 Y10\nG0 Z3\nG1 Z-2 F100\nG1 X15 F600\n"
                              "G0 Z3\nG0 X5 Y5\nG1 Z-6.5 F100\nG0 Z3\n");
    StockPlayer p(g, {flat(1.5875, 12)}, 20, 20, 6, 4e4);  // 0.1 mm cells
    auto h = [&](double x, double y) {
        const SimResult& v = p.view();
        return v.stock[(size_t)std::floor(y / v.res) * v.nx + (size_t)std::floor(x / v.res)];
    };
    CHECK(p.seek_time(p.total_time(), 0), "player reaches the end");
    CHECK_NEAR(h(12.05, 10.05), -2, 1e-6, "player: slot cut 2 mm deep");
    CHECK_NEAR(h(10.05, 14.05), 0, 1e-9, "player: stock beside the slot untouched");
    CHECK(h(5.05, 5.05) < -1e8, "player: through-hole shows as air");
    // halfway along the slot move: the far end is not cut yet
    double t_mid = (p.time_of_move(1) + p.time_of_move(2)) / 2;  // move 1 = the slot (moves with an unknown start are skipped)
    p.seek_time(t_mid, 0);
    CHECK_NEAR(h(14.95, 10.05), 0, 1e-9, "player: seeking back restores the uncut stock");
    CHECK_NEAR(h(11.05, 10.05), -2, 1e-6, "player: first half of the slot is cut");
    CHECK_NEAR(p.tool_tip().x, 12.5, 1e-6, "player: tool halfway along the move");
}

static void test_qr() {
    // ISO 18004 / Thonky worked example: "HELLO WORLD" 1-M data codewords -> these 10 ECC codewords
    std::vector<uint8_t> d{32, 91, 11, 120, 209, 114, 220, 77, 67, 64, 236, 17, 236, 17, 236, 17};
    std::vector<uint8_t> e{196, 35, 39, 119, 235, 215, 231, 226, 93, 23};
    CHECK(qr_rs_remainder(d, 10) == e, "QR Reed-Solomon matches the standard's example");
    CHECK(qr_format_bits(0, 0) == 0b101010000010010, "QR format bits M / mask 0");
    CHECK(qr_format_bits(1, 0) == 0b111011111000100, "QR format bits L / mask 0");
    CHECK(qr_format_bits(0, 5) == 0b100000011001110, "QR format bits M / mask 5");
    CHECK(qr_version_bits(7) == 0b000111110010010100, "QR version 7 information bits");
    QrCode q = qr_encode("http://qr-sample.test:8765/k3j9x2/plate_2d.nc");
    CHECK(q.version == 4 && q.size == 33, "QR: a 46-byte URL needs version 4 (3-M holds 42 bytes)");
    bool finder = true;
    for (auto c : {std::pair<int, int>{0, 0}, {q.size - 7, 0}, {0, q.size - 7}})
        for (int y = 0; y < 7; ++y)
            for (int x = 0; x < 7; ++x) {
                int d2 = std::max(std::abs(x - 3), std::abs(y - 3));
                finder &= q.dark[c.second + y][c.first + x] == (d2 != 2);
            }
    CHECK(finder, "QR finder patterns");
    bool timing = true;
    for (int i = 8; i < q.size - 8; ++i) timing &= q.dark[6][i] == (i % 2 == 0) && q.dark[i][6] == (i % 2 == 0);
    CHECK(timing, "QR timing patterns");
    CHECK(q.dark[q.size - 8][8], "QR dark module");
    // the format bits read back from the first copy match the chosen mask
    int f = 0;
    for (int i = 0; i <= 5; ++i) f |= q.dark[i][8] << i;
    f |= q.dark[7][8] << 6;
    f |= q.dark[8][8] << 7;
    f |= q.dark[8][7] << 8;
    for (int i = 9; i < 15; ++i) f |= q.dark[8][14 - i] << i;
    CHECK(f == qr_format_bits(0, q.mask), "QR format bits placed (first copy)");
    if (const char* dump = std::getenv("Z1_QR_DUMP")) {  // for the independent Python reader
        for (const char* text : {"http://qr-sample.test:8765/k3j9x2/plate_2d.nc", "HELLO", "http://qr2.test:8765/abcdefgh/a_very_long_job_name_for_testing_v7.nc"}) {
            QrCode qq = qr_encode(text);
            std::ofstream o(std::string(dump) + "_" + std::to_string(qq.version) + ".txt");
            o << text << '\n';
            for (auto& row : qq.dark) { for (bool b : row) o << (b ? '#' : '.'); o << '\n'; }
        }
    }
}

#include <algorithm>
#include "test_origin.inc"
#include "test_library.inc"
#include "test_bracket.inc"
#include "test_workflow.inc"
#include "test_stock.inc"
#include "test_slopes.inc"
#include "test_reach.inc"
#include "z1cam/rescue.hpp"
#include "test_rescue.inc"
#include "z1cam/json.hpp"
#include "test_vectors.inc"
#include "test_numbers.inc"
#include "test_sheet.inc"
#include "z1cam/measure.hpp"
#include "test_jobs.inc"

struct TestCase { const char* name; void (*fn)(); };
static const TestCase kTests[] = {
    {"test_dropcutter", test_dropcutter},
    {"test_gcode", test_gcode},
    {"test_sim", test_sim},
    {"test_lint", test_lint},
    {"test_keepout", test_keepout},
    {"test_2d", test_2d},
    {"test_2d_round2", test_2d_round2},
    {"test_player", test_player},
    {"test_qr", test_qr},
    {"test_origin", test_origin},
    {"test_routines", test_routines},
    {"test_routine_reader", test_routine_reader},
    {"test_reach_kind", test_reach_kind},
    {"test_lay_flat", test_lay_flat},
    {"test_origin_post_all", test_origin_post_all},
    {"test_grounding_scale", test_grounding_scale},
    {"test_library_hull", test_library_hull},
    {"test_library_json", test_library_json},
    {"test_library_user_library", test_library_user_library},
    {"test_library_scene", test_library_scene},
    {"test_library_follow_surface", test_library_follow_surface},
    {"test_bracket_bracket", test_bracket_bracket},
    {"test_bracket_job_start", test_bracket_job_start},
    {"test_bracket_working_area", test_bracket_working_area},
    {"test_bracket_recommend_math", test_bracket_recommend_math},
    {"test_workflow_workflow", test_workflow_workflow},
    {"test_workflow_header", test_workflow_header},
    {"test_workflow_stickout", test_workflow_stickout},
    {"test_workflow_machine", test_workflow_machine},
    {"test_workflow_speed_limits", test_workflow_speed_limits},
    {"test_stock_stockgrid", test_stock_stockgrid},
    {"test_stock_chain", test_stock_chain},
    {"test_stock_margin", test_stock_margin},
    {"test_stock_replan", test_stock_replan},
    {"test_slopes_plane_model", test_slopes_plane_model},
    {"test_slopes_slope_rows", test_slopes_slope_rows},
    {"test_slopes_gcode_forms", test_slopes_gcode_forms},
    {"test_reach_reach", test_reach_reach},
    {"test_reach_big_relief", test_reach_big_relief},
    {"test_reach_calibration", test_reach_calibration},
    {"test_reach_post", test_reach_post},
    {"test_reach_speed_hold", test_reach_speed_hold},
    {"test_rescue_reach_warning", test_rescue_reach_warning},
    {"test_rescue_fit", test_rescue_fit},
    {"test_rescue_front_rule", test_rescue_front_rule},
    {"test_rescue_origin", test_rescue_origin},
    {"test_rescue_rescue", test_rescue_rescue},
    {"test_vectors_dollar_hash_vectors", test_vectors_dollar_hash_vectors},
    {"test_vectors_config_vectors", test_vectors_config_vectors},
    {"test_numbers_numbers", test_numbers_numbers},
    {"test_numbers_rescue_time", test_numbers_rescue_time},
    {"test_numbers_mark", test_numbers_mark},
    {"test_numbers_sheet_page", test_numbers_sheet_page},
    {"test_jobs_outline", test_jobs_outline},
    {"test_jobs_cutout", test_jobs_cutout},
    {"test_jobs_measure", test_jobs_measure},
    {"test_jobs_rotary", test_jobs_rotary},
    {"test_jobs_thread", test_jobs_thread},
    {"test_jobs_twosided", test_jobs_twosided},
    {"test_jobs_twosided_dowels", test_jobs_twosided_dowels},
};

// no arguments: every test. "--shard i/n": every n-th one (ctest runs the shards side by side; together they are the same checks).
// "--times": seconds per test
int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);  // a crash keeps the output so far
    int shard = 0, shards = 1;
    bool times = false;
    std::vector<std::string> only;
    for (int a = 1; a < argc; ++a) {
        if (std::string(argv[a]) == "--shard" && a + 1 < argc) {
            if (std::sscanf(argv[++a], "%d/%d", &shard, &shards) != 2 || shards < 1 || shard < 0 || shard >= shards) {
                std::printf("--shard i/n with 0 <= i < n\n");
                return 2;
            }
        } else if (std::string(argv[a]) == "--times") times = true;
        else only.push_back(argv[a]);  // names (or parts of names): just those
    }
    int k = 0;
    for (auto& t : kTests) {
        if (k++ % shards != shard) continue;
        if (!only.empty() && std::none_of(only.begin(), only.end(), [&](const std::string& o) { return std::string(t.name).find(o) != std::string::npos; })) continue;
        std::fprintf(stderr, "[%s]\n", t.name);
        const auto t0 = std::chrono::steady_clock::now();
        t.fn();
        if (times) std::printf("%8.2f s  %s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), t.name);
    }
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
