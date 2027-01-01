// unit checks: the plane ridge model against a reference table, slope-aware finishing rows.
#include "z1cam/ridge.hpp"

static void test_slopes_plane_model() {
    // the 3.175 x 0.3 x 30 deg engraving bit (tip radius 0.15, half angle 15) and a 3.175 ball
    const Tool v = vbit(1.5875, 0.15, 15, 5);
    const Tool b = ball(1.5875, 22);
    CHECK_NEAR(plane_ridge(v, 0.15, 0, 0), 0.0, 0.001, "plane model: V-bit 0.15 on flat ground leaves no ridge");
    CHECK_NEAR(plane_ridge(v, 0.30, 0, 0), 0.0, 0.001, "plane model: V-bit 0.30 (its tip width) on flat ground leaves no ridge");
    struct Row { double s, th, ph, want; };
    const Row rows[] = {
        {0.15, 15, 90, 0.037}, {0.15, 30, 90, 0.073}, {0.15, 45, 90, 0.110}, {0.15, 60, 90, 0.139},
        {0.30, 15, 90, 0.075}, {0.30, 30, 90, 0.146}, {0.30, 45, 90, 0.220}, {0.30, 60, 90, 0.278},
        {0.30, 30, 0, 0.080}, {0.30, 45, 0, 0.129}, {0.30, 60, 0, 0.195},
        {0.30, 30, 45, 0.104}, {0.30, 45, 45, 0.154},
    };
    for (auto& r : rows) {
        char w[120];
        std::snprintf(w, sizeof w, "plane model: V-bit s=%.2f slope %.0f dir %.0f -> %.3f", r.s, r.th, r.ph, r.want);
        CHECK_NEAR(plane_ridge(v, r.s, r.th, r.ph), r.want, 0.004, w);
    }
    CHECK_NEAR(plane_ridge(b, 0.30, 0, 0), 0.007, 0.001, "plane model: 3.175 ball 0.30 on flat ground");
    CHECK_NEAR(plane_ridge(b, 0.30, 60, 90), 0.057, 0.004, "plane model: 3.175 ball 0.30, 60 deg across");
    // reference spacing table: spacing that holds 0.10 mm on a 30 / 45 / 60 deg slope across the rows
    auto T = ridge_table(v, 0.10, 0.40);
    CHECK_NEAR(T->allowed_at(30, 90), 0.21, 0.012, "ridge table: 0.10 mm at 30 deg across needs ~0.21 mm rows");
    CHECK_NEAR(T->allowed_at(45, 90), 0.14, 0.012, "ridge table: 0.10 mm at 45 deg across needs ~0.14 mm rows");
    CHECK_NEAR(T->allowed_at(60, 90), 0.11, 0.012, "ridge table: 0.10 mm at 60 deg across needs ~0.11 mm rows");
    CHECK(T->allowed_at(45, 0) > T->allowed_at(45, 90) * 1.5, "ridge table: a slope along the rows allows much wider rows");
    CHECK(T->allowed_at(31, 80) <= T->allowed_at(30, 75) + 1e-12, "ridge table: lookups round up (conservative)");
    // the model never allows wider rows on a steeper slope
    bool mono = true;
    for (int it = 1; it < RidgeTable::kTheta; ++it)
        mono &= T->allowed[(size_t)(it * RidgeTable::kPhi + 12)] <= T->allowed[(size_t)((it - 1) * RidgeTable::kPhi + 12)] + 1e-12;
    CHECK(mono, "ridge table: monotone in the slope");
    CHECK_NEAR(quality_ridge(0), 0.15, 1e-12, "Draft target ridge 0.15");
    CHECK_NEAR(quality_ridge(1), 0.10, 1e-12, "Normal target ridge 0.10");
    CHECK_NEAR(quality_ridge(2), 0.05, 1e-12, "Fine target ridge 0.05");
    CHECK_NEAR(ridge_for_scallop(0.01), 0.10, 1e-12, "a Normal scallop job gets the Normal ridge");
}

static void test_slopes_slope_rows() {
    // a 30 deg plane z = tan(30) x over 40 x 40 (rows along X: the slope runs along them; rows along Y: across them)
    Mesh m = slope(std::tan(30 * M_PI / 180));
    Scene sc = build_scene("", 40, 40, 26, "top", true, {}, &m);
    MeshIndex idx(sc.target, 1.0);
    Job job;
    job.name = "r7";
    job.L = 40; job.W = 40; job.H = 26;
    job.finish_clip = false;
    Operation fo;
    fo.type = OpType::Finishing;
    fo.name = "finish";
    fo.tool_number = 2;
    fo.rpm = 12000; fo.feed = 1000; fo.plunge_feed = 500;
    fo.scallop = 0.01;
    fo.boundary_offset = 2;
    fo.on_reach_refuse = false;
    fo.preset_stepover = 0.15;  // Makera's preset for this bit (50 % of the tip)
    const Tool tv = vbit(1.5875, 0.15, 15, 6);
    Operation across = fo;
    across.angle = 90;
    OpPath A = make_finishing(job, across, tv, sc, idx, 2);
    Operation along = fo;
    along.angle = 0;
    OpPath B = make_finishing(job, along, tv, sc, idx, 2);
    CHECK_NEAR(A.ridge_target, 0.10, 1e-12, "slope-aware: Normal target 0.10 mm");
    CHECK_NEAR(A.row_base, 0.30, 0.011, "slope-aware: base rows at the flat-ground spacing (tip width; preset cap auto)");
    CHECK(A.fill_runs > 0, "slope-aware: a 30 deg slope across the rows gets fill-in runs");
    CHECK(B.fill_runs == 0, "slope-aware: the same slope along the rows needs none (0.30 mm leaves < 0.10 mm)");
    // the across job's rows: the spacing actually cut on the slope is at most the plane model's 0.21 mm
    {
        std::vector<double> xs;
        for (size_t i = 1; i < A.pts.size(); ++i) {  // row segments (rows along Y): consecutive cutting points at one X
            const auto &a = A.pts[i - 1], &b = A.pts[i];
            if (b.motion == 1 && std::fabs(a.x - b.x) < 1e-9 && std::fabs(a.y - b.y) > 0.2 && std::min(a.y, b.y) < 30 && std::max(a.y, b.y) > 10)
                xs.push_back(b.x);
        }
        std::sort(xs.begin(), xs.end());
        xs.erase(std::unique(xs.begin(), xs.end(), [](double a, double b) { return std::fabs(a - b) < 1e-9; }), xs.end());
        double widest = 0;
        for (size_t i = 1; i < xs.size(); ++i)
            if (xs[i - 1] > 8 && xs[i] < 32) widest = std::max(widest, xs[i] - xs[i - 1]);
        CHECK(widest > 0 && widest <= 0.21 + 0.006, "slope-aware: rows on the 30 deg slope across are <= 0.21 mm apart");
    }
    // literal preset cap: rows never wider than Makera's 0.15
    Operation capped = across;
    capped.preset_cap = 1;
    OpPath C = make_finishing(job, capped, tv, sc, idx, 2);
    CHECK_NEAR(C.row_base, 0.15, 0.006, "preset cap on: base rows at the preset 0.15 mm");
    // switch off: the old flat-ground rule (0.305 -> 0.30 mm everywhere, no fill-in)
    Operation off = across;
    off.slope_aware = false;
    OpPath D = make_finishing(job, off, tv, sc, idx, 2);
    CHECK(D.fill_runs == 0 && D.ridge_target == 0, "slope-aware off: the flat-ground scallop rule alone");
    CHECK(A.pts.size() > D.pts.size(), "slope-aware: more points than the flat-ground rule on a slope across the rows");
    // a ball at Normal: 0.356 mm rows leave < 0.10 mm even at 30 deg: no fill-in, the same spacing as before
    const Tool tb = ball(1.5875, 22);
    Operation bo = across;
    bo.preset_stepover = 2.0;
    OpPath E = make_finishing(job, bo, tb, sc, idx, 2);
    CHECK(E.fill_runs == 0, "slope-aware: a 3.175 ball at Normal needs no fill-in on a 30 deg slope");
    CHECK_NEAR(E.row_base, 0.35, 0.011, "slope-aware: the ball keeps its flat-ground spacing (scallop 0.01 mm)");
}

static void test_slopes_gcode_forms() {
    // decimal numbers only ("G0X10.12" is not the hexadecimal 0X10.12), modal motion, ".5", CR LF
    const std::string t = "G90 G21\r\nT1 M6\r\nG0 X1 Y1\r\nS10000 M3\r\nG0Z3\r\nG0X10.12Y3.21\r\nG1Z-.5F300\r\nX12.5\r\nY4F500\r\nG0 Z3\r\n";
    GCodeFile g = parse_gcode(t, "forms.nc");
    CHECK(g.codes.count("G16.0703") == 0 && g.codes.count("G0") == 1 && g.codes.count("G1") == 1, "parser: G0X.. is G0 and X, not a hex number");
    bool at = false, modal = false, lead = false;
    for (auto& m : g.moves) {
        if (m.motion == 0 && std::fabs(m.b.x - 10.12) < 1e-9 && std::fabs(m.b.y - 3.21) < 1e-9) at = true;
        if (m.motion == 1 && std::fabs(m.b.x - 12.5) < 1e-9 && std::fabs(m.b.z + 0.5) < 1e-9) modal = true;
        if (m.motion == 1 && std::fabs(m.b.z + 0.5) < 1e-9 && m.feed == 300) lead = true;
    }
    CHECK(at, "parser: no-space words (G0X10.12Y3.21)");
    CHECK(modal, "parser: a line without G keeps G1 (X12.5)");
    CHECK(lead, "parser: no leading zero (Z-.5)");
}
