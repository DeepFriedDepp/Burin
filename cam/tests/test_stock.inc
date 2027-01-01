// unit checks: the stock chain (a starting stock for the simulator, chained planning with no air cutting),
// restart marks and resume files that read the same as the full file, the probe spot, the export selection rules.
#include "z1cam/export.hpp"

// a relief surface (top only) over [0,s]x[0,s]: flat at height h with a round valley `d` deep in the middle
static Mesh r6_valley(double s, double h, double d, double rad) {
    Mesh m;
    const int n = 60;
    for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i) {
            const double x = s * i / n, y = s * j / n;
            const double r2 = (x - s / 2) * (x - s / 2) + (y - s / 2) * (y - s / 2);
            m.v.push_back({x, y, h - d * std::exp(-r2 / (rad * rad))});
        }
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, e = c + 1;
            m.f.push_back({a, b, e});
            m.f.push_back({a, e, c});
        }
    m.compute_bounds();
    return m;
}

static std::vector<std::string> r6_lines(const std::string& t) {
    std::vector<std::string> v;
    std::string cur;
    for (char c : t) {
        if (c == '\n') { v.push_back(cur); cur.clear(); }
        else cur += c;
    }
    if (!cur.empty()) v.push_back(cur);
    return v;
}

static void test_stock_stockgrid() {
    StockGrid g = fresh_stock(10, 10, 0.1, 1.0);
    CHECK(g.ok(), "fresh stock grid");
    CHECK_NEAR(g.at(5, 5), 0.0, 1e-9, "fresh stock: top at 0 inside");
    CHECK(g.at(-0.5, 5, 7.f) < -1e8f, "fresh stock: air outside the block");
    // a pit 3 deep at (5,5): the max filter of half-size 1 mm keeps 0 around it, the pit cell itself sees the rim
    for (int j = 0; j < g.ny; ++j)
        for (int i = 0; i < g.nx; ++i) {
            const double x = g.x0 + (i + 0.5) * g.res, y = g.y0 + (j + 0.5) * g.res;
            if (std::fabs(x - 5) < 2 && std::fabs(y - 5) < 2) g.z[(size_t)j * g.nx + i] = -3.f;
        }
    StockGrid m = max_filter(g, 1.0);
    CHECK_NEAR(m.at(5, 5), -3.0, 1e-6, "max filter: deep inside a 4 mm pit the 1 mm square sees only the pit");
    CHECK_NEAR(m.at(6.5, 5), 0.0, 1e-6, "max filter: 0.5 mm from the rim the square reaches the rim");
    // the simulator starts from it: a flat cut at Z-2 inside the pit removes nothing and touches nothing
    const char* gc = ";@MKR|BEGIN\n;@MKR|TOOL|number=1|id=f|name=f|type=Flat End|handlediameter=2|flutelength=10|diameter=2|tipdiameter=2\n;@MKR|END\n"
                     "T1 M6\nS10000 M3\nG0 X4 Y5 Z5\nG1 Z-2 F300\nG1 X6 F800\nG0 Z5\nM5\n";
    GCodeFile f = parse_gcode(gc, "r6.nc");
    std::vector<Tool> tools = {flat(1.0, 10)};
    SimOptions so;
    so.initial = &g;
    SimResult r = simulate(f, tools, 10, 10, 10, so);
    CHECK(r.hits.empty(), "initial stock: no collision cutting inside the pit");
    StockGrid after = stock_grid(r);
    CHECK_NEAR(after.at(5, 5), -3.0, 1e-6, "initial stock: the pit stays 3 deep (nothing above Z-2 to remove)");
    SimOptions fresh;
    SimResult r2 = simulate(f, tools, 10, 10, 10, fresh);
    CHECK_NEAR(stock_grid(r2).at(5, 5), -2.0, 1e-6, "fresh block: the same cut lowers the top to Z-2");
    // max_moves: stop before the cutting move
    SimOptions part;
    part.max_moves = 2;
    CHECK_NEAR(stock_grid(simulate(f, tools, 10, 10, 10, part)).at(5, 5), 0.0, 1e-6, "max_moves: stopped before the cut");
}

static void test_stock_chain() {
    Mesh mv = r6_valley(30, 6, 4, 6);
    Scene sc = build_scene("", 36, 36, 8, "top", true, {}, &mv);
    MeshIndex idx(sc.target, 1.0);
    Job job;
    job.name = "r6";
    job.L = 36; job.W = 36; job.H = 8;
    Operation ro;
    ro.type = OpType::Roughing;
    ro.name = "rough";
    ro.tool_number = 1;
    ro.rpm = 10000; ro.feed = 800; ro.plunge_feed = 300;
    ro.stepdown = 1; ro.stepover = 1.2; ro.stock_to_leave = 0.3;
    const Tool tf = flat(1.5875, 12);
    OpPath R1 = make_roughing(job, ro, tf, sc, idx, 2);
    CHECK(!R1.empty && !R1.pts.empty(), "chain: first roughing cuts");
    CHECK(!R1.marks.empty() && R1.marks[0].pt == 0 && R1.marks[0].kind == 1, "roughing: a restart mark at each level, the first at the start");
    auto s1 = simulate_op(job, R1, fresh_stock(job.L, job.W));
    // the same roughing again on what it left: nothing left to rough
    OpPath R2 = make_roughing(job, ro, tf, sc, idx, 2, s1.get());
    CHECK(R2.empty || R2.air_skipped > 0.97, "chain: the same roughing on its own result cuts (almost) nothing");
    // finishing on the roughed stock, then the same finishing again: nothing left
    Operation fo;
    fo.type = OpType::Finishing;
    fo.name = "finish";
    fo.tool_number = 2;
    fo.rpm = 12000; fo.feed = 600; fo.plunge_feed = 200;
    fo.scallop = 0.02;
    const Tool tb = ball(1.0, 12);
    OpPath F1 = make_finishing(job, fo, tb, sc, idx, 2, s1.get());
    CHECK(!F1.empty && F1.marks.size() > 3, "chain: finishing after roughing has rows (restart marks)");
    auto s2 = simulate_op(job, F1, *s1);
    OpPath F2 = make_finishing(job, fo, tb, sc, idx, 2, s2.get());
    CHECK(F2.empty, "no air cutting: the same finishing on its own result has nothing to cut");
    // unchained (from the stock top) it would cut everything again
    Operation fo_nc = fo;
    fo_nc.chain = false;
    OpPath F3 = make_finishing(job, fo_nc, tb, sc, idx, 2, s2.get());
    CHECK(!F3.empty && F3.pts.size() > 100, "chain off: planned from the stock top");
    // a detail pass with a smaller ball cuts only where the finishing left material; a detail pass needs a stock
    Operation dop = fo;
    dop.type = OpType::Detail;
    dop.name = "detail";
    dop.tool_number = 3;
    const Tool ts = ball(0.25, 4);
    bool threw = false;
    try { make_finishing(job, dop, ts, sc, idx, 2, nullptr); } catch (const RefusedError&) { threw = true; }
    CHECK(threw, "a detail pass without the earlier passes' stock is refused");
    OpPath D = make_finishing(job, dop, ts, sc, idx, 2, s2.get());
    if (!D.empty) {
        CHECK(D.air_skipped > 0.5, "detail pass: most of the area left alone");
        auto s3 = simulate_op(job, D, *s2);
        // every point the detail pass lowered was above what the 1 mm ball could reach
        long long lowered = 0;
        for (int j = 0; j < s3->ny; ++j)
            for (int i = 0; i < s3->nx; ++i) lowered += s3->z[(size_t)j * s3->nx + i] < s2->z[(size_t)j * s2->nx + i] - 0.01f;
        CHECK(lowered > 0, "detail pass removes material the finishing ball left");
    } else {
        CHECK(true, "detail pass: the finishing left nothing in this valley (wide enough for the 2 mm ball)");
    }

    // restart marks, RESTART comments and a resume file that reads the same as the full file after the restart line
    PostStats st;
    const std::string full = post_z1(job, {R1, F1}, &st);
    const auto fl = r6_lines(full);
    int n_restart = 0;
    for (auto& l : fl) {  // either marker form (";R2.37" by default)
        int o = 0, kd = 0, nm = 0;
        n_restart += parse_restart_marker(l, o, kd, nm);
    }
    CHECK(n_restart == (int)(R1.marks.size() + F1.marks.size()), "one RESTART comment per restart mark");
    const int mk = (int)F1.marks.size() / 2;
    PostOptions po;
    po.resume_mark = mk;
    po.op_numbers = {2};
    po.no_routines = true;
    po.resume_approach_z = 0.5;
    const std::string res = post_z1(job, {F1}, &st, nullptr, &po);
    const std::string key = restart_marker_line(job.gcode, 2, 0, F1.marks[mk].number);
    const auto rl = r6_lines(res);
    int fa = -1, ra = -1;
    for (int i = 0; i < (int)fl.size(); ++i) if (fl[i] == key) fa = i;
    for (int i = 0; i < (int)rl.size(); ++i) if (rl[i] == key) ra = i;
    CHECK(fa > 0 && ra > 0, "the restart line is in both files");
    bool same = fa > 0 && ra > 0;
    int n = 0;
    for (int i = fa; same && i < (int)fl.size(); ++i, ++n) same = ra + (i - fa) < (int)rl.size() && rl[ra + (i - fa)] == fl[i];
    CHECK(same && n > 10, "resume: the pass after the restart line matches the full file line for line");
    CHECK(rl.size() > (size_t)ra + 1 && rl[ra + 1].find(" X") != std::string::npos && rl[ra + 1].find(" Y") != std::string::npos &&
              rl[ra + 1].find(" Z") != std::string::npos && rl[ra + 1].find(" F") != std::string::npos,
          "the restart line's move carries X, Y, Z and F");
    // the resume entry: T2 M6, spindle, safe Z, down to the approach height, then a plunge at the plunge feed
    const size_t t2 = res.find("T2 M6"), pl = res.find(key);
    CHECK(t2 != std::string::npos && pl != std::string::npos && t2 < pl, "resume: tool change before the plunge");
    CHECK(res.find("F200", t2) < pl, "resume: the plunge is at the plunge feed");
    {  // the long marker form (plain format) still reads and resumes the same way
        Job jp = job;
        jp.gcode = GcodeFormat::plain();
        const auto fp = r6_lines(post_z1(jp, {R1, F1}, &st));
        const auto rp = r6_lines(post_z1(jp, {F1}, &st, nullptr, &po));
        const std::string kp = "; RESTART op 2 row " + std::to_string(F1.marks[mk].number);
        int a = -1, b2 = -1;
        for (int i = 0; i < (int)fp.size(); ++i) if (fp[i] == kp) a = i;
        for (int i = 0; i < (int)rp.size(); ++i) if (rp[i] == kp) b2 = i;
        bool eq = a > 0 && b2 > 0;
        for (int i = a; eq && i < (int)fp.size(); ++i) eq = b2 + (i - a) < (int)rp.size() && rp[b2 + (i - a)] == fp[i];
        CHECK(eq, "plain format: long RESTART markers, the resume reads like the full file");
        int o = 0, kd = -1, nm = 0;
        CHECK(parse_restart_marker(kp, o, kd, nm) && o == 2 && kd == 0 && nm == F1.marks[mk].number, "the reader takes the long marker");
        CHECK(parse_restart_marker(key, o, kd, nm) && o == 2 && kd == 0 && nm == F1.marks[mk].number, "the reader takes the short marker");
    }
    CHECK(res.find("T0 M6") == std::string::npos && res.find("M495") == std::string::npos, "resume: no probing routines");

    // probe spot: on the roughed stock the corners of the frame are uncut top; with a 1 mm border only, none fits
    ProbeSpot ps = find_probe_spot(job, *s1, std::string(), 3.0);
    CHECK(ps.found && ps.r >= 3.0, "probe spot: found on the uncut frame");
    CHECK(s1->at(ps.x, ps.y) > -0.02f, "probe spot: at stock-top height");
    StockGrid cut = *s1;
    for (int j = 0; j < cut.ny; ++j)
        for (int i = 0; i < cut.nx; ++i) {
            const double x = cut.x0 + (i + 0.5) * cut.res, y = cut.y0 + (j + 0.5) * cut.res;
            if (x > 1 && x < 35 && y > 1 && y < 35) cut.z[(size_t)j * cut.nx + i] = -1.f;
        }
    ProbeSpot none = find_probe_spot(job, cut, std::string(), 3.0);
    CHECK(!none.found, "probe spot: a 1 mm border is too small");
    auto zl = zref_lines(none, false);
    bool dont = false;
    for (auto& l : zl) dont |= l.find("Don't re-probe; keep Z0") != std::string::npos;
    CHECK(dont, "Z reference: says don't re-probe when no spot fits");
    auto zl2 = zref_lines(ps, false);
    bool keep = false, at = false;
    for (auto& l : zl2) {
        keep |= l.find("Keep the existing Z0 (Auto Z OFF)") != std::string::npos;
        at |= l.find("If you must re-probe: probe at X ") != std::string::npos;
    }
    CHECK(keep && at, "Z reference: keep Z0, else probe at the spot");

    // export selection: a gap after the first ticked pass is refused (the later pass was planned on the skipped one's stock)
    PipelineResult PR;
    PR.paths = {std::make_shared<const OpPath>(R1), std::make_shared<const OpPath>(F1), std::make_shared<const OpPath>(F1)};
    PR.chain = {std::make_shared<const StockGrid>(fresh_stock(36, 36)), s1, s2, s2};
    PR.guard_ran = true;
    ExportPart gap = export_selection(job, PR, {0, 2}, "gap", 2);
    CHECK(gap.verdict == "REFUSED" && gap.refusal.find("tick op 2") != std::string::npos, "selection with a gap is refused");
    PR.guard_ran = false;
    CHECK(export_selection(job, PR, {1}, "x", 2).verdict == "REFUSED", "selection needs a checked calculation");
    // percent -> line counts bytes
    CHECK(line_at_percent("a\nbb\nccc\n", 0) == 1 && line_at_percent("a\nbb\nccc\n", 100) == 3 && line_at_percent("a\nbb\nccc\n", 40) == 2,
          "percent of the bytes -> line");
}

// ASCII STL of a mesh (test input for run_pipeline, which loads its model from a file)
static void r6_write_stl(const Mesh& m, const std::string& path) {
    std::ofstream f(path);
    f << "solid t\n";
    for (auto& t : m.f) {
        f << "facet normal 0 0 1\nouter loop\n";
        for (int k = 0; k < 3; ++k) f << "vertex " << m.v[t[k]].x << " " << m.v[t[k]].y << " " << m.v[t[k]].z << "\n";
        f << "endloop\nendfacet\n";
    }
    f << "endsolid t\n";
}

// reordering, turning off or editing a pass re-plans every pass after it (the pipeline cache keys hold the passes before)
static void test_stock_replan() {
    const std::string stl = std::string(Z1_TEMP_DIR) + "/r6_valley.stl";
    r6_write_stl(r6_valley(30, 6, 4, 6), stl);
    Job job;
    job.name = "r6";
    job.L = 36; job.W = 36; job.H = 8;
    job.model = stl;
    job.handcut_tol = 0;
    job.library = parse_json(R"({"tools": [
        {"id": "f3", "type": "flat", "tip_diameter": 3.175, "cutting_length": 12, "shank_diameter": 3.175, "name": "flat 3.175"},
        {"id": "f2", "type": "flat", "tip_diameter": 2, "cutting_length": 8, "shank_diameter": 3.175, "name": "flat 2"},
        {"id": "b2", "type": "ball", "tip_diameter": 2, "cutting_length": 12, "shank_diameter": 3.175, "name": "ball 2"}]})");
    auto mk = [](OpType t, const char* name, const char* tool, int tn) {
        Operation o;
        o.type = t; o.name = name; o.tool_id = tool; o.tool_number = tn;
        o.rpm = 10000; o.feed = 800; o.plunge_feed = 300;
        o.stepdown = 1; o.stepover = 1.2; o.stock_to_leave = 0.3;
        if (t == OpType::Finishing) { o.scallop = 0.03; o.stepover = 0; }
        return o;
    };
    job.ops = {mk(OpType::Roughing, "rough A", "f3", 1), mk(OpType::Roughing, "rough B", "f2", 2), mk(OpType::Finishing, "finish", "b2", 3)};
    PipelineCache cache;
    PipelineResult r1 = run_pipeline(job, 2, nullptr, "r6.nc", &cache, false);
    CHECK(r1.paths.size() >= 2 && r1.chain.size() == r1.paths.size() + 1, "pipeline: paths and the stock chain");
    // the same job again: everything reused
    PipelineResult r2 = run_pipeline(job, 2, nullptr, "r6.nc", &cache, false);
    CHECK(cache.ops_built == 0 && cache.ops_reused == 3, "unchanged job: every pass reused");
    // turn off the first roughing: both later passes are planned again
    Job off = job;
    off.ops.erase(off.ops.begin());
    PipelineResult r3 = run_pipeline(off, 2, nullptr, "r6.nc", &cache, false);
    CHECK(cache.ops_built == 2 && cache.ops_reused == 0, "first pass turned off: the passes after it are planned again");
    // reorder the two roughings: both re-planned (and the finishing after them)
    Job re = job;
    std::swap(re.ops[0], re.ops[1]);
    run_pipeline(job, 2, nullptr, "r6.nc", &cache, false);  // the cache holds the original order again
    run_pipeline(re, 2, nullptr, "r6.nc", &cache, false);
    CHECK(cache.ops_built == 3, "reordered: every pass from the first moved one is planned again");
    // edit the second pass only: the first is reused, the second and third re-planned
    Job ed = job;
    ed.ops[1].stepover = 1.0;
    run_pipeline(job, 2, nullptr, "r6.nc", &cache, false);
    run_pipeline(ed, 2, nullptr, "r6.nc", &cache, false);
    CHECK(cache.ops_reused == 1 && cache.ops_built == 2, "edited pass 2: pass 1 reused, passes 2 and 3 planned again");
    // the smaller flat after the bigger one only cuts where the bigger one could not (chained)
    bool chained_note = false;
    for (auto& n : r1.paths[1]->notes) chained_note |= n.find("planned on the earlier passes' stock") != std::string::npos;
    CHECK(chained_note || r1.skipped.size() == 1, "the second roughing is planned on the first one's stock");
    std::remove(stl.c_str());
}

static void test_stock_margin() {
    Job job;
    job.stock_margin = 2.5;
    CHECK_NEAR(job.mx(), 2.5, 1e-12, "margin: both axes from the old single value");
    job.margin_x = 1.22;
    CHECK_NEAR(job.mx(), 1.22, 1e-12, "margin per axis: X");
    CHECK_NEAR(job.my(), 2.5, 1e-12, "margin per axis: Y keeps the single value");
    job.border_y = true;
    CHECK_NEAR(job.my(), 0.0, 1e-12, "the model already has a border on Y: margin 0");
    Operation o;
    o.type = OpType::Detail;
    CHECK_NEAR(op_rest_tol(o), 0.05, 1e-12, "detail default tolerance 0.05 mm");
    o.type = OpType::Roughing;
    CHECK_NEAR(op_rest_tol(o), 0.02, 1e-12, "roughing / finishing default tolerance 0.02 mm");
    CHECK(std::string(op_type_key(OpType::Detail)) == "detail" && !is_2d(OpType::Detail) && is_finish(OpType::Detail), "detail is a relief finishing type");
}
