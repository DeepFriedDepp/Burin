// holding tabs on carved parts

// a dome on a short foot, closed, about its own centre: radius rx / ry, `h` high
static Mesh r11_dome(double rx, double ry, double h, int seg = 48, int rows = 8) {
    Mesh m;
    m.v.push_back({0, 0, 0});  // the middle of the flat bottom
    for (int k = 0; k <= rows; ++k) {
        const double a = k * (M_PI / 2) / (rows + 1);  // an elliptical edge: vertical at the bottom, flat at the top
        for (int i = 0; i < seg; ++i) {
            const double t = 2 * M_PI * i / seg;
            m.v.push_back({rx * std::cos(a) * std::cos(t), ry * std::cos(a) * std::sin(t), h * std::sin(a)});
        }
    }
    const int top = (int)m.v.size();
    m.v.push_back({0, 0, h});
    for (int i = 0; i < seg; ++i) {
        const int n = (i + 1) % seg;
        m.f.push_back({0, 1 + n, 1 + i});
        for (int k = 0; k < rows; ++k) {
            const int a = 1 + k * seg + i, b = 1 + k * seg + n, c = a + seg, d = b + seg;
            m.f.push_back({a, b, d});
            m.f.push_back({a, d, c});
        }
        m.f.push_back({1 + rows * seg + i, 1 + rows * seg + n, top});
    }
    m.compute_bounds();
    return m;
}

static Job r11_job(const std::string& stl, double L, double W) {
    Job job;
    job.name = "r11";
    job.L = L; job.W = W; job.H = 5;
    job.model = stl;
    job.library = parse_json(R"({"tools": [
        {"id": "f3", "type": "flat", "tip_diameter": 3.175, "cutting_length": 12, "shank_diameter": 3.175, "name": "flat 3.175"},
        {"id": "f1", "type": "flat", "tip_diameter": 1, "cutting_length": 3, "shank_diameter": 3.175, "name": "flat 1"},
        {"id": "b2", "type": "ball", "tip_diameter": 2, "cutting_length": 12, "shank_diameter": 3.175, "name": "ball 2"}]})");
    auto mk = [](OpType t, const char* name, const char* tool, int tn) {
        Operation o;
        o.type = t; o.name = name; o.tool_id = tool; o.tool_number = tn;
        o.rpm = 10000; o.feed = 800; o.plunge_feed = 300;
        o.stepdown = 1; o.stepover = 1.2; o.stock_to_leave = 0.3;
        if (t == OpType::Finishing) { o.scallop = 0.03; o.stepover = 0; }
        if (t == OpType::Cutout) { o.depth = 5; o.tabs = 0; o.tab_width = o.tab_height = 0; o.ramp_angle = 3; }
        return o;
    };
    job.ops = {mk(OpType::Roughing, "rough", "f3", 1), mk(OpType::Finishing, "finish", "b2", 2), mk(OpType::Cutout, "cut out", "f3", 1)};
    return job;
}

static void test_jobs_outline() {
    const Mesh m = r11_dome(15, 11, 4);
    const MeshIndex idx(m, 1.0);
    int holes = -1;
    const MPoly o = model_outline(m, idx, &holes);
    CHECK(o.size() == 1 && holes == 0, "outline: one piece, no holes");
    const MPoly grown = offset(o, 0.015);  // its own simplification; the cut stays kOutlineGap (0.03) off, so never into the model
    bool in = true;
    for (auto& v : m.v) in &= bg::covered_by(P2(v.x, v.y), grown);
    CHECK(in, "outline: every model vertex inside to 0.015 mm, half the gap the cut keeps");
    double a48 = 0;  // the area of the 48-gon the mesh really is
    a48 = 0.5 * 48 * std::sin(2 * M_PI / 48) * 15 * 11;
    CHECK_NEAR(bg::area(o), a48, 0.01 * a48, "outline: the model's own area within 1 %");

    TabSizes t = auto_tabs({}, 6, 300, 3.175);
    CHECK(t.count == 4 && t.width == 5 && t.height >= 2 && t.height <= 3, "automatic tabs: 4 on a 300 mm outline, 5 mm wide, 2-3 mm thick");
    CHECK(auto_tabs({}, 6, 60, 3.175).count == 3, "automatic tabs: never fewer than 3");
    CHECK(auto_tabs({}, 3, 300, 3.175).height <= 1.5 + 1e-9, "automatic tabs: never more than half the thickness");
    t = auto_tabs({6, 8, 1}, 6, 300, 3.175);
    CHECK(t.count == 6 && t.width == 8 && t.height == 1, "tabs: the user's own values are kept");

    const Path2 ring{P2(0, 0), P2(60, 0), P2(60, 40), P2(0, 40), P2(0, 0)};
    const auto sp = place_tabs(ring, 4, 5, 2, 3.175);
    bool corner = false;
    for (auto& s : sp)
        for (auto& c : ring) corner |= std::hypot(s.x - c.x(), s.y - c.y()) < 2.5 + 3.175 / 2;
    CHECK(sp.size() == 4 && !corner, "tabs: on the straight sides, clear of the corners");
    double gap = 1e9;
    for (size_t i = 0; i < sp.size(); ++i)
        for (size_t j = 0; j < i; ++j) gap = std::min(gap, std::hypot(sp[i].x - sp[j].x, sp[i].y - sp[j].y));
    CHECK(gap > 20, "tabs: spread around the part");
}

static void test_jobs_cutout() {
    const std::string stl = std::string(Z1_TEMP_DIR) + "/r11_dome.stl";
    r6_write_stl(r11_dome(15, 11, 4), stl);
    Job job = r11_job(stl, 60, 52);
    double bx = 0, by = 0;
    cutout_border_needed(job, bx, by);
    CHECK(bx >= 3.175 + kFrameMin && bx <= 14.5, "border: room for the bit and the frame");
    PipelineCache cache;
    const PipelineResult r = run_pipeline(job, 2, nullptr, "r11.nc", &cache);
    CHECK(r.guard_ran && r.verdict != "FAIL" && r.verdict != "REFUSED", "cut-out: the guard accepts it");
    const HoldReport& h = r.guard.hold;
    CHECK(h.ran && h.held && h.frame_ok, "cut-out: the simulated part is still joined to one whole frame");
    CHECK(!r.paths.empty() && h.tabs == (int)r.paths.back()->tabs.size() && h.tabs >= 3, "cut-out: as many bridges stand as tabs were planned");
    CHECK(h.min_width >= 4.5 && h.min_height >= 1.8, "cut-out: the bridges are as wide and thick as planned");
    CHECK(r.setup_sheet.find("## Cutting the part free") != std::string::npos, "setup sheet: how to saw the part off");
    CHECK(r.edge.ran && r.edge.max < 1.8, "rounded edge: carved down to the tabs' height");
    double zmin = 0;
    for (auto& p : r.paths.back()->pts) zmin = std::min(zmin, p.z);
    CHECK_NEAR(zmin, -job.H, 1e-9, "cut-out: through the stock and not below it");
    // the guard sees it from the G-code alone: the same file with the tabs milled away, and with the cut moved into the part
    GuardOptions go = r.guard_options;
    auto recut = [&](double dx, bool no_tabs) {
        OpPath P = *r.paths.back();
        for (auto& p : P.pts) { p.x += dx; if (no_tabs && p.z < -job.H + 3.01 && p.z > -job.H) p.z = -job.H; }
        std::vector<OpPath> ops;
        for (size_t i = 0; i + 1 < r.paths.size(); ++i) ops.push_back(*r.paths[i]);
        ops.push_back(P);
        go.gcode_text = post_z1(job, ops, nullptr);
        return run_guard(go);
    };
    auto has = [](const GuardReport& g, const char* kind) {
        for (auto& v : g.violations) if (v.kind == kind) return true;
        return false;
    };
    CHECK(!has(recut(0, false), "hold") && !has(recut(0, false), "gouge"), "guard: the untouched file has neither problem");
    CHECK(has(recut(0, true), "hold"), "guard: a file that mills the tabs away is refused (the part would come loose)");
    CHECK(has(recut(1.0, false), "gouge"), "guard: a cut-out moved 1 mm into the part is refused");
    // cached: nothing changes, everything reused
    run_pipeline(job, 2, nullptr, "r11.nc", &cache);
    CHECK(cache.ops_built == 0, "cut-out: an unchanged job is reused");
    // refusals, in words with a fix
    auto refused = [&](Job j, const char* word) {
        const PipelineResult q = run_pipeline(j, 2, nullptr, "r11.nc", &cache, false);
        return q.verdict == "REFUSED" && q.refusal.find(word) != std::string::npos;
    };
    Job j = job;
    j.ops.erase(j.ops.begin(), j.ops.begin() + 2);
    const Job only = j;
    j.L = 38; j.W = 30;
    CHECK(refused(j, "Use stock of at least"), "refused: no frame would be left, with the stock size that works");
    j = only; j.ops[0].tool_id = "f1";
    CHECK(refused(j, "too short to cut through"), "refused: the bit cannot cut through");
    j = only; j.ops[0].tool_id = "b2";
    CHECK(refused(j, "flat end mill"), "refused: not a flat bit");
    j = only; j.ops[0].tabs = 1;
    CHECK(refused(j, "at least 2 tabs"), "refused: a single tab");
    j = only; j.ops[0].tab_height = 5;
    CHECK(refused(j, "as thick as the stock"), "refused: tabs as thick as the stock");
    j = job; std::swap(j.ops[1], j.ops[2]);
    CHECK(refused(j, "already cut free"), "refused: a toolpath after the cut-out");
    std::remove(stl.c_str());
}

// ---- measuring
static void test_jobs_measure() {
    const Measure q = measure({1, 2, 0}, {4, 6, -12});
    CHECK_NEAR(q.dist, 13, 1e-12, "measure: the distance through space");
    CHECK(q.dx == 3 && q.dy == 4 && q.dz == 12 && std::fabs(q.flat - 5) < 1e-12, "measure: X, Y and Z differences");
    const Mesh m = r11_dome(15, 11, 4);
    V3 h;
    int f = -1;
    CHECK(ray_mesh(m, {0.3, 0.2, 50}, {0, 0, -1}, h, &f) && std::fabs(h.z - 4) < 0.2 && f >= 0, "measure: the ray lands on the nearest surface");
    CHECK(!ray_mesh(m, {30, 0, 50}, {0, 0, -1}, h), "measure: a ray beside the model hits nothing");
    // the full width by two rays from the sides, snapped to the mesh's own corners
    V3 a, b;
    int fa, fb;
    ray_mesh(m, {-50, 0.02, 0.02}, {1, 0, 0}, a, &fa);
    ray_mesh(m, {50, 0.02, 0.02}, {-1, 0, 0}, b, &fb);
    CHECK_NEAR(measure(snap_to_triangle(m, fa, a, 0.5), snap_to_triangle(m, fb, b, 0.5)).dx, 30, 1e-4, "measure: two clicks give the model's true width");
    SimResult s;
    s.nx = s.ny = 20; s.res = 0.5;
    s.stock.assign(400, 0.f);
    for (int j = 0; j < 20; ++j) for (int i = 10; i < 20; ++i) s.stock[j * 20 + i] = i < 15 ? -3.f : -1e9f;  // a step down 3 mm at x = 5, air from 7.5
    CHECK(ray_stock(s, {2.2, 5.1, 40}, {0, 0, -1}, h) && h.z == 0, "measure: the uncut top");
    CHECK(ray_stock(s, {6.2, 5.1, 40}, {0, 0, -1}, h) && h.z == -3, "measure: the floor of a cut");
    CHECK(!ray_stock(s, {8.2, 5.1, 40}, {0, 0, -1}, h), "measure: through a cut-out there is nothing");
    CHECK(ray_stock(s, {20, 5.1, -1}, {-1, 0, 0}, h) && std::fabs(h.x - 5) < 1e-9, "measure: the wall of a step, from the side");
    Design d;
    Shape2 r;
    r.id = 1;
    r.rings = {{P2(10, 10), P2(40, 10), P2(40, 30), P2(10, 30), P2(10, 10)}};
    d.shapes = {r};
    std::string w;
    CHECK(snap_to_design(d, 10.4, 9.7, 1, h, &w) && h.x == 10 && h.y == 10 && w == "corner", "measure: a click near a corner of the drawing takes the corner");
    CHECK(snap_to_design(d, 25, 10.4, 1, h, &w) && h.y == 10 && h.x == 25 && w == "line", "measure: ... or the nearest place on its line");
    CHECK(!snap_to_design(d, 25, 20, 1, h, &w), "measure: nothing near: no snap");
}

// ---- the 4th axis ------------------------------------------------------------------------------------------------
#define R11C(c) CHECK(c, "jobs: " #c)
#define R11N(a, b, tol) CHECK_NEAR(a, b, tol, "jobs: " #a)
static Mesh r11_bar(double len, double half_y, double half_z) {  // a rectangular bar along X (a part that is not round)
    Mesh m;
    for (int i = 0; i < 8; ++i) m.v.push_back({i & 1 ? len : 0, i & 2 ? half_y : -half_y, i & 4 ? half_z : -half_z});
    m.f = {{0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6}, {0, 1, 5}, {0, 5, 4}, {2, 6, 7}, {2, 7, 3}, {0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}};
    m.compute_bounds();
    return m;
}
static Job r11_rotary_job(const std::string& stl) {
    Job job;
    job.name = "rot";
    job.kind = "rotary4";
    job.model = stl;
    job.L = 58; job.W = job.H = 16;
    job.library = parse_json(R"({"tools":[{"id":"f3","name":"flat 3.175","type":"flat","tip_diameter":3.175,"cutting_length":12,"shank_diameter":3.175}]})");
    Operation r;
    r.type = OpType::Roughing; r.name = "Rough"; r.tool_id = "f3"; r.tool_number = 1; r.rpm = 12000; r.feed = 900; r.plunge_feed = 300;
    r.stepdown = 1.5; r.stepover = 1.5; r.stock_to_leave = 0.3;
    Operation f = r;
    f.type = OpType::Finishing; f.name = "Finish"; f.stepover = 0.8; f.scallop = NAN; f.stock_to_leave = 0;
    job.ops = {r, f};
    return job;
}
static void test_jobs_rotary() {
    const std::string stl = std::string(Z1_TEMP_DIR) + "/r11_bar.stl";
    r6_write_stl(r11_bar(20, 5, 3), stl);
    Job job = r11_rotary_job(stl);
    const auto quiet = [](const std::string&) {};
    const PipelineResult R = run_pipeline(job, 0, quiet, "rot.nc");
    R11C(R.verdict == "UNCHECKED");  // the direction and the chuck are not known: never PASS
    if (R.verdict != "UNCHECKED") std::printf("%s\n", R.refusal.c_str());
    if (!R.rotary) { R11C(false); return; }
    // (a flat bit leaves small ridges on a flat side: up to 0.2 mm here, never below it)
    // the stock left: 10 mm across one way, 6 mm the other, in the middle of the part; the core at both ends; full stock at the chuck
    const RotaryGrid& g = R.rotary->stock;
    auto at = [&](double x, double deg) { return (double)g.at((int)(x / g.res), (int)std::lround(deg / 360 * g.na) % g.na); };
    R11N(at(29, 90), 5.1, 0.12);
    R11N(at(29, 270), 5.1, 0.12);
    R11N(at(29, 0), 3, 0.06);
    R11N(at(29, 180), 3, 0.06);
    const RotarySizes& s = R.rotary->sizes;
    R11N(at(s.x0 - 2.5, 45), s.neck_r, 0.06);
    R11N(at(s.x1 + 2.5, 200), s.neck_r, 0.06);
    R11N(at(1, 10), 8, 1e-3);
    R11N(at(57, 10), 8, 1e-3);
    R11C(R.guard.hold.held);
    R11C(R.gcode.find(" A") != std::string::npos);
    R11C(R.setup_sheet.find("UNVERIFIED") != std::string::npos);
    // the guard judges the text alone: each kind of damage is found
    const Mesh part = rotary_model(job);
    auto fails = [&](const std::string& g2, const char* kind, const Job& j) {
        const GuardReport r = check_rotary(j, g2, &part, 0);
        bool any = false;
        for (auto& v : r.violations) any |= v.kind == kind;
        R11C(r.verdict == "FAIL");
        R11C(any);
        if (!any) std::printf("  expected %s\n", kind);
    };
    auto with = [&](const std::string& extra) {  // before the final spindle stop
        std::string t = R.gcode;
        t.insert(t.rfind("M05"), extra);
        return t;
    };
    fails(with("G1 X29 Z2 F300\n"), "gouge", job);
    fails(with("G0 X29 A45\nG0 Z4\nG0 Z20\n"), "gouge", job);
    fails(with("G0 X3 A0\n"), "keepout", job);
    fails(with("G0 X57\n"), "keepout", job);
    fails(with("G0 X17 A0\nG1 Z1 F300\nG1 A360\n"), "hold", job);
    fails(with("M5\nG0 X12\nG1 Z6 F300\n"), "spindle_off", job);
    // the other way round (the file's A words negated) leaves the same part when the machine turns the other way, and is caught when not
    {
        Job rev = job;
        rev.rotary.reversed = true;
        const PipelineResult Q = run_pipeline(rev, 0, quiet, "rev.nc");
        R11C(Q.verdict == "UNCHECKED");
        R11C(Q.gcode.find("A-") != std::string::npos);
        R11N(Q.rotary->leftover_max, R.rotary->leftover_max, 1e-6);
    }
    // the ordinary guard does not wave a rotary file through
    {
        const auto l = lint_z1(parse_gcode(R.gcode, "rot.nc"));
        bool a = false;
        for (auto& i : l) a |= i.rule == "axis.a" && i.sev == Sev::Error;
        R11C(a);
    }
    // whole numbers too; the leveling command's A is a size, not the 4th axis
    {
        auto turns = [](const char* text) {
            for (auto& i : lint_z1(parse_gcode(text, "a.nc"))) if (i.rule == "axis.a") return true;
            return false;
        };
        R11C(turns("G90 G21\nG1 X10 A90 F300\n"));
        R11C(turns("G90 G21\nG0 A12.5\n"));
        R11C(turns("G90 G21\nM495 X10Y10A79.5B60I5J5H5\nA45\n"));
        R11C(!turns("G90 G21\nM495 X10.5Y10A79.5B60.25I5J5H5\nG1 X10 F300\n"));
    }
    // refusals say what to do
    auto refused = [&](Job j, const char* word) {
        const PipelineResult q = run_pipeline(j, 0, quiet, "x.nc");
        R11C(q.verdict == "REFUSED");
        R11C(q.gcode.empty());
        R11C(q.refusal.find(word) != std::string::npos);
        if (q.refusal.find(word) == std::string::npos) std::printf("  %s\n", q.refusal.c_str());
    };
    { Job j = job; j.W = j.H = 11; refused(j, "Fit to model gives"); }
    { Job j = job; j.L = 40; refused(j, "too short"); }
    { Job j = job; j.rotary.neck_d = 2; refused(j, "too thin"); }
    { Job j = job; j.ops[0].type = OpType::Pocket; refused(j, "roughing and finishing"); }
    // the test file for scrap: passes its own check, the flats are where the sheet says
    {
        Job j = job;
        j.L = 80; j.W = j.H = 20;
        j.ops.resize(1);
        std::string sh;
        const std::string t = rotary_test_gcode(j, &sh);
        RotaryResult out;
        const GuardReport r = check_rotary(j, t, nullptr, 0, &out);
        R11C(r.verdict == "UNCHECKED");
        const double X = 14;  // body radius 11 + 2 + 1
        const RotaryGrid& q = out.stock;
        R11N(q.at((int)((X + 28) / q.res), q.na / 4), 9, 0.01);
        R11N(q.at((int)((X + 28) / q.res), 3 * q.na / 4), 9, 0.01);
        R11N(q.at((int)((X + 12) / q.res), 0), 9.4, 0.01);              // the long line only
        R11N(q.at((int)((X + 12) / q.res), q.na / 9), 10, 0.01);
        R11N(q.at((int)((X + 3) / q.res), q.na / 9), 9.4, 0.01);        // the short line, 40 degrees on
        R11C(sh.find("**18 mm**") != std::string::npos);
        for (double D : {10.0, 12.7, 16.5, 25.4, 31.0}) {  // any bar: nothing touches the walls the flats leave (the bit stands beside the axis there)
            j.W = j.H = D;
            R11C(check_rotary(j, rotary_test_gcode(j, nullptr), nullptr, 0).verdict == "UNCHECKED");
        }
    }
    std::remove(stl.c_str());
}

static void test_jobs_thread() {
    Job j;
    j.kind = "cnc2d"; j.name = "thread"; j.L = 40; j.W = 30; j.H = 8; j.max_feed = 1200;
    j.library = parse_json(R"({"tools": [
        {"id": "m3", "name": "M3", "type": "thread_mill", "shank_diameter": 3.175, "tip_diameter": 2.42, "cutting_length": 10, "shoulder_length": 9,
         "thread": {"spec": 3, "pitch": 0.5, "angle_deg": 60, "drill_diameter": 2.5}},
        {"id": "d25", "name": "drill", "type": "drill", "shank_diameter": 3.175, "tip_diameter": 2.5, "cutting_length": 12, "shoulder_length": 12},
        {"id": "d30", "name": "drill", "type": "drill", "shank_diameter": 3.175, "tip_diameter": 3.0, "cutting_length": 12, "shoulder_length": 12},
        {"id": "f2", "name": "flat", "type": "flat", "shank_diameter": 3.175, "tip_diameter": 2, "cutting_length": 8, "shoulder_length": 8}]})");
    const std::string svg = "jobs_thread.svg";
    {
        std::ofstream f(svg);
        f << "<svg width='30mm' height='20mm' viewBox='0 0 30 20'><rect x='0' y='0' width='30' height='20'/><circle cx='8.005' cy='10' r='1.25'/>"
             "<circle cx='20' cy='10' r='1.5'/><circle cx='25' cy='4' r='2.1'/></svg>";
    }
    j.design = svg;
    auto op = [&](OpType t, const char* tool, int n, std::vector<int> sh, double depth) {
        Operation o;
        o.type = t; o.name = op_type_key(t); o.tool_id = tool; o.tool_number = n; o.shapes = sh; o.depth = depth; o.stepdown = 1e9;
        o.rpm = 12000; o.feed = 300; o.plunge_feed = 200; o.passes = 2;
        return o;
    };
    const Operation drill = op(OpType::Drill, "d25", 1, {2, 3}, 8), thread = op(OpType::Thread, "m3", 2, {2, 3}, 6);
    j.ops = {drill, thread};
    const PipelineResult R = run_pipeline(j, 0, nullptr, "t.nc");
    if (R.verdict != "UNCHECKED")
        for (auto& v : R.guard.violations) std::printf("  thread: %s %s (line %d)\n", v.kind.c_str(), v.detail.c_str(), v.line);
    R11C(R.verdict == "UNCHECKED" && R.guard.threads.size() == 2);
    for (auto& h : R.guard.threads) {
        R11N(h.depth, 6, 1e-9);
        R11N(h.diameter, 3.0, 0.02);
        R11C(h.passes == 2);
        R11N(h.clear, 8 - 1.21 / std::tan(59 * M_PI / 180), 0.02);  // the drill's point leaves the bottom narrower
    }
    // the thread itself: straight above any point of the wall the mill passes every 0.5 mm, a quarter of a pitch higher a quarter turn
    // further round anticlockwise, from the bottom to the top
    const GCodeFile g = parse_gcode(R.gcode, "t.nc");
    double phase[4];
    for (int q = 0; q < 4; ++q) {
        const double ux = std::cos(q * M_PI / 2 + 0.01), uy = std::sin(q * M_PI / 2 + 0.01);
        std::vector<double> at;
        for (auto& m : g.moves) {
            if (m.tool != 2 || m.motion == 0) continue;
            const double ax = m.a.x - 25, ay = m.a.y - 15, bx = m.b.x - 25, by = m.b.y - 15;  // the hole drawn at 20 / 10
            if (std::hypot(bx, by) > 1 || std::hypot(ax, ay) < 0.27) continue;
            const double ca = ux * ay - uy * ax, cb = ux * by - uy * bx;
            if (ca <= 0 && cb > 0 && ux * bx + uy * by > 0) at.push_back(m.a.z + (m.b.z - m.a.z) * ca / (ca - cb));
        }
        R11C(at.size() >= 12);
        double worst = 0;
        for (size_t k = 1; k < at.size(); ++k) worst = std::max(worst, std::fabs(at[k] - at[k - 1] - 0.5));
        R11C(worst < 0.03);
        R11C(!at.empty() && at.back() > -0.26);  // half a pitch: the next turn's tooth would be above the stock
        phase[q] = at.empty() ? 0 : at[2];
    }
    for (int q = 1; q < 4; ++q) R11N(std::remainder(phase[q] - phase[0] - q * 0.125, 0.5), 0, 0.03);
    R11C(R.setup_sheet.find("## Threads") != std::string::npos && R.setup_sheet.find("M3 x 0.5") != std::string::npos);
    // wrong jobs: found by the check in the file, not by the planner
    auto fails = [&](std::vector<Operation> ops, const char* text) {
        Job q = j;
        q.ops = std::move(ops);
        const PipelineResult r = run_pipeline(q, 0, nullptr, "t.nc");
        bool found = false;
        for (auto& v : r.guard.violations) found |= v.kind == "thread" && v.detail.find(text) != std::string::npos;
        return r.verdict == "FAIL" && found;
    };
    R11C(fails({thread}, "no hole"));
    R11C(fails({thread, drill}, "no hole"));
    { Operation o = thread; o.depth = 7.6; R11C(fails({drill, o}, "only 7.27 mm deep")); }
    { Operation o = drill; o.tool_id = "d30"; R11C(fails({o, thread}, "too wide")); }
    // damaged files
    auto damaged = [&](const std::function<void(GCodeFile&)>& change, const char* text) {
        GCodeFile f = g;
        f.header = g.header;
        change(f);
        std::vector<Violation> bad;
        check_threads(f, tools_from_header(g, &j.library), nullptr, bad);
        for (auto& v : bad) if (v.detail.find(text) != std::string::npos) return true;
        return false;
    };
    auto mill = [](GCodeFile& f, auto fn) { for (auto& m : f.moves) if (m.tool == 2) { fn(m.a); fn(m.b); } };
    R11C(!damaged([](GCodeFile&) {}, ""));
    R11C(damaged([&](GCodeFile& f) { mill(f, [](V3& p) { p.y = 30 - p.y; }); }, "left-hand"));
    R11C(damaged([&](GCodeFile& f) { mill(f, [](V3& p) { if (p.z < 1) p.z *= 1.05; }); }, "one pitch"));
    R11C(damaged([&](GCodeFile& f) { mill(f, [](V3& p) { p.z -= 0.6; }); }, "below the top"));
    R11C(damaged([&](GCodeFile& f) { mill(f, [](V3& p) { p.x += 0.3; }); }, "too narrow"));
    // the planner refuses what cannot be right
    auto refused = [&](Operation o) { Job q = j; q.ops = {drill, o}; return run_pipeline(q, 0, nullptr, "t.nc").verdict == "REFUSED"; };
    { Operation o = thread; o.shapes = {4}; R11C(refused(o)); }        // a 4.2 mm circle
    { Operation o = thread; o.shapes = {1}; R11C(refused(o)); }        // not a circle
    { Operation o = thread; o.tool_id = "f2"; R11C(refused(o)); }      // not a thread mill
    { Operation o = drill; o.tool_id = "m3"; o.tool_number = 2; R11C(refused(o)); }  // a thread mill used as a drill
    { Job q = j; q.H = 12; q.ops = {drill, thread}; q.ops[1].depth = 9.5; R11C(run_pipeline(q, 0, nullptr, "t.nc").verdict == "REFUSED"); }  // longer than the mill
    { Job q = j; q.ops[1].thread_fit = 0.1; const PipelineResult r = run_pipeline(q, 0, nullptr, "t.nc"); R11C(r.verdict == "UNCHECKED"); R11N(r.guard.threads.at(0).diameter, 3.1, 0.02); }
    std::remove(svg.c_str());
}

// ---- two-sided parts

// A solid between two height functions on a 1 mm grid of cells; cells where `in` is false are open right through.
static Mesh r11_solid(int nx, int ny, const std::function<double(double, double)>& top, const std::function<double(double, double)>& bot,
                      const std::function<bool(int, int)>& in) {
    Mesh m;
    auto quad = [&](V3 a, V3 b, V3 c, V3 d) {
        const int k = (int)m.v.size();
        m.v.push_back(a); m.v.push_back(b); m.v.push_back(c); m.v.push_back(d);
        m.f.push_back({k, k + 1, k + 2});
        m.f.push_back({k, k + 2, k + 3});
    };
    auto T = [&](int i, int j) { return V3{(double)i, (double)j, top(i, j)}; };
    auto B = [&](int i, int j) { return V3{(double)i, (double)j, bot(i, j)}; };
    auto I = [&](int i, int j) { return i >= 0 && j >= 0 && i < nx && j < ny && in(i, j); };
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            if (!I(i, j)) continue;
            quad(T(i, j), T(i + 1, j), T(i + 1, j + 1), T(i, j + 1));
            quad(B(i, j), B(i, j + 1), B(i + 1, j + 1), B(i + 1, j));
            if (!I(i, j - 1)) quad(B(i, j), B(i + 1, j), T(i + 1, j), T(i, j));
            if (!I(i, j + 1)) quad(B(i + 1, j + 1), B(i, j + 1), T(i, j + 1), T(i + 1, j + 1));
            if (!I(i - 1, j)) quad(B(i, j + 1), B(i, j), T(i, j), T(i, j + 1));
            if (!I(i + 1, j)) quad(B(i + 1, j), B(i + 1, j + 1), T(i + 1, j + 1), T(i + 1, j));
        }
    m.compute_bounds();
    return m;
}
// different in every direction, so a part turned the wrong way cannot pass: sloping top, sloping underside, an opening off the middle
static double r11_top(double x, double y) { return 7 + 0.05 * x - 0.04 * y; }
static double r11_bot(double x, double y) { return 1.2 - 0.03 * x + 0.02 * y; }
static Mesh r11_plate(bool opening) {
    return r11_solid(30, 20, r11_top, r11_bot, [=](int i, int j) { return !(opening && i >= 5 && i < 13 && j >= 6 && j < 14); });
}

static Job r11_two_job(const std::string& stl, double L, double W, double H) {
    Job job = r11_job(stl, L, W);
    job.kind = "cnc3d";
    job.H = H;
    std::vector<Operation> ops;
    Operation cut;
    for (auto& o : job.ops)
        if (o.type == OpType::Cutout) cut = o;
    for (int s = 0; s < 2; ++s)
        for (auto o : job.ops) {
            if (o.type == OpType::Cutout) continue;
            o.face = s;
            o.name += s ? " back" : " front";
            ops.push_back(o);
        }
    cut.face = 1;
    cut.tabs = 0; cut.tab_width = 0; cut.tab_height = 0;
    ops.push_back(cut);
    job.ops = ops;
    return job;
}

static void test_jobs_twosided() {
    const std::string stl = std::string(Z1_TEMP_DIR) + "/r11_plate.stl";
    r6_write_stl(r11_plate(false), stl);
    // ---- the turned transform is the turned part, whatever the model's own transform
    for (int turn = 0; turn < 2; ++turn) {
        Job job = r11_two_job(stl, 70, 66, 14);
        job.two.turn = turn;
        double r[9];
        mat3_axis(0, 25, r);
        for (int k = 0; k < 9; ++k) job.transform.orient[k] = r[k];
        job.transform.rotate = 33;
        job.transform.mirror = true;
        job.transform.scale = 0.8;
        job.transform.scale_z = 0.6;
        job.transform.ox = 2; job.transform.oy = -1.5;
        const Job a = side_job(job, 0), b = side_job(job, 1);
        const Scene sa = build_scene(a.model, a.L, a.W, a.H, a.placement, false, a.transform), sb = build_scene(b.model, b.L, b.W, b.H, b.placement, false, b.transform);
        const Mesh want = turned_mesh(sa.model, turn, 70, 66, 14);
        R11C(want.v.size() == sb.model.v.size());
        double worst = 0;
        for (size_t k = 0; k < want.v.size() && k < sb.model.v.size(); ++k)
            worst = std::max(worst, std::max(std::fabs(want.v[k].x - sb.model.v[k].x), std::max(std::fabs(want.v[k].y - sb.model.v[k].y), std::fabs(want.v[k].z - sb.model.v[k].z))));
        R11C(worst < 1e-5);
    }
    // ---- the finished part has the model's thickness everywhere, for both ways of turning
    for (int turn = 0; turn < 2; ++turn) {
        Job job = r11_two_job(stl, 60, 50, 11);
        job.two.turn = turn;
        const TwoSidedResult T = run_twosided(job, 0, nullptr, "t");
        if (T.verdict != "PASS" && T.verdict != "UNCHECKED") std::printf("two-sided: %s %s\n", T.verdict.c_str(), T.refusal.c_str());
        R11C(T.verdict == "UNCHECKED");  // how the turned board lines up is never known
        R11C(T.side[0]->guard_ran && T.side[1]->guard_ran && T.side[0]->guard.violations.empty() && T.side[1]->guard.violations.empty());
        R11C(T.finished.ran && T.finished.into <= 0.15);
        const StockGrid a = stock_grid(T.side[0]->guard.sim), b = stock_grid(T.side[1]->guard.sim);
        const double mz = T.plan.mz, x0 = 15, y0 = 15, up = T.plan.skim[0], hi = r11_top(30, 0);  // the model's highest point lies `up` below the face
        for (double x : {5.0, 15.0, 25.0})
            for (double y : {5.0, 10.0, 15.0}) {
                const double za = a.at(x0 + x, y0 + y), zb = turn == 0 ? b.at(x0 + x, 50 - (y0 + y)) : b.at(60 - (x0 + x), y0 + y);
                R11N(za, -(up + hi - r11_top(x, y)), 0.13);                       // the first face
                R11N(za + zb + 11, r11_top(x, y) - r11_bot(x, y), 0.2);           // and the thickness
            }
        R11N(T.plan.skim[0] + T.plan.skim[1] + mz, 11, 1e-6);
        // ---- held: tabs in the web, cut free between them, nothing under the web's lower face but air
        const HoldReport& h = T.side[1]->guard.hold;
        R11C(h.ran && h.held && h.frame_ok && h.tabs >= 2);
        R11C(h.min_height > T.plan.web - 0.1 && h.min_height < T.plan.web + 0.4);  // roughing leaves 0.3 mm on the trench floor
        int open = 0, joined = 0;
        for (double x = x0 - 1.6; x <= x0 + 31.6; x += 0.2) {  // along the front of the part, in the middle of the cut
            const double za = a.at(x, y0 - 1.6), zb = turn == 0 ? b.at(x, 50 - (y0 - 1.6)) : b.at(60 - x, y0 - 1.6);
            (za + zb + 11 > 0.05 ? joined : open)++;
        }
        R11C(open > joined);
        // the wrong way round is noticed
        Job wrong = job;
        wrong.two.turn = 1 - turn;
        const Scene sc = build_scene(T.jobs[0]->model, 60, 50, 11, T.jobs[0]->placement, false, T.jobs[0]->transform);
        R11C(finished_part(job, sc.model, a, b).into <= 0.15);
        R11C(finished_part(wrong, sc.model, a, b).into > 0.15);
        R11C(T.part.f.size() > 1000 && T.sheet.find(turn ? "left to right" : "front to back") != std::string::npos);
        // the hold check sees the air the first side left: with the board untouched below, nothing would be cut free
        const Mesh back = turned_mesh(sc.model, turn, 60, 50, 11);
        const MeshIndex mi(back, 1.0);
        R11C(check_hold(b, back, mi, 60, 50, 11, T.jobs[1]->sp.under.get()).tabs == h.tabs);
        R11C(check_hold(b, back, mi, 60, 50, 11).tabs != h.tabs);
        StockGrid deep = *T.jobs[1]->sp.under;  // a first side carved through the web: the part falls out
        for (int j = 0; j < deep.ny; ++j)
            for (int i = 0; i < deep.nx; ++i) {
                const double x = (i + 0.5) * deep.res, y = (j + 0.5) * deep.res;
                if (x > 10 && x < 50 && y > 10 && y < 40 && !(x > 15 && x < 45 && y > 15 && y < 35)) deep.z[(size_t)j * deep.nx + i] = 0;
            }
        R11C(!check_hold(b, back, mi, 60, 50, 11, &deep).held);
    }
    // ---- an opening keeps a skin of the web's thickness: nothing is cut below it
    {
        const std::string st2 = std::string(Z1_TEMP_DIR) + "/r11_plate_open.stl";
        r6_write_stl(r11_plate(true), st2);
        const TwoSidedResult T = run_twosided(r11_two_job(st2, 60, 50, 11), 0, nullptr, "t");
        R11C(T.verdict == "UNCHECKED");
        const StockGrid a = stock_grid(T.side[0]->guard.sim), b = stock_grid(T.side[1]->guard.sim);
        const double skin = a.at(15 + 9, 15 + 10) + b.at(15 + 9, 50 - 25) + 11;
        R11C(skin > T.plan.web - 0.05 && skin < T.plan.web + 0.7);  // roughing leaves 0.3 mm on each side of it
        R11C(T.plan.openings == 1 && T.sheet.find("1 opening through it") != std::string::npos);
    }
    // ---- what is refused, in words
    auto why = [&](Job j) { const TwoSidedResult T = run_twosided(j, 0, nullptr, "t"); return T.verdict == "REFUSED" ? T.refusal : "not refused: " + T.verdict; };
    auto has = [](const std::string& s, const char* w) { if (s.find(w) == std::string::npos) std::printf("got: %s\n", s.c_str()); return s.find(w) != std::string::npos; };
    const Job ok = r11_two_job(stl, 60, 50, 11);
    { Job j = ok; j.H = 6; R11C(has(why(j), "thicker stock")); }
    { Job j = ok; j.L = 46; R11C(has(why(j), "of stock beside the part")); }
    { Job j = ok; j.ops.back().face = 0; R11C(has(why(j), "second side")); }
    { Job j = ok; for (auto& o : j.ops) if (o.type != OpType::Cutout) o.face = 0; R11C(has(why(j), "no toolpath")); }
    { Job j = ok; j.two.top = 6; R11C(has(why(j), "sticks out")); }
    { Job j = ok; j.two.web = 0.5; R11C(has(why(j), "too thin")); }
    { Job j = ok; j.ops[1].tool_id = "f1"; R11C(has(why(j), "cutting length")); }
    { Job j = ok; j.ops[0].type = OpType::Pocket; R11C(has(why(j), "drawing")); }
    R11C(run_pipeline(ok, 0, nullptr, "t.nc").verdict == "REFUSED");
    // ---- a changed first side is a changed second side (nothing old is reused), an unchanged job is reused whole
    {
        PipelineCache c[2];
        Job j = ok;
        const TwoSidedResult A = run_twosided(j, 0, nullptr, "t", c), B = run_twosided(j, 0, nullptr, "t", c);
        R11C(c[0].guard_reused && c[1].guard_reused && A.side[1]->gcode == B.side[1]->gcode && A.verdict == B.verdict);
        j.ops[0].stock_to_leave += 0.1;
        run_twosided(j, 0, nullptr, "t", c);
        R11C(!c[1].guard_reused);
    }
}

static void test_jobs_twosided_dowels() {
    {  // a circle shrunk by more than its radius is gone (the pocket's inner rings in a hole little wider than the bit)
        Path2 r;
        for (int i = 0; i <= 96; ++i) r.push_back(P2(5 + 2.05 * std::cos(2 * M_PI * (i % 96) / 96), 27 + 2.05 * std::sin(2 * M_PI * (i % 96) / 96)));
        const MPoly c = region_from_rings({r}), in = offset(c, -1.5875);
        R11N(bg::area(in), M_PI * 0.4625 * 0.4625, 0.02);
        for (double d : {0.4, 0.47, 0.6, 0.8, 1.27, 3.0}) R11C(bg::area(offset(in, -d)) < 0.02);
        R11C(offset(in, -1.27).empty() && offset(c, -2.1).empty());
    }
    const std::string stl = std::string(Z1_TEMP_DIR) + "/r11_plate_d.stl";
    r6_write_stl(r11_plate(false), stl);
    for (int turn = 0; turn < 2; ++turn) {
        Job job = r11_two_job(stl, 74, 50, 9);
        job.two.turn = turn;
        job.two.pins = true;
        job.two.pin_depth = 3;
        const TwoSidedResult T = run_twosided(job, 0, nullptr, "t");
        if (T.verdict != "UNCHECKED") std::printf("dowels: %s %s\n", T.verdict.c_str(), T.refusal.c_str());
        R11C(T.verdict == "UNCHECKED" && T.pins && T.pins->guard_ran && T.pins->guard.violations.empty());
        const StockGrid g = stock_grid(T.pins->guard.sim);
        for (int k = 0; k < 2; ++k) {
            const double x = T.plan.pin_x[k], y = T.plan.pin_y[k];
            R11N(g.at(x, y), -12, 0.02);  // through the stock and 3 mm into the board under it
            int n = 0;
            for (double q = -4; q <= 4; q += 0.1) n += g.at(x + q, y) < -11.9;
            R11N(n * 0.1, 4.1, 0.25);     // as wide as the dowel and a little
            // turned over, the hole lies on a hole again
            const V3 p = turn_point({x, y, 0}, turn, 74, 50, 9);
            R11C(std::min(std::hypot(p.x - T.plan.pin_x[0], p.y - T.plan.pin_y[0]), std::hypot(p.x - T.plan.pin_x[1], p.y - T.plan.pin_y[1])) < 1e-9);
            // turned the other way it does not
            const V3 w = turn_point({x, y, 0}, 1 - turn, 74, 50, 9);
            R11C(std::min(std::hypot(w.x - T.plan.pin_x[0], w.y - T.plan.pin_y[0]), std::hypot(w.x - T.plan.pin_x[1], w.y - T.plan.pin_y[1])) > 1.5);
        }
        // the carving stays off the holes
        const StockGrid a = stock_grid(T.side[0]->guard.sim), b = stock_grid(T.side[1]->guard.sim);
        for (int k = 0; k < 2; ++k)
            for (double q : {-3.0, 3.0}) R11C(a.at(T.plan.pin_x[k] + q, T.plan.pin_y[k]) > -0.001 && b.at(T.plan.pin_x[k] + q, T.plan.pin_y[k]) > -0.001);
        R11C(T.sheet.find("dowels through the holes") != std::string::npos);
    }
    auto why = [&](Job j) { return run_twosided(j, 0, nullptr, "t").refusal; };
    Job job = r11_two_job(stl, 74, 50, 9);
    job.two.pins = true;
    R11C(why(job).find("Use a longer flat bit") != std::string::npos);  // 9 + 5 mm deep, the bit cuts 12
    job.two.pin_depth = 3;
    job.two.pin_d = 3;
    R11C(why(job).find("Use thicker dowels") != std::string::npos);
    job.two.pin_d = 4;
    job.L = 60;
    R11C(why(job).find("dowels") != std::string::npos);
}
