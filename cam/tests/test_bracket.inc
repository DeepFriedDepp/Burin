// engine checks: L-bracket model and snapping, job start order and the safe Z-probe point,
// working area = every toolpath + tool radius, the G10 L2 bracket origin and the reader's check of it.
// Included from test_main.cpp.

static Machine r4_machine() {
    Machine m;
    m.bed_x = 200; m.bed_y = 200;
    m.clearance = 2;
    m.bracket.defined = true;  // defaults: arms 100 x 15 from (0, 0), height 10, anchor 1 at machine (-192.4, -194.3)
    m.sensor_x = m.bracket.ix() + 181;
    m.sensor_y = m.bracket.iy() + 181;
    return m;
}

static void test_bracket_bracket() {
    Machine m = r4_machine();
    auto ko = bracket_keepouts(m.bracket);
    CHECK(ko.size() == 2 && ko[0].x1 == 100 && ko[0].y1 == 15 && ko[1].x1 == 15 && ko[1].y1 == 100 && ko[0].z_top == 6,
          "bracket: two arms 100 x 15 mm, 6 mm tall (guess)");
    CHECK(ko[0].bracket && std::fabs(keepout_clearance(m, ko[0]) - 0.2) < 1e-12 && keepout_clearance(m, KeepOut{}) == 2,
          "bracket: its own small clearance, other keep-outs the machine's");
    CHECK(m.bracket.ix() == 15 && m.bracket.iy() == 15 && m.sensor_x == 196, "bracket: anchor 1 = inside corner (15, 15); sensor at anchor + 181");
    double x = 0, y = 0;
    CHECK(stock_snap_position(m, StockSnap::Bracket, 80, 60, 50, 50, x, y) && x == 15 && y == 15, "snap: against the bracket = inside corner");
    CHECK(stock_snap_of(m, true, 80, 60, x, y) == StockSnap::Bracket && stock_snap_of(m, false, 80, 60, x, y) == StockSnap::Free,
          "snap: recognised only with the bracket on");
    stock_snap_position(m, StockSnap::BracketX, 80, 60, 50, 70, x, y);
    CHECK(x == 50 && y == 15 && stock_snap_of(m, true, 80, 60, x, y) == StockSnap::BracketX, "snap: X arm only keeps X");
    stock_snap_position(m, StockSnap::BracketY, 80, 60, 50, 70, x, y);
    CHECK(x == 15 && y == 70 && stock_snap_of(m, true, 80, 60, x, y) == StockSnap::BracketY, "snap: Y arm only keeps Y");
    stock_snap_position(m, StockSnap::Centre, 80, 60, 0, 0, x, y);
    CHECK(x == 60 && y == 70, "snap: centre of the bed");
    // dragging: within 2.5 mm of the bracket face it snaps there, else to the 5 mm grid; never onto the bracket
    x = 16.9; y = 41.2;
    snap_stock_drag(m, true, 80, 60, x, y);
    CHECK(x == 15 && y == 40, "drag: snaps to the bracket face in X and the 5 mm grid in Y");
    x = 5; y = 5;
    snap_stock_drag(m, true, 80, 60, x, y, 5, 0.1);
    CHECK(check_stock_on_bed(m, 80, 60, x, y, true).empty(), "drag: pushed off the bracket");
    CHECK(!check_stock_on_bed(m, 80, 60, 10, 30, true).empty() && check_stock_on_bed(m, 80, 60, 10, 30, false).empty(),
          "bed: overlapping the bracket is a problem only with the bracket on");
    CHECK(check_stock_on_bed(m, 80, 60, 15, 15, true).empty(), "bed: touching the bracket is fine");
}

static RoutineInput r4_input(const Machine& m, double sx, double sy) {
    RoutineInput in;
    in.L = 80; in.W = 60; in.H = 12;
    in.ex0 = -1.5875; in.ey0 = -1.5875; in.ex1 = 81.5875; in.ey1 = 61.5875;
    in.first_tool = 1;
    in.first_tool_name = "flat";
    in.have_bed = true;
    in.stock_x = sx; in.stock_y = sy;
    in.machine = m;
    in.bracket_on = true;
    in.extent_has_radius = true;
    return in;
}

static void test_bracket_job_start() {
    const Machine m = r4_machine();
    RoutineSettings rs;  // defaults
    rs.xy_probe = false;  // #7 with the bracket
    RoutineInput in = r4_input(m, 15, 15);
    RoutinePlan p = plan_routines(rs, in);
    std::vector<std::string> kinds;
    for (auto& s : p.steps) kinds.push_back(s.kind);
    CHECK((kinds == std::vector<std::string>{"origin_set", "probe_change", "z_probe", "sensor", "trace"}),
          "job start: bracket origin, probe, Z probe at the centre, sensor, trace (defaults)");
    auto has = [&](const std::string& line) {
        for (auto& s : p.steps)
            for (auto& l : s.gcode)
                if (l == line) return true;
        return false;
    };
    // anchor 1 from this machine's config.txt (was the firmware default -192.4 / -194.3)
    CHECK(has("G10 L2 P0 X-189.55 Y-193.83"), "job start: front-left origin at the bracket corner = anchor 1 itself");
    CHECK(p.have_z && p.z_point.x == 40 && p.z_point.y == 30 && !p.z_moved, "job start: Z probe at the stock centre");
    CHECK(has("M495 X-1.59Y-1.59O41.59F31.59"), "job start: M495 Z probe relative to the working area's corner");
    int t1 = 0;
    for (auto& s : p.steps)
        for (auto& l : s.gcode) t1 += l == "T1 M6";
    CHECK(t1 == 1 && p.have_sensor, "job start: one change to T1 (the sensor step); the trace does not repeat it");
    for (auto& l : routine_lines(p)) CHECK(l.size() <= 63 || l[0] == ';', "job start: lines fit the firmware's 64-byte reader");
    // centre origin: G10 offset = half the stock from the corner
    in.origin = {OriginCorner::Centre, false};
    p = plan_routines(rs, in);
    CHECK(p.have_origin_set && std::fabs(p.g10_x - (-189.55 + 40)) < 1e-9 && std::fabs(p.g10_y - (-193.83 + 30)) < 1e-9,
          "job start: centre origin = anchor 1 + half the stock");
    in.origin = {};
    // the bracket origin switch off: no G10, the sheet says to set it by hand
    RoutineSettings man = rs;
    man.bracket_origin = false;
    p = plan_routines(man, in);
    CHECK(!p.have_origin_set && p.bracket_origin_manual, "job start: bracket origin by hand when the switch is off");
    // not against the bracket: no G10
    in = r4_input(m, 40, 40);
    p = plan_routines(rs, in);
    CHECK(!p.have_origin_set && !p.bracket_origin_manual && p.steps.front().kind == "probe_change", "job start: no bracket origin away from it");
    // a clamp over the centre: moved to the nearest safe point, with a note
    in = r4_input(m, 15, 15);
    KeepOut c;
    c.id = "c1"; c.name = "top clamp";
    c.x0 = 15 + 30; c.x1 = 15 + 50; c.y0 = 15 + 20; c.y1 = 15 + 40; c.z_top = 20;
    in.clamps = {c};
    p = plan_routines(rs, in);
    const double d = footprint_dist(c, p.z_point.x + 15, p.z_point.y + 15);
    CHECK(p.z_moved && !p.z_note.empty() && d >= 1 + 2 + 1 - 1e-9 && d < 5, "job start: Z probe moved off the clamp to the nearest safe point");
    // a low clamp (below the stock top) does not move it
    in.clamps[0].z_top = 5;
    p = plan_routines(rs, in);
    CHECK(!p.z_moved && p.z_point.x == 40, "job start: a clamp lower than the stock top is not over it");
    // XY probe and leveling on: before the Z probe
    RoutineSettings all = rs;
    all.xy_probe = all.level = true;
    in = r4_input(m, 40, 40);
    p = plan_routines(all, in);
    kinds.clear();
    for (auto& s : p.steps) kinds.push_back(s.kind);
    CHECK((kinds == std::vector<std::string>{"probe_change", "xy_probe", "leveling", "z_probe", "sensor", "trace"}),
          "job start: XY probe and leveling go before the centre Z probe");
    // laser trace: before the bit's change
    RoutineSettings las = rs;
    las.trace_mode = 1;
    in = r4_input(m, 15, 15);
    p = plan_routines(las, in);
    kinds.clear();
    for (auto& s : p.steps) kinds.push_back(s.kind);
    CHECK((kinds == std::vector<std::string>{"origin_set", "probe_change", "z_probe", "trace", "sensor"}), "job start: laser trace while the probe is in");
}

static void test_bracket_working_area() {
    const Machine m = r4_machine();
    RoutineSettings rs;
    RoutineInput in = r4_input(m, 15, 15);
    RoutinePlan p = plan_routines(rs, in);
    // the area is checked against the machine's reach (soft limits from anchor 1), not the plate's edges
    CHECK(p.area_known && p.area_fits && p.area_line.find("in the Z1's reach") != std::string::npos, "area: fits");
    CHECK_NEAR(p.area_bx0, 15 - 1.5875, 1e-9, "area: bed X starts one tool radius before the stock");
    in = r4_input(m, 125, 15);  // 80 mm stock at X 125: the area reaches X 206.6
    p = plan_routines(rs, in);
    // the reach ends at X 203.55 (anchor 1 + 188.55: soft max -1), so 3.04 mm out (was "X above 200 by 6.6")
    CHECK(!p.area_fits && p.area_problems.size() == 1 && p.area_line.find("the right 3.04 mm out of reach") != std::string::npos,
          "area: leaving the travel is reported with the amount");
    // through the post: the trace = union of all toolpaths + each op's tool radius
    Job job;
    job.L = 80; job.W = 60; job.H = 12;
    job.machine = m;
    job.machine_file = "m.json";
    job.bracket_on = true;
    job.stock_x = 15; job.stock_y = 15;
    job.routines.embed = true;  // routines are off by default now; this test is about routines in the file
    job.routines.xy_probe = false;
    OpPath a, b;
    a.op.name = "a"; a.op.tool_number = 1; a.op.rpm = 10000;
    a.tool = flat(1.5875, 12);
    a.start_x = 10; a.start_y = 10;
    a.pts = {{10, 10, -1, 1, 300}, {70, 10, -1, 1, 800}};
    b.op.name = "b"; b.op.tool_number = 2; b.op.rpm = 10000;
    b.tool = ball(0.5, 6);
    b.start_x = 5; b.start_y = 50;
    b.pts = {{5, 50, -1, 1, 300}, {78, 55, -1, 1, 800}};
    PostStats st;
    RoutinePlan plan;
    const std::string gc = post_z1(job, {a, b}, &st, &plan);
    CHECK_NEAR(st.ex0, 5 - 0.5, 1e-9, "area: X min = op b's path - its 0.5 mm radius");
    CHECK_NEAR(st.ex1, 78 + 0.5, 1e-9, "area: X max = op b's path + 0.5");
    CHECK_NEAR(st.ey0, 10 - 1.5875, 1e-9, "area: Y min = op a's path - its 1.5875 radius");
    CHECK_NEAR(st.ey1, 55 + 0.5, 1e-9, "area: Y max = op b's path + 0.5");
    CHECK(gc.find("G10 L2 P0 X-189.55 Y-193.83\n") != std::string::npos, "post: the bracket origin line is in the file");
    // the reader: G10 is no motion; a G10 that disagrees with the stock's place is a routine error
    ParseEnv env;
    env.expand = true;
    env.stock_x = 15; env.stock_y = 15;
    env.anchor_known = true;
    env.anchor_mx = -189.55; env.anchor_my = -193.83; env.anchor_bx = 15; env.anchor_by = 15;  // config.txt
    GCodeFile g = parse_gcode(gc, "a.nc", &env);
    bool g10_move = false;
    for (auto& mv : g.moves) g10_move |= mv.line > 0 && mv.line < 30 && !mv.fw && std::fabs(mv.b.x + 189.55) < 1e-6;
    CHECK(!g10_move && g.routine_errors.empty(), "reader: G10 L2 is not a move and agrees with the stock at the bracket");
    CHECK(!g.routines.empty() && g.routines[0].kind == "origin_set", "reader: G10 block is an origin_set event");
    bool sensor = false;
    for (auto& r : g.routines) sensor |= r.kind == "sensor";
    CHECK(sensor, "reader: the tool-sensor step is its own event");
    env.stock_x = 25;  // the stock is not where the G10 says
    g = parse_gcode(gc, "a.nc", &env);
    bool off = false;
    for (auto& e : g.routine_errors) off |= e.text.find("G10 L2 puts X0 Y0") != std::string::npos;
    CHECK(off, "reader: a G10 origin that does not match the stock is refused");
    // routines JSON round trip
    RoutineSettings r1;
    r1.z_point_mode = 2; r1.z_x = 12.5; r1.z_y = 7; r1.sensor_step = false; r1.bracket_origin = false; r1.level = true;
    RoutineSettings r2;
    routines_from_json(parse_json(routines_to_json(r1)), r2);
    CHECK(r2.z_point_mode == 2 && r2.z_x == 12.5 && r2.z_y == 7 && !r2.sensor_step && !r2.bracket_origin && r2.level,
          "routines: JSON round trip");
}

static void test_bracket_recommend_math() {
    // a flat relief 2 mm below the top with a 1 mm wide, 2 mm deep slot along Y in the middle
    Heightfield hf;
    hf.g = 0.1; hf.nx = 200; hf.ny = 100; hf.x0 = 0.05; hf.y0 = 0.05;
    hf.z.assign((size_t)hf.nx * hf.ny, -2.f);
    hf.on_model.assign(hf.z.size(), 1);
    for (int j = 0; j < hf.ny; ++j)
        for (int i = 95; i < 105; ++i) hf.z[(size_t)j * hf.nx + i] = -4.f;
    const double area_slot = 10.0 / 200;  // fraction of cells in the slot
    Tool small = ball(0.4, 10), big = ball(1.5, 10);
    Residual rs = relief_residual(hf, small, 0.05), rb = relief_residual(hf, big, 0.05);
    CHECK(rs.frac_over < area_slot && rs.max <= 0.41, "residual: a 0.8 mm ball reaches the bottom of a 1 mm slot (only its own fillets stay)");
    CHECK(rb.frac_over >= area_slot * 0.9 && rb.max > 1.5, "residual: a 3 mm ball leaves the slot's bottom");
    const double vr = smallest_valley_radius(hf, 0.05, 0.01);
    CHECK(vr >= 0.25 && vr <= 0.5, "valley: the largest ball that fits the 1 mm slot is 0.5 .. 1 mm");
    // scallop -> stepover for a 2 mm ball at 0.01 mm: 2 * sqrt(2 * 1 * 0.01 - 0.0001)
    CHECK_NEAR(scallop_stepover(ball(1, 10), 0.01), 2 * std::sqrt(0.02 - 0.0001), 1e-12, "scallop: ball stepover");
    CHECK(fmt_duration(7800) == "2 h 10 m" && fmt_duration(840) == "14 m", "duration text");
    CHECK(quality_from_key("fine") == Quality::Fine && std::string(quality_key(Quality::Draft)) == "draft", "quality keys");
}
