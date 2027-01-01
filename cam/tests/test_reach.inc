// engine checks: the reach model (soft limits relative to anchor 1), the guard's reach and Makera-app checks on the
// a large relief's placement (flush with the plate corner: refused; against the bracket: passes), Calibrate reach, the Z feed
// cap and the time model, air commands in the file, the Speed Mode roughing hold, LF line ends by default.
// Included from test_main.cpp.

static Machine reach_machine() {
    Machine m;  // the defaults are this machine's config.txt values (anchor 1, soft limits, rates)
    m.bed_x = 200; m.bed_y = 200;
    m.clearance = 2;
    m.bracket.defined = true;
    m.bracket.height = 4.94;
    m.sensor_x = m.bracket.ix() + 181;
    m.sensor_y = m.bracket.iy() + 181;
    return m;
}

// A file with a large relief job's extent: moves X 3.42..151.62, Y 3.26..191.81 on 155 x 195 x 18 stock, origin at the
// stock's top front-left corner (the real file's path box; a 0.5 mm deep loop with a 3.175 flat)
static std::string big_relief_like() {
    const char* tool =
        ";@MKR|TOOL|number=1|id=f3|name=flat 3.175|type=Flat End|handlediameter=3.175|sticklength=0|shoulderlength=25|flutelength=25|"
        "diameter=3.175|tipdiameter=3.175|cornerradius=0|angle=0|halfAngle=0\n";
    std::string g = rc_header(155, 195, 18, "topFrontLeft", tool);
    g += "T1 M6\nG0 X3.42 Y3.26\nS10000 M3\nG0 Z3\nG1 Z-0.5 F300\nG1 X151.62 F800\nG1 Y191.81\nG1 X3.42\nG1 Y3.26\nG0 Z15\nM5\n";
    return g;
}

static GuardReport reach_guard(double sx, double sy, bool against, bool stock_error = false) {
    GuardOptions o;
    o.gcode = "relief.nc";
    o.gcode_text = big_relief_like();
    o.use_machine = true;
    o.machine = reach_machine();
    o.stock_x = sx; o.stock_y = sy;
    o.against_bracket = against;
    o.reach_tol = reach_tol(o.machine, against);
    o.stock_outline_error = stock_error;
    return run_guard(o);
}

static void test_reach_reach() {
    const Machine m = reach_machine();
    const ReachRect r = machine_reach(m);
    CHECK_NEAR(r.x0, -2.45, 1e-9, "reach: X from -2.45 on the plate (anchor 1 X -189.55, soft min -207, anchor at plate 15)");
    CHECK_NEAR(r.y0, 2.83, 1e-9, "reach: Y from +2.83: the front 2.83 mm of the plate is out of reach");
    CHECK_NEAR(r.x1, 203.55, 1e-9, "reach: X up to 203.55 (soft max -1, firmware source)");
    CHECK_NEAR(r.y1, 207.83, 1e-9, "reach: Y up to 207.83");
    CHECK(reach_tol(m, true) == 0 && reach_tol(m, false) == 1.0, "reach: no tolerance against the bracket, 1 mm by the plate's edges");
    double ox = 0, oy = 0;
    anchor1_offset(m, 15, 15, ox, oy);
    CHECK(ox == 0 && oy == 0, "reach: an origin at the bracket corner is Anchor1 + 0 / 0");
    anchor1_offset(m, 0, 0, ox, oy);
    CHECK(ox == -15 && oy == -15, "reach: the plate corner is Anchor1 - 15 / - 15");
    // the machine file carries the same numbers
    const Machine f = load_machine(std::string(Z1_SOURCE_DIR) + "/../data/machine_z1.json");
    const ReachRect rf = machine_reach(f);
    CHECK(std::fabs(rf.x0 + 2.45) < 1e-9 && std::fabs(rf.y0 - 2.83) < 1e-9 && std::fabs(rf.y1 - 207.83) < 1e-9 && f.reach.z_rate == 600 &&
              f.reach.cfg_anchor_mx == -189.55,
          "reach: data/machine_z1.json has the config's anchor 1, soft limits and Z rate");
    // a board may overhang the plate now (a 195 mm board against the bracket reaches Y 210), but not off it
    CHECK(check_stock_on_bed(m, 155, 195, 15, 15, true).empty() && stock_overhang(m, 155, 195, 15, 15).size() == 1,
          "stock: 155 x 195 against the bracket is fine, with an overhang note at the back");
    CHECK(!check_stock_on_bed(m, 100, 100, 160, 20, false).empty(), "stock: its middle off the plate is refused");
}

static void test_reach_big_relief() {
    // (a) flush with the plate's front-left corner
    GuardReport a = reach_guard(0, 0, false);
    bool moves = false, scan = false, probe = false;
    for (auto& v : a.violations) {
        moves |= v.kind == "outside_bed";
        scan |= v.kind == "app_scan";
        probe |= v.kind == "app_probe";
    }
    CHECK(a.verdict == "FAIL" && moves && scan && !probe, "Big relief flush with the plate corner: refused (moves and the scan box)");
    CHECK_NEAR(a.app.front, 0.43, 1e-6, "Big relief flush: the moves are only 0.43 mm inside the reach at the front");
    CHECK(!a.app.stock_ok && std::fabs(a.app.s_front + 2.83) < 1e-6, "Big relief flush: the stock's front edge is 2.83 mm out of reach");
    CHECK(a.app.probe_ok && std::fabs(a.app.probe.x - 77.52) < 1e-6 && std::fabs(a.app.probe.y - 97.535) < 1e-6,
          "Big relief flush: Auto Z Recommended = the path box centre (77.52, 97.535), as Makera's app showed; usable");
    bool named = false;
    for (auto& v : a.violations) named |= v.kind == "app_scan" && v.detail.find("the front only 0.43 mm inside the reach") != std::string::npos;
    CHECK(named, "Big relief flush: the refusal says which side and by how much");
    // (b) against the L-bracket: passes, with the spare reach on each side
    GuardReport b = reach_guard(15, 15, true);
    bool bad = false;
    for (auto& v : b.violations) bad |= v.kind == "outside_bed" || v.kind == "app_scan" || v.kind == "app_probe";
    CHECK(!bad && b.app.scan_ok && b.app.probe_ok, "Big relief against the bracket: moves, scan box and Auto Z point in reach");
    CHECK_NEAR(b.app.left, 20.87, 1e-6, "Big relief against the bracket: 20.87 mm spare on the left");
    CHECK_NEAR(b.app.front, 15.43, 1e-6, "Big relief against the bracket: 15.43 mm spare at the front");
    CHECK_NEAR(b.app.right, 36.93, 1e-6, "Big relief against the bracket: 36.93 mm spare on the right");
    CHECK_NEAR(b.app.back, 1.02, 1e-6, "Big relief against the bracket: 1.02 mm spare at the back (soft max -1)");
    CHECK(!b.app.stock_ok && !b.app.warnings.empty() && std::fabs(b.app.s_back + 2.17) < 1e-6,
          "Big relief against the bracket: the board's back edge (Y 210) is 2.17 mm out of reach: a warning");
    GuardReport c = reach_guard(15, 15, true, true);
    bool stock_err = false;
    for (auto& v : c.violations) stock_err |= v.kind == "app_scan";
    CHECK(stock_err && c.verdict == "FAIL", "switch: the stock outline out of reach as an error");
}

static void test_reach_calibration() {
    Machine m = reach_machine();
    ReachCalibration c;
    c.use_jog = true;
    c.jog_mx = -190.0; c.jog_my = -194.5;
    c.date = "2026-11-25";
    std::string err;
    CHECK(apply_reach_calibration(m, c, err), "calibrate: the machine X/Y at anchor 1");
    CHECK_NEAR(machine_reach(m).x0, -2.0, 1e-9, "calibrate: the reach follows the measured anchor (X from -2.0)");
    CHECK(m.reach.calibrated.find("2026-11-25") != std::string::npos && reach_source_label(m).find("measured") != std::string::npos,
          "calibrate: the source says measured, with the date");
    CHECK(m.reach.plate_tol == 1.0, "calibrate: jogging does not tie the plate to anchor 1 (tolerance kept)");
    double ox = 0, oy = 0;
    anchor1_offset(m, 15, 15, ox, oy);
    CHECK_NEAR(ox, -0.45, 1e-9, "calibrate: a measured anchor 0.45 mm left of the config's: Set Origin Anchor1 X -0.45");
    Machine bad = reach_machine();
    c.jog_mx = -175;
    CHECK(!apply_reach_calibration(bad, c, err) && !err.empty() && bad.bracket.anchor_mx == -189.55, "calibrate: 10 mm off the config is refused");
    // a test piece: board at the plate corner, origin at machine X -200 / Y -205, carving edge at file X 10 / Y 8, measured 14 / 11.17
    Machine tp = reach_machine();
    ReachCalibration p;
    p.use_piece = true;
    p.origin_mx = -200; p.origin_my = -205;
    p.carve_x = 10; p.carve_y = 8;
    p.dist_left = 14; p.dist_front = 11.17;
    p.board_x = 0; p.board_y = 0;
    CHECK(apply_reach_calibration(tp, p, err), "calibrate: a test piece");
    CHECK_NEAR(tp.bracket.anchor_mx, -189.0, 1e-9, "calibrate: test piece gives anchor 1 X -189.0");
    CHECK_NEAR(tp.bracket.anchor_my, -193.17, 1e-9, "calibrate: test piece gives anchor 1 Y -193.17");
    CHECK(tp.reach.plate_tol <= 0.3 + 1e-12, "calibrate: a test piece ties the plate to anchor 1 (tolerance 0.3)");
    const ReachCalibration back = reach_calibration_from_json(parse_json(reach_calibration_to_json(p)));
    CHECK(back.use_piece && back.dist_front == 11.17 && back.origin_my == -205, "calibrate: JSON round trip");
}

static void test_reach_post() {
    Job job;
    job.L = 50; job.W = 40; job.H = 10;
    OpPath a;
    a.op.name = "rough"; a.op.tool_number = 1; a.op.rpm = 10000; a.op.plunge_feed = 1000; a.op.feed = 1000;
    a.tool = flat(1.5875, 12);
    a.start_x = 10; a.start_y = 10;
    a.pts = {{10, 10, -5, 1, 1000}, {30, 10, -5, 1, 1000}};  // a 5 mm plunge at F1000 from start Z 3, then a cut at F1000
    PostStats st;
    std::string gc = post_z1(job, {a}, &st);
    CHECK(gc.find("G1 Z-5 F600\n") != std::string::npos && st.z_capped == 1, "Z cap: a plunge at F1000 is written at F600 (gamma_max_rate)");
    CHECK(gc.find("G1 X30 F1000\n") != std::string::npos, "Z cap: the next XY move gets its own feed back");
    CHECK_NEAR(st.cut_seconds, 8.0 / 600 * 60 + 20.0 / 1000 * 60, 1e-9, "time: the plunge at 600 mm/min, the cut at its feed");
    CHECK(gc.find('\r') == std::string::npos && gcode_file_text(gc, job.gcode).find('\r') == std::string::npos && !GcodeFormat{}.crlf,
          "line ends: LF by default");
    CHECK(std::fabs(feed_seconds({0, 0, 0}, {0, 0, -6}, 1200) - 0.6) < 1e-9 && std::fabs(feed_seconds({0, 0, 0}, {12, 0, 0}, 600) - 1.2) < 1e-9,
          "time: Z at most 600 mm/min, X at its feed");
    // air: nothing unless the job turns it on
    a.op.air = 2;
    OpPath b = a;
    b.op.name = "finish"; b.op.tool_number = 2; b.op.air = 1;
    gc = post_z1(job, {a, b}, &st);
    CHECK(gc.find("M331") == std::string::npos && gc.find("M811") == std::string::npos && st.air_lines == 0, "air: off unless air_in_file");
    job.air_in_file = true;
    gc = post_z1(job, {a, b}, &st);
    const size_t on = gc.find("M331.1\nS10000 M3\n"), m5 = gc.find("M5\nM332.1\n"), fan = gc.find("S10000 M3\nM811 S100\n"),
                 off = gc.find("M400\nM812\n"), end = gc.find("M05\nG28");
    CHECK(on != std::string::npos && m5 != std::string::npos && on < m5, "air Auto: Auto Blow on before the pass's M3, off after its M5");
    CHECK(fan != std::string::npos && off != std::string::npos && fan < off && off < end, "air On: the fan switch after M3, off once the moves are done");
    CHECK(st.air_lines == 5, "air: five command lines");
    const std::string t = air_test_gcode(false);
    CHECK(t.find("G0 Z20\n") != std::string::npos && t.find("M3") == std::string::npos && t.find("G4 S5") != std::string::npos &&
              t.find("M811 S100") != std::string::npos && t.find("M812") != std::string::npos && t.find("\nG0 X") == std::string::npos &&
              t.find("\nG1") == std::string::npos,
          "air test: spindle off, Z20, fan on 5 s / off twice, no X / Y move");
    // the guard reads the air lines without complaint
    GCodeFile g = parse_gcode(gc);
    auto L = lint_z1(g);
    bool err = false;
    for (auto& i : L) err |= i.sev == Sev::Error;
    CHECK(!err, "air: the lint finds no error in a file with air commands");
}

static void test_reach_speed_hold() {
    Job job;
    job.library = parse_json(R"({"tools": [
        {"id": "f3", "name": "flat 3.175 x 12", "type": "flat", "tip_diameter": 3.175, "cutting_length": 12, "shank_diameter": 3.175},
        {"id": "b3", "name": "ball 3.175 x 22", "type": "ball", "tip_diameter": 3.175, "cutting_length": 22, "shank_diameter": 3.175},
        {"id": "b1", "name": "ball 1 x 4", "type": "ball", "tip_diameter": 1, "cutting_length": 4, "shank_diameter": 3.175}]})");
    Operation r, f, d;
    r.type = OpType::Roughing; r.tool_id = "f3"; r.tool_number = 1; r.name = "rough";
    f.type = OpType::Finishing; f.tool_id = "b3"; f.tool_number = 2; f.name = "finish";
    d.type = OpType::Detail; d.tool_id = "b1"; d.tool_number = 3; d.name = "detail";
    job.ops = {r, f, d};
    const std::string h = speed_rough_hold(job, 0, 12);
    CHECK(h.find("T3 has a 4 mm flute") != std::string::npos, "Speed Mode: roughing kept at Normal: T3 has a 4 mm flute");
    CHECK(speed_rough_hold(job, 0, 3).empty(), "Speed Mode: a 3 mm relief: the 4 mm flute is long enough");
    CHECK(speed_rough_hold(job, 1, 12).empty(), "Speed Mode: only roughing is held");
    job.ops = {r, f};
    CHECK(speed_rough_hold(job, 0, 12).empty(), "Speed Mode: no short-flute bit later: roughing gets Speed Mode");
    job.ops = {r, f, d};
    job.speed_rough_hold = false;
    CHECK(speed_rough_hold(job, 0, 12).empty(), "Speed Mode: the switch turns the hold off");
}
