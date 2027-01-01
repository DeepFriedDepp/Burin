// engine checks: placement certainty and the reach warning (by eye: a warning, not a refusal), the per-pass sentence,
// Fit it in, the front-edge rule and snap, both Auto Z candidates, the origin lines, the `$#` reader, the rescue filter and the
// reach lint, the clearance Z. Included from test_main.cpp (after test_reach.inc: it reuses reach_machine / big_relief_like).

static GuardReport r9_guard(double sx, double sy, bool soft, PlaceCert cert, bool corner = false) {
    GuardOptions o;
    o.autoz_corner = corner;
    o.gcode = "relief.nc";
    o.gcode_text = big_relief_like();
    {  // one named pass
        const size_t at = o.gcode_text.find("T1 M6\n");
        o.gcode_text.insert(at, ";@MKR|TOOLPATH_START|toolpath_number=1\n");
        const size_t m5 = o.gcode_text.rfind("M5\n");  // the end sequence the lint wants
        o.gcode_text.replace(m5, 3, "M05\nG28\nM02\n");
    }
    o.use_machine = true;
    o.machine = reach_machine();
    o.stock_x = sx; o.stock_y = sy;
    o.against_bracket = cert == PlaceCert::Bracket;
    o.cert = cert;
    o.reach_tol = cert == PlaceCert::Eye ? o.machine.reach.plate_tol : 0.0;
    o.reach_soft = soft;
    o.op_names[1] = "Relief finishing 1";
    return run_guard(o);
}

static void test_rescue_reach_warning() {
    // flush with the plate's front-left corner, placed by eye: the front of the job is 0.43 mm inside the reach, 1 mm is kept
    GuardReport a = r9_guard(0, 0, true, PlaceCert::Eye);
    bool reach_err = false;
    for (auto& v : a.violations) reach_err |= v.kind == "outside_bed" || v.kind == "app_scan" || v.kind == "app_probe";
    CHECK(!reach_err && a.verdict != "FAIL", "by eye: out of reach is not a refusal");
    if (a.verdict == "FAIL") {
        for (auto& v : a.violations) std::fprintf(stderr, "  violation %s: %s\n", v.kind.c_str(), v.detail.c_str());
        for (auto& l : a.lint) if (l.sev == Sev::Error) std::fprintf(stderr, "  lint %d %s: %s\n", l.line, l.rule.c_str(), l.msg.c_str());
    }
    CHECK(!a.reach_soft.empty() && a.reach.is_warning() && !a.reach.is_error(), "by eye: the reach problems are listed as a warning");
    CHECK(a.reach.headline.find("Relief finishing 1") != std::string::npos && a.reach.headline.find("front") != std::string::npos,
          "by eye: one sentence names the pass and the side");
    CHECK_NEAR(a.reach.need[1], 0.57, 1e-6, "by eye: the job must move 0.57 mm back (1 mm tolerance - 0.43 mm spare)");
    // the same placement, exact (origin from the machine at that position): the soft limit is 0.43 mm away, no tolerance: passes
    GuardReport e = r9_guard(0, 0, false, PlaceCert::Machine);
    CHECK(!e.reach.short_any(), "exact: 0.43 mm inside the reach is in reach");
    // exact and really out of reach: an error
    GuardReport f = r9_guard(0, -1, false, PlaceCert::Machine);
    bool err = false;
    for (auto& v : f.violations) err |= v.kind == "outside_bed";
    CHECK(err && f.verdict == "FAIL" && f.reach.is_error(), "exact and out of reach: refused");
    CHECK(f.reach.headline.find("out of the machine's reach") != std::string::npos, "exact: the sentence says out of reach");
    // app 1.0.5 uses the path-box centre ("Recommended", also its default): only that candidate by default
    CHECK(a.app.autoz.size() == 1 && std::fabs(a.app.autoz[0].p.x - 77.52) < 1e-6 && std::fabs(a.app.autoz[0].p.y - 97.535) < 1e-6,
          "Auto Z (app 1.0.5): only the path-box centre (77.52, 97.535) is checked");
    CHECK(a.app.autoz_choice == "Recommended", "Auto Z: Recommended is the one to use when it works");
    // the 1.0.0 candidate (path corner + 5 / 5) is still available as an option
    GuardReport c = r9_guard(0, 0, true, PlaceCert::Eye, true);
    CHECK(c.app.autoz.size() == 2 && std::fabs(c.app.autoz[1].p.x - 8.42) < 1e-6 && std::fabs(c.app.autoz[1].p.y - 8.26) < 1e-6,
          "Auto Z option: the path corner + 5 / 5 (8.42, 8.26) checked too when asked for");
}

static void test_rescue_fit() {
    GuardReport a = r9_guard(0, 0, true, PlaceCert::Eye);
    const Machine m = reach_machine();
    FitInput in;
    in.v = a.reach;
    in.L = 155; in.W = 195;
    in.model_x0 = 2.52; in.model_y0 = 2.51; in.model_x1 = 152.48; in.model_y1 = 192.49;  // a real model footprint
    in.model_movable = true;
    in.bit_r = 1.5875;
    in.machine = &m;
    FitPlan p = plan_fit(in);
    CHECK(p.possible && p.how == 1 && std::fabs(p.dx) < 1e-9 && p.dy >= 0.57 && p.dy <= 0.92 + 1e-9,
          "fit: the carving moves back inside the board (0.57 .. 0.92 mm: the back keeps the bit's radius)");
    CHECK(p.sentence.find("Carving moved 0.7 mm back") != std::string::npos, "fit: says what moved");
    CHECK(p.alt_possible && p.alt_how == 2, "fit: the other way (the board moves) is offered too");
    // the job's hand-cut check keeps 2 mm at the back (a board up to 2 mm short): the carving may not eat into it, so the board moves
    // (to the front-edge rule) and moving the carving is the other way, with its cost said
    FitInput hc = in;
    hc.hc[3] = 2;
    FitPlan h = plan_fit(hc);
    CHECK(h.possible && h.how == 2 && std::fabs(h.dy - 4.0) < 1e-9, "fit: hand-cut tolerance kept -> the board moves back to 4 mm");
    CHECK(h.alt_possible && h.alt_how == 1 && std::fabs(h.alt_dy - 0.7) < 1e-9 && h.alt_sentence.find("1.81 mm short") != std::string::npos,
          "fit: the carving move is the other way, saying the back margin drops to 1.81 mm");
    // no room on the board: the board moves on the plate, to the front-edge rule
    in.model_y1 = 194.0;
    FitPlan q = plan_fit(in);
    CHECK(q.possible && q.how == 2 && std::fabs(q.dy - 4.0) < 1e-9, "fit: no room on the board -> the board moves back to 4 mm");
    CHECK(q.sentence.find("X 0, Y 4") != std::string::npos, "fit: says where the board goes");
    // exact placements are never moved by Burin
    in.stock_movable = false;
    CHECK(!plan_fit(in).possible, "fit: an exact placement cannot be moved");
    // short at the front and the back: no fit
    FitInput w = in;
    w.stock_movable = true;
    w.v.need[1] = 0.5; w.v.need[3] = 0.5;
    CHECK(!plan_fit(w).possible && plan_fit(w).why_not.find("deeper than the machine's reach") != std::string::npos,
          "fit: short on both sides of an axis is not possible, and says why");
    Job j;
    j.L = 155; j.W = 195;
    FitPlan ap = p;
    CHECK(apply_fit(j, ap) && std::fabs(j.transform.oy - p.dy) < 1e-12 && j.stock_y == 0, "fit: applying moves the model, not the board");
}

static void test_rescue_front_rule() {
    const Machine m = reach_machine();
    CHECK(front_rule(m) == 4.0, "front-edge rule: 2.83 unreachable + 1 mm tolerance -> 4 mm");
    CHECK(front_rule_line(m) == "Keep the board at least 4 mm back from the plate's front edge.", "front-edge rule: the sentence");
    double x = 60, y = 1.2;
    bool snapped = false;
    snap_stock_drag(m, false, 80, 60, x, y, 5, 2.5, front_rule(m), &snapped);
    CHECK(y == 4 && snapped, "snap: dragged against the plate's front edge -> 4 mm back, with a note");
    x = 60; y = 41.2;
    snap_stock_drag(m, false, 80, 60, x, y, 5, 2.5, front_rule(m), &snapped);
    CHECK(y == 40 && !snapped, "snap: elsewhere unchanged");
    x = 16.9; y = 16.2;
    snap_stock_drag(m, true, 80, 60, x, y, 5, 2.5, front_rule(m), &snapped);
    CHECK(x == 15 && y == 15 && !snapped, "snap: the bracket corner is unaffected");
}

static void test_rescue_origin() {
    const std::string dh = "[G54:-208.7631,-212.3094,-62.5000]\n[G55:0.0000,0.0000,0.0000]\n[G28:0.0000,0.0000,0.0000]\n[G92:0.0000,0.0000,0.0000]\n"
                           "[TLO:0.0000]\n[PRB:0.0000,0.0000,0.0000:0]\nok\n";
    MachineOrigin o = parse_dollar_hash(dh);
    CHECK(o.ok && o.g54[0] == -208.7631 && o.g54[1] == -212.3094 && o.have_g92 && o.g92_zero() && o.warnings.empty(), "$#: G54 and a zero G92");
    MachineOrigin g = parse_dollar_hash("[G54:-208.7631,-212.3094,-62.5]\n[G92:1.319,0.516,0]\n");
    bool loud = false;
    for (auto& w : g.warnings) loud |= w.find("G92 IS NOT ZERO") != std::string::npos;
    CHECK(g.ok && loud && std::fabs(g.wx() + 207.4441) < 1e-9, "$#: a non-zero G92 is warned loudly and added to the origin");
    CHECK(!parse_dollar_hash("ok\n").ok, "$#: no G54 row -> not read");
    const ReachRect wr = work_reach_from_origin(reach_machine(), o.wx(), o.wy());
    CHECK_NEAR(wr.y0, 6.3094, 1e-9, "$#: with G54 Y -212.3094 the reach starts at file Y 6.31");
    // the setup sheet's origin lines: G54 = anchor 1 + the Set Origin offset, "(x, y) from Anchor1"
    Job j;
    j.L = 155; j.W = 195; j.H = 18;
    j.machine_file = "x";
    j.machine = reach_machine();
    j.stock_x = 0; j.stock_y = 0;
    double gx, gy, ax, ay;
    job_g54(j, gx, gy, ax, ay);
    CHECK(std::fabs(gx + 204.55) < 1e-9 && std::fabs(gy + 208.83) < 1e-9 && std::fabs(ax + 15) < 1e-9 && std::fabs(ay + 15) < 1e-9,
          "origin: a board at the plate corner is G54 -204.55 / -208.83 = (-15, -15) from Anchor1");
    const auto ol = origin_lines(j);
    CHECK(ol.size() == 2 && ol[0].find("(-15.000, -15.000) from Anchor1") != std::string::npos && ol[1].find("just Next") != std::string::npos,
          "origin: the sheet's lines (G54, from Anchor1, the Set Origin sheet warning)");
    j.machine_origin = o;
    j.use_machine_origin = true;
    CHECK(j.place_cert() == PlaceCert::Machine, "origin from the machine: exact placement");
    job_g54(j, gx, gy, ax, ay);
    CHECK(gx == -208.7631 && std::fabs(ax + 19.2131) < 1e-9, "origin from the machine: G54 as pasted, -19.213 from Anchor1");
    double sx, sy;
    job_stock_position(j, sx, sy);
    CHECK(std::fabs(sx + 4.2131) < 1e-9 && std::fabs(sy + 3.4794) < 1e-9, "origin from the machine: the stock where G54 puts it");
    ProbeSpot ps;
    bool off = false;
    for (auto& l : zref_lines(ps, false)) off |= l.find("Auto Z OFF, margin scan OFF") != std::string::npos;
    CHECK(off, "partial files: the Z-reference block says Auto Z OFF, margin scan OFF");
    const Machine mf = load_machine(std::string(Z1_SOURCE_DIR) + "/../data/machine_z1.json");
    CHECK(mf.clear_z == -3.0, "machine file: clearance position Z -3 (config.txt)");
}

static void test_rescue_rescue() {
    // rows along X at Y 3, 5, 7, 9 (a zigzag at Z -0.5, linked by G1), reach from file Y 6.3 (margin 0.5 -> 6.8)
    const char* tool =
        ";@MKR|TOOL|number=1|id=f3|name=flat 3.175|type=Flat End|handlediameter=3.175|sticklength=0|shoulderlength=10|flutelength=10|"
        "diameter=3.175|tipdiameter=3.175|cornerradius=0|angle=0|halfAngle=0\n";
    std::string g = rc_header(60, 40, 10, "topFrontLeft", tool);
    g += "T1 M6\nG0 X5 Y3\nS10000 M3\nG0 Z15\nG0 Z3\nG1 X5 Y3 Z-0.5 F300\nG1 X50 F800\nG1 Y5\nG1 X5\nG1 Y7\nG1 X50\nG1 Y9\nG1 X5\nG0 Z0.2\n"
         "G0 X5 Y20\nG1 Z-0.5 F300\nG1 X50 F800\nG0 Z15\nM5\n";
    ReachRect r;
    r.x0 = -100; r.x1 = 200; r.y0 = 6.3; r.y1 = 200;
    RescueOptions o;
    RescueResult R = rescue_filter(g, r, o);
    CHECK(R.ok && R.dropped > 0 && R.reapproaches == 1, "rescue: the front rows dropped, one re-approach");
    CHECK(R.side[1] && !R.side[0] && !R.side[2] && !R.side[3], "rescue: removed along the front only");
    CHECK(R.dy0 >= 3 - 1e-9 && R.dropped_lines.size() == (size_t)R.dropped, "rescue: removed moves listed");
    CHECK(R.text.find("; RESCUE: re-approach") != std::string::npos, "rescue: the re-approach is marked");
    CHECK(R.text.find("G0 Z15\nG0 X5 Y7\nG0 Z0.5\nG1 Z-0.5 F300\nG1 X50 Y7 Z-0.5 F800") != std::string::npos,
          "rescue: lift to clearance, rapid over, down to Z 0.5, feed down at the plunge rate, the next move restates its feed");
    CHECK(lint_reach(R.text, r).empty(), "rescue: every move of the result is in reach (lint)");
    CHECK(!lint_reach(g, r).empty(), "lint: the original file has moves out of reach");
    CHECK(R.low_rapids == 1 && R.text.find("G0 Z0.2\nG0 Z0.5\nG0 X5 Y20\nG1 Z0.2 F300\nG1 X5 Y20 Z-0.5 F300") != std::string::npos,
          "rescue: a low rapid near the strip goes over at Z 0.5 and feeds down; a straight lift stays");
    // the shank: a deep cut next to the strip with a short flute is refused
    std::string d = rc_header(60, 40, 10, "topFrontLeft",
                              ";@MKR|TOOL|number=1|id=f3|name=flat 3.175|type=Flat End|handlediameter=6|sticklength=0|shoulderlength=3|"
                              "flutelength=3|diameter=3.175|tipdiameter=3.175|cornerradius=0|angle=0|halfAngle=0\n");
    d += "T1 M6\nG0 X5 Y3\nS10000 M3\nG0 Z3\nG1 Z-1 F300\nG1 X50 F800\nG1 Y7\nG1 Z-5\nG1 X5\nG0 Z15\nM5\n";
    RescueResult D = rescue_filter(d, r, o);
    CHECK(!D.ok && D.refusal.find("shank") != std::string::npos, "rescue: refused when the shank would meet the uncut strip");
    // the block a rescue file carries
    MachineOrigin mo = parse_dollar_hash("[G54:-208.7631,-212.3094,0]\n[G92:0,0,0]\n");
    const std::string w = with_rescue_block(g, rescue_block(mo, R));
    CHECK(w.find(";@MKR|END\n\n; RESCUE FILE") != std::string::npos && w.find("Auto Z OFF, margin scan OFF") != std::string::npos,
          "rescue: the header block after ;@MKR|END (Auto Z OFF, margin scan OFF, keep the origin)");
}
