// checks: work origin, machine routines, lay flat / grounding, collision kinds.
// Included by test_main.cpp (same CHECK macros).
#include "z1cam/origin.hpp"
#include "z1cam/routines.hpp"
#include "z1cam/scene.hpp"

static std::string rc_header(double L, double W, double H, const char* origin, const char* tools) {
    char b[600];
    std::snprintf(b, sizeof b,
                  ";@MKR|BEGIN\n;@MKR|SCHEMA|v=1.0.0\n;@MKR|MACHINE|id=Z1|name=Makera Z1\n;@MKR|STOCK|id=cuboid|length=%g|width=%g|height=%g\n"
                  ";@MKR|ORIGIN|id=0|type_name=%s|x=0|y=0|z=0\n;@MKR|CAM|id=z1cam|v=0\n;@MKR|UNIT|value=mm\n;@MKR|MAXFEEDRATE|value=1200\n%s"
                  ";@MKR|TIME|seconds=1\n;@MKR|END\n\nG90 G21\n",
                  L, W, H, origin, tools);
    return b;
}

static void test_origin() {
    V3 p = origin_in_stock({OriginCorner::FrontRight, false}, 40, 30, 10);
    CHECK(p.x == 40 && p.y == 0 && p.z == 0, "origin: front-right top");
    p = origin_in_stock({OriginCorner::Centre, true}, 40, 30, 10);
    CHECK(p.x == 20 && p.y == 15 && p.z == -10, "origin: centre, Z0 at the bed");
    p = origin_in_stock({OriginCorner::BackLeft, false}, 40, 30, 10);
    CHECK(p.x == 0 && p.y == 30, "origin: back-left");
    for (int c = 0; c < 5; ++c)
        for (int zb = 0; zb < 2; ++zb) {
            WorkOrigin o{(OriginCorner)c, zb == 1}, back;
            CHECK(origin_from_type_name(origin_type_name(o), back) && back == o, "origin: type name round trip");
        }
    CHECK(origin_type_name({OriginCorner::FrontLeft, false}) == "topFrontLeft" && origin_record_id({OriginCorner::FrontLeft, false}) == 0,
          "origin: default is Makera's topFrontLeft id 0");
    CHECK(corner_probe_subcode(OriginCorner::FrontLeft) == 4 && corner_probe_subcode(OriginCorner::BackLeft) == 1 &&
              corner_probe_subcode(OriginCorner::BackRight) == 2 && corner_probe_subcode(OriginCorner::FrontRight) == 3,
          "origin: corner probe subcodes (M480.1 back-left .. .4 front-left)");
    CHECK(origin_sentence({OriginCorner::FrontLeft, false}) == "Probe the FRONT-LEFT corner of the stock; Z0 = top of the stock.",
          "origin: sentence");
    // the reader shifts a file written for another origin back into the stock frame
    const std::string tools = ";@MKR|TOOL|number=1|id=a|name=flat|type=flat|handlediameter=3.175|flutelength=12|diameter=3.175\n";
    GCodeFile g = parse_gcode(rc_header(40, 30, 10, "topFrontRight", tools.c_str()) + "T1 M6\nG0 X-5 Y5\nS10000 M3\nG0 Z3\nG1 Z-1 F300\n");
    CHECK(!g.moves.empty() && std::fabs(g.moves.back().b.x - 35) < 1e-9 && std::fabs(g.moves.back().b.y - 5) < 1e-9 &&
              std::fabs(g.moves.back().b.z + 1) < 1e-9,
          "origin: front-right file read back into the stock frame");
    g = parse_gcode(rc_header(40, 30, 10, "bottomCenter", tools.c_str()) + "T1 M6\nG0 X0 Y0\nS10000 M3\nG0 Z13\nG1 Z9 F300\n");
    CHECK(std::fabs(g.moves.back().b.x - 20) < 1e-9 && std::fabs(g.moves.back().b.y - 15) < 1e-9 && std::fabs(g.moves.back().b.z + 1) < 1e-9,
          "origin: centre / bed file read back into the stock frame");
    auto L = lint_z1(g);
    bool origin_warn = false, origin_err = false;
    for (auto& i : L) { origin_warn |= i.rule == "header.origin" && i.sev == Sev::Warning; origin_err |= i.rule == "header.origin" && i.sev == Sev::Error; }
    CHECK(origin_warn && !origin_err, "origin: non-default origin is a lint warning, not an error");
}

static void test_routines() {
    RoutineSettings rs;
    rs.level = true; rs.z_point_mode = 1; rs.sensor_step = false;  // the older default settings
    RoutineInput in;
    in.L = 100; in.W = 80; in.H = 10;
    in.ex0 = 5; in.ey0 = 5; in.ex1 = 95; in.ey1 = 75;
    in.first_tool = 1;
    RoutinePlan p = plan_routines(rs, in);
    std::vector<std::string> kinds;
    for (auto& s : p.steps) kinds.push_back(s.kind);
    // leveling before the Z probe
    CHECK((kinds == std::vector<std::string>{"probe_change", "xy_probe", "leveling", "z_probe", "trace"}), "routines: all five on, in order");
    auto has = [&](const std::string& line) {
        for (auto& s : p.steps)
            for (auto& l : s.gcode)
                if (l == line) return true;
        return false;
    };
    CHECK(has("T0 M6") && has("G0 X10 Y10") && has("M480.4 X20 Y20 Z2 D2"), "routines: front-left corner probe lines");
    {
        bool wait_first = false;
        for (auto& s : p.steps)
            for (size_t i = 1; i < s.gcode.size(); ++i)
                if (s.gcode[i].rfind("M480", 0) == 0) wait_first = s.gcode[i - 1] == "M400";
        CHECK(wait_first, "routines: M400 (moves finished) right before the corner probe, which starts from the real-time position");
    }
    CHECK(has("M495 X5Y5O5F5"), "routines: Z probe at the first leveling point (10,10) relative to the path corner (5,5)");
    CHECK(has("M495 X10Y10A80B60I5J5H5"), "routines: leveling grid 5x5 inside a 5 mm margin");
    CHECK(has("T1 M6") && has("G0 X5 Y75") && has("G0 X95 Y5"), "routines: G0 boundary trace with T1");
    CHECK(p.grid.size() == 25 && std::fabs(p.grid[4].x - 90) < 1e-9 && std::fabs(p.grid[5].x - 90) < 1e-9, "routines: grid back and forth");
    for (auto& l : routine_lines(p)) CHECK(l.size() <= 63 || l[0] == ';', "routines: lines fit the firmware's 64-byte reader");
    // another origin: front-right, coordinates relative to it
    in.origin = {OriginCorner::FrontRight, false};
    p = plan_routines(rs, in);
    CHECK(has("M480.3 X20 Y20 Z2 D2") && has("G0 X-10 Y10") && has("M495 X-95Y5O5F5"), "routines: front-right origin lines");
    // centre origin uses the boss probe, distances from half the stock size
    in.origin = {OriginCorner::Centre, false};
    p = plan_routines(rs, in);
    CHECK(has("M480.10 X70 Y60 Z2 D2") && has("G0 X0 Y0"), "routines: centre origin boss probe");
    // Z0 at the bed: the Z probe goes onto the bed beside the stock
    in.origin = {OriginCorner::FrontLeft, true};
    p = plan_routines(rs, in);
    CHECK(p.have_z && p.z_point.z == -10 && p.z_point.y < 0, "routines: bed origin probes the bed");
    // reach: stock at the bed edge -> the corner probe leaves the work area. the reach (not the plate) is the limit; it
    // covers 2.45 mm past the plate's left edge but stops 2.83 mm short of its front edge, so the front edge is the one tested (was X 0)
    in.origin = {OriginCorner::FrontLeft, false};
    in.have_bed = true;
    in.stock_x = 30; in.stock_y = 0;
    p = plan_routines(rs, in);
    bool reach = false;
    for (auto& w : p.warnings) reach |= w.find("out of reach") != std::string::npos;
    CHECK(reach, "routines: corner probe out of reach is warned");
    // nothing on
    RoutineSettings off;
    off.xy_probe = off.z_probe = off.level = off.trace = off.sensor_step = false;
    CHECK(plan_routines(off, in).steps.empty(), "routines: all off writes nothing");
}

static void test_routine_reader() {
    RoutineSettings rs;
    rs.level = true; rs.z_point_mode = 1; rs.sensor_step = false;  // the older default settings
    RoutineInput in;
    in.L = 100; in.W = 80; in.H = 10;
    in.ex0 = 5; in.ey0 = 5; in.ex1 = 95; in.ey1 = 75;
    RoutinePlan p = plan_routines(rs, in);
    std::string body;
    for (auto& l : routine_lines(p)) body += l + "\n";
    const std::string tools = ";@MKR|TOOL|number=1|id=a|name=flat|type=flat|handlediameter=3.175|flutelength=12|diameter=3.175\n";
    const std::string cut = ";@MKR|TOOLPATH_START|toolpath_number=1\n\n; T1-flat\n\nT1 M6\nG0 X10 Y10\nS10000 M3\nG0 Z15\nG0 Z3\nG1 Z-1 F300\nG1 X20 F1000\nG0 Z15\nM05\nG28\nM02\n";
    ParseEnv env;
    env.expand = true;
    env.stock_x = 20; env.stock_y = 20;
    GCodeFile g = parse_gcode(rc_header(100, 80, 10, "topFrontLeft", tools.c_str()) + body + cut, "r.nc", &env);
    std::vector<std::string> kinds;
    for (auto& r : g.routines) kinds.push_back(r.kind);
    CHECK((kinds == std::vector<std::string>{"probe_change", "xy_probe", "leveling", "z_probe", "trace"}), "reader: routine events from our blocks");
    size_t fw = 0;
    for (auto& m : g.moves) fw += m.fw;
    CHECK(fw > 80, "reader: firmware motion modelled (probe touches, grid, tool trips)");
    CHECK(g.routine_errors.empty(), "reader: routines consistent with the file's origin");
    bool touched = false;
    for (auto& m : g.moves)
        if (m.fw && m.tool == 0 && std::fabs(m.b.x - (-1)) < 1e-9 && std::fabs(m.b.z + 2) < 1e-9) touched = true;
    CHECK(touched, "reader: corner probe touches the left face at X = -tip radius, 2 mm below the top");
    // the probe code for the wrong corner: every move would be offset -> reported
    std::string wrong = body;
    wrong.replace(wrong.find("M480.4"), 6, "M480.2");
    g = parse_gcode(rc_header(100, 80, 10, "topFrontLeft", tools.c_str()) + wrong + cut, "r.nc", &env);
    bool mism = false;
    for (auto& e : g.routine_errors) mism |= e.text.find("BACK-RIGHT") != std::string::npos;
    CHECK(mism, "reader: corner probe at another corner than the file's origin is reported");
    // routine parameters are never moves or feeds
    g = parse_gcode(rc_header(100, 80, 10, "topFrontLeft", tools.c_str()) + "T1 M6\nG0 X1 Y1\nM495 X5Y5O5F5\nG1 X2 F300\n");
    size_t moves_to_5 = 0;
    for (auto& m : g.moves) moves_to_5 += std::fabs(m.b.x - 5) < 1e-9;
    CHECK(moves_to_5 == 0 && g.moves.back().feed == 300, "reader: M495 letters are parameters, not motion or feed");
    // full guard on the routine file: the probe goes through a clamp put in its path
    GuardOptions o;
    o.gcode = "r.nc";
    o.gcode_text = rc_header(100, 80, 10, "topFrontLeft", tools.c_str()) + body + cut;
    o.use_machine = true;
    o.stock_x = 20; o.stock_y = 20;
    KeepOut sensor;
    sensor.id = "tool_sensor"; sensor.name = "sensor"; sensor.x0 = 165; sensor.x1 = 200; sensor.y0 = 165; sensor.y1 = 200;
    o.machine.keepouts.push_back(sensor);
    GuardReport r = run_guard(o);
    int bad = 0;
    for (auto& v : r.violations) bad += v.kind != "spindle_off";
    CHECK(bad == 0, "guard: routines + cut on a well-placed stock: no problems");
    CHECK(r.ops.size() == 2 && r.ops[0].toolpath == 0 && r.ops[0].fw_s > 60, "guard: per-op report has the routines (probing takes minutes)");
    KeepOut clamp;
    clamp.name = "left clamp"; clamp.x0 = 5; clamp.x1 = 15; clamp.y0 = 25; clamp.y1 = 40; clamp.z_top = 20;
    o.clamps.push_back(clamp);
    r = run_guard(o);
    bool clamp_fw = false;
    for (auto& v : r.violations) clamp_fw |= v.kind == "clamp" && v.fw;
    CHECK(clamp_fw, "guard: probe moving into a clamp is a 'clamp' problem on a routine move");
    o.clamps.clear();
    o.stock_x = 0;
    r = run_guard(o);
    bool out_bed = false;
    for (auto& v : r.violations) out_bed |= v.kind == "outside_bed";
    CHECK(out_bed, "guard: corner probe beyond the work area is 'outside_bed'");
}

static void test_reach_kind() {
    // a 30 deg V-bit with a 5 mm flute plunged 8 mm into fresh stock: shank in material deeper than the flute = reach
    const std::string tools =
        ";@MKR|TOOL|number=1|id=v|name=vbit|type=Engraving|handlediameter=3.175|flutelength=5|diameter=3.175|tipdiameter=0.2|halfAngle=15\n";
    GuardOptions o;
    o.gcode = "v.nc";
    o.gcode_text = rc_header(40, 40, 10, "topFrontLeft", tools.c_str()) +
                   ";@MKR|TOOLPATH_START|toolpath_number=1\nT1 M6\nG0 X20 Y20\nS12000 M3\nG0 Z3\nG1 Z-8 F100\nG1 X25 F500\nG0 Z15\nM05\nG28\nM02\n";
    GuardReport r = run_guard(o);
    bool reach = false;
    for (auto& v : r.violations) reach |= v.kind == "reach" && v.toolpath == 1 && v.tool == 1;
    CHECK(reach, "guard: V-bit beyond its cutting length is a 'reach' problem with op and tool");
    CHECK(!r.sim.hitkind.empty() && std::count(r.sim.hitkind.begin(), r.sim.hitkind.end(), (unsigned char)HK_Shank) > 0,
          "sim: shank contact cells marked for the red colour");
}

static Mesh rc_box(double a, double b, double c) {
    Mesh m;
    m.v = {{0, 0, 0}, {a, 0, 0}, {a, b, 0}, {0, b, 0}, {0, 0, c}, {a, 0, c}, {a, b, c}, {0, b, c}};
    m.f = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    m.compute_bounds();
    return m;
}

static void test_lay_flat() {
    Mesh box = rc_box(30, 20, 5);
    ModelTransform t;
    double R1[9], R2[9];
    mat3_axis(0, 37, R1);
    mat3_axis(1, -23, R2);
    mat3_mul(R2, R1, t.orient);
    Mesh tilted = box;
    apply_model_transform(tilted, t);
    CHECK(tilted.bmax.z - tilted.bmin.z > 10, "lay flat: the test box is tilted");
    auto faces = flat_faces(tilted);
    CHECK(!faces.empty() && std::fabs(faces[0].area - 600) < 1e-6, "lay flat: the largest flat face is the 30 x 20 face");
    double D[9];
    mat3_to_down(faces[0].n, D);
    ModelTransform t2 = t;
    mat3_mul(D, t.orient, t2.orient);
    Mesh flat_box = box;
    apply_model_transform(flat_box, t2);
    CHECK_NEAR(flat_box.bmax.z - flat_box.bmin.z, 5, 1e-9, "lay flat: one click brings the box back to 5 mm tall");
    // 90 degree turns are exact
    ModelTransform t3;
    mat3_axis(0, 90, t3.orient);
    Mesh up = box;
    apply_model_transform(up, t3);
    CHECK_NEAR(up.bmax.z - up.bmin.z, 20, 1e-12, "turn 90 about X: height becomes the old Y size");
    // units
    ModelTransform tu;
    tu.unit = 25.4;
    Mesh in_box = rc_box(1, 1, 0.5);
    apply_model_transform(in_box, tu);
    CHECK_NEAR(in_box.bmax.x - in_box.bmin.x, 25.4, 1e-9, "units: inch file converted to mm");
    // grounding: drop to stock puts the lowest point on the stock floor, also after a turn
    Scene s = build_scene("", 50, 50, 25, "floor", true, t3, &box);
    CHECK_NEAR(s.model.bmin.z, -25, 1e-9, "drop to stock: lowest point on the floor");
    CHECK_NEAR(s.model.bmax.z, -5, 1e-9, "drop to stock: turned box 20 mm tall stands on the floor");
    Scene s2 = build_scene("", 50, 50, 25, "top", true, t3, &box);
    CHECK_NEAR(s2.model.bmax.z, 0, 1e-9, "top flush: model top at the stock top");
}

static void test_origin_post_all() {
    // every origin: the header names it, the coordinates are written relative to it, and the reader brings them back
    Job job;
    job.L = 40; job.W = 30; job.H = 10;
    job.routines.xy_probe = job.routines.z_probe = job.routines.level = job.routines.trace = job.routines.sensor_step = false;
    OpPath P;
    P.op.name = "t";
    P.op.tool_number = 1;
    P.op.rpm = 10000;
    P.tool = flat(1.5875, 12);
    P.start_x = 5; P.start_y = 6;
    P.pts = {{5, 6, -1, 1, 300}, {25, 6, -1, 1, 800}, {25, 20, -2, 1, 800}};
    const char* names[10] = {"topFrontLeft", "topFrontRight", "topBackLeft", "topBackRight", "topCenter",
                             "bottomFrontLeft", "bottomFrontRight", "bottomBackLeft", "bottomBackRight", "bottomCenter"};
    int k = 0;
    for (int zb = 0; zb < 2; ++zb)
        for (int c = 0; c < 5; ++c, ++k) {
            job.origin = {(OriginCorner)c, zb == 1};
            const std::string g = post_z1(job, {P}, nullptr);
            const V3 sh = origin_in_stock(job.origin, 40, 30, 10);
            CHECK(g.find(std::string("type_name=") + names[k]) != std::string::npos, "origin post: ORIGIN record names the origin");
            char want[64];
            std::snprintf(want, sizeof want, "G1 Y%s Z%s", fmt2(20 - sh.y).c_str(), fmt2(-2 - sh.z).c_str());
            CHECK(g.find(want) != std::string::npos, "origin post: coordinates relative to the origin");
            GCodeFile back = parse_gcode(g);
            const Move& m = back.moves.back();
            bool found = false;
            for (auto& mv : back.moves) found |= std::fabs(mv.b.x - 25) < 1e-9 && std::fabs(mv.b.y - 20) < 1e-9 && std::fabs(mv.b.z + 2) < 1e-9;
            (void)m;
            CHECK(found, "origin post: the reader brings the coordinates back to the stock frame");
            int lint_errors = 0;
            for (auto& li : lint_z1(back))
                if (li.sev == Sev::Error) { ++lint_errors; if (k == 0) std::printf("  lint: %s %s\n", li.rule.c_str(), li.msg.c_str()); }
            CHECK(lint_errors == 0, "origin post: lint clean for every origin");
        }
}


static void test_grounding_scale() {
    Mesh box = rc_box(30, 20, 5);
    ModelTransform t;
    t.scale = 0.5;
    t.scale_z = 2;
    Scene s = build_scene("", 50, 50, 25, "floor", true, t, &box);
    CHECK_NEAR(s.model.bmin.z, -25, 1e-9, "drop to stock: still on the floor after scaling");
    CHECK_NEAR(s.model.bmax.z - s.model.bmin.z, 10, 1e-9, "drop to stock: scaled height");
    t.rotate = 33;
    s = build_scene("", 50, 50, 25, "top", true, t, &box);
    CHECK_NEAR(s.model.bmax.z, 0, 1e-9, "top flush: still flush after rotate and scale");
}
