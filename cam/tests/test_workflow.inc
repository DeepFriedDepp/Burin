// unit checks: Makera-app workflow (no routines, file starts at T1 M6), no repeated tool changes,
// the lint rule for them, the ;@MKR header matching the job, stick-out assumed from LS, collar warnings.
#include "z1cam/pipeline.hpp"

static OpPath r5_op(const char* name, int tnum, const Tool& t, double x0, double y0, double x1, double y1, double z) {
    OpPath P;
    P.op.name = name;
    P.op.tool_number = tnum;
    P.op.rpm = 12000;
    P.op.feed = 800;
    P.op.plunge_feed = 300;
    P.tool = t;
    P.tool.number = tnum;
    P.tool.name = std::string("bit") + std::to_string(tnum);
    P.tool.id = "id" + std::to_string(tnum);
    P.start_x = x0; P.start_y = y0;
    P.pts = {{x0, y0, z, 1, 300}, {x1, y1, z, 1, 800}, {x1, y1, 3, 0, 0}};
    P.zmin = z;
    return P;
}

// lines of the file that are tool changes ("T<n> M6"), in order
static std::vector<std::string> r5_changes(const std::string& gc) {
    std::vector<std::string> out;
    size_t a = 0;
    while (a < gc.size()) {
        size_t b = gc.find('\n', a);
        if (b == std::string::npos) b = gc.size();
        std::string l = gc.substr(a, b - a);
        if (!l.empty() && l[0] == 'T' && l.find(" M6") != std::string::npos) out.push_back(l);
        a = b + 1;
    }
    return out;
}

static void test_workflow_workflow() {
    Job job;
    job.name = "r5";
    job.L = 45; job.W = 40; job.H = 9;
    CHECK(!job.routines.embed, "new jobs: routines are not written into the file (Makera's app does them)");
    const OpPath a = r5_op("rough", 1, flat(1.5875, 12), 5, 5, 40, 5, -2);
    const OpPath b = r5_op("finish", 1, flat(1.5875, 12), 5, 10, 40, 10, -3);  // same bit again
    const OpPath c = r5_op("detail", 2, ball(0.5, 4), 5, 20, 40, 20, -1);
    PostStats st;
    const std::string gc = post_z1(job, {a, b, c}, &st);
    // the body starts at the first bit's change: nothing but G90 G21 / comments / records before T1 M6
    const size_t t1 = gc.find("\nT1 M6\n");
    CHECK(t1 != std::string::npos, "the file has T1 M6");
    const size_t first_motion = gc.find("\nG0 ");
    CHECK(t1 < first_motion, "T1 M6 comes before the first move");
    for (const char* bad : {"T0 M6", "M480", "M495", "G10 "}) CHECK(gc.find(bad) == std::string::npos, "no probe / origin routine in a new job's file");
    auto ch = r5_changes(gc);
    CHECK(ch.size() == 2 && ch[0] == "T1 M6" && ch[1] == "T2 M6", "two ops on T1 then T2: exactly T1 M6, T2 M6 (no repeat for the second T1 op)");
    // lint: our file is clean, a planted repeat is caught
    GCodeFile g = parse_gcode(gc, "r5.nc");
    bool rep = false;
    for (auto& l : lint_z1(g)) rep |= l.rule == "tool.repeat_change";
    CHECK(!rep, "lint: no tool.repeat_change in our file");
    std::string planted = gc;
    planted.replace(planted.find("\nT1 M6\n"), 7, "\nT1 M6\nT1 M6\n");
    GCodeFile gp = parse_gcode(planted, "planted.nc");
    int nrep = 0;
    for (auto& l : lint_z1(gp))
        if (l.rule == "tool.repeat_change" && l.sev == Sev::Error) ++nrep;
    CHECK(nrep == 1, "lint: a planted second T1 M6 is an error (tool.repeat_change)");

    // routines on (the switch under Advanced): the sensor step loads T1, so toolpath 1 has no second T1 M6
    Job jr = job;
    jr.routines.embed = true;
    const std::string gr = post_z1(jr, {a, b, c}, &st);
    auto chr = r5_changes(gr);
    int n_t1 = 0;
    for (size_t i = 0; i + 1 < chr.size(); ++i) CHECK(chr[i] != chr[i + 1], "routines on: no two consecutive changes to the same tool");
    for (auto& l : chr) n_t1 += l == "T1 M6";
    CHECK(n_t1 == 1, "routines on: T1 M6 once (the sensor step), not again for toolpath 1");
    GCodeFile gg = parse_gcode(gr, "r5r.nc");
    bool rep2 = false;
    for (auto& l : lint_z1(gg)) rep2 |= l.rule == "tool.repeat_change";
    CHECK(!rep2, "lint: routines-on file has no repeated tool change");
}

// The ;@MKR header must describe the job for Makera's app (stock, origin, path box via the toolpaths, tools).
static void test_workflow_header() {
    for (int corner = 0; corner < 5; ++corner) {
        Job job;
        job.name = "hdr";
        job.L = 47; job.W = 52; job.H = 11.5;
        job.origin.corner = (OriginCorner)corner;
        job.material_name2 = "Hardwood";
        const OpPath a = r5_op("rough", 1, flat(1.5875, 12), 3, 3, 44, 49, -4);
        const OpPath c = r5_op("detail", 2, ball(0.5, 4), 5, 20, 40, 20, -1);
        PostStats st;
        const std::string gc = post_z1(job, {a, c}, &st);
        GCodeFile g = parse_gcode(gc, "hdr.nc");
        auto* stk = g.first("STOCK");
        CHECK(stk && std::atof(stk->kv.at("length").c_str()) == 47 && std::atof(stk->kv.at("width").c_str()) == 52 &&
                  std::atof(stk->kv.at("height").c_str()) == 11.5,
              "header STOCK = the job's stock");
        const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
        auto* org = g.first("ORIGIN");
        CHECK(org && org->kv.at("type_name") == origin_type_name(job.origin), "header ORIGIN type = the job's origin");
        CHECK(org && std::fabs(std::atof(org->kv.at("x").c_str()) - (sh.x - job.L / 2)) < 0.006 &&
                  std::fabs(std::atof(org->kv.at("y").c_str()) - (sh.y - job.W / 2)) < 0.006 &&
                  std::fabs(std::atof(org->kv.at("z").c_str()) - (sh.z + job.H / 2)) < 0.006,
              "header ORIGIN x/y/z = the origin in Makera's centred stock frame");
        CHECK(g.origin_known && std::fabs(g.origin_shift.x - sh.x) < 1e-6 && std::fabs(g.origin_shift.y - sh.y) < 1e-6,
              "reader: the header's origin puts the moves back in the stock frame");
        CHECK(g.all("TOOL").size() == 2 && g.all("TOOLPATH").size() == 2, "header: one TOOL per bit, one TOOLPATH per op");
        auto* mt = g.first("MATERIAL");
        CHECK(mt && mt->kv.at("name2") == "Hardwood", "header MATERIAL = the stock material");
        // the path box Makera's app traces (margin scan) = the moves' extent: inside the stock for this job
        double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
        for (auto& m : g.moves) {
            if (m.fw || std::isnan(m.b.x)) continue;
            x0 = std::min(x0, m.b.x); x1 = std::max(x1, m.b.x);
            y0 = std::min(y0, m.b.y); y1 = std::max(y1, m.b.y);
        }
        CHECK(x0 >= -1e-6 && y0 >= -1e-6 && x1 <= 47 + 1e-6 && y1 <= 52 + 1e-6, "moves (the app's path box) lie on the stock");
        // the shape of the header is unchanged from the file the first real cut used
        const char* keys[] = {"BEGIN", "SCHEMA", "MACHINE", "MATERIAL", "STOCK", "ORIGIN", "CAM", "UNIT", "MAXFEEDRATE", "TOOL", "TOOL", "TIME",
                              "TOOLPATH", "TOOLPATH", "END"};
        bool same = g.header.size() >= 15;
        for (size_t k = 0; same && k < 15; ++k) same = g.header[k].key == keys[k];
        CHECK(same, "header records in the same order as before (BEGIN .. END)");
    }
}

static void test_workflow_stickout() {
    // LS as an assumed stick-out; the collar warning only within 3 mm of it
    OpPath deep = r5_op("deep", 1, ball(1.5875, 22), 5, 5, 30, 5, -12);
    deep.tool.stickout = 22;
    deep.tool.stickout_assumed = true;
    CHECK(collar_warnings({deep}).empty(), "12 mm deep, 22 mm assumed stick-out: no collar warning");
    deep.zmin = -19.5;
    auto w = collar_warnings({deep});
    CHECK(w.size() == 1 && w[0].find("cuts 19.5 mm deep") != std::string::npos && w[0].find("at least 22.5 mm below its collar") != std::string::npos,
          "19.5 mm deep with 22 mm: 'This job cuts 19.5 mm deep ... at least 22.5 mm below its collar'");
    OpPath unk = deep;
    unk.tool.stickout = NAN;
    CHECK(collar_warnings({unk}).empty(), "no stick-out at all: no warning (nothing to compare)");
    // the header overlay: an entry with shoulder_length and no stickout gets LS as an assumed stick-out
    Json lib = parse_json(R"({"tools": [{"id": "b", "makera_id": "mk1", "type": "ball", "shank_diameter": 3.175, "cutting_length": 22,
                          "shoulder_length": 25, "tip_diameter": 3.175}]})");
    GCodeFile g = parse_gcode(";@MKR|BEGIN\n;@MKR|TOOL|number=1|id=mk1|name=b|type=Ball Nose|handlediameter=3.175|sticklength=0|"
                              "shoulderlength=22|flutelength=22|diameter=3.175|tipdiameter=3.175|cornerradius=1.5875|angle=0|halfAngle=0\n;@MKR|END\n");
    auto ts = tools_from_header(g, &lib);
    CHECK(ts.size() == 1 && ts[0].stickout_assumed && std::fabs(ts[0].stickout - 25) < 1e-9, "guard: stick-out ASSUMED = LS 25 mm");
}

static void test_workflow_machine() {
    Machine m = load_machine(std::string(Z1_SOURCE_DIR) + "/../data/machine_z1.json");
    CHECK(std::fabs(m.bracket.height - 4.94) < 1e-9 && m.bracket.measured, "machine file: bracket 4.94 mm, measured");
    CHECK(m.bracket.ix() == 15 && m.bracket.iy() == 15, "machine file: anchor 1 at (15, 15)");
    CHECK(m.sensor_x == 196 && m.sensor_y == 196, "machine file: sensor at the firmware point (196, 196)");
    bool shrunk = false;
    for (auto& k : m.keepouts)
        if (k.id == "tool_sensor") shrunk = k.x0 >= 178 && k.y0 >= 178 && std::isnan(k.z_top);
    CHECK(shrunk, "sensor keep-out shrunk to the housing (from 165), full height");
    CHECK(std::fabs(m.clamp.stack() - 11.07) < 1e-9 && !m.clamp.screw_measured, "clamp stack 5.07 + ASSUMED 6 mm screw head");
    CHECK(m.facts.size() >= 10, "machine facts listed with their sources");
}

// Speed Mode limits: feed <= x1.25 / x1.5 of the preset and <= the machine's 1200 mm/min, plunge never raised,
// no feed increase for bits under 2 mm; roughing within the preset x level, capped by the bit; Off changes nothing
#include "z1cam/speed.hpp"
static void test_workflow_speed_limits() {
    Operation fin;
    fin.type = OpType::Finishing;
    fin.feed = 500; fin.plunge_feed = 200; fin.stepover = 0.3;
    Operation f1 = speed_adjust(fin, ball(1.5875, 22), SpeedLevel::Fast, 1200, nullptr);
    CHECK(f1.feed == 625 && f1.plunge_feed == 200, "Fast: 3.175 ball feed 500 -> 625 (x1.25), plunge 200 unchanged");
    CHECK(std::fabs(f1.speed_scallop - 0.10) < 1e-12 && f1.low_lifts, "Fast finishing: 0.10 mm scallop budget, low lifts");
    Operation f2 = speed_adjust(fin, ball(1.5875, 22), SpeedLevel::Turbo, 1200, nullptr);
    CHECK(f2.feed == 750 && std::fabs(f2.speed_scallop - 0.25) < 1e-12, "Turbo: feed x1.5, 0.25 mm scallop");
    Operation f3 = speed_adjust(fin, ball(0.5, 4), SpeedLevel::Turbo, 1200, nullptr);
    CHECK(f3.feed == 500, "a 1 mm ball (under 2 mm): no feed increase");
    Operation f4 = speed_adjust(fin, vbit(1.5875, 0.15, 15, 5), SpeedLevel::Turbo, 1200, nullptr);
    CHECK(f4.feed == 500, "a V-bit with a 0.3 mm tip: no feed increase");
    Operation rough;
    rough.type = OpType::Roughing;
    rough.feed = 1000; rough.plunge_feed = 300; rough.stepdown = 1; rough.stepover = 2; rough.stock_to_leave = 0.3;
    Operation r1 = speed_adjust(rough, flat(1.5875, 12), SpeedLevel::Fast, 1200, nullptr);
    CHECK(r1.feed == 1200 && r1.plunge_feed == 300, "Fast roughing feed 1000 -> 1200: capped at the machine maximum, plunge unchanged");
    CHECK(std::fabs(r1.stepdown - 1.25) < 1e-9 && std::fabs(r1.stepover - 2.5) < 1e-9, "Fast roughing: stepdown 1 -> 1.25, stepover 2 -> 2.5");
    CHECK(r1.stock_to_leave > rough.stock_to_leave && r1.low_lifts, "Fast roughing: a larger leave-stock, low lifts");
    Operation r2 = speed_adjust(rough, flat(1.5875, 12), SpeedLevel::Turbo, 1200, nullptr);
    CHECK(std::fabs(r2.stepover - 2.54) < 1e-9, "Turbo roughing stepover capped at 80 % of the diameter (2.54 mm)");
    Operation r3 = speed_adjust(rough, flat(0.5, 3), SpeedLevel::Turbo, 1200, nullptr);
    CHECK(r3.feed == 1000 && r3.stepdown <= 1.0 + 1e-9, "a 1 mm flat: no feed increase, stepdown capped at its diameter");
    Operation off = speed_adjust(rough, flat(1.5875, 12), SpeedLevel::Off, 1200, nullptr);
    CHECK(off.feed == rough.feed && off.stepdown == rough.stepdown && !off.low_lifts && std::isnan(off.speed_scallop), "Off: unchanged");
    Operation hi = rough;
    hi.feed = 1200;
    CHECK(speed_adjust(hi, flat(1.5875, 12), SpeedLevel::Turbo, 1200, nullptr).feed == 1200, "a feed already at the maximum stays there");
}
