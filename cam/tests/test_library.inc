// engine checks: convex-hull lay flat, JSON writer, the user tool library overlay
//, over-tall models shown but refused, per-axis (Y) scale. Included from test_main.cpp.
#include "z1cam/hull.hpp"
#include "z1cam/job.hpp"
#include "z1cam/pipeline.hpp"
#include "z1cam/json.hpp"

// A closed box mesh with its min corner at (x0, y0, z0).
static Mesh r3_box(double x0, double y0, double z0, double a, double b, double c) {
    Mesh m;
    const double x1 = x0 + a, y1 = y0 + b, z1 = z0 + c;
    m.v = {{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}};
    m.f = {{4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}, {0, 2, 1}, {0, 3, 2}};
    m.compute_bounds();
    return m;
}
static void r3_append(Mesh& m, const Mesh& b) {
    const int o = (int)m.v.size();
    m.v.insert(m.v.end(), b.v.begin(), b.v.end());
    for (auto f : b.f) m.f.push_back({f[0] + o, f[1] + o, f[2] + o});
    m.compute_bounds();
}

static void test_library_hull() {
    // a cube: 6 hull faces of 100 mm2 each, volume check via the face count
    Mesh cube = r3_box(0, 0, 0, 10, 10, 10);
    Hull h = convex_hull(cube.v);
    CHECK(h.ok && h.tris.size() == 12 && h.pts.size() == 8, "hull: a cube has 8 corners and 12 triangles");
    // random points inside a tetrahedron's hull do not add vertices
    std::vector<V3> pts = {{0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {0, 0, 10}};
    unsigned seed = 7;
    auto rnd = [&]() { seed = seed * 1103515245u + 12345u; return (seed >> 8 & 0xFFFF) / 65536.0; };
    for (int i = 0; i < 2000; ++i) {
        double a = rnd(), b = rnd(), c = rnd();
        if (a + b + c > 1) continue;
        pts.push_back({a * 10, b * 10, c * 10});
    }
    Hull t = convex_hull(pts);
    CHECK(t.ok && t.pts.size() == 4 && t.tris.size() == 4, "hull: interior points do not become hull vertices");

    // a table: 40 x 30 top 2 mm thick on four 3 x 3 legs 20 mm long, turned upside down and tilted
    Mesh table = r3_box(0, 0, 20, 40, 30, 2);
    for (double x : {0.0, 37.0})
        for (double y : {0.0, 27.0}) r3_append(table, r3_box(x, y, 0, 3, 3, 20));
    // legs down: the largest support polygon is the leg footprint 40 x 30 (contact only 4 x 9 mm2)
    auto f0 = flat_faces(table);
    CHECK(!f0.empty(), "feet: faces found");
    if (!f0.empty()) {
        CHECK_NEAR(std::fabs(f0[0].n.z), 1, 1e-9, "feet: the best face is horizontal (top or the feet)");
        CHECK_NEAR(f0[0].area, 1200, 1e-6, "feet: support polygon 40 x 30");
    }
    bool found_feet = false;
    for (auto& f : f0)
        if (f.n.z < -0.999) {
            found_feet = true;
            CHECK_NEAR(f.contact, 36, 1e-6, "feet: real contact = four 3 x 3 leg ends");
            CHECK(f.feet(), "feet: marked as resting on separate feet");
            CHECK(f.outline.size() == 4, "feet: outline is the 4-corner support rectangle");
        }
    CHECK(found_feet, "feet: the leg ends are a candidate face (not found by mesh faces alone)");
    // tilt it; lay flat on the feet face brings the legs back down: total height 22 mm
    ModelTransform tt;
    double R1[9], R2[9];
    mat3_axis(0, 31, R1);
    mat3_axis(1, 17, R2);
    mat3_mul(R2, R1, tt.orient);
    Mesh tilted = table;
    apply_model_transform(tilted, tt);
    V3 feet_n{0, 0, 0};
    for (auto& f : flat_faces(tilted, 40))
        if (f.feet() && std::fabs(f.area - 1200) < 1e-3 && f.contact < 37) feet_n = f.n;
    CHECK(feet_n.x != 0 || feet_n.y != 0 || feet_n.z != 0, "feet: found on the tilted table");
    double D[9];
    mat3_to_down(feet_n, D);
    ModelTransform t2 = tt;
    mat3_mul(D, tt.orient, t2.orient);
    Mesh down = table;
    apply_model_transform(down, t2);
    CHECK_NEAR(down.bmax.z - down.bmin.z, 22, 1e-6, "feet: lay flat stands the tilted table on its legs (22 mm tall)");
}

static void test_library_json() {
    Json j = parse_json("{\"a\": 1.5, \"b\": [1, 2, 3], \"c\": {\"d\": \"x\\\"y\", \"e\": null, \"f\": true}, \"g\": 0.1, \"h\": 1e-7}");
    const std::string t1 = json_dump(j), t2 = json_dump(parse_json(t1));
    CHECK(t1 == t2, "json: dump -> parse -> dump is stable");
    Json k = parse_json(t1);
    CHECK(k.get("g") && k.get("g")->num == 0.1, "json: 0.1 reads back exactly");
    CHECK(k.get("h") && k.get("h")->num == 1e-7, "json: 1e-7 reads back exactly");
    CHECK(k.get("c") && k.get("c")->get("d") && k.get("c")->get("d")->str == "x\"y", "json: escaped quote survives");
    json_set(k, "a", json_num(2));
    CHECK(k.get("a")->num == 2 && k.obj.size() == 5, "json: json_set replaces a key in place");
}

static void test_library_user_library() {
    Job job;
    job.library = parse_json("{\"tools\": [{\"id\": \"own1\", \"makera_id\": \"111\", \"type\": \"flat\", \"tip_diameter\": 3, \"shank_diameter\": 3, "
                             "\"cutting_length\": 10, \"stickout\": 18}]}");
    job.makera = parse_json("{\"tools\": [{\"id\": \"mk_111\", \"makera_id\": \"111\", \"type\": \"flat\", \"tip_diameter\": 3, \"shank_diameter\": 3, "
                            "\"cutting_length\": 10, \"presets\": {\"Hardwood\": {\"rpm\": 10000, \"feed\": 800}}},"
                            "{\"id\": \"mk_222\", \"makera_id\": \"222\", \"type\": \"vbit\", \"tip_diameter\": 0.2, \"included_angle_deg\": 30, "
                            "\"shank_diameter\": 3.175, \"cutting_length\": 5},"
                            "{\"id\": \"mk_333\", \"makera_id\": \"333\", \"type\": \"ball\", \"tip_diameter\": 2, \"shank_diameter\": 3.175, "
                            "\"cutting_length\": 8}]}");
    const auto before = list_tools(job);
    const std::string fp0 = library_fingerprint(job);
    // the user edited mk_222 (stick-out measured), hid mk_333 and added a custom bit
    Json user = parse_json("{\"tools\": [{\"id\": \"mk_222\", \"makera_id\": \"222\", \"type\": \"vbit\", \"tip_diameter\": 0.2, "
                           "\"included_angle_deg\": 30, \"shank_diameter\": 3.175, \"cutting_length\": 5, \"stickout\": 14.5},"
                           "{\"id\": \"user_1\", \"type\": \"flat\", \"tip_diameter\": 6, \"shank_diameter\": 6, \"cutting_length\": 20}],"
                           "\"hidden\": [\"mk_333\"]}");
    apply_user_library(job, user);
    const auto after = list_tools(job);
    int n222 = 0, n333 = 0, nuser = 0;
    for (auto& t : after) {
        n222 += t.id == "mk_222";
        n333 += t.id == "mk_333";
        nuser += t.id == "user_1";
    }
    CHECK(n222 == 1, "user library: an edited Makera bit is listed once");
    CHECK(n333 == 0, "user library: a deleted (hidden) bit is gone");
    CHECK(nuser == 1, "user library: a custom bit is added");
    CHECK(after.size() == before.size(), "user library: 4 - 1 hidden + 1 custom = 4 entries");
    Tool v = tool_from_library(job, "mk_222", 2);
    CHECK_NEAR(v.stickout, 14.5, 1e-12, "user library: the edited stick-out reaches the CAM tool");
    // the guard overlays measured data by makera_id from the effective library
    GCodeFile g = parse_gcode(";@MKR|TOOL|number=2|id=222|name=v|type=Engraving|diameter=3.175|tipdiameter=0.2|halfAngle=15|flutelength=5|handlediameter=3.175\n"
                              "T2 M6\n", "t.nc");
    auto gt = tools_from_header(g, &job.library);
    CHECK(!gt.empty() && std::fabs(gt[0].stickout - 14.5) < 1e-12, "user library: the guard sees the edited stick-out");
    CHECK(library_fingerprint(job) != fp0, "user library: the fingerprint changes with the edits (caches recalculate)");
    // the measured entry's preset lookup still works
    Operation op;
    op.tool_id = "own1";
    CHECK(fill_from_preset(job, op, "Hardwood") && op.rpm == 10000, "user library: measured entries still find Makera's presets");
}

static void test_library_scene() {
    Mesh b = r3_box(0, 0, 0, 30, 20, 12);
    bool threw = false;
    try { build_scene("", 50, 50, 10, "top", true, {}, &b); } catch (const std::exception&) { threw = true; }
    CHECK(threw, "tall model: the CAM still refuses a model taller than the stock");
    Scene s = build_scene("", 50, 50, 10, "top", true, {}, &b, true);
    CHECK(s.too_tall && std::fabs(s.model.bmax.z) < 1e-9, "tall model: the app can show it (top flush, sticking out below)");
    ModelTransform t;
    t.scale = 2;
    t.stretch_y = 0.5;
    Mesh m = b;
    apply_model_transform(m, t);
    CHECK_NEAR(m.bmax.x - m.bmin.x, 60, 1e-9, "per-axis scale: X = scale");
    CHECK_NEAR(m.bmax.y - m.bmin.y, 20, 1e-9, "per-axis scale: Y = scale x stretch_y");
    CHECK(t.key() != ModelTransform{}.key() && t.key().find("sy0.5") != std::string::npos, "per-axis scale: part of the cache key");
}

static void test_library_follow_surface() {
    // a tilted surface z = 0.1 x - 5 (below the stock top) and a flat 1 mm end mill engraving 0.5 mm deep along X
    Mesh m;
    m.v = {{0, 0, -5}, {60, 0, 1}, {60, 40, 1}, {0, 40, -5}};
    m.f = {{0, 1, 2}, {0, 2, 3}};
    m.compute_bounds();
    MeshIndex idx(m, 1.0);
    Tool t;
    t.kind = ToolKind::Flat;
    t.R = 0.5;
    t.flute = 5;
    t.shank_r = 0.5;
    t.number = 1;
    t.finalize();
    OpPath P;
    P.pts = {{10, 20, 3, 1, 300}, {10, 20, -0.5, 1, 300}, {30, 20, -0.5, 1, 1000}, {30, 20, 3, 1, 1000}};
    project_onto_surface(P, idx, t, 0.2);
    double worst = 0, worst_above = 0;
    int cut = 0;
    for (auto& p : P.pts) {
        if (p.z >= 0) continue;
        ++cut;
        const double surf = std::min(0.0, 0.1 * (p.x + 0.5) - 5);  // the flat end touches the uphill edge first
        worst = std::max(worst, (surf - 0.5) - p.z);           // deeper than wanted (must not happen)
        worst_above = std::max(worst_above, p.z - (surf - 0.5));
    }
    CHECK(cut > 90, "follow surface: the 20 mm cut is split into 0.2 mm pieces");
    CHECK(worst <= 1e-9, "follow surface: never deeper than 0.5 mm below the surface");
    CHECK(worst_above <= 0.0100001, "follow surface: within 0.01 mm (rounded up) of 0.5 mm below the surface");
    CHECK(P.pts.front().z == 3 && P.pts.back().z == 3, "follow surface: clearance moves unchanged");
    CHECK_NEAR(P.zmin, std::ceil((0.1 * 10.5 - 5 - 0.5) * 100 - 1e-6) / 100, 1e-9, "follow surface: deepest point at the low end (x = 10)");
}
