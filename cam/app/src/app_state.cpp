#include "app_state.hpp"
#include "app_root.hpp"
#include "z1cam/ridge.hpp"

#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <algorithm>
#include <cstdlib>

#include "z1cam/cancel.hpp"


namespace fs = std::filesystem;

namespace z1app {
std::string num_text(double v);

static const char* kPlacement[] = {"top", "makera", "none", "floor"};

const JobTypeInfo& job_type_info(JobType t) {
    static const JobTypeInfo kInfo[] = {
        {"relief3d", "3D Relief", "Carve a heightfield model (STL) from the top: z-level roughing + drop-cutter finishing, "
                                  "outside of the model kept as uncut stock.", true},
        {"cnc3d", "3D CNC", "Machine a part from two sides: carve the top, turn the board over, carve the bottom. Tabs hold it until you saw it off.", true},
        {"cnc2d", "2D CNC", "Cut out, pocket, drill, thread and engrave from an SVG or DXF drawing: contours with tabs, pockets, "
                            "holes, M3 or M5 threads, engraving.", true},
        {"rotary4", "4-Axis Rotary", "Carve a model all the way round on the rotary module. It stays held at both ends until you saw it off.", true},
    };
    return kInfo[(int)t];
}

static fs::path app_data_dir() {
    const char* ad = std::getenv("APPDATA");
    fs::path p = ad ? fs::path(ad) / "Burin" : fs::path(".") / "Burin";
    std::error_code ec;
    fs::create_directories(p, ec);
    return p;
}

AppState::AppState() {
    const std::string repo = app_root();
    try {
        base.tool_library = repo + "/data/tool_library.json";
        raw_measured = z1::load_json_file(base.tool_library);
        base.library = raw_measured;
        base.makera_library = repo + "/inputs/makera_library.json";
        if (fs::exists(base.makera_library)) {
            raw_makera = z1::load_json_file(base.makera_library);
            base.makera = raw_makera;
            if (const z1::Json* m = base.makera.get("materials"))
                for (auto& v : m->arr) materials.push_back(v.str_or(""));
        } else {
            library_status = "Makera bit library not imported yet: run tools/import_makera_library.py";
            base.makera_library.clear();
        }
    } catch (const std::exception& e) {
        library_status = std::string("Tool library error: ") + e.what();
    }
    machine_file = repo + "/data/machine_z1.json";
    try {
        machine = z1::load_machine(machine_file);
        machine_base = machine;
        // a saved Calibrate-reach result applies to every job
        std::error_code ec;
        if (fs::exists(reach_cal_path(), ec)) {
            try {
                const z1::ReachCalibration c = z1::reach_calibration_from_json(z1::load_json_file(reach_cal_path()));
                std::string err;
                if (z1::apply_reach_calibration(machine, c, err)) { reach_cal = c; reach_cal_on = true; }
                else machine_error = "Calibrate reach: " + err;
            } catch (const std::exception& e) {
                machine_error = std::string("Calibrate reach file: ") + e.what();
            }
        }
    } catch (const std::exception& e) {
        machine_error = e.what();
        machine_file.clear();
    }
    // materials the bits in data/tool_library.json have feeds for, beside any from an imported library
    if (const z1::Json* arr = raw_measured.get("tools"))
        for (auto& e : arr->arr)
            if (const z1::Json* ps = e.get("presets"))
                for (auto& kv : ps->obj)
                    if (std::find(materials.begin(), materials.end(), kv.first) == materials.end()) materials.push_back(kv.first);
    if (materials.empty()) materials.push_back("Hardwood");
    // the user library: our own edits and custom tools, git-ignored user data
    {
        const char* env = std::getenv("BURIN_USER_LIBRARY");
        user_lib_path = env && *env ? std::string(env) : (app_data_dir() / "user_tool_library.json").string();
        user_lib = z1::Json{};
        user_lib.t = z1::Json::T::Obj;
        if (fs::exists(user_lib_path)) {
            try {
                user_lib = z1::load_json_file(user_lib_path);
            } catch (const std::exception& e) {
                library_status = std::string("User tool library unreadable (left untouched): ") + e.what();
                user_lib_path.clear();  // never overwrite a file we could not read
            }
        }
    }
    rebuild_tools();
    for (size_t i = 0; i < materials.size(); ++i)
        if (materials[i] == "Hardwood") material = (int)i;
    if (library_status.empty()) {
        char b[96];
        std::snprintf(b, sizeof b, "%zu bits, %zu materials", tools.size(), materials.size());
        library_status = b;
    }
    // recent jobs
    {
        std::ifstream f(app_data_dir() / "recent.txt");
        std::string line;
        while (std::getline(f, line))
            if (!line.empty() && fs::exists(line)) recent_jobs.push_back(line);
    }
}

void AppState::add_recent(const std::string& path) {
    std::string p = fs::absolute(path).string();
    recent_jobs.erase(std::remove(recent_jobs.begin(), recent_jobs.end(), p), recent_jobs.end());
    recent_jobs.insert(recent_jobs.begin(), p);
    if (recent_jobs.size() > 8) recent_jobs.resize(8);
    std::ofstream f(app_data_dir() / "recent.txt");
    for (auto& r : recent_jobs) f << r << "\n";
}

bool AppState::thread_circle(int tool, const z1::Shape2& q) const {
    if (!q.circle || tool < 0 || tool >= (int)tools.size() || tools[tool].type != "thread_mill") return false;
    try {
        const z1::Tool t = z1::tool_from_library(base, tools[tool].id, 1);
        return std::fabs(2 * q.r - t.thread_drill) <= z1::kThreadHoleTol || std::fabs(2 * q.r - t.thread_d) <= z1::kThreadHoleTol;
    } catch (...) { return false; }
}

OpUI AppState::make_op(z1::OpType type) const {
    OpUI o;
    o.type = type;
    int n = 1;
    for (auto& x : ops) n += x.type == type ? 1 : 0;
    static const char* kNames[] = {"Relief roughing ", "Relief finishing ", "Contour ", "Pocket ", "Drill ", "Engrave ", "Chamfer ", "V-carve ", "Detail pass ", "Cut out ", "Thread "};
    o.name = std::string(kNames[(int)type]) + std::to_string(n);
    if (is_rotary()) o.name = (type == z1::OpType::Roughing ? "Rotary roughing " : "Rotary finishing ") + std::to_string(n);
    auto find_tool = [&](const char* id) {
        for (size_t i = 0; i < tools.size(); ++i)
            if (tools[i].id == id) return (int)i;
        return -1;
    };
    if (z1::is_2d(type)) {
        o.tool = find_tool(type == z1::OpType::Engrave || type == z1::OpType::VCarve ? "vbit_30deg_0p3"
                           : type == z1::OpType::Chamfer                             ? "chamfer_90_3175"
                                                                                     : "flat_3175_12_metal");
        if (o.tool < 0)
            for (size_t i = 0; i < tools.size(); ++i)
                if (tool_fits(o, (int)i)) { o.tool = (int)i; break; }
        o.stepdown = 1;
        o.stepover = 1.2;
        switch (type) {
            case z1::OpType::Contour: o.depth = H; o.side = z1::Side::Outside; o.tabs = 4; o.ramp_angle = 3; break;
            case z1::OpType::Pocket: o.depth = std::min(2.0, H); o.side = z1::Side::Inside; o.ramp_angle = 3; break;
            case z1::OpType::Drill: o.depth = H; o.peck = 2; break;
            case z1::OpType::Thread: {  // the mill that suits the most circles, your own first
                auto taken = [&](int id) {  // has its thread from another toolpath
                    for (auto& x : ops) if (x.type == type && std::find(x.shapes.begin(), x.shapes.end(), id) != x.shapes.end()) return true;
                    return false;
                };
                int best = -1;
                for (int i = 0; i < (int)tools.size(); ++i) {
                    if (tools[i].type != "thread_mill") continue;
                    int n_ = tools[i].owned ? 1 : 0;
                    if (design) for (auto& q : design->shapes) n_ += thread_circle(i, q) && !taken(q.id) ? 1000 : 0;
                    if (n_ > best) { best = n_; o.tool = i; }
                }
                o.passes = 2;
                // a drill's point leaves the last bit of the hole narrower
                o.depth = std::max(0.5, std::min(H - 1.5, o.tool >= 0 ? tools[o.tool].flute - 1 : 8.0));
                break;
            }
            case z1::OpType::Cutout: o.side = z1::Side::Outside; o.depth = H; o.tabs = 0; o.tab_width = o.tab_height = 0; o.ramp_angle = 3; break;  // 0 = automatic
            case z1::OpType::Chamfer: o.side = z1::Side::Outside; o.chamfer_width = 0.5; o.depth = 0; break;
            case z1::OpType::Engrave:  // on a relief job new engravings follow the surface (switch in the editor)
                o.depth = 0.3; o.stepdown = 0.3; o.side = z1::Side::On; o.follow_surface = job_type == JobType::Relief3D; break;
            case z1::OpType::VCarve: o.depth = std::min(1.5, H); o.stepover = 0; o.side = z1::Side::Inside; break;
            default: o.depth = 0.3; o.stepdown = 0.3; o.side = z1::Side::On; break;
        }
        if (design && type != z1::OpType::Cutout) {  // preselect the shapes this op suits
            for (auto& s : design->shapes) {
                bool used = false;
                for (auto& x : ops) used |= x.type == z1::OpType::Thread && std::find(x.shapes.begin(), x.shapes.end(), s.id) != x.shapes.end();
                bool fits = type == z1::OpType::Thread ? thread_circle(o.tool, s) && !used : type == z1::OpType::Drill ? s.circle : (type == z1::OpType::Engrave ? true : !s.region.empty());
                if (fits) o.shapes.push_back(s.id);
            }
        }
    } else if (type == z1::OpType::Roughing) {
        o.stepover = 2;
        o.tool = find_tool("flat_3175_12_metal");  // measured end mill
        if (o.tool < 0)
            for (size_t i = 0; i < tools.size(); ++i)
                if (tools[i].type == "flat") { o.tool = (int)i; break; }
    } else if (type == z1::OpType::Detail) {
        // the smallest owned ball (the recommendation replaces it when the relief is known)
        double best = 1e9;
        for (size_t i = 0; i < tools.size(); ++i)
            if (tools[i].type == "ball" && tools[i].owned && tools[i].diameter < best) { best = tools[i].diameter; o.tool = (int)i; }
        if (o.tool < 0)
            for (size_t i = 0; i < tools.size(); ++i)
                if (tools[i].type == "ball") { o.tool = (int)i; break; }
        o.scallop = 0.01;
    } else if (is_rotary()) {  // a ball: the smallest owned one from 2 mm up (a V-bit leaves grooves on a round part)
        double best = 1e9;
        for (size_t i = 0; i < tools.size(); ++i)
            if (tools[i].type == "ball" && tools[i].diameter >= 1.99 && tools[i].diameter + (tools[i].owned ? 0 : 100) < best) {
                best = tools[i].diameter + (tools[i].owned ? 0 : 100);
                o.tool = (int)i;
            }
        o.scallop = 0.01;
    } else {
        o.tool = find_tool("vbit_30deg_0p3");  // measured 30 deg V-bit
        if (o.tool < 0)
            for (size_t i = 0; i < tools.size(); ++i)
                if (tools[i].type == "ball") { o.tool = (int)i; break; }
    }
    return o;
}

void AppState::new_project(JobType type, const std::string& model) {
    job_type = type;
    model_name.clear();
    design_name.clear();
    model_visible = design_visible = true;
    job_path.clear();
    model_path = model;
    job_name = model.empty() ? "untitled" : fs::path(model).stem().string();
    xf = {};
    design_path.clear();
    design.reset();
    design_placement = 0;
    placement = 0;
    outside = 0;
    stock_x = stock_y = 0;
    origin = {};
    routines = {};  // no routines in the file (Makera's app probes)
    clamps.clear();
    // the L-bracket is on and the stock goes against it (the machine's reach is referenced to its corner)
    bracket_on = !machine_file.empty() && machine.bracket.defined;
    air_in_file = false;
    speed_rough_hold = true;
    reach_stock_error = false;
    reach_warn = front_snap = true;
    machine_origin = {};
    use_machine_origin = false;
    fit_note.clear();
    gcode = z1::GcodeFormat{};  // LF line ends
    margin_setting = 2.5;
    stock_margin = fit_L = fit_W = NAN;
    margin_x_setting = margin_y_setting = 2.5;
    border_x = border_y = false;
    handcut_x = handcut_y = true;
    stock_margin_x = stock_margin_y = NAN;
    finish_clip = true;
    handcut_tol = 2;
    speed = 0;
    override_reason.clear();
    ops.clear();
    rotary = {};
    two = {};
    side = 0;
    side_ops.clear();
    if (type == JobType::Relief3D || type == JobType::Rotary4 || type == JobType::Cnc3D) {
        OpUI r = make_op(z1::OpType::Roughing);
        apply_preset(r);
        r.auto_bit = true;  // follows the recommendation (app tick)
        ops.push_back(r);
        OpUI f = make_op(z1::OpType::Finishing);
        apply_preset(f);
        f.auto_bit = true;
        ops.push_back(f);
        if (type == JobType::Cnc3D) {  // the same again on the other side, then the cut-out
            side_ops = ops;
            OpUI c = make_op(z1::OpType::Cutout);
            apply_preset(c);
            c.auto_bit = true;
            side_ops.push_back(c);
        }
    }
    if (!model.empty()) fit_stock_to_model();
    auto_place_stock(true);
    has_project = true;
    m_saved_text = job_text();
}

std::string AppState::reach_cal_path() const { return (app_data_dir() / "reach_calibration.json").string(); }

bool AppState::set_reach_calibration(const z1::ReachCalibration& c, std::string& err) {
    z1::Machine m = machine;
    // a calibration replaces the last one: start from the machine file's own anchor and tolerance
    m.bracket.anchor_mx = machine_base.bracket.anchor_mx;
    m.bracket.anchor_my = machine_base.bracket.anchor_my;
    m.bracket.anchor_measured = machine_base.bracket.anchor_measured;
    m.bracket.anchor_source = machine_base.bracket.anchor_source;
    m.reach.plate_tol = machine_base.reach.plate_tol;
    m.reach.calibrated.clear();
    if (!z1::apply_reach_calibration(m, c, err)) return false;
    std::ofstream f(reach_cal_path(), std::ios::binary);
    f << z1::reach_calibration_to_json(c) << "\n";
    if (!f) { err = "could not write " + reach_cal_path(); return false; }
    machine = m;
    reach_cal = c;
    reach_cal_on = true;
    return true;
}

void AppState::clear_reach_calibration() {
    std::error_code ec;
    fs::remove(reach_cal_path(), ec);
    machine.bracket.anchor_mx = machine_base.bracket.anchor_mx;
    machine.bracket.anchor_my = machine_base.bracket.anchor_my;
    machine.bracket.anchor_measured = machine_base.bracket.anchor_measured;
    machine.bracket.anchor_source = machine_base.bracket.anchor_source;
    machine.reach.plate_tol = machine_base.reach.plate_tol;
    machine.reach.calibrated.clear();
    reach_cal_on = false;
}

void AppState::origin_anchor_offset(double& ox, double& oy) const {
    const z1::V3 o = z1::origin_in_stock(origin, L, W, H);
    z1::anchor1_offset(machine, stock_x + o.x, stock_y + o.y, ox, oy);
}

z1::PlaceCert AppState::place_cert() const {
    if (use_machine_origin && machine_origin.ok && !machine_file.empty()) return z1::PlaceCert::Machine;
    return against_bracket() ? z1::PlaceCert::Bracket : z1::PlaceCert::Eye;
}

bool AppState::against_bracket() const {
    return bracket_on && !machine_file.empty() && machine.bracket.defined && stock_snap() == z1::StockSnap::Bracket;
}

z1::StockSnap AppState::stock_snap() const {
    if (machine_file.empty()) return z1::StockSnap::Free;
    return z1::stock_snap_of(machine, bracket_on && machine.bracket.defined, L, W, stock_x, stock_y);
}

bool AppState::snap_stock(z1::StockSnap where) {
    if (machine_file.empty()) return false;
    const bool needs_bracket = where == z1::StockSnap::Bracket || where == z1::StockSnap::BracketX || where == z1::StockSnap::BracketY;
    if (needs_bracket && !(bracket_on && machine.bracket.defined)) return false;
    double x = stock_x, y = stock_y;
    z1::stock_snap_position(machine, where, L, W, stock_x, stock_y, x, y);
    const bool was = against_bracket();
    stock_x = x;
    stock_y = y;
    const bool now = against_bracket();
    if (now != was) routines.xy_probe = !now;  // 11.7: origin from the bracket, so no XY probe; otherwise probe it
    return true;
}

void AppState::auto_place_stock(bool force) {
    if (machine_file.empty() || is_rotary()) return;  // the rotary module says where its stock is
    if (!force && bed_problems().empty()) return;
    // 11.6: against the L-bracket when it is on (and the stock fits there)
    if (bracket_on && machine.bracket.defined &&
        z1::check_stock_on_bed(machine, L, W, machine.bracket.ix(), machine.bracket.iy(), true).empty()) {
        stock_x = machine.bracket.ix();
        stock_y = machine.bracket.iy();
        routines.xy_probe = false;
        return;
    }
    // #6: without the bracket, the centre of the bed (Makera's app sets the origin on the stock itself)
    if (!bracket_on) {
        const double cx = std::round((machine.bed_x - L) / 2 * 10) / 10, cy = std::round((machine.bed_y - W) / 2 * 10) / 10;
        if (cx >= 0 && cy >= 0 && z1::check_stock_on_bed(machine, L, W, cx, cy, false).empty()) {
            stock_x = cx;
            stock_y = cy;
            return;
        }
    }
    // candidates: room for the corner probe round the front-left corner first, then anything that fits
    const double cand[][2] = {{20, 20}, {15, 15}, {12, 12}, {20, 0}, {0, 20}, {0, 0}};
    for (auto& c : cand) {
        if (!z1::check_stock_on_bed(machine, L, W, c[0], c[1], bracket_on && machine.bracket.defined).empty()) continue;
        stock_x = c[0];
        stock_y = c[1];
        return;
    }
    stock_x = std::max(0.0, std::min(20.0, machine.bed_x - L));
    stock_y = std::max(0.0, std::min(20.0, machine.bed_y - W));
}

z1::RoutinePlan AppState::routine_preview() const {
    z1::Job job = build_job();
    double x0 = 0, y0 = 0, x1 = L, y1 = W;
    if (!is_2d() && scene) { x0 = scene->fx0; y0 = scene->fy0; x1 = scene->fx1; y1 = scene->fy1; }
    if (is_2d() && design) { x0 = design->x0; y0 = design->y0; x1 = design->x1; y1 = design->y1; }
    std::vector<z1::OpPath> none;
    z1::RoutinePlan p = z1::job_routine_plan(job, none, x0, y0, x1, y1);
    int first = 0;
    for (auto& o : job.ops) { first = o.tool_number; break; }
    p.first_tool = first;
    return p;
}

static std::string units_file() {
    const char* ad = std::getenv("APPDATA");
    return std::string(ad ? ad : ".") + "/Burin/units.txt";
}

double AppState::remembered_unit(const std::string& model) const {
    std::ifstream f(units_file());
    std::string line;
    const std::string key = fs::absolute(model).generic_string();
    double found = 0;
    while (std::getline(f, line)) {
        auto tab = line.find('\t');
        if (tab != std::string::npos && line.substr(tab + 1) == key) found = std::atof(line.c_str());
    }
    return found;
}

void AppState::remember_unit(const std::string& model, double unit) {
    std::error_code ec;
    fs::create_directories(fs::path(units_file()).parent_path(), ec);
    std::ofstream f(units_file(), std::ios::app);
    f << num_text(unit) << "\t" << fs::absolute(model).generic_string() << "\n";
}

bool AppState::unit_suspicious(const z1::Mesh& m) const {
    const double d[3] = {m.bmax.x - m.bmin.x, m.bmax.y - m.bmin.y, m.bmax.z - m.bmin.z};
    for (double v : d)
        if (v < unit_min || v > unit_max) return true;  // any axis
    return false;
}

z1::ParseEnv AppState::parse_env() const {
    z1::ParseEnv e;
    e.expand = true;
    e.probe_tip = routines.probe_tip;
    if (!machine_file.empty()) {
        e.stock_x = stock_x;
        e.stock_y = stock_y;
        e.sensor_x = machine.sensor_x;
        e.sensor_y = machine.sensor_y;
        e.z_travel = machine.z_travel;
        for (auto& k : machine.keepouts)
            if (k.id == "tool_sensor" && !std::isnan(k.z_top)) e.sensor_top = k.z_top;
        e.anchor_known = true;
        e.anchor_mx = machine.bracket.anchor_mx;
        e.anchor_my = machine.bracket.anchor_my;
        e.anchor_bx = machine.bracket.ix();
        e.anchor_by = machine.bracket.iy();
    }
    return e;
}

int AppState::tool_count() const {
    std::vector<std::string> ids;
    for (auto& o : ops)
        if (o.enabled && o.tool >= 0 && std::find(ids.begin(), ids.end(), tools[o.tool].id) == ids.end()) ids.push_back(tools[o.tool].id);
    return (int)ids.size();
}

bool AppState::update_design() {
    design.reset();
    design_error.clear();
    if (design_path.empty()) return false;
    try {
        design = std::make_unique<z1::Design>(z1::load_design(design_path));
        z1::place_design(*design, L, W, design_placement == 1 ? "origin" : "centre");
        return true;
    } catch (const std::exception& e) {
        design_error = e.what();
        return false;
    }
}

bool AppState::fit_stock_to_design(double margin) {
    if (design_path.empty()) return false;
    try {
        z1::Design d = z1::load_design(design_path);
        L = std::ceil(d.x1 - d.x0 + 2 * margin);
        W = std::ceil(d.y1 - d.y0 + 2 * margin);
        return true;
    } catch (const std::exception& e) {
        design_error = e.what();
        return false;
    }
}

bool AppState::fit_stock_to_model() {
    if (model_path.empty()) return false;
    try {
        if (is_rotary()) {
            const z1::RotarySizes q = z1::rotary_sizes(build_job(), z1::rotary_model(build_job(), raw_mesh()));
            L = q.L;
            W = H = q.D;
            return true;
        }
        z1::Mesh m = *raw_mesh();
        z1::apply_model_transform(m, xf);
        xf.ox = xf.oy = 0;
        double mx = m.bmax.x - m.bmin.x, my = m.bmax.y - m.bmin.y, mz = m.bmax.z - m.bmin.z;
        // the model + the border on every side (hand-cut tolerance, clamp room), rounded up to whole mm
        // (the border is then margin .. margin + 0.5 mm per side); the model is centred
        // per axis; an axis whose model already has a border gets none (the stock = the model there)
        double mgx = border_x ? 0.0 : std::clamp(margin_x_setting, 0.0, 10.0);
        double mgy = border_y ? 0.0 : std::clamp(margin_y_setting, 0.0, 10.0);
        {  // a part that is cut out needs room for the bit and a frame that holds it
            double bx = 0, by = 0;
            H = std::ceil(mz) + (is_two() ? 2.0 : 1.0);
            cutout_border(bx, by);
            mgx = std::max(mgx, bx);
            mgy = std::max(mgy, by);
        }
        L = std::ceil(mx + 2 * mgx - 1e-9);
        W = std::ceil(my + 2 * mgy - 1e-9);
        H = std::ceil(mz) + (is_two() ? 2.0 : 1.0);  // 1 mm under the model so the cut never reaches the spoilboard (two sides: 1 mm on both)
        stock_margin_x = (L - mx) / 2;
        stock_margin_y = (W - my) / 2;
        stock_margin = std::fabs(mgx - mgy) < 1e-9 ? mgx : NAN;
        fit_L = L;
        fit_W = W;
        return true;
    } catch (const std::exception& e) {
        scene_error = e.what();
        return false;
    }
}

int AppState::cutout_index() const {
    for (int i = 0; i < (int)ops.size(); ++i)
        if (ops[i].type == z1::OpType::Cutout) return i;
    return -1;
}

void AppState::add_op_before_cutout(const OpUI& op, int* at) {
    const int c = op.type == z1::OpType::Cutout ? -1 : cutout_index();
    const int k = c < 0 ? (int)ops.size() : c;
    ops.insert(ops.begin() + k, op);
    if (at) *at = k;
}

void AppState::cutout_border(double& bx, double& by) const {
    bx = by = 0;
    if (is_two()) { z1::two_border(two_job(), bx, by); return; }
    const int c = cutout_index();
    if (c < 0 || !ops[c].enabled || job_type != JobType::Relief3D) return;
    z1::cutout_border_needed(build_job(), bx, by);
}

bool AppState::stock_fits_cutout() const {
    double bx = 0, by = 0;
    cutout_border(bx, by);
    if (!(bx > 0) || !scene) return true;
    // the board may come up short on one side only: half the need plus the tolerance is what each side really has to have, but the simple rule
    // (the full border everywhere) is what Fit to model gives, so that is what is asked for
    return scene->fx0 >= bx - 0.01 && scene->fy0 >= by - 0.01 && L - scene->fx1 >= bx - 0.01 && W - scene->fy1 >= by - 0.01;
}

int AppState::tool_number(int op_index) const {
    std::map<std::string, int> tnum;
    for (int i = 0; i < (int)ops.size(); ++i) {
        const OpUI& u = ops[i];
        if (!u.enabled || u.tool < 0) { if (i == op_index) return 0; continue; }
        const std::string& id = tools[u.tool].id;
        if (!tnum.count(id)) { int n = (int)tnum.size() + 1; tnum[id] = n; }
        if (i == op_index) return tnum[id];
    }
    return 0;
}

std::string AppState::op_signature(const OpUI& u) const {
    char b[512];
    std::snprintf(b, sizeof b, "%d|%d|%s|%g|%g|%g|%g|%g|%g|%g|%d|%d|%d|%g|%d|%d|%g|%g|%g|%g|%g|", (int)u.type, (int)u.enabled,
                  u.tool >= 0 ? tools[u.tool].id.c_str() : "-", u.rpm, u.feed, u.plunge, u.stepdown, u.stepover, u.leave,
                  u.scallop, (int)u.refuse_reach, u.angle, (int)u.side, u.depth, (int)u.climb, u.tabs, u.tab_width, u.tab_height, u.peck,
                  u.ramp_angle, u.chamfer_width);
    std::string s = b;
    if (u.type == z1::OpType::Cutout) s += "co" + num_text(u.frame_min) + (u.clear_edge ? "e|" : "|");
    if (u.type == z1::OpType::Thread) s += "th" + std::to_string(u.passes) + "," + num_text(u.thread_fit) + "|";
    if (u.follow_surface) s += "fs|";
    s += "sp" + std::to_string(u.speed) + "|" + (u.chain ? "" : "nc|");
    if (u.air) s += "air" + std::to_string(u.air) + "|";  // 
    for (int id : u.shapes) s += std::to_string(id) + ",";
    return s;
}

std::string AppState::setup_signature(int for_side) const {
    if (for_side < 0) for_side = side;
    char b[1024];
    std::string ko;
    for (auto& k : machine.keepouts) {
        char kb[160];
        std::snprintf(kb, sizeof kb, "|%g,%g,%g,%g,%g", k.x0, k.x1, k.y0, k.y1, k.z_top);
        ko += kb;
    }
    std::snprintf(b, sizeof b, "%s|%g|%g|%g|%d|%d|%g|%g%s", model_path.c_str(), L, W, H, placement, outside, stock_x, stock_y, ko.c_str());
    std::string r = std::string(b) + "|" + design_path + "|" + std::to_string(design_placement) + "|" + xf.key();
    r += "|sp" + std::to_string(speed) + (finish_clip ? "c" : "n") + std::to_string(handcut_tol) + (handcut_x ? "x" : "") + (handcut_y ? "y" : "");
    // air, Speed Mode hold, the stock-outline switch, the bracket and the calibrated reach
    r += std::string("|r8") + (air_in_file ? "a" : "") + (speed_rough_hold ? "h" : "") + (reach_stock_error ? "e" : "") + (bracket_on ? "b" : "");
    // the reach warning switch and the origin from the machine change the checks
    r += std::string("|r9") + (reach_warn ? "w" : "") + (place_cert() == z1::PlaceCert::Machine ? "m" + std::to_string(machine_origin.wx()) + "," +
                                                                                                    std::to_string(machine_origin.wy())
                                                                                              : std::string());
    {
        char rb[200];
        std::snprintf(rb, sizeof rb, "|anc%g,%g,%g", machine.bracket.anchor_mx, machine.bracket.anchor_my, machine.reach.plate_tol);
        r += rb;
    }
    r += std::string("|gc") + (gcode.merge ? "m" : "") + (gcode.short_markers ? "s" : "") + (gcode.crlf ? "c" : "") + (gcode.modal_motion ? "M" : "") +
         (gcode.no_spaces ? "N" : "") + (gcode.no_leading_zero ? "Z" : "");
    if (is_two()) {
        char q[200];
        std::snprintf(q, sizeof q, "|two%d,%d,%g,%g,%d,%g,%g", for_side, two.turn, two.web, two.top, (int)two.pins, two.pin_d, two.pin_depth);
        r += q;
        if (for_side == 1)  // it starts on what the first side leaves
            for (auto& o : face_ops(0)) r += "{" + op_signature(o) + "}";
        else                // the dowel holes are made with the cut-out's bit
            for (auto& o : face_ops(1)) if (two.pins && o.type == z1::OpType::Cutout) r += "{" + op_signature(o) + "}";
    }
    if (is_rotary()) {
        char q[200];
        std::snprintf(q, sizeof q, "|rot%d%d%d,%g,%g,%g,%g,%g", (int)rotary.square, (int)rotary.reversed, (int)rotary.direction_tested, rotary.neck_d, rotary.trench, rotary.stub, rotary.chuck_d, rotary.tail_d);
        r += q;
    }
    r += "|o" + std::to_string((int)origin.corner) + std::to_string((int)origin.z_bed);
    r += "|r" + z1::routines_to_json(routines);
    for (auto& c : clamps) {
        std::snprintf(b, sizeof b, "|c%g,%g,%g,%g,%g", c.x0, c.x1, c.y0, c.y1, c.z_top);
        r += b;
    }
    return r;
}

bool AppState::tool_fits(const OpUI& op, int t) const {
    if (t < 0 || t >= (int)tools.size()) return false;
    const std::string& ty = tools[t].type;
    switch (op.type) {
        case z1::OpType::Roughing: return ty == "flat";
        case z1::OpType::Finishing: return ty == "flat" || ty == "ball" || ty == "vbit" || ty == "chamfer";
        case z1::OpType::Detail: return ty == "ball" || ty == "vbit";
        case z1::OpType::Cutout: return ty == "flat";
        case z1::OpType::Contour: return ty == "flat" || ty == "ball" || ty == "vbit" || ty == "chamfer";
        case z1::OpType::Pocket: return ty == "flat" || ty == "ball";
        case z1::OpType::Drill: return ty == "drill" || ty == "flat";
        case z1::OpType::Thread: return ty == "thread_mill";
        case z1::OpType::Engrave: return ty == "vbit" || ty == "chamfer" || ty == "flat" || ty == "ball";
        case z1::OpType::Chamfer:
        case z1::OpType::VCarve: return ty == "vbit" || ty == "chamfer";
    }
    return false;
}

static bool metal_material(const std::string& m) {
    std::string s;
    for (char c : m) s += (char)std::tolower((unsigned char)c);
    for (const char* k : {"alumin", "brass", "copper", "steel", "titanium", "bronze"})
        if (s.find(k) != std::string::npos) return true;
    return false;
}

bool AppState::same_bit(int a, int b) const {
    if (a == b) return true;
    if (a < 0 || b < 0) return false;
    return !tools[a].makera_id.empty() && tools[a].makera_id == tools[b].makera_id;
}

std::vector<int> AppState::recommend(const OpUI& op, int n) const {
    const std::string mat = materials[std::max(0, material)];
    const bool metal = metal_material(mat);
    // hole size for drilling: the most common circle among the op's shapes
    double hole = 0;
    if ((op.type == z1::OpType::Drill || op.type == z1::OpType::Thread) && design) {
        std::map<long, int> cnt;
        for (int id : op.shapes)
            if (const z1::Shape2* s = z1::find_shape(*design, id))
                if (s->circle) ++cnt[std::lround(s->r * 200)];
        int best = 0;
        for (auto& kv : cnt)
            if (kv.second > best) { best = kv.second; hole = kv.first / 100.0; }
    }
    std::vector<std::pair<double, int>> c;
    for (int i = 0; i < (int)tools.size(); ++i) {
        if (!tool_fits(op, i)) continue;
        const auto& t = tools[i];
        z1::Operation probe;
        probe.tool_id = t.id;
        if (!z1::fill_from_preset(base, probe, mat)) continue;  // Makera has no preset for this bit in this material
        if (metal && !t.metal) continue;
        const double d = t.diameter;
        double sc = 0;
        switch (op.type) {
            case z1::OpType::Roughing: sc = -std::fabs(d - 3.175) + (t.flute >= 6 ? 0.5 : 0); break;
            case z1::OpType::Finishing:
            case z1::OpType::Detail:
                if (t.type == "vbit") sc = 3 - 2 * std::fabs(t.tip - 0.25) - std::fabs(t.angle - 30) / 30;
                else if (t.type == "ball") sc = 2 - d / 4;
                else sc = -1;
                break;
            case z1::OpType::Contour:
            case z1::OpType::Cutout:
            case z1::OpType::Pocket:
                sc = -std::fabs(d - 3.175) + (t.flute >= op_depth(op) ? 1 : -2) + (t.type == "flat" ? 0.5 : 0);
                break;
            case z1::OpType::Drill:
                sc = hole > 0 ? -4 * std::fabs(d - hole) : -std::fabs(d - 3.175);
                sc += t.type == "drill" ? 1 : 0;
                sc += t.flute >= op.depth ? 0.5 : -1;
                break;
            case z1::OpType::Thread: sc = hole > 0 ? -std::fabs(d - hole) : 0; break;
            case z1::OpType::Engrave:
                sc = (t.type == "vbit" ? 2 : 0) - t.tip * 2 - std::fabs(t.angle - 30) / 60;
                break;
            case z1::OpType::Chamfer: sc = (t.type == "chamfer" ? 3 : 1) - std::fabs(t.angle - 90) / 90; break;
            case z1::OpType::VCarve: sc = 2 - std::fabs(t.angle - 30) / 60 - t.tip; break;
        }
        if (t.own_entry && (t.measured || !t.makera_id.empty())) sc += 0.35;  // your own entry for this bit
        c.push_back({sc, i});
    }
    std::stable_sort(c.begin(), c.end(), [](auto& a, auto& b) { return a.first > b.first; });
    std::vector<int> out;
    std::vector<std::string> seen;  // one entry per physical bit (Makera id)
    for (auto& kv : c) {
        const std::string& mid = tools[kv.second].makera_id;
        if (!mid.empty() && std::find(seen.begin(), seen.end(), mid) != seen.end()) continue;
        if (!mid.empty()) seen.push_back(mid);
        out.push_back(kv.second);
        if ((int)out.size() >= n) break;
    }
    return out;
}

bool AppState::apply_preset(OpUI& op) {
    if (op.tool < 0 || op.tool >= (int)tools.size()) return false;
    z1::Operation o;
    o.tool_id = tools[op.tool].id;
    o.rpm = op.rpm; o.feed = op.feed; o.plunge_feed = op.plunge;
    o.stepdown = op.stepdown; o.stepover = op.stepover;
    if (!z1::fill_from_preset(base, o, materials[std::max(0, material)])) return false;
    op.rpm = o.rpm; op.feed = o.feed; op.plunge = o.plunge_feed;
    op.stepdown = o.stepdown; op.stepover = o.stepover;
    return true;
}

const z1::Mesh* AppState::raw_mesh() {
    if (model_path.empty()) return nullptr;
    if (!m_raw || m_raw_path != model_path) {
        m_raw = std::make_shared<z1::Mesh>(z1::load_stl(model_path));
        m_raw_path = model_path;
    }
    return m_raw.get();
}

bool AppState::model_exceeds_stock() const {
    if (!scene) return false;
    const double e = 0.01;
    if (is_rotary()) return rotary_sz.part_r > W / 2 + 1e-6 || rotary_sz.x0 < rotary_sz.trench + rotary_sz.stub - 1e-6;
    return scene->fx0 < -e || scene->fy0 < -e || scene->fx1 > L + e || scene->fy1 > W + e;
}

void AppState::scale_model_to_fit_stock() {
    const z1::Mesh* raw = raw_mesh();
    if (!raw) return;
    z1::Mesh m = *raw;
    z1::ModelTransform t = xf;
    t.scale = 1; t.scale_z = 1; t.ox = t.oy = 0;
    z1::apply_model_transform(m, t);
    double mw = m.bmax.x - m.bmin.x, mh = m.bmax.y - m.bmin.y, mz = m.bmax.z - m.bmin.z;
    if (mw <= 0 || mh <= 0) return;
    if (is_rotary()) {  // the circle it turns in, and the room at both ends
        const double r = rotary_sz.part_r / std::max(1e-9, xf.scale);
        const double k = std::min((L - 2 * (rotary_sz.trench + rotary_sz.stub)) / mw, W / (2 * r));
        if (k > 0) xf.scale = xf.scale_z = std::floor(k * 1000) / 1000;
        return;
    }
    double s = std::min(L / mw, W / mh);
    s = std::floor(s * 1000) / 1000;  // 0.1 % steps, never larger than the stock
    xf.scale = s;
    if (link_height) xf.scale_z = s;
    if (mz * xf.scale_z > H) xf.scale_z = std::floor(H / mz * 1000) / 1000;  // the relief must fit in the stock's height
    xf.ox = xf.oy = 0;
}

bool AppState::update_scene() {
    scene.reset();
    scene_error.clear();
    ++scene_version;
    if (model_path.empty()) return false;
    try {
        if (is_rotary()) {  // round its own middle line, in the stock's box (axis at W/2, -H/2)
            H = W;
            xf.ox = xf.oy = 0;
            stock_x = rotary.axis_plate_x;
            stock_y = rotary.axis_plate_y - W / 2;
            const z1::Job j = build_job();
            auto sc = std::make_unique<z1::Scene>();
            sc->model = z1::rotary_model(j, raw_mesh());
            rotary_sz = z1::rotary_sizes(j, sc->model);
            sc->model.translate({0, W / 2, -H / 2});
            sc->model.compute_bounds();
            sc->L = L; sc->W = W; sc->H = H;
            sc->dx = sc->fx0 = sc->model.bmin.x; sc->dy = sc->fy0 = sc->model.bmin.y; sc->dz = sc->model.bmin.z;
            sc->fx1 = sc->model.bmax.x; sc->fy1 = sc->model.bmax.y;
            scene = std::move(sc);
            return true;
        }
        if (is_two()) {  // the side on show: the board as it lies on the machine then
            z1::Mesh m = *raw_mesh();
            z1::apply_model_transform(m, xf);
            m.compute_bounds();
            two_size[0] = m.bmax.x - m.bmin.x;
            two_size[1] = m.bmax.y - m.bmin.y;
            two_size[2] = m.bmax.z - m.bmin.z;
            const z1::Job j = build_job();
            scene = std::make_unique<z1::Scene>(z1::build_scene(model_path, L, W, H, j.placement, true, j.transform, raw_mesh(), true));
            return true;
        }
        scene = std::make_unique<z1::Scene>(z1::build_scene(model_path, L, W, H, kPlacement[placement], outside == 0, xf, raw_mesh(), true));
        return true;
    } catch (const std::exception& e) {
        scene_error = e.what();
        return false;
    }
}

z1::Job AppState::build_job(int up_to_op) const {
    z1::Job j = build_list(ops, up_to_op);
    if (!is_two() || !(two_size[2] > 0)) return j;
    j.kind = "cnc3d";
    for (auto& o : j.ops) o.face = side;
    return z1::side_job(j, side, nullptr, nullptr, two_size);
}

z1::Job AppState::two_job() const {
    z1::Job j = build_list(face_ops(0), -1);
    const z1::Job b = build_list(face_ops(1), -1);
    j.kind = "cnc3d";
    for (auto& o : j.ops) o.face = 0;
    for (auto o : b.ops) { o.face = 1; j.ops.push_back(o); }
    return j;
}

void AppState::set_side(int s) {
    if (!is_two() || s == side) return;
    std::swap(ops, side_ops);
    side = s;
}

void AppState::follow_first_side() {
    if (!is_two() || side != 0) return;
    for (auto& o : side_ops) {
        if (!o.auto_bit) continue;
        if (o.type == z1::OpType::Cutout) {
            const std::string k = rec_key(o);
            if (k == o.auto_key || !scene) continue;
            if (auto rv = recommendation_now(o)) { apply_view(o, *rv); o.auto_key = k; }
            continue;
        }
        for (auto& a : ops)
            if (a.type == o.type && a.tool >= 0) {
                if (o.auto_key == a.auto_key && o.tool == a.tool) break;
                const std::string name = o.name;
                const bool on = o.enabled;
                o = a;
                o.name = name;
                o.enabled = on;
                o.auto_bit = true;
                break;
            }
    }
}

std::string AppState::other_side_problem() const {
    if (!is_two()) return {};
    const std::string who = side == 0 ? "the second side" : "the first side";
    if (!result || !result->other || !result->two) return who + " is not calculated";
    const Result& o = *result->other;
    bool same = o.setup_signature == setup_signature(1 - side) && o.op_signatures.size() == side_ops.size();
    for (size_t i = 0; same && i < side_ops.size(); ++i) same = o.op_signatures[i] == op_signature(side_ops[i]);
    if (!same) return "settings changed after calculating (" + who + ")";
    const auto& P = result->two->pins;
    if (P && P->verdict != "PASS" && P->verdict != "UNCHECKED") return "the dowel holes: " + P->verdict;
    if (o.pipe.verdict != "PASS" && o.pipe.verdict != "UNCHECKED") return who + ": " + o.pipe.verdict;
    return {};
}

z1::Job AppState::build_list(const std::vector<OpUI>& ops, int up_to_op) const {
    z1::Job job = base;
    job.name = job_name;
    job.L = L; job.W = W; job.H = H;
    job.model = model_path;
    job.placement = kPlacement[placement];
    job.transform = xf;
    job.outside_stock_top = outside == 0;
    job.material_name1 = "Wood";
    job.material_name2 = materials[std::max(0, material)];
    job.machine_file = machine_file;
    job.machine = machine;
    job.stock_x = stock_x;
    job.stock_y = stock_y;
    job.bracket_on = bracket_on && !machine_file.empty() && machine.bracket.defined;
    job.kind = is_2d() ? "cnc2d" : is_rotary() ? "rotary4" : "relief3d";
    job.rotary = rotary;
    job.two = two;
    if (is_rotary()) job.H = W;
    job.design = design_path;
    job.design_placement = design_placement == 1 ? "origin" : "centre";
    job.origin = origin;
    job.routines = routines;
    job.clamps = clamps;
    job.stock_margin = margin_now();
    job.margin_x = margin_now_x();
    job.margin_y = margin_now_y();
    job.border_x = border_x;
    job.border_y = border_y;
    job.handcut_x = handcut_x;
    job.handcut_y = handcut_y;
    if (!std::isfinite(job.stock_margin) && std::isfinite(job.margin_x) && std::isfinite(job.margin_y))
        job.stock_margin = std::min(job.margin_x, job.margin_y);
    job.finish_clip = finish_clip;
    job.gcode = gcode;
    job.handcut_tol = handcut_tol;
    job.speed = speed;
    job.air_in_file = air_in_file;
    job.speed_rough_hold = speed_rough_hold;
    job.reach_stock_error = reach_stock_error;
    job.reach_warn = reach_warn;
    job.front_snap = front_snap;
    job.machine_origin = machine_origin;
    job.use_machine_origin = use_machine_origin;
    job.ops.clear();
    std::map<std::string, int> tnum;  // one T number per distinct bit, in order of first use
    for (int oi = 0; oi < (int)ops.size(); ++oi) {
        if (up_to_op >= 0 && oi > up_to_op) break;
        const OpUI& u = ops[oi];
        if (!u.enabled || !ready(u)) continue;
        z1::Operation o;
        o.type = u.type;
        o.name = u.name;
        o.tool_id = tools[u.tool].id;
        if (!tnum.count(o.tool_id)) { int n = (int)tnum.size() + 1; tnum[o.tool_id] = n; }
        o.tool_number = tnum[o.tool_id];
        o.rpm = u.rpm; o.feed = u.feed; o.plunge_feed = u.plunge;
        o.stepdown = u.stepdown; o.stepover = u.stepover; o.stock_to_leave = u.leave;
        o.scallop = (z1::is_finish(u.type) && u.scallop > 0) ? u.scallop : NAN;
        o.on_reach_refuse = u.refuse_reach;
        o.angle = u.angle;
        o.side = u.side; o.depth = op_depth(u); o.frame_min = u.frame_min; o.clear_edge = u.clear_edge; o.shapes = u.shapes; o.climb = u.climb;
        o.tabs = u.tabs; o.tab_width = u.tab_width; o.tab_height = u.tab_height; o.peck = u.peck;
        o.ramp_angle = u.ramp_angle; o.chamfer_width = u.chamfer_width;
        o.follow_surface = u.follow_surface && u.type == z1::OpType::Engrave && !is_2d();
        o.speed = u.speed;
        o.air = u.air;  // 
        o.chain = u.chain || u.type == z1::OpType::Detail;
        // slope-aware rows to the quality's ridge, the preset cap, staying inside the stock, the run order
        o.slope_aware = u.slope_aware;
        o.ridge = u.ridge > 0 ? u.ridge : z1::quality_ridge(std::clamp(u.quality, 0, 2));
        o.preset_cap = u.preset_cap;
        o.inside_stock = u.inside_stock;
        o.order_runs = u.order_runs;
        if (z1::is_finish(u.type)) {
            z1::Operation tmp;
            tmp.tool_id = o.tool_id;
            if (z1::fill_from_preset(job, tmp, job.material_name2)) o.preset_stepover = tmp.stepover;
        }
        if (o.type == z1::OpType::Engrave) o.side = z1::Side::On;
        if (o.type == z1::OpType::VCarve || o.type == z1::OpType::Thread) o.stepdown = 1e9;
        if (o.type == z1::OpType::Thread) { o.passes = u.passes; o.thread_fit = u.thread_fit; }
        job.ops.push_back(o);
    }
    return job;
}

void AppState::cancel() {
    m_cancelled = true;
    z1::cancel_flag() = true;
}

// The file's moves for the viewer, and which toolpath of the list each toolpath of the file is. an operation with nothing
// left to cut is not in the file, so the names follow the file.
static void read_back(Result& res, const z1::Job& job, const std::vector<int>& job_op, const z1::ParseEnv& penv) {
    if (res.gcode.moves.empty() && !res.pipe.gcode.empty()) res.gcode = z1::parse_gcode(res.pipe.gcode, job.name + ".nc", &penv);
    res.op_names.clear();
    size_t k = 0;  // the file's toolpaths are the job's, in order, some left out
    for (auto& p : res.pipe.paths) {
        res.op_names.push_back("[T" + std::to_string(p->op.tool_number) + "] " + p->op.name);
        size_t q = k;
        while (q < job.ops.size() && (job.ops[q].name != p->op.name || job.ops[q].type != p->op.type || job.ops[q].tool_number != p->op.tool_number)) ++q;
        const bool found = q < job.ops.size() && q < job_op.size();
        res.path_op.push_back(found ? job_op[q] : -1);
        if (found) k = q + 1;
    }
}

void AppState::start_generate(int up_to_op, bool check) {
    if (m_running.load()) return;
    if (m_worker.joinable()) m_worker.join();
    generate_error.clear();
    z1::cancel_flag() = false;
    if (is_two()) up_to_op = -1;  // the second side starts on what the whole first side leaves
    z1::Job job = is_two() ? two_job() : build_job(up_to_op);
    if (is_2d() && job.design.empty()) { generate_error = "Choose a design (SVG) first."; return; }
    if (!is_2d() && job.model.empty()) { generate_error = "Choose a model first."; return; }
    for (auto& o : job.ops)
        if (!is_2d() && z1::is_2d(o.type) && o.type != z1::OpType::Cutout && job.design.empty()) {
            generate_error = o.name + " works on a design: choose a design (SVG or DXF) in step 1 first.";
            return;
        }
    if (!machine_file.empty() && tool_count() > machine.max_tool_number) {
        generate_error = "This job uses " + std::to_string(tool_count()) + " bits; T numbers above T" + std::to_string(machine.max_tool_number) +
                         " are refused by Makera's sender.";
        return;
    }
    const z1::ParseEnv penv = parse_env();
    if (job.ops.empty()) { generate_error = "Add at least one enabled operation with a bit."; return; }
    for (auto& o : job.ops)
        if (o.feed > job.max_feed || o.plunge_feed > job.max_feed) {
            generate_error = "Feed above the Z1 maximum (" + std::to_string((int)job.max_feed) + " mm/min) in " + o.name;
            return;
        }
    std::vector<std::string> names;
    for (auto& o : job.ops) names.push_back("[T" + std::to_string(o.tool_number) + "] " + o.name);
    const int n_included = up_to_op < 0 ? (int)ops.size() : std::min((int)ops.size(), up_to_op + 1);
    std::vector<std::string> sigs;
    for (int i = 0; i < n_included; ++i) sigs.push_back(op_signature(ops[i]));
    const std::string setup_sig = setup_signature();
    std::vector<int> job_op;  // job.ops[k] is ops[job_op[k]] (toolpaths that are off or have no bit are not in the job)
    for (int i = 0; i < n_included; ++i)
        if (ops[i].enabled && ready(ops[i])) job_op.push_back(i);
    const int epoch = job_epoch;
    {
        std::lock_guard<std::mutex> lk(m_mx);
        m_log.clear();
        m_log.push_back("starting...");
    }
    m_cancelled = false;
    m_running = true;
    override_reason.clear();
    if (is_two()) {
        std::shared_ptr<Result> r[2];
        std::vector<int> index[2];
        for (int f = 0; f < 2; ++f) {
            r[f] = std::make_shared<Result>();
            r[f]->setup_signature = setup_signature(f);
            r[f]->ops_included = (int)face_ops(f).size();
            r[f]->epoch = epoch;
            for (int i = 0; i < (int)face_ops(f).size(); ++i) {
                const OpUI& u = face_ops(f)[i];
                r[f]->op_signatures.push_back(op_signature(u));
                if (u.enabled && ready(u)) index[f].push_back(i);
            }
        }
        m_worker = std::thread([this, job = std::move(job), check, penv, r0 = r[0], r1 = r[1], i0 = index[0], i1 = index[1], shown = side]() {
            const std::shared_ptr<Result> r[2] = {r0, r1};
            const auto t0 = std::chrono::steady_clock::now();
            try {
                auto T = std::make_shared<z1::TwoSidedResult>(z1::run_twosided(job, 0, [this](const std::string& line) {
                    std::lock_guard<std::mutex> lk(m_mx);
                    m_log.push_back(line);
                }, job.name, m_side_cache, check));
                for (int f = 0; f < 2; ++f) {
                    r[f]->two = T;
                    r[f]->job = *T->jobs[f];
                    r[f]->pipe = *T->side[f];
                    if (T->verdict == "REFUSED" && r[f]->pipe.verdict != "REFUSED" && !r[f]->pipe.guard_ran) { r[f]->pipe.verdict = "REFUSED"; r[f]->pipe.refusal = T->refusal; }
                    r[f]->ops_reused = m_side_cache[f].ops_reused;
                    r[f]->ops_built = m_side_cache[f].ops_built;
                    r[f]->guard_reused = m_side_cache[f].guard_reused;
                    read_back(*r[f], r[f]->job, f ? i1 : i0, penv);
                }
            } catch (const std::exception& e) {
                for (auto& q : r) { q->pipe.verdict = "ERROR"; q->pipe.refusal = e.what(); }
            }
            for (auto& q : r) {
                q->seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                q->cancelled = m_cancelled.load();
            }
            z1::cancel_flag() = false;
            r[shown]->other = r[1 - shown];
            {
                std::lock_guard<std::mutex> lk(m_mx);
                m_log.push_back("finished: " + r[shown]->pipe.verdict);
                m_pending = r[shown];
            }
            m_running = false;
        });
        return;
    }
    m_worker = std::thread([this, job = std::move(job), names, sigs, setup_sig, n_included, check, penv, job_op, epoch]()
    {
        auto res = std::make_shared<Result>();
        res->job = job;
        const auto t0 = std::chrono::steady_clock::now();
        res->op_names = names;
        res->op_signatures = sigs;
        res->setup_signature = setup_sig;
        res->ops_included = n_included;
        res->epoch = epoch;
        try {
            res->pipe = z1::run_pipeline(job, 0, [this](const std::string& line)
            {
                std::lock_guard<std::mutex> lk(m_mx);
                m_log.push_back(line);
            }, job.name + ".nc", &m_cache, check);
            res->ops_reused = m_cache.ops_reused;
            res->ops_built = m_cache.ops_built;
            res->guard_reused = m_cache.guard_reused;
            if (res->pipe.rotary) res->gcode = res->pipe.rotary->view;  // the moves as seen on the part
            else if (!res->pipe.gcode.empty()) res->gcode = z1::parse_gcode(res->pipe.gcode, job.name + ".nc", &penv);
            if (!res->pipe.paths.empty()) read_back(*res, job, job_op, penv);
        } catch (const std::exception& e) {
            res->pipe.verdict = "ERROR";
            res->pipe.refusal = e.what();
        }
        res->seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        res->cancelled = m_cancelled.load();
        z1::cancel_flag() = false;  // it stopped this calculation only: an export or a preview made next is not cancelled with it
        {
            std::lock_guard<std::mutex> lk(m_mx);
            m_log.push_back("finished: " + res->pipe.verdict);
            m_pending = res;
        }
        m_running = false;
    });
}

void AppState::start_check_file(const std::string& nc, const std::string& model, const std::string& library) {
    if (m_running.load()) return;
    if (m_worker.joinable()) m_worker.join();
    generate_error.clear();
    z1::cancel_flag() = false;
    z1::GuardOptions go;
    go.gcode = nc;
    go.model = model;
    go.library = library.empty() ? base.tool_library : library;
    go.threads = 0;
    go.max_list = 30;
    go.probe_tip = routines.probe_tip;
    if (!machine_file.empty()) {
        go.use_machine = true;
        go.machine = machine;
        go.stock_x = stock_x;
        go.stock_y = stock_y;
        go.clamps = clamps;
        // reach with the placement's tolerance
        go.against_bracket = against_bracket();
        go.reach_tol = z1::reach_tol(machine, go.against_bracket);
        go.stock_outline_error = reach_stock_error;
        go.cert = place_cert();  // an outside file is checked for the same placement, warnings by eye
        go.reach_soft = reach_warn && go.cert == z1::PlaceCert::Eye;
        if (go.cert == z1::PlaceCert::Machine) go.reach_tol = 0;
    }
    const z1::ParseEnv penv = z1::guard_parse_env(go);
    {
        std::lock_guard<std::mutex> lk(m_mx);
        m_log.clear();
        m_log.push_back("checking " + nc + "...");
    }
    m_cancelled = false;
    m_running = true;
    m_worker = std::thread([this, go, penv, nc, epoch = job_epoch]() {
        auto res = std::make_shared<Result>();
        const auto t0 = std::chrono::steady_clock::now();
        res->external = nc;
        res->epoch = epoch;
        res->setup_signature = "external:" + nc;
        try {
            std::ifstream f(nc, std::ios::binary);
            std::stringstream ss;
            ss << f.rdbuf();
            res->pipe.gcode = ss.str();
            res->pipe.guard = z1::run_guard(go);
            res->pipe.guard_ran = true;
            res->pipe.guard_options = go;
            res->pipe.verdict = res->pipe.guard.verdict;
            res->gcode = z1::parse_gcode(res->pipe.gcode, nc, &penv);
            for (auto* tp : res->gcode.all("TOOLPATH")) {
                const auto it = tp->kv.find("name");
                res->pipe.op_names.push_back(it == tp->kv.end() ? std::string("toolpath") : it->second);
            }
            res->op_names = res->pipe.op_names;
            res->pipe.refusal = z1::text_summary(res->pipe.guard, go);
        } catch (const std::exception& e) {
            res->pipe.verdict = "ERROR";
            res->pipe.refusal = e.what();
        }
        res->seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        res->cancelled = m_cancelled.load();
        z1::cancel_flag() = false;  // it stopped this calculation only: an export or a preview made next is not cancelled with it
        {
            std::lock_guard<std::mutex> lk(m_mx);
            m_log.push_back("finished: " + res->pipe.verdict);
            m_pending = res;
        }
        m_running = false;
    });
}

std::string AppState::progress() {
    std::lock_guard<std::mutex> lk(m_mx);
    return m_log.empty() ? std::string() : m_log.back();
}

std::vector<std::string> AppState::progress_log() {
    std::lock_guard<std::mutex> lk(m_mx);
    return m_log;
}

bool AppState::take_result(std::shared_ptr<Result>& out) {
    std::lock_guard<std::mutex> lk(m_mx);
    if (!m_pending) return false;
    out = std::move(m_pending);
    m_pending.reset();
    return true;
}

// ---- files ---------------------------------------------------------------------------------

static std::string num(double v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.6g", v);
    return b;
}
std::string num_text(double v) { return num(v); }

std::string AppState::job_text() const {
    std::ostringstream s;
    s << "{\n  \"_about\": \"Burin job (also runs with: burin-cli JOB.json --out PREFIX)\",\n";
    s << "  \"name\": \"" << z1::json_escape(job_name) << "\",\n";
    s << "  \"job_type\": \"" << job_type_info(job_type).key << "\",\n";
    s << "  \"stock\": {\"length\": " << num(L) << ", \"width\": " << num(W) << ", \"height\": " << num(H);
    if (std::isfinite(margin_now())) s << ", \"margin\": " << num(margin_now());
    if (std::isfinite(margin_now_x()) && std::isfinite(margin_now_y()) && std::fabs(margin_now_x() - margin_now_y()) > 1e-9)
        s << ", \"margin_x\": " << num(margin_now_x()) << ", \"margin_y\": " << num(margin_now_y());
    if (border_x) s << ", \"border_x\": true";
    if (border_y) s << ", \"border_y\": true";
    if (margin_x_setting != 2.5 || margin_y_setting != 2.5)
        s << ", \"margin_x_setting\": " << num(margin_x_setting) << ", \"margin_y_setting\": " << num(margin_y_setting);
    s << "},\n";
    if (!handcut_x || !handcut_y) s << "  \"handcut_axes\": \"" << (handcut_x ? "x" : "") << (handcut_y ? "y" : "") << "\",\n";
    if (speed > 0) s << "  \"speed\": \"" << (speed == 2 ? "turbo" : "fast") << "\",\n";
    if (!finish_clip) s << "  \"finish_clip\": false,\n";
    if (air_in_file) s << "  \"air_in_file\": true,\n";
    if (!speed_rough_hold) s << "  \"speed_rough_hold\": false,\n";
    if (reach_stock_error) s << "  \"reach_stock_error\": true,\n";
    if (!reach_warn) s << "  \"reach_warn\": false,\n";
    if (!front_snap) s << "  \"front_snap\": false,\n";
    if (machine_origin.ok)
        s << "  \"machine_origin\": {\"dollar_hash\": \"" << z1::json_escape(machine_origin.text) << "\", \"use\": " << (use_machine_origin ? "true" : "false")
          << "},\n";
    s << "  \"gcode\": {\"merge\": " << (gcode.merge ? "true" : "false") << ", \"short_markers\": " << (gcode.short_markers ? "true" : "false")
      << ", \"crlf\": " << (gcode.crlf ? "true" : "false") << ", \"modal_motion\": " << (gcode.modal_motion ? "true" : "false")
      << ", \"no_spaces\": " << (gcode.no_spaces ? "true" : "false") << ", \"no_leading_zero\": " << (gcode.no_leading_zero ? "true" : "false") << "},\n";
    if (handcut_tol != 2) s << "  \"handcut_check\": " << num(handcut_tol) << ",\n";
    s << "  \"model\": \"" << z1::json_escape(model_path.empty() ? std::string() : fs::absolute(model_path).generic_string()) << "\",\n";
    if (!model_name.empty()) s << "  \"model_name\": \"" << z1::json_escape(model_name) << "\",\n";
    if (!design_name.empty()) s << "  \"design_name\": \"" << z1::json_escape(design_name) << "\",\n";
    s << "  \"placement\": \"" << kPlacement[placement] << "\",\n";
    if (!xf.identity()) {
        s << "  \"model_transform\": {\"rotate\": " << num(xf.rotate) << ", \"scale\": " << num(xf.scale) << ", \"scale_z\": " << num(xf.scale_z)
          << ", \"mirror\": " << (xf.mirror ? "true" : "false") << ", \"x\": " << num(xf.ox) << ", \"y\": " << num(xf.oy);
        if (xf.unit != 1) s << ", \"unit\": " << num(xf.unit);
        if (xf.stretch_y != 1) s << ", \"stretch_y\": " << num(xf.stretch_y);
        if (xf.oriented()) {
            s << ", \"orient\": [";
            for (int k = 0; k < 9; ++k) {
                char b[40];
                std::snprintf(b, sizeof b, "%.15g", xf.orient[k]);
                s << (k ? ", " : "") << b;
            }
            s << "]";
        }
        s << "},\n";
    }
    s << "  \"origin\": {\"corner\": \"" << z1::corner_key(origin.corner) << "\", \"z\": \"" << (origin.z_bed ? "bed" : "top") << "\"},\n";
    s << "  \"routines\": " << z1::routines_to_json(routines) << ",\n";
    if (bracket_on) s << "  \"bracket\": {\"on\": true},\n";
    if (!clamps.empty()) {
        s << "  \"clamps\": [";
        for (size_t i = 0; i < clamps.size(); ++i) {
            const auto& c = clamps[i];
            s << (i ? ", " : "") << "{\"id\": \"" << z1::json_escape(c.id) << "\", \"name\": \"" << z1::json_escape(c.name) << "\", \"x_min\": " << num(c.x0)
              << ", \"x_max\": " << num(c.x1) << ", \"y_min\": " << num(c.y0) << ", \"y_max\": " << num(c.y1)
              << ", \"z_top\": " << (std::isnan(c.z_top) ? std::string("null") : num(c.z_top)) << "}";
        }
        s << "],\n";
    }
    if (is_2d() || has_design()) {
        s << "  \"design\": \"" << z1::json_escape(design_path.empty() ? std::string() : fs::absolute(design_path).generic_string()) << "\",\n";
        s << "  \"design_placement\": \"" << (design_placement == 1 ? "origin" : "centre") << "\",\n";
    }
    if (is_rotary())
        s << "  \"rotary\": {\"square\": " << (rotary.square ? "true" : "false") << ", \"core\": " << num(rotary.neck_d) << ", \"trench\": " << num(rotary.trench)
          << ", \"stub\": " << num(rotary.stub) << ", \"chuck_diameter\": " << num(rotary.chuck_d) << ", \"tailstock_diameter\": " << num(rotary.tail_d)
          << ", \"reversed\": " << (rotary.reversed ? "true" : "false") << ", \"direction_tested\": " << (rotary.direction_tested ? "true" : "false") << "},\n";
    if (is_two()) {
        s << "  \"two_sided\": {\"turn\": \"" << (two.turn ? "left_to_right" : "front_to_back") << "\", \"line_up\": \"" << (two.pins ? "dowels" : "corner") << "\", \"web\": " << num(two.web)
          << ", \"top\": " << num(two.top) << ", \"dowel\": " << num(two.pin_d) << ", \"dowel_depth\": " << num(two.pin_depth) << "},\n";
    }
    s << "  \"outside\": \"" << (outside == 0 ? "stock_top" : "floor") << "\",\n";
    s << "  \"stock_on_bed\": {\"x\": " << num(stock_x) << ", \"y\": " << num(stock_y) << "},\n";
    if (!machine_file.empty()) s << "  \"machine\": \"" << z1::json_escape(fs::path(machine_file).generic_string()) << "\",\n";
    s << "  \"tool_library\": \"" << z1::json_escape(fs::path(base.tool_library).generic_string()) << "\",\n";
    if (!base.makera_library.empty())
        s << "  \"makera_library\": \"" << z1::json_escape(fs::path(base.makera_library).generic_string()) << "\",\n";
    if (!user_lib_path.empty() && fs::exists(user_lib_path))
        s << "  \"user_library\": \"" << z1::json_escape(fs::path(user_lib_path).generic_string()) << "\",\n";
    s << "  \"material\": {\"name1\": \"Wood\", \"name2\": \"" << z1::json_escape(materials[std::max(0, material)]) << "\"},\n";
    s << "  \"operations\": [\n";
    bool first = true;
    std::vector<std::pair<const OpUI*, int>> list;  // two sides: the first one's toolpaths first, whichever is on show
    for (int f = 0; f < (is_two() ? 2 : 1); ++f)
        for (const OpUI& u : is_two() ? face_ops(f) : ops) list.push_back({&u, f});
    for (auto& [pu, face] : list) {
        const OpUI& u = *pu;
        if (!ready(u)) continue;
        s << (first ? "" : ",\n") << "    {\"type\": \"" << z1::op_type_key(u.type) << "\", \"name\": \""
          << z1::json_escape(u.name) << (is_two() ? face ? "\", \"face\": \"second" : "\", \"face\": \"first" : "") << "\", \"enabled\": " << (u.enabled ? "true" : "false") << ", \"tool\": \""
          << z1::json_escape(tools[u.tool].id) << "\", \"rpm\": " << num(u.rpm) << ", \"feed\": " << num(u.feed)
          << ", \"plunge_feed\": " << num(u.plunge);
        if (z1::is_2d(u.type)) {
            static const char* kSide[] = {"outside", "inside", "on"};
            s << ", \"depth\": " << num(u.depth) << ", \"stepdown\": " << num(u.stepdown) << ", \"stepover\": " << num(u.stepover)
              << ", \"side\": \"" << kSide[(int)u.side] << "\", \"climb\": " << (u.climb ? "true" : "false") << ", \"tabs\": " << u.tabs
              << ", \"tab_width\": " << num(u.tab_width) << ", \"tab_height\": " << num(u.tab_height) << ", \"peck\": " << num(u.peck)
              << ", \"ramp_angle\": " << num(u.ramp_angle) << ", \"chamfer_width\": " << num(u.chamfer_width);
            if (u.follow_surface && u.type == z1::OpType::Engrave && !is_2d()) s << ", \"follow_surface\": true";
            if (u.type == z1::OpType::Cutout) s << ", \"frame\": " << num(u.frame_min) << ", \"clear_edge\": " << (u.clear_edge ? "true" : "false");
            if (u.type == z1::OpType::Thread) s << ", \"passes\": " << u.passes << ", \"fit\": " << num(u.thread_fit);
            s << ", \"shapes\": [";
            for (size_t k = 0; k < u.shapes.size(); ++k) s << (k ? ", " : "") << u.shapes[k];
            s << "]";
        } else if (u.type == z1::OpType::Roughing)
            s << ", \"stepdown\": " << num(u.stepdown) << ", \"stepover\": " << num(u.stepover) << ", \"stock_to_leave\": " << num(u.leave);
        else {
            s << ", \"stepover\": " << num(u.stepover) << ", \"on_reach\": \"" << (u.refuse_reach ? "refuse" : "limit") << "\"";
            if (u.air) s << ", \"air\": \"" << (u.air == 2 ? "auto" : "on") << "\"";  // 
            if (u.scallop > 0) s << ", \"scallop\": " << num(u.scallop);
        }
        if (!z1::is_2d(u.type)) s << ", \"angle\": " << u.angle;
        if (u.quality != 1) s << ", \"quality\": \"" << z1::quality_key((z1::Quality)u.quality) << "\"";
        if (u.speed >= 0) s << ", \"speed\": \"" << (u.speed == 2 ? "turbo" : u.speed == 1 ? "fast" : "off") << "\"";
        if (!u.chain) s << ", \"chain\": false";
        if (!u.slope_aware) s << ", \"slope_aware\": false";
        if (u.ridge > 0) s << ", \"ridge\": " << num(u.ridge);
        if (u.preset_cap) s << ", \"preset_cap\": \"" << (u.preset_cap == 1 ? "on" : "off") << "\"";
        if (!u.inside_stock) s << ", \"inside_stock\": false";
        if (!u.order_runs) s << ", \"order_runs\": false";
        if (u.fine_first) s << ", \"fine_first\": true";
        s << "}";
        first = false;
    }
    s << "\n  ]\n}\n";
    return s.str();
}

bool AppState::save_job(const std::string& path, std::string& err) {
    const std::string text = job_text();
    std::ofstream f(path, std::ios::binary);
    f << text;
    if (!f) { err = "cannot write " + path; return false; }
    job_path = path;
    m_saved_text = text;
    add_recent(path);
    return true;
}

bool AppState::load_job(const std::string& path, std::string& err) {
    try {
        const z1::Json j = z1::load_json_file(path);
        if (!apply_job_json(j, path, err)) return false;
        job_path = path;
        m_saved_text = job_text();
        add_recent(path);
        return true;
    } catch (const std::exception& e) {
        err = e.what();
        return false;
    }
}

namespace {
std::string jstr(const z1::Json& o, const char* k, const std::string& d) {
    const z1::Json* v = o.get(k);
    return v && v->t == z1::Json::T::Str ? v->str : d;
}
double jnum(const z1::Json& o, const char* k, double d) {
    const z1::Json* v = o.get(k);
    return v && v->t == z1::Json::T::Num ? v->num : d;
}
bool jbool(const z1::Json& o, const char* k, bool d) {
    const z1::Json* v = o.get(k);
    return v && v->t == z1::Json::T::Bool ? v->b : d;
}
}  // namespace

bool AppState::apply_job_json(const z1::Json& j, const std::string& path, std::string& err) {
    try {
        const auto slash = path.find_last_of("/\\");
        const std::string base_dir = slash == std::string::npos ? "" : path.substr(0, slash + 1);
        auto resolve = [&](const std::string& p) {
            const bool abs = (p.size() > 1 && p[1] == ':') || (!p.empty() && (p[0] == '/' || p[0] == '\\'));
            return (p.empty() || abs) ? p : base_dir + p;
        };
        const z1::Json* st = j.get("stock");
        if (!st) throw std::runtime_error("job: missing 'stock'");
        job_name = jstr(j, "name", "job");
        L = jnum(*st, "length", 100);
        W = jnum(*st, "width", 100);
        H = jnum(*st, "height", 10);
        // a job file keeps its stock; its margin (if it was fitted with one) stays valid until L / W change
        stock_margin = jnum(*st, "margin", NAN);
        fit_L = L;
        fit_W = W;
        margin_setting = std::isfinite(stock_margin) ? stock_margin : 2.5;
        stock_margin_x = jnum(*st, "margin_x", stock_margin);
        stock_margin_y = jnum(*st, "margin_y", stock_margin);
        border_x = jbool(*st, "border_x", false);
        border_y = jbool(*st, "border_y", false);
        margin_x_setting = jnum(*st, "margin_x_setting", std::isfinite(stock_margin_x) ? stock_margin_x : margin_setting);
        margin_y_setting = jnum(*st, "margin_y_setting", std::isfinite(stock_margin_y) ? stock_margin_y : margin_setting);
        {
            const std::string ha = jstr(j, "handcut_axes", "xy");
            handcut_x = ha.find('x') != std::string::npos;
            handcut_y = ha.find('y') != std::string::npos;
        }
        {
            const std::string sp = jstr(j, "speed", "off");
            speed = sp == "turbo" ? 2 : sp == "fast" ? 1 : 0;
            finish_clip = jbool(j, "finish_clip", true);
            air_in_file = jbool(j, "air_in_file", false);
            speed_rough_hold = jbool(j, "speed_rough_hold", true);
            reach_stock_error = jbool(j, "reach_stock_error", false);
            reach_warn = jbool(j, "reach_warn", true);
            front_snap = jbool(j, "front_snap", true);
            machine_origin = {};
            use_machine_origin = false;
            if (const z1::Json* mo = j.get("machine_origin")) {
                machine_origin = z1::parse_dollar_hash(jstr(*mo, "dollar_hash", ""));
                use_machine_origin = machine_origin.ok && jbool(*mo, "use", false);
            }
            gcode = z1::GcodeFormat();
            if (const z1::Json* gf = j.get("gcode")) {
                gcode.merge = jbool(*gf, "merge", true);
                gcode.short_markers = jbool(*gf, "short_markers", true);
                gcode.crlf = jbool(*gf, "crlf", false);  // LF unless the job says so
                gcode.modal_motion = jbool(*gf, "modal_motion", false);
                gcode.no_spaces = jbool(*gf, "no_spaces", false);
                gcode.no_leading_zero = jbool(*gf, "no_leading_zero", false);
            }
            const z1::Json* hc = j.get("handcut_check");
            handcut_tol = !hc ? 2.0 : hc->t == z1::Json::T::Bool ? (hc->b ? 2.0 : 0.0) : hc->num_or(2);
        }
        job_type = JobType::Relief3D;
        const std::string jt = jstr(j, "job_type", "relief3d");
        for (int t = 0; t < (int)JobType::COUNT; ++t)
            if (jt == job_type_info((JobType)t).key) job_type = (JobType)t;
        if (!job_type_info(job_type).available || (jt != job_type_info(job_type).key)) throw std::runtime_error("job: type '" + jt + "' is not available in this version");
        two = {};
        side = 0;
        side_ops.clear();
        if (const z1::Json* q = j.get("two_sided")) {
            two.turn = jstr(*q, "turn", "") == "left_to_right" ? 1 : 0;
            two.pins = jstr(*q, "line_up", "") == "dowels";
            two.web = std::max(0.0, jnum(*q, "web", 0));
            two.top = jnum(*q, "top", -1);
            two.pin_d = jnum(*q, "dowel", two.pin_d);
            two.pin_depth = jnum(*q, "dowel_depth", two.pin_depth);
        }
        rotary = {};
        if (const z1::Json* q = j.get("rotary")) {
            rotary.square = jbool(*q, "square", false);
            rotary.reversed = jbool(*q, "reversed", false);
            rotary.direction_tested = jbool(*q, "direction_tested", false);
            rotary.neck_d = jnum(*q, "core", 0);
            rotary.trench = jnum(*q, "trench", 0);
            rotary.stub = jnum(*q, "stub", 0);
            rotary.chuck_d = jnum(*q, "chuck_diameter", 0);
            rotary.tail_d = jnum(*q, "tailstock_diameter", 0);
        }
        model_path = resolve(jstr(j, "model", ""));
        model_name = jstr(j, "model_name", "");
        design_name = jstr(j, "design_name", "");
        design_path = resolve(jstr(j, "design", ""));
        design_placement = jstr(j, "design_placement", "centre") == "origin" ? 1 : 0;
        design.reset();
        const std::string pl = jstr(j, "placement", "top");
        placement = pl == "makera" ? 1 : (pl == "none" ? 2 : (pl == "floor" ? 3 : 0));
        xf = {};
        if (const z1::Json* t = j.get("model_transform")) {
            xf.rotate = jnum(*t, "rotate", 0);
            xf.scale = jnum(*t, "scale", 1);
            xf.scale_z = jnum(*t, "scale_z", xf.scale);
            xf.stretch_y = jnum(*t, "stretch_y", 1);
            xf.ox = jnum(*t, "x", 0);
            xf.oy = jnum(*t, "y", 0);
            xf.mirror = jbool(*t, "mirror", false);
            xf.unit = jnum(*t, "unit", 1);
            if (const z1::Json* o = t->get("orient"))
                if (o->t == z1::Json::T::Arr && o->arr.size() == 9)
                    for (int k = 0; k < 9; ++k) xf.orient[k] = o->arr[k].num_or(k % 4 == 0 ? 1 : 0);
            if (!(xf.scale > 0) || !(xf.scale_z > 0) || !(xf.stretch_y > 0) || !(xf.unit > 0))
                throw std::runtime_error("job: model_transform scales and unit must be > 0");
        }
        link_height = std::fabs(xf.scale - xf.scale_z) < 1e-12;
        origin = {};
        if (const z1::Json* o = j.get("origin")) {
            if (!z1::corner_from_key(jstr(*o, "corner", "front_left"), origin.corner))
                throw std::runtime_error("job: unknown origin corner");
            origin.z_bed = jstr(*o, "z", "top") == "bed";
        }
        clamps.clear();
        if (const z1::Json* c = j.get("clamps")) clamps = z1::keepouts_from_json(*c, "job clamps");
        routines = {};
        if (const z1::Json* r = j.get("routines")) z1::routines_from_json(*r, routines);
        bracket_on = false;  // older job files have no bracket
        if (const z1::Json* bk = j.get("bracket")) bracket_on = jbool(*bk, "on", false);
        outside = jstr(j, "outside", "stock_top") == "floor" ? 1 : 0;
        stock_x = stock_y = 0;
        if (const z1::Json* sb = j.get("stock_on_bed")) {
            stock_x = jnum(*sb, "x", 0);
            stock_y = jnum(*sb, "y", 0);
        }
        if (const z1::Json* m = j.get("material")) {
            const std::string n2 = jstr(*m, "name2", "");
            for (size_t i = 0; i < materials.size(); ++i)
                if (materials[i] == n2) material = (int)i;
        }
        ops.clear();
        if (const z1::Json* rops = j.get("operations"))
            for (auto& o : rops->arr) {
                OpUI u;
                const std::string type = jstr(o, "type", "");
                static const char* kTypes[] = {"roughing", "finishing", "contour", "pocket", "drill", "engrave", "chamfer", "vcarve", "detail", "cutout", "thread"};
                int ti = -1;
                for (int k = 0; k < (int)(sizeof kTypes / sizeof *kTypes); ++k)
                    if (type == kTypes[k]) ti = k;
                if (ti < 0) throw std::runtime_error("job: unknown operation type '" + type + "'");
                u.type = (z1::OpType)ti;
                u.name = jstr(o, "name", type);
                u.enabled = jbool(o, "enabled", true);
                u.tool = find_tool(jstr(o, "tool", ""));
                u.rpm = jnum(o, "rpm", 0);
                u.feed = jnum(o, "feed", 0);
                u.plunge = jnum(o, "plunge_feed", 0);
                u.stepdown = jnum(o, "stepdown", u.stepdown);
                u.stepover = jnum(o, "stepover", u.stepover);
                u.passes = std::clamp((int)jnum(o, "passes", u.type == z1::OpType::Thread ? 2 : 1), 1, 50);
                u.thread_fit = std::clamp(jnum(o, "fit", 0), 0.0, 0.3);
                u.leave = jnum(o, "stock_to_leave", u.type == z1::OpType::Roughing ? 0 : u.leave);
                u.scallop = jnum(o, "scallop", 0);
                u.refuse_reach = jstr(o, "on_reach", "refuse") != "limit";
                {  // 
                    const std::string a = jstr(o, "air", "off");
                    u.air = a == "on" ? 1 : a == "auto" ? 2 : 0;
                }
                u.angle = (int)jnum(o, "angle", 0);
                const std::string side = jstr(o, "side", u.type == z1::OpType::Engrave ? "on" : "outside");
                u.side = side == "inside" ? z1::Side::Inside : side == "on" ? z1::Side::On : z1::Side::Outside;
                u.depth = jnum(o, "depth", u.depth);
                if (const z1::Json* sh = o.get("shapes"))
                    for (auto& v : sh->arr)
                        if (v.t == z1::Json::T::Num) u.shapes.push_back((int)v.num);
                u.climb = jbool(o, "climb", true);
                u.tabs = (int)jnum(o, "tabs", 0);
                u.tab_width = jnum(o, "tab_width", u.type == z1::OpType::Cutout ? 0 : u.tab_width);
                u.tab_height = jnum(o, "tab_height", u.type == z1::OpType::Cutout ? 0 : u.tab_height);
                u.frame_min = jnum(o, "frame", u.frame_min);
                u.clear_edge = jbool(o, "clear_edge", true);
                u.peck = jnum(o, "peck", 0);
                u.ramp_angle = jnum(o, "ramp_angle", 0);
                u.chamfer_width = jnum(o, "chamfer_width", u.chamfer_width);
                u.follow_surface = jbool(o, "follow_surface", false);
                u.slope_aware = jbool(o, "slope_aware", true);
                u.ridge = jnum(o, "ridge", 0);
                {
                    const std::string pc = jstr(o, "preset_cap", "auto");
                    u.preset_cap = pc == "on" ? 1 : pc == "off" ? 2 : 0;
                }
                u.inside_stock = jbool(o, "inside_stock", true);
                u.order_runs = jbool(o, "order_runs", true);
                u.fine_first = jbool(o, "fine_first", false);
                u.quality = (int)z1::quality_from_key(jstr(o, "quality", "normal"));
                u.chain = jbool(o, "chain", true);
                {
                    const std::string sp = jstr(o, "speed", "job");
                    u.speed = sp == "off" ? 0 : sp == "fast" ? 1 : sp == "turbo" ? 2 : -1;
                }
                if ((u.rpm <= 0 || u.feed <= 0) && u.tool >= 0) apply_preset(u);  // a job that relied on a preset
                (is_two() && jstr(o, "face", "first") == "second" ? side_ops : ops).push_back(u);
            }
        override_reason.clear();
        has_project = true;
        return true;
    } catch (const std::exception& e) {
        err = e.what();
        return false;
    }
}

// ---- undo snapshots -------------------------------------------------------------------------------------

ProjectState AppState::capture() const {
    ProjectState p;
    p.has_project = has_project;
    p.job_type = job_type;
    p.job_name = job_name;
    p.L = L; p.W = W; p.H = H;
    p.model_path = model_path;
    p.model_name = model_name;
    p.design_name = design_name;
    p.xf = xf;
    p.link_height = link_height;
    p.placement = placement; p.outside = outside; p.material = material;
    p.ops = ops;
    for (auto& o : ops) p.op_tool_ids.push_back(o.tool >= 0 && o.tool < (int)tools.size() ? tools[o.tool].id : std::string());
    p.stock_x = stock_x; p.stock_y = stock_y;
    p.origin = origin;
    p.routines = routines;
    p.clamps = clamps;
    p.design_path = design_path;
    p.design_placement = design_placement;
    p.machine_keepouts = machine.keepouts;
    p.machine_clearance = machine.clearance;
    p.bracket_on = bracket_on;
    p.machine_bracket = machine.bracket;
    p.user_lib_text = user_lib_text();
    p.margin_setting = margin_setting; p.stock_margin = stock_margin; p.fit_L = fit_L; p.fit_W = fit_W;
    p.finish_clip = finish_clip; p.handcut_tol = handcut_tol; p.speed = speed; p.gcode = gcode;
    p.air_in_file = air_in_file; p.speed_rough_hold = speed_rough_hold; p.reach_stock_error = reach_stock_error;
    p.margin_x_setting = margin_x_setting; p.margin_y_setting = margin_y_setting; p.stock_margin_x = stock_margin_x; p.stock_margin_y = stock_margin_y;
    p.rotary = rotary;
    p.two = two; p.side = side; p.side_ops = side_ops;
    for (auto& o : side_ops) p.side_tool_ids.push_back(o.tool >= 0 && o.tool < (int)tools.size() ? tools[o.tool].id : std::string());
    p.border_x = border_x; p.border_y = border_y; p.handcut_x = handcut_x; p.handcut_y = handcut_y;
    return p;
}

void AppState::restore(const ProjectState& p) {
    if (p.user_lib_text != user_lib_text()) set_user_lib_text(p.user_lib_text);
    has_project = p.has_project;
    job_type = p.job_type;
    job_name = p.job_name;
    L = p.L; W = p.W; H = p.H;
    model_path = p.model_path;
    model_name = p.model_name;
    design_name = p.design_name;
    xf = p.xf;
    link_height = p.link_height;
    placement = p.placement; outside = p.outside; material = p.material;
    ops = p.ops;
    for (size_t i = 0; i < ops.size() && i < p.op_tool_ids.size(); ++i) ops[i].tool = p.op_tool_ids[i].empty() ? -1 : find_tool(p.op_tool_ids[i]);
    stock_x = p.stock_x; stock_y = p.stock_y;
    origin = p.origin;
    routines = p.routines;
    clamps = p.clamps;
    if (design_path != p.design_path) design.reset();
    design_path = p.design_path;
    design_placement = p.design_placement;
    machine.keepouts = p.machine_keepouts;
    machine.clearance = p.machine_clearance;
    bracket_on = p.bracket_on;
    margin_setting = p.margin_setting; stock_margin = p.stock_margin; fit_L = p.fit_L; fit_W = p.fit_W;
    finish_clip = p.finish_clip; handcut_tol = p.handcut_tol; speed = p.speed; gcode = p.gcode;
    air_in_file = p.air_in_file; speed_rough_hold = p.speed_rough_hold; reach_stock_error = p.reach_stock_error;
    margin_x_setting = p.margin_x_setting; margin_y_setting = p.margin_y_setting; stock_margin_x = p.stock_margin_x; stock_margin_y = p.stock_margin_y;
    rotary = p.rotary;
    two = p.two; side = p.side; side_ops = p.side_ops;
    for (size_t i = 0; i < side_ops.size() && i < p.side_tool_ids.size(); ++i) side_ops[i].tool = p.side_tool_ids[i].empty() ? -1 : find_tool(p.side_tool_ids[i]);
    border_x = p.border_x; border_y = p.border_y; handcut_x = p.handcut_x; handcut_y = p.handcut_y;
    if (machine.bracket.defined) {
        machine.bracket = p.machine_bracket;
        if (!machine.sensor_explicit) { machine.sensor_x = machine.bracket.ix() + 181; machine.sensor_y = machine.bracket.iy() + 181; }
    }
}

std::string AppState::state_key() const {
    std::string k = job_text();
    k += link_height ? "|lh1" : "|lh0";
    for (int f = 0; f < (is_two() ? 2 : 1); ++f)
        for (auto& o : is_two() ? face_ops(f) : ops) k += "|" + o.name + "#" + op_signature(o);
    k += "|lib" + std::to_string(user_lib_version);
    char b[200];
    for (auto& z : machine.keepouts) {
        std::snprintf(b, sizeof b, "|k%g,%g,%g,%g,%g,%d", z.x0, z.x1, z.y0, z.y1, z.z_top, (int)z.measured);
        k += b;
    }
    std::snprintf(b, sizeof b, "|cl%g", machine.clearance);
    k += b;
    const auto& B = machine.bracket;
    std::snprintf(b, sizeof b, "|bk%d%g,%g,%g,%g,%g,%g,%d,%g,%g,%d,%g", (int)bracket_on, B.x0, B.y0, B.arm_x, B.arm_y, B.width, B.height, (int)B.measured,
                  B.anchor_mx, B.anchor_my, (int)B.anchor_measured, B.clearance);
    return k + b;
}

// ---- model / design deletion --------------------------------------------------------------------------

std::vector<int> AppState::ops_needing_model() const {
    std::vector<int> r;
    if (is_2d()) return r;
    for (int i = 0; i < (int)ops.size(); ++i)
        if (!z1::is_2d(ops[i].type) || ops[i].type == z1::OpType::Cutout) r.push_back(i);
    return r;
}

std::vector<int> AppState::ops_needing_design() const {
    std::vector<int> r;
    for (int i = 0; i < (int)ops.size(); ++i)
        if (z1::is_2d(ops[i].type) && ops[i].type != z1::OpType::Cutout) r.push_back(i);
    return r;
}

void AppState::remove_model() {
    const auto dep = ops_needing_model();
    for (auto it = dep.rbegin(); it != dep.rend(); ++it) ops.erase(ops.begin() + *it);
    side_ops.clear();
    side = 0;
    model_path.clear();
    xf = {};
    scene.reset();
    ++scene_version;
}

void AppState::remove_design() {
    const auto dep = ops_needing_design();
    for (auto it = dep.rbegin(); it != dep.rend(); ++it) ops.erase(ops.begin() + *it);
    design_path.clear();
    design.reset();
}

void AppState::ensure_relief_ops() {
    if ((job_type != JobType::Relief3D && !is_two()) || model_path.empty()) return;
    if (is_two()) set_side(0);
    for (auto& o : ops)
        if (!z1::is_2d(o.type)) return;
    OpUI r = make_op(z1::OpType::Roughing);
    apply_preset(r);
    OpUI f = make_op(z1::OpType::Finishing);
    apply_preset(f);
    r.auto_bit = f.auto_bit = true;  // the recommended bits replace the fixed defaults (app tick)
    ops.insert(ops.begin(), {r, f});
    if (is_two() && side_ops.empty()) {
        side_ops = {r, f};
        OpUI c = make_op(z1::OpType::Cutout);
        apply_preset(c);
        c.auto_bit = true;
        side_ops.push_back(c);
    }
}

bool AppState::replace_model(const std::string& path, std::string& err) {
    try {
        z1::Mesh m = z1::load_stl(path);
        if (m.f.empty()) { err = "the file has no triangles"; return false; }
    } catch (const std::exception& e) {
        err = e.what();
        return false;
    }
    model_path = path;
    const double known = remembered_unit(path);
    if (known > 0) xf.unit = known;  // units belong to the file; everything else is kept
    return true;
}

// ---- user tool library -----------------------------------------------------------------------------

int AppState::find_tool(const std::string& id) const {
    if (id.empty()) return -1;
    for (size_t i = 0; i < tools.size(); ++i)
        if (tools[i].id == id) return (int)i;
    return -1;
}

void AppState::rebuild_tools() {
    std::vector<std::string> ids;
    for (auto& o : ops) ids.push_back(o.tool >= 0 && o.tool < (int)tools.size() ? tools[o.tool].id : std::string());
    base.library = raw_measured;
    base.makera = raw_makera;
    base.owned_ids.clear();
    if (user_lib.t == z1::Json::T::Obj && !user_lib.obj.empty()) z1::apply_user_library(base, user_lib);
    else base.library_fingerprint = z1::library_fingerprint(base);
    base.user_library = (!user_lib_path.empty() && fs::exists(user_lib_path)) ? user_lib_path : std::string();
    std::vector<std::string> ids2;
    for (auto& o : side_ops) ids2.push_back(o.tool >= 0 && o.tool < (int)tools.size() ? tools[o.tool].id : std::string());
    tools = z1::list_tools(base);
    for (size_t i = 0; i < ops.size(); ++i) ops[i].tool = find_tool(ids[i]);
    for (size_t i = 0; i < side_ops.size(); ++i) side_ops[i].tool = find_tool(ids2[i]);
}

bool AppState::save_user_lib(std::string& err) {
    if (user_lib_path.empty()) { err = "the user tool library could not be read at start, so it is not overwritten"; return false; }
    std::error_code ec;
    fs::create_directories(fs::path(user_lib_path).parent_path(), ec);
    if (!user_lib.get("_about"))
        z1::json_set(user_lib, "_about", z1::json_str("Burin user tool library: your edits of Makera / measured bits, your own tools, "
                                                      "hidden bits, favourites. Git-ignored user data; Makera's library is never changed."));
    std::ofstream f(user_lib_path, std::ios::binary);
    f << z1::json_dump(user_lib);
    if (!f) { err = "cannot write " + user_lib_path; return false; }
    base.user_library = user_lib_path;
    return true;
}

const z1::Json* AppState::tool_entry(int i) const {
    if (i < 0 || i >= (int)tools.size()) return nullptr;
    return z1::find_tool_entry(base, tools[i].id);
}

std::string AppState::user_lib_text() const { return z1::json_dump(user_lib, -1); }

void AppState::set_user_lib_text(const std::string& text) {
    try {
        user_lib = text.empty() ? z1::Json{} : z1::parse_json(text);
    } catch (...) {
        user_lib = z1::Json{};
    }
    if (user_lib.t != z1::Json::T::Obj) { user_lib = z1::Json{}; user_lib.t = z1::Json::T::Obj; }
    ++user_lib_version;
    rebuild_tools();
    std::string err;
    save_user_lib(err);
}

std::vector<std::string> AppState::bed_problems() const {
    if (machine_file.empty() || is_rotary()) return {};
    return z1::check_stock_on_bed(machine, L, W, stock_x, stock_y, bracket_on && machine.bracket.defined);
}

bool AppState::save_machine(std::string& err) {
    if (machine_file.empty()) { err = "no machine file loaded"; return false; }
    // update the loaded file in place, so keys the app does not edit (sources, facts, clamp, probe) survive
    z1::Json j;
    try { j = z1::load_json_file(machine_file); } catch (...) { j = z1::Json{}; j.t = z1::Json::T::Obj; }
    if (j.t != z1::Json::T::Obj) { j = z1::Json{}; j.t = z1::Json::T::Obj; }
    auto obj = [&](z1::Json& parent, const char* k) -> z1::Json& {
        for (auto& kv : parent.obj)
            if (kv.first == k && kv.second.t == z1::Json::T::Obj) return kv.second;
        z1::Json o;
        o.t = z1::Json::T::Obj;
        return *z1::json_set(parent, k, o);
    };
    z1::json_set(j, "name", z1::json_str(machine.name));
    {
        z1::Json& b = obj(j, "bed");
        z1::json_set(b, "x", z1::json_num(machine.bed_x));
        z1::json_set(b, "y", z1::json_num(machine.bed_y));
    }
    z1::json_set(j, "clearance", z1::json_num(machine.clearance));
    if (machine.bracket.defined) {
        const auto& B = machine.bracket;
        z1::Json& b = obj(j, "bracket");
        z1::json_set(b, "x", z1::json_num(B.x0));
        z1::json_set(b, "y", z1::json_num(B.y0));
        z1::json_set(b, "arm_x", z1::json_num(B.arm_x));
        z1::json_set(b, "arm_y", z1::json_num(B.arm_y));
        z1::json_set(b, "width", z1::json_num(B.width));
        z1::json_set(b, "height", z1::json_num(B.height));
        z1::json_set(b, "clearance", z1::json_num(B.clearance));
        z1::json_set(b, "measured", z1::json_bool(B.measured));
        z1::Json& a = obj(b, "anchor1_machine");
        // a Calibrate-reach result stays in %APPDATA% (the file keeps its own anchor 1)
        const auto& A = reach_cal_on ? machine_base.bracket : B;
        z1::json_set(a, "x", z1::json_num(A.anchor_mx));
        z1::json_set(a, "y", z1::json_num(A.anchor_my));
        z1::json_set(a, "measured", z1::json_bool(A.anchor_measured));
    }
    if (machine.sensor_explicit) {
        z1::Json& t = obj(j, "tool_sensor_point");
        z1::json_set(t, "x", z1::json_num(machine.sensor_x));
        z1::json_set(t, "y", z1::json_num(machine.sensor_y));
    }
    z1::json_set(j, "z_travel", z1::json_num(machine.z_travel));
    z1::json_set(j, "max_tool_number", z1::json_num(machine.max_tool_number));
    z1::Json ks;
    ks.t = z1::Json::T::Arr;
    for (const auto& k : machine.keepouts) {
        z1::Json e;
        e.t = z1::Json::T::Obj;
        z1::json_set(e, "id", z1::json_str(k.id));
        z1::json_set(e, "name", z1::json_str(k.name));
        z1::json_set(e, "x_min", z1::json_num(k.x0));
        z1::json_set(e, "x_max", z1::json_num(k.x1));
        z1::json_set(e, "y_min", z1::json_num(k.y0));
        z1::json_set(e, "y_max", z1::json_num(k.y1));
        z1::json_set(e, "z_top", std::isnan(k.z_top) ? z1::Json{} : z1::json_num(k.z_top));
        z1::json_set(e, "measured", z1::json_bool(k.measured));
        z1::json_set(e, "note", z1::json_str(k.note));
        ks.arr.push_back(e);
    }
    z1::json_set(j, "keepouts", ks);
    std::ofstream f(machine_file, std::ios::binary);
    f << z1::json_dump(j, 2) << "\n";
    if (!f) { err = "cannot write " + machine_file; return false; }
    return true;
}

bool AppState::save_gcode(const std::string& path, std::string& err) const {
    const bool overridden = result && result->pipe.verdict == "FAIL" && result->pipe.guard_ran && !override_reason.empty();
    if (!result || !(result->pipe.verdict == "PASS" || result->pipe.verdict == "UNCHECKED" || overridden)) {
        err = "Nothing to save: generate a job that is not refused first (or override the refusal with a reason).";
        return false;
    }
    fs::path p = path;
    if (p.extension() != ".nc") p += ".nc";
    std::ofstream f(p, std::ios::binary);
    f << z1::gcode_file_text(result->pipe.gcode, result->job.gcode);
    fs::path sheet = p;
    sheet.replace_extension(".setup.md");
    std::ofstream g(sheet, std::ios::binary);
    g << result->pipe.setup_sheet;
    if (overridden) g << z1::override_section(result->pipe.guard, override_reason);
    if (!f || !g) { err = "cannot write " + p.string(); return false; }
    return true;
}

// ---- owned bits and recommendations -----------------------------------------------------------

void AppState::set_owned(const std::string& id, bool on) {
    z1::Json* arr = nullptr;
    for (auto& kv : user_lib.obj)
        if (kv.first == "owned") arr = &kv.second;
    if (!arr) {
        z1::Json a;
        a.t = z1::Json::T::Arr;
        arr = z1::json_set(user_lib, "owned", a);
    }
    auto& v = arr->arr;
    v.erase(std::remove_if(v.begin(), v.end(), [&](const z1::Json& x) { return x.str == id; }), v.end());
    if (on) v.push_back(z1::json_str(id));
    ++user_lib_version;
    rebuild_tools();
    std::string err;
    save_user_lib(err);
}

int AppState::owned_count() const {
    int n = 0;
    std::set<std::string> seen;
    for (auto& t : tools)
        if (t.owned && seen.insert(t.makera_id.empty() ? t.id : t.makera_id).second) ++n;
    return n;
}

struct AppState::RecReq {
    std::string key;
    z1::Job job;
    std::vector<z1::ToolChoice> tools;
    z1::Operation op;
    z1::Quality quality = z1::Quality::Normal;
    std::shared_ptr<z1::Scene> scene;  // set when the heightfield must be (re)built
    std::string scene_key;
    std::shared_ptr<z1::Design> design;
    std::string chain_key;             // job.ops = the passes before this one
    bool detail = false;               // a detail-pass suggestion request (job.ops = the whole job)
    bool fine_first = false;           // 
};

std::string AppState::scene_key() const {
    char b[200];
    std::snprintf(b, sizeof b, "%g|%g|%g|%d|%d|", L, W, H, placement, outside);
    return model_path + "|" + b + xf.key() + (is_two() ? "|side" + std::to_string(side) + "," + std::to_string(two.turn) + "," + num_text(two.top) : std::string());
}

int AppState::index_of(const OpUI& op) const {
    for (size_t i = 0; i < ops.size(); ++i)
        if (&ops[i] == &op) return (int)i;
    return (int)ops.size();
}

std::string AppState::chain_key(int op_index) const {
    std::string k;
    for (int i = 0; i < op_index && i < (int)ops.size(); ++i) {
        const OpUI& u = ops[i];
        if (!u.enabled || u.tool < 0 || z1::is_2d(u.type)) continue;
        char b[200];
        std::snprintf(b, sizeof b, "{%d|%s|%g|%g}", (int)u.type, tools[u.tool].id.c_str(), u.type == z1::OpType::Roughing ? u.leave : 0.0,
                      u.type == z1::OpType::Roughing ? u.stepdown : 0.0);
        k += b;
    }
    return k;
}

// how deep the bit must be able to cut: with dowels the cut-out's bit also makes their holes, through the stock and into the board below
double AppState::rec_depth(const OpUI& op) const {
    return op_depth(op) + (is_two() && two.pins && op.type == z1::OpType::Cutout ? two.pin_depth : 0);
}
std::string AppState::rec_key(const OpUI& op) const {
    char b[400];
    std::snprintf(b, sizeof b, "%d|%d|%g|%d|%g|%d|%d|%d|%s|%d|", (int)op.type, op.quality, rec_depth(op), (int)op.side, op.chamfer_width,
                  (int)op.follow_surface, user_lib_version, design_placement, materials[std::max(0, material)].c_str(), (int)job_type);
    std::string k = b + scene_key();
    for (int id : op.shapes) k += "," + std::to_string(id);
    k += "|" + design_path;
    if (!z1::is_2d(op.type)) k += "|chain:" + chain_key(index_of(op));  // picks know the passes before
    if (op.fine_first) k += "|fine-first";  // 
    return k;
}

std::shared_ptr<AppState::RecReq> AppState::rec_request(const OpUI& u) const {
    auto q = std::make_shared<RecReq>();
    q->key = rec_key(u);
    q->job = build_job();
    q->tools = tools;
    q->op.type = u.type;
    q->op.depth = rec_depth(u);
    q->op.side = u.side;
    q->op.shapes = u.shapes;
    q->op.chamfer_width = u.chamfer_width;
    q->op.follow_surface = u.follow_surface && u.type == z1::OpType::Engrave && !is_2d();
    q->quality = (z1::Quality)std::clamp(u.quality, 0, 2);
    q->fine_first = u.fine_first;
    // the passes before this one (the predicted stock it starts on)
    {
        const int at = index_of(u);
        const z1::Job full = q->job;
        q->job.ops.clear();
        int seen = 0;
        for (int i = 0; i < at && i < (int)ops.size(); ++i) {
            if (!ops[i].enabled || ops[i].tool < 0) continue;
            if (seen < (int)full.ops.size()) q->job.ops.push_back(full.ops[seen]);
            ++seen;
        }
        q->chain_key = chain_key(at);
    }
    const bool relief_needed = (!z1::is_2d(u.type) || q->op.follow_surface) && scene;
    if (relief_needed && m_hf_key != scene_key()) {
        q->scene = std::make_shared<z1::Scene>(*scene);
        q->scene_key = scene_key();
    }
    if (design) q->design = std::make_shared<z1::Design>(*design);
    return q;
}

std::shared_ptr<RecView> AppState::rec_compute(RecReq& q) {
    // runs on the worker thread (or on the main thread with no worker running)
    if (q.scene) {
        auto hf = std::make_shared<z1::Heightfield>(z1::target_heightfield(*q.scene));
        std::lock_guard<std::mutex> lk(m_rec_mx);
        m_hf = hf;
        m_hf_key = q.scene_key;
        m_res_cache.clear();
        m_valley.clear();
    }
    std::shared_ptr<z1::Heightfield> hf;
    double valley = NAN;
    {
        std::lock_guard<std::mutex> lk(m_rec_mx);
        hf = m_hf;
        auto it = m_valley.find((int)q.quality);
        if (it != m_valley.end()) valley = it->second;
    }
    const bool relief = !z1::is_2d(q.op.type) || q.op.follow_surface;
    const z1::Heightfield* hp = relief && hf && hf->ok() ? hf.get() : nullptr;
    if (q.op.type == z1::OpType::Finishing && hp && std::isnan(valley)) {
        valley = z1::smallest_valley_radius(*hp, z1::quality_detail_tol(q.quality), z1::quality_detail_frac(q.quality));
        std::lock_guard<std::mutex> lk(m_rec_mx);
        m_valley[(int)q.quality] = valley;
    }
    if (q.detail) {  // 
        auto ds = std::make_shared<z1::DetailSuggestion>();
        if (hp) *ds = z1::suggest_detail(q.job, q.tools, *hp, q.quality, 0, &m_res_cache, &m_reach_cache);
        std::lock_guard<std::mutex> lk(m_rec_mx);
        m_detail[q.key] = ds;
        return nullptr;
    }
    z1::RecInput in = z1::rec_input_for(q.job, q.op, q.tools, hp, q.design.get(), q.quality);
    in.valley_r = valley;
    in.fine_first = q.fine_first;
    in.residual_cache = &m_res_cache;  // only one computation runs at a time
    in.reach_cache = &m_reach_cache;
    if (q.op.type == z1::OpType::Detail) in.finer_than = z1::finishing_radius_before(q.job, (int)q.job.ops.size());
    std::vector<float> before;
    if (hp && !z1::is_2d(q.op.type)) {
        const auto ch = z1::predicted_chain(q.job, *hp);
        if (!ch.empty()) before = ch.back();
        in.stock_before = before.empty() ? nullptr : &before;
    }
    auto v = std::make_shared<RecView>();
    v->r = z1::recommend_bits(in, 3);
    for (auto& p : v->r.picks) v->pick_ids.push_back(q.tools[p.tool].id);
    for (auto& p : v->r.library) v->lib_ids.push_back(q.tools[p.tool].id);
    std::lock_guard<std::mutex> lk(m_rec_mx);
    m_rec[q.key] = v;
    return v;
}

std::shared_ptr<const RecView> AppState::recommendation(int op_index) {
    if (op_index < 0 || op_index >= (int)ops.size()) return nullptr;
    static const auto kNoRec = std::make_shared<const RecView>();
    if (is_rotary()) return kNoRec;  // the recommendations are worked out for a relief seen from the top
    const OpUI& op = ops[op_index];
    const std::string key = rec_key(op);
    {
        std::lock_guard<std::mutex> lk(m_rec_mx);
        auto it = m_rec.find(key);
        if (it != m_rec.end()) return it->second;
    }
    if (m_rec_running.load()) return nullptr;  // busy with another one: ask again next frame
    if (m_rec_thread.joinable()) m_rec_thread.join();
    auto q = rec_request(op);
    m_rec_running = true;
    m_rec_thread = std::thread([this, q]() {
        try { rec_compute(*q); } catch (...) {}
        m_rec_running = false;
    });
    return nullptr;
}

std::shared_ptr<const RecView> AppState::recommendation_now(const OpUI& op) {
    if (is_rotary()) return nullptr;
    if (m_rec_thread.joinable()) m_rec_thread.join();
    const std::string key = rec_key(op);
    {
        std::lock_guard<std::mutex> lk(m_rec_mx);
        auto it = m_rec.find(key);
        if (it != m_rec.end()) return it->second;
    }
    auto q = rec_request(op);
    try { return rec_compute(*q); } catch (...) { return nullptr; }
}

bool AppState::apply_pick(OpUI& op, const std::string& tool_id, const z1::RecPick& p) {
    const int t = find_tool(tool_id);
    if (t < 0) return false;
    op.tool = t;
    apply_preset(op);
    if (z1::is_finish(op.type) && p.stepover > 0) {
        op.scallop = p.scallop;
        op.stepover = p.stepover;
    }
    return true;
}

bool AppState::apply_view(OpUI& op, const RecView& v) {
    // the best owned bit that fits is the default, with a line on what it misses; a better bit you do
    // not own is only a "consider buying" note. The library's best only when no owned bit fits at all.
    const bool owned_fits = !v.r.picks.empty() && (v.r.none_marked || v.r.picks[0].owned);
    if (owned_fits) return apply_pick(op, v.pick_ids[0], v.r.picks[0]);
    if (!v.r.library.empty()) return apply_pick(op, v.lib_ids[0], v.r.library[0]);
    if (!v.r.picks.empty()) return apply_pick(op, v.pick_ids[0], v.r.picks[0]);
    return false;
}

std::string AppState::detail_key() const {
    char b[200];
    int q = 1;
    for (auto& o : ops)
        if (o.type == z1::OpType::Finishing) q = o.quality;
    std::snprintf(b, sizeof b, "detail|%d|%d|%s|", q, user_lib_version, materials[std::max(0, material)].c_str());
    std::string k = b + scene_key() + "|" + chain_key((int)ops.size());
    for (auto& o : ops) k += o.type == z1::OpType::Detail && o.enabled ? "D" : "-";
    return k;
}

std::shared_ptr<const z1::DetailSuggestion> AppState::detail_suggestion() {
    if (is_2d() || is_rotary() || !scene) return nullptr;
    const std::string key = detail_key();
    {
        std::lock_guard<std::mutex> lk(m_rec_mx);
        auto it = m_detail.find(key);
        if (it != m_detail.end()) return it->second;
    }
    if (m_rec_running.load()) return nullptr;
    if (m_rec_thread.joinable()) m_rec_thread.join();
    auto q = std::make_shared<RecReq>();
    q->key = key;
    q->detail = true;
    q->job = build_job();
    q->tools = tools;
    int ql = 1;
    for (auto& o : ops)
        if (o.type == z1::OpType::Finishing) ql = o.quality;
    q->quality = (z1::Quality)std::clamp(ql, 0, 2);
    if (m_hf_key != scene_key()) {
        q->scene = std::make_shared<z1::Scene>(*scene);
        q->scene_key = scene_key();
    }
    m_rec_running = true;
    m_rec_thread = std::thread([this, q]() {
        try { rec_compute(*q); } catch (...) {}
        m_rec_running = false;
    });
    return nullptr;
}

std::shared_ptr<const std::vector<float>> AppState::chain_before_ui(int op_index, const std::shared_ptr<z1::Heightfield>& hf) {
    const std::string k = chain_key(op_index) + "|" + m_hf_key;
    auto it = m_chain.find(k);
    if (it != m_chain.end()) return it->second;
    z1::Job job = build_job();
    z1::Job pre = job;
    pre.ops.clear();
    int seen = 0;
    for (int i = 0; i < op_index && i < (int)ops.size(); ++i) {
        if (!ops[i].enabled || ops[i].tool < 0) continue;
        if (seen < (int)job.ops.size()) pre.ops.push_back(job.ops[seen]);
        ++seen;
    }
    const auto ch = z1::predicted_chain(pre, *hf);
    auto v = std::make_shared<const std::vector<float>>(ch.empty() ? std::vector<float>() : ch.back());
    if (m_chain.size() > 64) m_chain.clear();
    m_chain[k] = v;
    return v;
}

std::string AppState::reach_estimate(int op_index, int tool, bool* pending) {
    if (pending) *pending = false;
    if (op_index < 0 || op_index >= (int)ops.size() || tool < 0 || tool >= (int)tools.size()) return {};
    const OpUI& op = ops[op_index];
    if (z1::is_2d(op.type) || is_rotary()) return {};
    std::shared_ptr<z1::Heightfield> hf;
    {
        std::lock_guard<std::mutex> lk(m_rec_mx);
        if (m_hf_key == scene_key()) hf = m_hf;
    }
    if (!hf || !hf->ok()) { if (pending) *pending = true; return {}; }
    z1::Tool t;
    try { t = z1::tool_from_library(base, tools[tool].id, 1); } catch (...) { return {}; }
    if (op.type == z1::OpType::Roughing && t.kind != z1::ToolKind::Flat) return {};
    const std::string k = chain_key(op_index) + "|" + m_hf_key + "|" + tools[tool].id;
    auto it = m_reach_ui.find(k);
    if (it == m_reach_ui.end()) {
        if (m_reach_budget <= 0) { if (pending) *pending = true; return {}; }
        --m_reach_budget;
        auto before = chain_before_ui(op_index, hf);
        if (!before || before->empty()) return {};
        if (m_reach_ui.size() > 2000) m_reach_ui.clear();
        it = m_reach_ui.emplace(k, z1::local_reach(*hf, *before, t, 0.02)).first;
    }
    const z1::LocalReach& lr = it->second;
    char b[300];
    if (lr.p995 + z1::kLocalReachMargin > t.flute + 1e-9) {
        std::snprintf(b, sizeof b, "Might rub (estimate): it must reach %.1f mm below the material still standing around it (%.1f %% of where it cuts "
                      "is deeper than its %.1f mm flute). The simulation decides.", lr.p995, 100 * lr.frac_over, t.flute);
        return b;
    }
    if (lr.need > t.flute + 1e-9) {
        std::snprintf(b, sizeof b, "Might rub in a few spots (estimate): up to %.1f mm below the material around it, flute %.1f mm. The simulation "
                      "decides.", lr.need, t.flute);
        return b;
    }
    return {};
}

bool AppState::use_recommended(OpUI& op, std::string* note) {
    auto v = recommendation_now(op);
    if (!v) return false;
    if (note) *note = v->r.none_reason;
    const bool ok = apply_view(op, *v);
    op.auto_key = rec_key(op);
    return ok;
}

}  // namespace z1app
