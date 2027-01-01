#include "z1cam/job.hpp"
#include "z1cam/ridge.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace z1 {

namespace {
double num(const Json& o, const char* k, double d) {
    const Json* v = o.get(k);
    return (v && v->t == Json::T::Num) ? v->num : d;
}
double req(const Json& o, const char* k, const std::string& where) {
    const Json* v = o.get(k);
    if (!v || v->t != Json::T::Num) throw std::runtime_error(where + ": missing number '" + k + "'");
    return v->num;
}
std::string str(const Json& o, const char* k, const std::string& d) {
    const Json* v = o.get(k);
    return (v && v->t == Json::T::Str) ? v->str : d;
}
bool absolute_path(const std::string& p) {
    return (p.size() > 1 && p[1] == ':') || (!p.empty() && (p[0] == '/' || p[0] == '\\'));
}
}  // namespace

namespace {
const Json* find_in(const Json& lib, const std::string& id) {
    const Json* arr = lib.get("tools");
    if (!arr) return nullptr;
    for (auto& e : arr->arr)
        if (str(e, "id", "") == id || str(e, "makera_id", "") == id) return &e;
    return nullptr;
}
const Json* measured_for(const Json& lib, const std::string& makera_id) {
    if (makera_id.empty()) return nullptr;
    const Json* arr = lib.get("tools");
    if (!arr) return nullptr;
    for (auto& e : arr->arr)
        if (str(e, "makera_id", "") == makera_id) return &e;
    return nullptr;
}
// value from the measured entry if present (non-null), else from the base entry
double pick(const Json* meas, const Json& base, const char* k) {
    if (meas) {
        const Json* v = meas->get(k);
        if (v && v->t == Json::T::Num) return v->num;
    }
    return num(base, k, NAN);
}
const Json* pick_obj(const Json* meas, const Json& base, const char* k) {
    if (meas)
        if (const Json* v = meas->get(k)) if (v->t == Json::T::Obj) return v;
    const Json* v = base.get(k);
    return (v && v->t == Json::T::Obj) ? v : nullptr;
}
}  // namespace

const Json* find_tool_entry(const Job& job, const std::string& id) {
    if (const Json* e = find_in(job.library, id)) return e;
    if (job.makera.t == Json::T::Obj) return find_in(job.makera, id);
    return nullptr;
}

Tool tool_from_library(const Job& job, const std::string& id, int number) {
    const Json* ep = find_tool_entry(job, id);
    if (!ep) throw std::runtime_error("tool '" + id + "' not found in the tool library or the Makera library");
    const Json& e = *ep;
    // measured overlay (only when the base is a Makera entry, i.e. a different object)
    const Json* meas = measured_for(job.library, str(e, "makera_id", ""));
    if (meas == ep) meas = nullptr;
    Tool t;
    t.number = number;
    t.id = str(e, "makera_id", id);
    t.name = str(e, "name", id);
    std::string type = str(e, "type", "");
    double tip = pick(meas, e, "tip_diameter");
    double shank = pick(meas, e, "shank_diameter");
    if (std::isnan(shank)) throw std::runtime_error("tool '" + id + "': shank_diameter missing");
    t.shank_r = shank / 2;
    t.flute = pick(meas, e, "cutting_length");
    if (std::isnan(t.flute)) throw std::runtime_error("tool '" + id + "': cutting_length missing");
    if (type == "flat") {
        t.kind = ToolKind::Flat;
        t.R = (std::isnan(tip) ? shank : tip) / 2;
    } else if (type == "ball") {
        t.kind = ToolKind::Ball;
        t.R = (std::isnan(tip) ? shank : tip) / 2;
    } else if (type == "vbit" || type == "chamfer") {
        t.kind = ToolKind::VBit;
        double ang = pick(meas, e, "included_angle_deg");
        if (std::isnan(ang) || std::isnan(tip)) throw std::runtime_error("tool '" + id + "': V-bit needs tip_diameter and included_angle_deg");
        t.half_angle = ang / 2;
        t.rt = tip / 2;
        double maxd = pick(meas, e, "max_diameter");
        t.R = (std::isnan(maxd) ? shank : maxd) / 2;
    } else if (type == "drill") {
        // twist drill: full diameter = tip_diameter; the point is modelled as a 118 deg cone
        // (Makera's library has no point angle)
        t.kind = ToolKind::VBit;
        double ang = pick(meas, e, "included_angle_deg");
        if (std::isnan(ang)) {
            ang = 118;
            t.notes.push_back("drill point angle not in the library: 118 deg assumed (only shapes the cone below full diameter)");
        }
        if (std::isnan(tip)) throw std::runtime_error("tool '" + id + "': drill needs tip_diameter");
        t.half_angle = ang / 2;
        t.rt = 0;
        t.R = tip / 2;
        t.is_drill = true;
    } else if (type == "thread_mill") {  // modelled as a plain cylinder of its cutting diameter (its neck is not in the library)
        t.kind = ToolKind::Flat;
        const Json* th = pick_obj(meas, e, "thread");
        if (th) {
            t.thread_d = num(*th, "spec", 0);
            t.thread_pitch = num(*th, "pitch", 0);
            t.thread_drill = num(*th, "drill_diameter", 0);
        }
        if (!(t.thread_d > 0) || !(t.thread_pitch > 0) || !(t.thread_drill > 0) || std::isnan(tip))
            throw std::runtime_error("tool '" + id + "': a thread mill needs tip_diameter and thread {spec, pitch, drill_diameter}");
        t.R = tip / 2;
        const double ls = pick(meas, e, "shoulder_length");
        if (ls > 0) t.flute = std::min(t.flute, ls);
    } else if (type == "tapered_ball") {
        throw std::runtime_error("tool '" + id + "': tapered ball bits need a measured taper angle (not in Makera's library) - not supported yet");
    } else {
        throw std::runtime_error("tool '" + id + "': type '" + type + "' is not supported");
    }
    t.stickout = pick(meas, e, "stickout");
    {
        const Json& from = meas && meas->get("stickout") && meas->get("stickout")->t == Json::T::Num ? *meas : e;
        const Json* ex = from.get("stickout_example");
        t.stickout_example = !std::isnan(t.stickout) && ex && ex->t == Json::T::Bool && ex->b;
    }
    if (std::isnan(t.stickout)) {  // the shoulder length (LS) as an ASSUMED stick-out (collar warning only)
        const double ls = pick(meas, e, "shoulder_length");
        if (ls > 0) { t.stickout = std::max(ls, t.flute); t.stickout_assumed = true; }
    }
    if (const Json* c = pick_obj(meas, e, "collar")) {
        double d = num(*c, "diameter", NAN);
        t.collar_r = std::isnan(d) ? NAN : d / 2;
        t.collar_h = num(*c, "height", NAN);
    }
    if (const Json* h = pick_obj(meas, e, "holder")) {
        double d = num(*h, "collet_nut_diameter", NAN);
        t.nut_r = std::isnan(d) ? NAN : d / 2;
        t.nut_h = num(*h, "collet_nut_height", NAN);
    }
    t.notes.push_back("from library entry '" + str(e, "id", id) + "'" + (meas ? " + measured data '" + str(*meas, "id", "") + "'" : ""));
    if (std::isnan(t.stickout)) t.notes.push_back("stick-out unknown (no shoulder length either): collar not modelled");
    else if (t.stickout_example) t.notes.push_back("stick-out is an example value: check it on your bit");
    else if (t.stickout_assumed) t.notes.push_back("stick-out ASSUMED " + std::to_string(t.stickout).substr(0, 5) + " mm = the shoulder length (LS)");
    t.finalize();
    return t;
}

void apply_user_library(Job& job, const Json& user) {
    std::vector<std::string> hidden, ids;
    job.owned_ids.clear();
    if (const Json* o = user.get("owned"))
        for (auto& v : o->arr)
            if (v.t == Json::T::Str) job.owned_ids.push_back(v.str);
    if (const Json* h = user.get("hidden"))
        for (auto& v : h->arr)
            if (v.t == Json::T::Str) hidden.push_back(v.str);
    const Json* ut = user.get("tools");
    if (ut)
        for (auto& e : ut->arr) ids.push_back(str(e, "id", ""));
    auto listed = [](const std::vector<std::string>& v, const std::string& id) { return std::find(v.begin(), v.end(), id) != v.end(); };
    auto tools_of = [](Json& lib) -> Json* {
        for (auto& kv : lib.obj)
            if (kv.first == "tools") return &kv.second;
        return nullptr;
    };
    auto filter = [&](Json& lib) {
        Json* arr = tools_of(lib);
        if (!arr) return;
        std::vector<Json> keep;
        for (auto& e : arr->arr) {
            const std::string id = str(e, "id", "");
            if (listed(hidden, id) || listed(ids, id)) continue;
            keep.push_back(e);
        }
        arr->arr = std::move(keep);
    };
    if (job.library.t != Json::T::Obj) { job.library = Json{}; job.library.t = Json::T::Obj; }
    filter(job.library);
    if (job.makera.t == Json::T::Obj) filter(job.makera);
    Json* arr = tools_of(job.library);
    if (!arr) {
        Json a;
        a.t = Json::T::Arr;
        arr = json_set(job.library, "tools", a);
    }
    if (ut) {
        std::vector<Json> merged;
        for (auto& e : ut->arr)  // user entries first: they win the makera_id overlay lookups
            if (!listed(hidden, str(e, "id", ""))) merged.push_back(e);
        for (auto& e : arr->arr) merged.push_back(e);
        arr->arr = std::move(merged);
    }
    job.library_fingerprint = library_fingerprint(job);
}

std::string library_fingerprint(const Job& job) {
    const std::string a = json_dump(job.library, -1), b = job.makera.t == Json::T::Obj ? json_dump(job.makera, -1) : std::string();
    return std::to_string(std::hash<std::string>{}(a)) + ":" + std::to_string(a.size()) + "/" + std::to_string(std::hash<std::string>{}(b)) +
           ":" + std::to_string(b.size());
}

const char* op_type_key(OpType t) {
    switch (t) {
        case OpType::Roughing: return "roughing";
        case OpType::Finishing: return "finishing";
        case OpType::Contour: return "contour";
        case OpType::Pocket: return "pocket";
        case OpType::Drill: return "drill";
        case OpType::Engrave: return "engrave";
        case OpType::Chamfer: return "chamfer";
        case OpType::VCarve: return "vcarve";
        case OpType::Detail: return "detail";
        case OpType::Cutout: return "cutout";
        case OpType::Thread: return "thread";
    }
    return "?";
}

double op_rest_tol(const Operation& op) {
    if (std::isfinite(op.rest_tol) && op.rest_tol > 0) return op.rest_tol;
    return op.type == OpType::Detail ? 0.05 : 0.02;
}
double op_ridge(const Operation& op) {
    if (std::isfinite(op.ridge) && op.ridge > 0) return op.ridge;
    return ridge_for_scallop(op.scallop);
}

Job load_job(const std::string& path) {
    Json j = load_json_file(path);
    Job job;
    auto slash = path.find_last_of("/\\");
    job.base_dir = slash == std::string::npos ? "" : path.substr(0, slash + 1);
    auto resolve = [&](const std::string& p) { return (p.empty() || absolute_path(p)) ? p : job.base_dir + p; };
    job.name = str(j, "name", "job");
    const Json* st = j.get("stock");
    if (!st) throw std::runtime_error("job: missing 'stock'");
    job.L = req(*st, "length", "stock"); job.W = req(*st, "width", "stock"); job.H = req(*st, "height", "stock");
    job.kind = str(j, "job_type", "relief3d");
    if (job.kind == "rotary4") {  // 
        RotarySettings& r = job.rotary;
        job.H = job.W;
        if (const Json* q = j.get("rotary")) {
            auto flag = [&](const char* k) { const Json* b = q->get(k); return b && b->t == Json::T::Bool && b->b; };
            r.square = flag("square");
            r.reversed = flag("reversed");
            r.direction_tested = flag("direction_tested");
            r.neck_d = num(*q, "core", 0);
            r.trench = num(*q, "trench", 0);
            r.stub = num(*q, "stub", 0);
            r.chuck_d = num(*q, "chuck_diameter", 0);
            r.tail_d = num(*q, "tailstock_diameter", 0);
            if (r.neck_d < 0 || r.trench < 0 || r.stub < 0 || r.chuck_d < 0 || r.tail_d < 0) throw std::runtime_error("job: rotary sizes must be 0 or more");
        }
        if (!(job.W > 0) || !(job.L > 0)) throw std::runtime_error("job: the stock's length and diameter must be > 0");
    } else if (job.kind == "cnc3d") {  // two sides
        if (const Json* q = j.get("two_sided")) {
            const std::string t = str(*q, "turn", "front_to_back");
            if (t != "front_to_back" && t != "left_to_right") throw std::runtime_error("job: two_sided turn must be front_to_back or left_to_right");
            job.two.turn = t == "left_to_right" ? 1 : 0;
            job.two.web = num(*q, "web", 0);
            job.two.top = num(*q, "top", -1);
            const std::string l = str(*q, "line_up", "corner");
            if (l != "corner" && l != "dowels") throw std::runtime_error("job: two_sided line_up must be corner or dowels");
            job.two.pins = l == "dowels";
            job.two.pin_d = num(*q, "dowel", job.two.pin_d);
            job.two.pin_depth = num(*q, "dowel_depth", job.two.pin_depth);
            if (job.two.web < 0 || !(job.two.pin_d > 0) || job.two.pin_depth < 0) throw std::runtime_error("job: two_sided sizes must be 0 or more");
        }
        if (!(job.L > 0 && job.W > 0 && job.H > 0)) throw std::runtime_error("job: the stock's size must be > 0");
    } else if (job.kind != "cnc2d" && job.kind != "relief3d") {
        throw std::runtime_error("job: unknown job type '" + job.kind + "' (made by a newer version?)");
    }
    job.model = resolve(str(j, "model", ""));
    job.design = resolve(str(j, "design", ""));
    job.design_placement = str(j, "design_placement", "centre");
    if (job.kind == "cnc2d") {
        if (job.design.empty()) throw std::runtime_error("job: 2D job without 'design' (SVG)");
    } else if (job.model.empty()) {
        throw std::runtime_error("job: missing 'model'");
    }
    job.placement = str(j, "placement", "top");
    if (const Json* t = j.get("model_transform")) {
        job.transform.rotate = num(*t, "rotate", 0);
        job.transform.scale = num(*t, "scale", 1);
        job.transform.scale_z = num(*t, "scale_z", job.transform.scale);
        job.transform.stretch_y = num(*t, "stretch_y", 1);
        job.transform.ox = num(*t, "x", 0);
        job.transform.oy = num(*t, "y", 0);
        const Json* mi = t->get("mirror");
        job.transform.mirror = mi && mi->t == Json::T::Bool && mi->b;
        job.transform.unit = num(*t, "unit", 1);
        if (!(job.transform.unit > 0)) throw std::runtime_error("job: model_transform unit must be > 0");
        if (const Json* o = t->get("orient")) {
            if (o->t != Json::T::Arr || o->arr.size() != 9) throw std::runtime_error("job: model_transform orient must be 9 numbers");
            for (int k = 0; k < 9; ++k) job.transform.orient[k] = o->arr[k].t == Json::T::Num ? o->arr[k].num : (k % 4 == 0 ? 1 : 0);
        }
        if (!(job.transform.scale > 0) || !(job.transform.scale_z > 0) || !(job.transform.stretch_y > 0)) throw std::runtime_error("job: model_transform scales must be > 0");
    }
    job.outside_stock_top = str(j, "outside", "stock_top") != "floor";
    job.tool_library = resolve(str(j, "tool_library", ""));
    if (job.tool_library.empty()) throw std::runtime_error("job: missing 'tool_library'");
    job.library = load_json_file(job.tool_library);
    job.makera_library = resolve(str(j, "makera_library", ""));
    if (!job.makera_library.empty()) job.makera = load_json_file(job.makera_library);
    job.user_library = resolve(str(j, "user_library", ""));
    if (!job.user_library.empty()) apply_user_library(job, load_json_file(job.user_library));
    else job.library_fingerprint = library_fingerprint(job);
    if (const Json* m = j.get("material")) {
        job.material_name1 = str(*m, "name1", job.material_name1);
        job.material_name2 = str(*m, "name2", "");
    }
    job.machine_file = resolve(str(j, "machine", ""));
    if (!job.machine_file.empty()) job.machine = load_machine(job.machine_file);
    if (const Json* sb = j.get("stock_on_bed")) {
        job.stock_x = num(*sb, "x", 0);
        job.stock_y = num(*sb, "y", 0);
    }
    if (const Json* o = j.get("origin")) {
        if (!corner_from_key(str(*o, "corner", "front_left"), job.origin.corner))
            throw std::runtime_error("job: origin corner must be front_left, front_right, back_left, back_right or centre");
        job.origin.z_bed = str(*o, "z", "top") == "bed";
    }
    if (const Json* c = j.get("clamps")) job.clamps = keepouts_from_json(*c, "job clamps");
    if (const Json* r = j.get("routines")) routines_from_json(*r, job.routines);
    if (const Json* bk = j.get("bracket")) {
        const Json* on = bk->get("on");
        job.bracket_on = on && on->t == Json::T::Bool && on->b;
        if (job.bracket_on && job.machine_file.empty()) throw std::runtime_error("job: bracket on needs a machine file");
    }
    job.stock_margin = num(*st, "margin", NAN);
    job.margin_x = num(*st, "margin_x", NAN);
    job.margin_y = num(*st, "margin_y", NAN);
    if (const Json* b = st->get("border_x")) job.border_x = b->t == Json::T::Bool && b->b;
    if (const Json* b = st->get("border_y")) job.border_y = b->t == Json::T::Bool && b->b;
    if (const Json* ha = j.get("handcut_axes")) {
        const std::string a = ha->str_or("xy");
        job.handcut_x = a.find('x') != std::string::npos;
        job.handcut_y = a.find('y') != std::string::npos;
    }
    if (const Json* hc = j.get("handcut_check")) {
        if (hc->t == Json::T::Bool) job.handcut_tol = hc->b ? 2.0 : 0.0;
        else job.handcut_tol = hc->num_or(2);
    }
    if (const Json* sp = j.get("speed")) {
        const std::string k = sp->str_or("off");
        job.speed = k == "fast" ? 1 : k == "turbo" ? 2 : 0;
        if (k != "off" && k != "fast" && k != "turbo") throw std::runtime_error("job: speed must be off, fast or turbo");
    }
    if (const Json* fc = j.get("finish_clip")) job.finish_clip = !(fc->t == Json::T::Bool && !fc->b);
    if (const Json* fl = j.get("frame_lift")) job.frame_lift = !(fl->t == Json::T::Bool && !fl->b);
    if (const Json* sh = j.get("speed_rough_hold")) job.speed_rough_hold = !(sh->t == Json::T::Bool && !sh->b);
    if (const Json* rs = j.get("reach_stock_error")) job.reach_stock_error = rs->t == Json::T::Bool && rs->b;
    if (const Json* af = j.get("air_in_file")) job.air_in_file = af->t == Json::T::Bool && af->b;
    // reach warnings (on), the front-edge snap (on), the origin from the machine (the $# text as pasted)
    if (const Json* rw = j.get("reach_warn")) job.reach_warn = !(rw->t == Json::T::Bool && !rw->b);
    if (const Json* fs = j.get("front_snap")) job.front_snap = !(fs->t == Json::T::Bool && !fs->b);
    if (const Json* mo = j.get("machine_origin")) {
        if (const Json* t = mo->get("dollar_hash")) job.machine_origin = parse_dollar_hash(t->str_or(""));
        if (const Json* u = mo->get("use")) job.use_machine_origin = u->t == Json::T::Bool && u->b;
    }
    if (const Json* gf = j.get("gcode")) {  // 
        auto flag = [&](const char* k, bool& v) {
            if (const Json* b = gf->get(k))
                if (b->t == Json::T::Bool) v = b->b;
        };
        flag("merge", job.gcode.merge);
        flag("short_markers", job.gcode.short_markers);
        flag("crlf", job.gcode.crlf);
        flag("modal_motion", job.gcode.modal_motion);
        flag("no_spaces", job.gcode.no_spaces);
        flag("no_leading_zero", job.gcode.no_leading_zero);
    }
    job.safe_z = num(j, "safe_z", job.safe_z);
    job.start_z = num(j, "start_z", job.start_z);
    job.max_feed = num(j, "max_feed", job.max_feed);
    job.rapid_feed_estimate = num(j, "rapid_feed_estimate", 0);
    const Json* ops = j.get("operations");
    if (!ops || ops->arr.empty()) throw std::runtime_error("job: no 'operations'");
    int k = 0;
    for (auto& o : ops->arr) {
        ++k;
        std::string where = "operation " + std::to_string(k);
        Operation op;
        std::string type = str(o, "type", "");
        if (type == "roughing") op.type = OpType::Roughing;
        else if (type == "finishing") op.type = OpType::Finishing;
        else if (type == "contour") op.type = OpType::Contour;
        else if (type == "pocket") op.type = OpType::Pocket;
        else if (type == "drill") op.type = OpType::Drill;
        else if (type == "engrave") op.type = OpType::Engrave;
        else if (type == "chamfer") op.type = OpType::Chamfer;
        else if (type == "vcarve") op.type = OpType::VCarve;
        else if (type == "detail") op.type = OpType::Detail;
        else if (type == "cutout") op.type = OpType::Cutout;
        else if (type == "thread") op.type = OpType::Thread;
        else throw std::runtime_error(where + ": unknown type '" + type + "'");
        if (job.kind == "rotary4" && op.type != OpType::Roughing && op.type != OpType::Finishing)
            throw std::runtime_error(where + ": a 4th-axis job has roughing and finishing toolpaths only, not '" + type + "'");
        if (job.kind == "cnc2d" && !is_2d(op.type))
            throw std::runtime_error(where + ": '" + type + "' does not belong in a " + job.kind + " job");
        if (job.kind == "cnc2d" && op.type == OpType::Cutout)
            throw std::runtime_error(where + ": 'cutout' follows a model's outline; in a 2D job use a contour with tabs");
        if (job.kind == "relief3d" && is_2d(op.type) && op.type != OpType::Cutout && job.design.empty())
            throw std::runtime_error(where + ": '" + type + "' in a relief job needs a 'design' (SVG or DXF) to work on");
        if (op.type == OpType::Thread && job.kind != "cnc2d") throw std::runtime_error(where + ": threads belong in a 2D job");
        op.name = str(o, "name", type);
        op.tool_id = str(o, "tool", "");
        op.tool_number = (int)num(o, "tool_number", 1);
        if (job.kind == "cnc3d") {
            const std::string f = str(o, "face", "first");
            if (f != "first" && f != "second") throw std::runtime_error(where + ": 'face' must be first or second");
            op.face = f == "second" ? 1 : 0;
        }
        op.preset_material = str(o, "preset_material", "");
        if (const Json* sp = o.get("speed")) {
            const std::string k = sp->str_or("job");
            op.speed = k == "off" ? 0 : k == "fast" ? 1 : k == "turbo" ? 2 : -1;
        }
        const Json* preset = nullptr;
        if (!op.preset_material.empty()) {
            const Json* te = find_tool_entry(job, op.tool_id);
            const Json* ps = te ? te->get("presets") : nullptr;
            // a measured entry has no presets of its own: use its Makera twin's (as the app does)
            if (!ps && te && job.makera.t == Json::T::Obj)
                if (const Json* arr = job.makera.get("tools"))
                    for (auto& e : arr->arr)
                        if (!str(*te, "makera_id", "").empty() && str(e, "makera_id", "") == str(*te, "makera_id", "")) { ps = e.get("presets"); break; }
            preset = ps ? ps->get(op.preset_material) : nullptr;
            if (!preset) throw std::runtime_error(where + ": no preset for tool '" + op.tool_id + "' and material '" + op.preset_material + "'");
        }
        auto val = [&](const char* k, const char* pk) {
            const Json* v = o.get(k);
            if (v && v->t == Json::T::Num) return v->num;
            if (preset) { double pv = num(*preset, pk, NAN); if (!std::isnan(pv)) return pv; }
            throw std::runtime_error(where + ": missing number '" + std::string(k) + "' (and no preset value)");
        };
        op.rpm = val("rpm", "rpm");
        op.feed = val("feed", "feed");
        op.plunge_feed = val("plunge_feed", "plunge_feed");
        op.boundary_offset = num(o, "boundary_offset", 0);
        op.angle = num(o, "angle", 0);
        {  // "off" / "on" / "auto"
            const std::string a = str(o, "air", "off");
            op.air = a == "on" ? 1 : a == "auto" ? 2 : 0;
        }
        op.on_reach_refuse = str(o, "on_reach", "refuse") != "limit";
        if (is_2d(op.type)) {
            op.chamfer_width = num(o, "chamfer_width", op.chamfer_width);
            op.ramp_angle = num(o, "ramp_angle", 0);
            if (op.ramp_angle < 0 || op.ramp_angle > 45) throw std::runtime_error(where + ": 'ramp_angle' must be 0..45 degrees");
            // chamfer: depth follows from the width; v-carve: depth 0 = only limited by the bit and the stock
            if (op.type == OpType::Cutout) op.depth = job.H;  // always through the stock, never below it
            else
            op.depth = num(o, "depth", (op.type == OpType::Chamfer || op.type == OpType::VCarve) ? 0.0 : NAN);
            if (!(op.depth > 0) && op.type != OpType::Chamfer && op.type != OpType::VCarve)
                throw std::runtime_error(where + ": 'depth' (mm below the stock top, > 0) missing");
            if (op.type == OpType::Chamfer && !(op.chamfer_width > 0)) throw std::runtime_error(where + ": 'chamfer_width' must be > 0");
            op.stepdown = (op.type == OpType::Drill || op.type == OpType::VCarve || op.type == OpType::Thread) ? num(o, "stepdown", 1e9) : val("stepdown", "stepdown");
            if (!(op.stepdown > 0)) throw std::runtime_error(where + ": 'stepdown' must be > 0");
            if (op.type == OpType::VCarve) op.stepover = num(o, "stepover", 0);  // 0 = automatic (from the tip)
            if (op.type == OpType::Pocket) {
                op.stepover = val("stepover", "stepover");
                if (!(op.stepover > 0)) throw std::runtime_error(where + ": 'stepover' must be > 0");
            }
            std::string side = str(o, "side", op.type == OpType::Engrave ? "on" : "outside");
            op.side = side == "inside" ? Side::Inside : side == "on" ? Side::On : Side::Outside;
            if (op.type == OpType::Engrave) op.side = Side::On;
            if (const Json* sh = o.get("shapes"))
                for (auto& v : sh->arr)
                    if (v.t == Json::T::Num) op.shapes.push_back((int)v.num);
            if (const Json* c = o.get("climb")) op.climb = !(c->t == Json::T::Bool && !c->b);
            op.tabs = (int)num(o, "tabs", 0);
            op.tab_width = num(o, "tab_width", op.type == OpType::Cutout ? 0.0 : op.tab_width);
            op.tab_height = num(o, "tab_height", op.type == OpType::Cutout ? 0.0 : op.tab_height);
            op.frame_min = num(o, "frame", op.frame_min);
            if (const Json* ce = o.get("clear_edge")) op.clear_edge = !(ce->t == Json::T::Bool && !ce->b);
            op.peck = num(o, "peck", 0);
            if (op.type == OpType::Thread) {
                op.passes = (int)num(o, "passes", 2);
                op.thread_fit = num(o, "fit", 0);
                if (op.passes < 1 || op.passes > 10) throw std::runtime_error(where + ": 'passes' must be 1..10");
                if (op.thread_fit < 0 || op.thread_fit > 0.3) throw std::runtime_error(where + ": 'fit' must be 0..0.3 mm");
            }
            if (const Json* fs = o.get("follow_surface")) op.follow_surface = fs->t == Json::T::Bool && fs->b;
            if (op.follow_surface && op.type != OpType::Engrave)
                throw std::runtime_error(where + ": 'follow_surface' is only for engrave operations");
            if (op.follow_surface && job.kind == "cnc2d") throw std::runtime_error(where + ": 'follow_surface' needs a relief model");
        } else if (op.type == OpType::Roughing) {
            op.stepdown = val("stepdown", "stepdown");
            op.stepover = val("stepover", "stepover");
            op.stock_to_leave = num(o, "stock_to_leave", 0);
        } else {
            op.scallop = num(o, "scallop", NAN);
            op.stepover = num(o, "stepover", 0);
            if (std::isnan(op.scallop) && op.stepover <= 0 && preset) op.stepover = num(*preset, "stepover", 0);
            if (std::isnan(op.scallop) && op.stepover <= 0) throw std::runtime_error(where + ": give 'stepover' or 'scallop'");
            op.sample_step = num(o, "sample_step", 0.05);
            op.leave_tol = num(o, "leave_tol", 0.01);
            // 
            op.ridge = num(o, "ridge", NAN);
            if (const Json* sa = o.get("slope_aware")) op.slope_aware = !(sa->t == Json::T::Bool && !sa->b);
            if (preset) op.preset_stepover = num(*preset, "stepover", NAN);
            op.preset_stepover = num(o, "preset_stepover", op.preset_stepover);
            const std::string pc = str(o, "preset_cap", "auto");
            op.preset_cap = pc == "on" ? 1 : pc == "off" ? 2 : 0;
            if (const Json* is = o.get("inside_stock")) op.inside_stock = !(is->t == Json::T::Bool && !is->b);
            if (const Json* orr = o.get("order_runs")) op.order_runs = !(orr->t == Json::T::Bool && !orr->b);
        }
        op.rest_tol = num(o, "rest_tol", NAN);
        if (const Json* ch = o.get("chain")) op.chain = !(ch->t == Json::T::Bool && !ch->b);
        if (op.feed > job.max_feed || op.plunge_feed > job.max_feed)
            throw std::runtime_error(where + ": feed above max_feed " + std::to_string((int)job.max_feed));
        if (op.angle != 0 && op.angle != 90) throw std::runtime_error(where + ": angle must be 0 or 90");
        job.ops.push_back(op);
    }
    // material name for the header: from the first preset if the job does not name one
    if (job.material_name2.empty())
        for (auto& op : job.ops)
            if (!op.preset_material.empty()) { job.material_name2 = op.preset_material; break; }
    return job;
}

}  // namespace z1

namespace z1 {

void job_stock_position(const Job& job, double& sx, double& sy) {
    sx = job.stock_x;
    sy = job.stock_y;
    if (job.place_cert() != PlaceCert::Machine) return;
    const Bracket& b = job.machine.bracket;
    const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
    sx = b.ix() + (job.machine_origin.wx() - b.anchor_mx) - sh.x;
    sy = b.iy() + (job.machine_origin.wy() - b.anchor_my) - sh.y;
}

ReachRect job_reach_stock(const Job& job) {
    double sx = 0, sy = 0;
    job_stock_position(job, sx, sy);
    ReachRect r = machine_reach(job.machine);
    r.x0 -= sx; r.x1 -= sx; r.y0 -= sy; r.y1 -= sy;
    return r;
}

double job_reach_tol(const Job& job) { return job.place_cert() == PlaceCert::Eye ? job.machine.reach.plate_tol : 0.0; }

void job_g54(const Job& job, double& gx, double& gy, double& ax, double& ay) {
    const Machine& M = job.machine;
    if (job.place_cert() == PlaceCert::Machine) {
        gx = job.machine_origin.wx();
        gy = job.machine_origin.wy();
    } else {
        double sx = 0, sy = 0;
        job_stock_position(job, sx, sy);
        const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
        double ox = 0, oy = 0;
        anchor1_offset(M, sx + sh.x, sy + sh.y, ox, oy);
        gx = M.reach.cfg_anchor_mx + ox;
        gy = M.reach.cfg_anchor_my + oy;
    }
    ax = gx - M.reach.cfg_anchor_mx;
    ay = gy - M.reach.cfg_anchor_my;
}

}  // namespace z1
