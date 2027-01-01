#include "z1cam/tool.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace z1 {

const char* part_name(Part p) {
    switch (p) {
        case Part::Cutting: return "cutting";
        case Part::Shank: return "shank";
        case Part::Collar: return "collar";
        case Part::Holder: return "holder";
    }
    return "?";
}

void Tool::finalize() {
    if (shank_r <= 0) shank_r = R;
    tan_ha = kind == ToolKind::VBit ? std::tan(half_angle * M_PI / 180.0) : 0;
    inv_tan = tan_ha > 0 ? 1.0 / tan_ha : 0;
    r_cut = kind == ToolKind::VBit ? std::min(R, rt + flute * tan_ha) : R;
    shank_lim = std::max(shank_r, R);
    collar_eff_r = std::isnan(stickout) ? NAN : (std::isnan(collar_r) ? shank_r : collar_r);
    nut_bottom = (std::isnan(stickout) || std::isnan(nut_r)) ? NAN : stickout + (std::isnan(collar_h) ? 0.0 : collar_h);
}

double Tool::cone_h(double r) const {
    switch (kind) {
        case ToolKind::Flat: return 0;
        case ToolKind::Ball: {
            double rr = std::min(r, R);
            return R - std::sqrt(std::max(0.0, R * R - rr * rr));
        }
        case ToolKind::VBit: return std::max(0.0, r - rt) * inv_tan;
    }
    return 0;
}

double Tool::radius_at_height(double h) const {
    if (h < 0) return 0;
    switch (kind) {
        case ToolKind::Flat: return r_cut;
        case ToolKind::Ball: return h >= R ? r_cut : std::min(r_cut, std::sqrt(std::max(0.0, R * R - (R - h) * (R - h))));
        case ToolKind::VBit: return std::min(r_cut, rt + h * tan_ha);
    }
    return r_cut;
}

double Tool::cut_h(double r) const { return cone_h(r); }

double Tool::contact_radius(double s) const {
    if (s <= 1e-12) return 0;
    switch (kind) {
        case ToolKind::Flat: return r_cut;
        case ToolKind::Ball: return std::min(r_cut, R * s / std::sqrt(1 + s * s));
        case ToolKind::VBit: return (s * tan_ha >= 1.0) ? r_cut : std::min(rt, r_cut);
    }
    return 0;
}

double Tool::noncut_h(double r, Part* part) const {
    double best = kInf;
    Part bp = Part::Shank;
    // Shank (and, for V-bit/ball, the part of the cutter body above the flute length).
    if (r <= shank_lim + 1e-12) {
        double h = flute;
        if (r <= R + 1e-12) h = std::max(flute, cone_h(r));
        best = h;
    }
    // collar: unknown outline is checked at least shank-sized (collar_eff_r)
    if (r <= collar_eff_r + 1e-12 && stickout < best) { best = stickout; bp = Part::Collar; }  // NaN compares false
    if (r <= nut_r + 1e-12 && nut_bottom < best) { best = nut_bottom; bp = Part::Holder; }
    if (part) *part = bp;
    return best;
}

double Tool::body_h(double r) const {
    double h = kInf;
    if (r <= r_cut + 1e-12) h = cut_h(r);
    return std::min(h, noncut_h(r));
}

double Tool::max_r() const {
    double m = shank_lim;
    if (!std::isnan(collar_eff_r)) m = std::max(m, collar_eff_r);
    if (!std::isnan(nut_bottom)) m = std::max(m, nut_r);
    return m;
}

namespace {
double num(const std::map<std::string, std::string>& kv, const char* k, double d) {
    auto it = kv.find(k);
    if (it == kv.end() || it->second.empty()) return d;
    return std::atof(it->second.c_str());
}
double jnum(const Json* o, const char* k) {
    if (!o) return NAN;
    const Json* v = o->get(k);
    return (v && v->t == Json::T::Num) ? v->num : NAN;
}
}  // namespace

std::vector<Tool> tools_from_header(const GCodeFile& g, const Json* library) {
    std::vector<Tool> out;
    for (auto* r : g.all("TOOL")) {
        Tool t;
        t.number = (int)num(r->kv, "number", 0);
        t.name = r->kv.count("name") ? r->kv.at("name") : "";
        t.id = r->kv.count("id") ? r->kv.at("id") : "";
        std::string type = r->kv.count("type") ? r->kv.at("type") : "";
        double d = num(r->kv, "diameter", 0);
        double tip = num(r->kv, "tipdiameter", d);
        double ha = num(r->kv, "halfAngle", 0);
        t.R = d / 2;
        t.flute = num(r->kv, "flutelength", 0);
        t.shank_r = num(r->kv, "handlediameter", d) / 2;
        if (ha > 0) { t.kind = ToolKind::VBit; t.half_angle = ha; t.rt = tip / 2; }
        else if (type.find("Ball") != std::string::npos) t.kind = ToolKind::Ball;
        else t.kind = ToolKind::Flat;
        t.notes.push_back("geometry from ;@MKR|TOOL header");
        // overlay measured library data
        const Json* lib = nullptr;
        if (library) {
            if (const Json* arr = library->get("tools")) {
                for (auto& e : arr->arr) {
                    const Json* mid = e.get("makera_id");
                    const Json* oid = e.get("id");
                    if ((mid && mid->t == Json::T::Str && mid->str == t.id) || (oid && oid->t == Json::T::Str && oid->str == t.id)) {
                        lib = &e;
                        break;
                    }
                }
            }
        }
        if (lib) {
            double v;
            if (!std::isnan(v = jnum(lib, "tip_diameter"))) {
                // a drill's "tip" is its full diameter: its point stays the cone of the header (it was simulated flat-ended)
                const Json* ty = lib->get("type");
                if (ty && ty->str_or("") == "drill") t.is_drill = true;
                else if (t.kind == ToolKind::VBit) t.rt = v / 2;
                else t.R = v / 2;
            }
            if (!std::isnan(v = jnum(lib, "cutting_length"))) t.flute = v;
            if (!std::isnan(v = jnum(lib, "shank_diameter"))) t.shank_r = v / 2;
            if (const Json* th = lib->get("thread"); th && jnum(th, "spec") > 0 && jnum(th, "pitch") > 0) {
                t.thread_d = jnum(th, "spec");
                t.thread_pitch = jnum(th, "pitch");
                t.thread_drill = jnum(th, "drill_diameter");
                if (const double ls = jnum(lib, "shoulder_length"); ls > 0) t.flute = std::min(t.flute, ls);
            }
            t.stickout = jnum(lib, "stickout");
            if (const Json* ex = lib->get("stickout_example"); ex && ex->t == Json::T::Bool && ex->b) t.stickout_example = !std::isnan(t.stickout);
            if (std::isnan(t.stickout)) {  // the shoulder length (LS) as an ASSUMED stick-out
                const double ls = jnum(lib, "shoulder_length");
                if (ls > 0) { t.stickout = std::max(ls, t.flute); t.stickout_assumed = true; }
            }
            if (const Json* c = lib->get("collar")) {
                double cd = jnum(c, "diameter");
                t.collar_r = std::isnan(cd) ? NAN : cd / 2;
                t.collar_h = jnum(c, "height");
            }
            if (const Json* h = lib->get("holder")) {
                double nd = jnum(h, "collet_nut_diameter");
                t.nut_r = std::isnan(nd) ? NAN : nd / 2;
                t.nut_h = jnum(h, "collet_nut_height");
            }
            const Json* nm = lib->get("id");
            t.notes.push_back("measured data from tool library entry '" + (nm ? nm->str_or("?") : std::string("?")) + "'");
        } else {
            t.notes.push_back("no tool library entry (makera_id " + t.id + ")");
        }
        if (std::isnan(t.stickout)) t.notes.push_back("stick-out unknown: collar/holder not modelled");
        else if (t.stickout_example) t.notes.push_back("stick-out is an example value: check it on your bit");
        else if (t.stickout_assumed) t.notes.push_back("stick-out ASSUMED = shoulder length (LS); collar at shank radius");
        else if (std::isnan(t.collar_r)) t.notes.push_back("collar outline unknown: collar checked at shank radius only");
        if (!std::isnan(t.stickout) && std::isnan(t.nut_r)) t.notes.push_back("collet nut outline unknown: not checked");
        t.finalize();
        out.push_back(t);
    }
    bool uses_probe = false;
    for (auto& r : g.routines) uses_probe |= r.kind == "probe_change" || r.kind == "xy_probe" || r.kind == "z_probe" || r.kind == "leveling" ||
                                             r.kind == "margin";
    for (auto& m : g.moves) uses_probe |= m.tool == 0;
    bool have0 = false;
    for (auto& t : out) have0 |= t.number == 0;
    if (uses_probe && !have0) out.push_back(make_probe_tool(g.probe_tip));
    return out;
}

Tool make_probe_tool(double tip_d) {
    Tool t;
    t.number = 0;
    t.name = "wired probe";
    t.id = "probe";
    t.kind = ToolKind::Ball;
    t.R = tip_d / 2;
    t.shank_r = tip_d / 2;
    t.flute = tip_d / 2;
    t.stickout = 20;   // stylus length to the housing (nominal)
    t.collar_r = 10;   // housing radius (nominal)
    t.collar_h = 30;
    t.probe = true;
    t.notes.push_back("wired probe: stylus " + std::to_string(tip_d) + " mm; stylus length 20 mm and housing 20 mm diameter are nominal (UNVERIFIED)");
    t.finalize();
    return t;
}

}  // namespace z1
