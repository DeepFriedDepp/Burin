#include "history.hpp"

#include <cstdio>
#include <filesystem>

namespace z1app {

namespace {
std::string routine_key(const z1::RoutineSettings& R) { return z1::routines_to_json(R); }
std::string op_key(const OpUI& u, const std::string& tool) {
    char b[600];
    std::snprintf(b, sizeof b, "%d|%d|%s|%g|%g|%g|%g|%g|%g|%g|%d|%d|%d|%g|%d|%d|%g|%g|%g|%g|%g|%s", (int)u.type, (int)u.enabled, tool.c_str(), u.rpm,
                  u.feed, u.plunge, u.stepdown, u.stepover, u.leave, u.scallop, (int)u.refuse_reach, u.angle, (int)u.side, u.depth, (int)u.climb,
                  u.tabs, u.tab_width, u.tab_height, u.peck, u.ramp_angle, u.chamfer_width, u.name.c_str());
    std::string s = b;
    for (int id : u.shapes) s += std::to_string(id) + ",";
    s += "|" + std::to_string((int)u.slope_aware) + std::to_string(u.ridge) + std::to_string(u.preset_cap) + std::to_string((int)u.inside_stock) +
         std::to_string((int)u.order_runs) + std::to_string((int)u.fine_first);
    if (u.follow_surface) s += "fs";
    s += "|q" + std::to_string(u.quality);
    return s;
}
std::string clamp_key(const z1::KeepOut& c) {
    char b[200];
    std::snprintf(b, sizeof b, "%g,%g,%g,%g,%g", c.x0, c.x1, c.y0, c.y1, c.z_top);
    return b;
}
std::string fname(const std::string& p) { return std::filesystem::path(p).filename().string(); }
}  // namespace

std::string describe_change(const ProjectState& a, const ProjectState& b) {
    if (a.has_project != b.has_project) return b.has_project ? "New project" : "Close project";
    if (a.model_path != b.model_path) {
        if (b.model_path.empty()) return "Delete model " + fname(a.model_path);
        if (a.model_path.empty()) return "Add model " + fname(b.model_path);
        return "Replace model with " + fname(b.model_path);
    }
    if (a.design_path != b.design_path) {
        if (b.design_path.empty()) return "Delete design " + fname(a.design_path);
        if (a.design_path.empty()) return "Add design " + fname(b.design_path);
        return "Replace design with " + fname(b.design_path);
    }
    if (a.user_lib_text != b.user_lib_text) return "Edit tool library";
    const auto &x = a.xf, &y = b.xf;
    if (x.unit != y.unit) return "Change model units";
    for (int k = 0; k < 9; ++k)
        if (x.orient[k] != y.orient[k]) return "Turn model";
    if (x.mirror != y.mirror) return "Mirror model";
    if (x.rotate != y.rotate) return "Rotate model";
    if (x.scale != y.scale || x.scale_z != y.scale_z || x.stretch_y != y.stretch_y) return "Scale model";
    if (x.ox != y.ox || x.oy != y.oy) return "Move model";
    if (a.link_height != b.link_height) return "Height follows scale";
    if (a.placement != b.placement) return "Change grounding";
    if (a.L != b.L || a.W != b.W || a.H != b.H) return "Change stock size";
    if (a.material != b.material) return "Change material";
    if (a.outside != b.outside) return "Change outside-the-model rule";
    if (a.stock_x != b.stock_x || a.stock_y != b.stock_y) return "Move stock on the bed";
    if (a.bracket_on != b.bracket_on) return b.bracket_on ? "Put the L-bracket on the bed" : "Take the L-bracket off the bed";
    if (a.origin != b.origin) return "Change work origin";
    if (routine_key(a.routines) != routine_key(b.routines)) return "Change machine routines";
    if (a.clamps.size() < b.clamps.size()) return "Add clamp";
    if (a.clamps.size() > b.clamps.size()) return "Delete clamp";
    for (size_t i = 0; i < a.clamps.size(); ++i)
        if (clamp_key(a.clamps[i]) != clamp_key(b.clamps[i])) return "Edit clamp";
    if (a.ops.size() < b.ops.size()) return "Add toolpath " + b.ops.back().name;
    if (a.ops.size() > b.ops.size()) return "Delete toolpath";
    {
        bool same_set = true, same_order = true;
        for (size_t i = 0; i < a.ops.size(); ++i) {
            const std::string ka = op_key(a.ops[i], i < a.op_tool_ids.size() ? a.op_tool_ids[i] : ""),
                              kb = op_key(b.ops[i], i < b.op_tool_ids.size() ? b.op_tool_ids[i] : "");
            if (ka == kb) continue;
            same_order = false;
            if (a.ops[i].name != b.ops[i].name) {
                same_set = false;
                break;
            }
            const std::string ta = i < a.op_tool_ids.size() ? a.op_tool_ids[i] : "", tb = i < b.op_tool_ids.size() ? b.op_tool_ids[i] : "";
            if (ta != tb) return "Change bit of " + b.ops[i].name;
            if (a.ops[i].enabled != b.ops[i].enabled) return (b.ops[i].enabled ? "Enable " : "Disable ") + b.ops[i].name;
            return "Edit " + b.ops[i].name;
        }
        if (!same_order && !same_set) {
            bool renamed = a.ops.size() == b.ops.size();
            for (size_t i = 0; i < a.ops.size() && renamed; ++i) renamed = a.ops[i].type == b.ops[i].type;
            return renamed ? "Rename or reorder toolpaths" : "Reorder toolpaths";
        }
    }
    if (a.machine_keepouts.size() != b.machine_keepouts.size() || a.machine_clearance != b.machine_clearance) return "Edit tool sensor";
    for (size_t i = 0; i < a.machine_keepouts.size(); ++i)
        if (clamp_key(a.machine_keepouts[i]) != clamp_key(b.machine_keepouts[i]) || a.machine_keepouts[i].measured != b.machine_keepouts[i].measured)
            return "Edit tool sensor";
    if (a.job_name != b.job_name) return "Rename job";
    if (a.model_name != b.model_name) return "Rename model";
    if (a.design_name != b.design_name) return "Rename design";
    if (a.design_placement != b.design_placement) return "Change design placement";
    if (a.job_type != b.job_type) return "Change job type";
    return "Edit";
}

}  // namespace z1app
