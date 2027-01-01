// Tool assembly: cutting profile + non-cutting envelope (shank, stop collar, collet nut).
// All heights are measured upward from the tool tip; radii from the tool axis (mm).
#pragma once
#include <string>
#include <vector>

#include "z1cam/gcode.hpp"
#include "z1cam/json.hpp"

namespace z1 {

enum class ToolKind { Flat, Ball, VBit };
constexpr double kThreadHoleTol = 0.15;  // a drawn circle this close to a thread's hole, or to its nominal size, is meant for it
enum class Part { Cutting = 0, Shank = 1, Collar = 2, Holder = 3 };
const char* part_name(Part p);

struct Tool {
    int number = 0;
    std::string name, id;
    ToolKind kind = ToolKind::Flat;
    double R = 0;            // nominal cutter radius (flat/ball radius; V-bit cone radius at full width)
    double rt = 0;           // V-bit tip radius
    double half_angle = 0;   // V-bit half angle (deg)
    double flute = 0;        // cutting length
    double shank_r = 0;
    double stickout = NAN;   // tip -> underside of stop collar
    // the tool-length sensor sets each bit's Z, so the stick-out only matters for collar clearance. When it
    // was not measured it is ASSUMED to be Makera's shoulder length (LS) and only drives the collar warning.
    bool stickout_assumed = false;
    bool stickout_example = false;  // the number is an example shipped with Burin, not measured on this bit
    double collar_r = NAN, collar_h = NAN;
    double nut_r = NAN, nut_h = NAN;
    std::vector<std::string> notes;  // what is assumed / unknown

    // derived (finalize)
    double r_cut = 0;  // max radius of the cutting part
    double tan_ha = 0, inv_tan = 0;   // V-bit
    double shank_lim = 0;             // max(shank_r, R)
    double collar_eff_r = NAN;        // collar radius used (shank radius if outline unknown)
    double nut_bottom = NAN;
    void finalize();

    double cut_h(double r) const;            // cutting surface height at r (r <= r_cut)
    double contact_radius(double s) const;   // argmax_r (s*r - cut_h(r)) on [0, r_cut]
    double cone_h(double r) const;           // geometric tool body lower surface ignoring flute limit
    // Lowest non-cutting body height at radius r (+inf if no known non-cutting body there).
    double noncut_h(double r, Part* part = nullptr) const;
    // Lowest body height at radius r (cutting or not), +inf if nothing.
    double body_h(double r) const;
    double max_r() const;  // largest known body radius
    // Cutting radius at height h above the tip (0 below the tip).
    double radius_at_height(double h) const;
    bool is_drill = false;
    double thread_d = 0, thread_pitch = 0, thread_drill = 0;  // a thread mill (0 = it is none): nominal size, pitch, hole to drill
    bool probe = false;      // the wired probe (T0): never cuts; any contact beyond a touch is a collision
    bool collar_known() const { return !std::isnan(stickout) && !std::isnan(collar_r); }
    bool holder_known() const { return collar_known() && !std::isnan(collar_h) && !std::isnan(nut_r); }
};

// Build tools from ;@MKR|TOOL header records, then overlay measured data from the library
// (matched by "makera_id"). Library may be null. If the file loads the probe (T0 M6, M480, M495), a
// probe tool number 0 is added (make_probe_tool).
std::vector<Tool> tools_from_header(const GCodeFile& g, const Json* library);

// The wired probe as a tool body: stylus ball (tip_d), stylus 20 mm long, housing radius 10 mm above it.
// Stylus length and housing size are nominal (UNVERIFIED, not measured).
Tool make_probe_tool(double tip_d);

}  // namespace z1
