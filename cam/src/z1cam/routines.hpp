// Machine-side routines written at the top of the G-code: work origin from the
// L-bracket, change to the wired probe, XY origin probe (corner or boss centre), surface leveling, stock-top Z
// probe (centre of the stock by default), tool-length measurement of the first bit at the sensor, boundary
// trace of the working area.
//
// How the firmware runs each routine, and why most of them are UNVERIFIED when written into a file,
// is in routines.cpp. Everything here works in the stock frame
// (X0 Y0 = stock front-left, Z0 = stock top); G-code lines are written in the job's origin frame.
#pragma once
#include <cmath>
#include <string>
#include <vector>

#include "z1cam/geom.hpp"
#include "z1cam/machine.hpp"
#include "z1cam/origin.hpp"

namespace z1 {

struct RoutineSettings {
    // write the routines into the file : off for new jobs (Makera's app probes, Auto Z, margin
    // scan, Auto Blow); a job file with a "routines" object but no "embed" key is an older one and keeps them (on)
    bool embed = false;
    double probe_tip = 2.0;     // wired probe stylus ball diameter, mm (firmware default; UNVERIFIED, D11)
    // XY origin probe at the chosen origin (outside corner M480.1-4, or boss centre M480.10)
    bool xy_probe = true;
    double xy_inset = 10;       // the probe starts this far inside the corner (rough origin must be within inset - tip/2 - 1)
    double xy_dist = 20;        // corner: move out / probe distance; centre: margin beyond half the stock size
    double xy_depth = 2;        // the faces are probed this far below the stock top
    // stock-top Z probe (M495 ... O F)
    bool z_probe = true;
    // 0 = centre of the stock top, moved to the nearest safe point when a clamp covers it (the default);
    // 1 = automatic (first leveling point, else 10 mm in from the origin corner); 2 = the point z_x, z_y.
    // Z0 at the bed: always beside the stock (10 mm in front of the front-left corner) unless 2.
    int z_point_mode = 0;
    double z_x = 10, z_y = 10;  // probe point in the stock frame (mode 2)
    // tool-length measurement at the sensor: change to the first bit right after the Z probe (the firmware measures it
    // on the sensor, which ties the probed Z0 to the bit). VERIFIED dialect (T<n> M6).
    bool sensor_step = true;
    // stock against the L-bracket: write the work XY origin as G10 L2 P0 (anchor 1 + offset), as Makera sends it live
    bool bracket_origin = true;
    // surface leveling (M495 ... A B I J H -> firmware grid, firmware compensation); off by default
    bool level = false;
    int level_nx = 5, level_ny = 5;   // grid points including both edges (Makera family default, D5)
    double level_margin = 5;          // grid kept this far inside the stock and the job's extent
    double level_height = 5;          // travel height above the surface between grid points
    // boundary trace
    bool trace = true;
    int trace_mode = 0;         // 0 = G0 rectangle at safe Z with the first bit (VERIFIED dialect); 1 = firmware laser trace (M495 C D)
    bool any() const { return xy_probe || z_probe || level || trace; }
    bool needs_probe() const { return xy_probe || z_probe || level || (trace && trace_mode == 1); }
};

struct RoutineStep {
    std::string kind;   // "origin_set", "probe_change", "xy_probe", "leveling", "z_probe", "sensor", "trace"
    std::string title;  // short title for lists and the timeline
    bool verified = false;
    std::string evidence;              // why it is (UN)VERIFIED
    std::vector<std::string> gcode;    // lines written to the file (origin frame)
    std::string detail;                // what the machine does, for the setup sheet
    std::vector<V3> points;            // probe touch points / grid points / trace corners (stock frame), for the views
};

struct RoutinePlan {
    std::vector<RoutineStep> steps;    // in file order (tool changes of the job itself are not included)
    std::vector<std::string> warnings; // reach / clamp / geometry problems found while planning
    // geometry for the views (stock frame)
    double ex0 = 0, ey0 = 0, ex1 = 0, ey1 = 0;  // job X/Y extent used for the trace / leveling / M495 X Y
    bool have_xy = false, have_z = false, have_grid = false, have_trace = false;
    V3 xy_start{};                     // where the XY probe starts (stock frame, on the stock top)
    std::vector<V3> xy_touch;          // touch points of the XY probe (stock frame)
    V3 z_point{};                      // Z probe point (stock frame; z = the surface it touches)
    std::vector<V3> grid;              // leveling points (stock frame)
    double grid_x0 = 0, grid_y0 = 0, grid_w = 0, grid_d = 0;
    std::string sentence;              // origin sentence
    int first_tool = 0;                // T number of the first bit (trace mode 0 runs with it)
    bool have_origin_set = false;      // G10 L2 P0 from the L-bracket
    double g10_x = 0, g10_y = 0;       // its values (machine coordinates)
    double origin_dx = 0, origin_dy = 0;  // the job's X0 Y0 relative to the bracket's inside corner (anchor 1)
    bool bracket_origin_manual = false;   // stock against the bracket but G10 not written: set "(dx, dy) from anchor 1" by hand
    V3 z_wanted{};                     // where the Z probe should have gone (stock frame) before the safety search
    bool z_moved = false;              // moved to the nearest safe point
    std::string z_note;                // why (for a card)
    bool have_sensor = false;          // the tool-length measurement step is written
    // the path area (tool centre of every move) checked against the machine's reach (machine_reach, minus the
    // placement's tolerance); with an embedded boundary trace, the trace rectangle (+ the tool radius) too
    bool area_known = false;           // the stock's place on the bed is known (machine file)
    double area_cx0 = 0, area_cy0 = 0, area_cx1 = 0, area_cy1 = 0;  // path area, tool centre (bed coordinates)
    double spare_left = 0, spare_front = 0, spare_right = 0, spare_back = 0;  // reach left on each side (mm, tolerance not taken off)
    double reach_tol = 0;
    double area_bx0 = 0, area_by0 = 0, area_bx1 = 0, area_by1 = 0;  // bed coordinates
    bool area_fits = true;
    std::string area_line;             // "Working area X 5.0-155.0, Y 5.0-195.0 - fits the Z1"
    std::vector<std::string> area_problems;  // why it does not fit (travel)
    std::vector<std::string> area_notes;     // overlaps with the bracket / clamps (the guard checks the depths)
};

struct RoutineInput {
    double L = 0, W = 0, H = 0;
    WorkOrigin origin;
    double safe_z = 15;                // stock frame (above the stock top)
    double ex0 = 0, ey0 = 0, ex1 = 0, ey1 = 0;  // X/Y extent of the job's moves (stock frame)
    int first_tool = 1;
    std::string first_tool_name;
    // optional: where the stock sits on the bed and what is around it, for reach / clamp warnings
    bool have_bed = false;
    double stock_x = 0, stock_y = 0;
    Machine machine;
    std::vector<KeepOut> clamps;
    bool bracket_on = false;           // the L-bracket is on the bed (machine.bracket)
    bool extent_has_radius = false;    // ex0..ey1 already include the tool radius (the working area)
    // the tool centre's extent (stock frame; NaN = use ex0..ey1) and the reach kept back for the placement
    // (NaN = from the machine: 0 against the bracket, else its plate tolerance)
    double cx0 = NAN, cy0 = NAN, cx1 = NAN, cy1 = NAN;
    double reach_tol = NAN;
};

RoutinePlan plan_routines(const RoutineSettings& r, const RoutineInput& in);

// Job-file "routines" object <-> settings (shared by the CLI's job reader and the app). Throws on bad values.
struct Json;
void routines_from_json(const Json& r, RoutineSettings& R);
std::string routines_to_json(const RoutineSettings& R);  // one-line JSON object

// The lines written to the file for the plan (empty when r.embed is false or nothing is on), with a
// header comment. `out` converts a stock-frame point to the origin frame.
std::vector<std::string> routine_lines(const RoutinePlan& p);

// Setup-sheet section (markdown) listing every routine in order, VERIFIED / UNVERIFIED, and what to
// do on the machine.
std::string routine_sheet(const RoutineSettings& r, const RoutinePlan& p, const std::vector<std::pair<int, std::string>>& tool_changes);

}  // namespace z1
