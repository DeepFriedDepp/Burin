// Machine geometry: the bed (work area) and keep-out zones such as the Z1's tool-length sensor in
// the rear-right corner of the bed.
//
// Bed coordinates: X to the right, Y to the back, origin at the front-left corner of the work
// area, Z0 = top of the bed / wasteboard. The stock sits on the bed with its front-left corner at
// (stock_x, stock_y), so a work-coordinate point (x, y, z) (zero at the stock's top front-left
// corner) is at bed (x + stock_x, y + stock_y, z + H).
#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace z1 {

struct KeepOut {
    std::string id, name;
    double x0 = 0, x1 = 0, y0 = 0, y1 = 0;  // footprint on the bed (mm)
    double z_top = NAN;                     // height above the bed; NaN = unknown, treated as full height
    bool measured = false;                  // false = provisional numbers, guard reports UNCHECKED
    std::string note;
    double clearance = NAN;                 // distance every tool part keeps from it; NaN = the machine's clearance
    bool bracket = false;                   // one of the L-bracket's arms (the stock is pushed against it on purpose)
};

// The L-bracket (Makera's "anchor"): two arms from the work area's front-left corner, one along X and one
// along Y. Its inside corner is the firmware's anchor 1. Geometry from Makera's controller drawing and the
// Z1 built-in config (arm 100 x 15 mm); height unknown. UNVERIFIED until measured.
struct Bracket {
    bool defined = false;           // the machine file describes one
    double x0 = 0, y0 = 0;          // outer corner on the bed
    double arm_x = 100, arm_y = 100;  // arm lengths along X and along Y
    double width = 15;              // arm width (Makera anchor_width)
    double height = 6;              // above the bed: no Makera source gives it (thin / thick variants exist); a guess
    bool measured = false;
    double clearance = 0.2;         // the stock is pushed against it, so only a small margin
    // machine coordinates of anchor 1 (the inside corner): the measured machine's config.txt; the firmware's
    // configZ1.default has -192.4 / -194.3. Calibrate reach replaces them with measured values.
    double anchor_mx = -189.55, anchor_my = -193.83;
    bool anchor_measured = false;
    std::string anchor_source = "config.txt of the measured machine (anchor1_x / anchor1_y in its coordinate section)";
    double ix() const { return x0 + width; }  // inside corner on the bed = anchor 1
    double iy() const { return y0 + width; }
};

// One measured / assumed fact about the machine, for the Bed -> Advanced table.
struct MachineFact {
    std::string item, value;
    std::string status;   // "Measured", "Assumed", "Unverified", "Firmware"
    std::string source;
};

// The clamp bar: size used for new clamps; the screw head on top is ASSUMED.
struct ClampSpec {
    double length = 65.08, width = 18, thickness = 5.07;  // caliper (length, thickness), photo (width)
    double screw_head = 6;                                // ASSUMED: above the clamp bar
    bool screw_measured = false;
    double stack() const { return thickness + screw_head; }  // clamp + screw above whatever it sits on
};

// where the tool centre can go. The firmware halts with a soft-limit error on any move whose target, in
// machine coordinates, is below soft_endstop.*_min or above the hard-coded max (-1 on X, Y and Z), on homed axes, except
// while it is probing. Anchor 1 (the L-bracket's inside corner) ties machine coordinates to
// the bed plate: plate = bracket inside corner + (machine - anchor1).
struct Reach {
    bool enabled = true;                                    // soft_endstop.enable
    double x_min = -207.0, y_min = -206.0, z_min = -102.0;  // config.txt of the measured machine
    double x_max = -1.0, y_max = -1.0, z_max = -1.0;        // firmware source: hard-coded, not in any config
    std::string min_source = "config.txt of the measured machine (soft_endstop.x_min / y_min)";
    std::string max_source = "firmware source (soft-endstop max fixed at -1 mm in the code; no config sets it)";
    // extra reach kept when the stock is placed by the plate's edges instead of against the L-bracket: the plate's corner is
    // tied to anchor 1 only through the bracket's position on the plate, measured from a photo (+-1-2 mm)
    double plate_tol = 1.0;
    // feeds and acceleration (config.txt of the measured machine): the firmware slows a move so no axis exceeds its max rate
    double x_rate = 1200, y_rate = 1200, z_rate = 600;  // alpha / beta / gamma_max_rate, mm/min
    double accel = 150;                                  // mm/s^2 (not used by the time model)
    // anchor 1 as the machine's config.txt has it: what Makera's app uses for "Set Origin: Anchor1" (bracket.anchor_mx/my is
    // where the bracket's inside corner really is; the same until Calibrate reach measures a difference)
    double cfg_anchor_mx = -189.55, cfg_anchor_my = -193.83;
    // Calibrate reach: how anchor 1 / the plate tolerance were last set; "" = not calibrated
    std::string calibrated;
};
struct ReachRect { double x0 = 0, y0 = 0, x1 = 0, y1 = 0; };

struct Machine {
    std::string name, source;
    Reach reach;
    std::vector<MachineFact> facts;   // what was measured and how (data/machine_z1.json "facts")
    ClampSpec clamp;
    double probe_stylus = 2;          // wired probe stylus diameter (UNVERIFIED; unused while Makera's app probes)
    bool probe_stylus_measured = false;
    double bed_x = 200, bed_y = 200;  // work area (mm)
    double clearance = 2;             // extra distance every tool part must keep from a keep-out (mm)
    std::vector<KeepOut> keepouts;
    // Where the firmware measures tools after a manual change (bed coordinates). The Z1 firmware moves
    // to anchor 1 + (181, 181); anchor 1 taken as the work area's front-left corner. UNVERIFIED.
    double sensor_x = 181, sensor_y = 181;
    bool sensor_explicit = false;     // the file gives tool_sensor_point; else anchor 1 (bracket inside corner) + (181, 181)
    Bracket bracket;
    double z_travel = 100;            // bed to the top of Z travel (mm)
    // the firmware's clearance position (machine coordinates), config.txt coordinate.clearance_x/y/z of this machine
    // (the firmware's default file has Z -1)
    double clear_x = -11.6, clear_y = -14.6, clear_z = -3.0;
    int max_tool_number = 20;         // Makera's sender refuses higher T numbers (UNVERIFIED as a firmware limit)
};

Machine load_machine(const std::string& path);
// Keep-out rectangles from a JSON array (machine keep-outs or a job's clamps); `what` names the source in errors.
struct Json;
std::vector<KeepOut> keepouts_from_json(const Json& arr, const std::string& what);

// Distance in XY from a point to a keep-out footprint (0 inside).
inline double footprint_dist(const KeepOut& k, double x, double y) {
    double dx = std::max({k.x0 - x, 0.0, x - k.x1});
    double dy = std::max({k.y0 - y, 0.0, y - k.y1});
    return std::hypot(dx, dy);
}

// The keep-out a tool part keeps from `k` (its own clearance, else the machine's).
inline double keepout_clearance(const Machine& m, const KeepOut& k) { return std::isnan(k.clearance) ? m.clearance : k.clearance; }

// The bracket's two arms as keep-outs (z_top = its height), ids "bracket_x" / "bracket_y".
std::vector<KeepOut> bracket_keepouts(const Bracket& b);

// Problems with where the stock sits: its middle off the bed plate (it would tip), on top of a keep-out or (bracket_on) on the
// bracket. Empty = fine. a board may overhang the plate (a 195 mm board against the bracket reaches Y 210);
// stock_overhang() says by how much (nothing beyond the plate was measured).
std::vector<std::string> check_stock_on_bed(const Machine& m, double L, double W, double stock_x, double stock_y, bool bracket_on = false);
std::vector<std::string> stock_overhang(const Machine& m, double L, double W, double stock_x, double stock_y);

// ---- reach ------------------------------------------------------------------------------------------------
// The rectangle the tool centre can reach, in plate coordinates: the soft limits relative to anchor 1, which is the bracket's
// inside corner on the plate. Default: X -2.45 .. 203.55, Y 2.83 .. 207.83.
ReachRect machine_reach(const Machine& m);
// Extra reach kept for a placement (mm): 0 against the L-bracket (the stock is referenced to anchor 1 itself), else the plate
// tolerance (the plate's edges are tied to anchor 1 only through the bracket's measured position).
double reach_tol(const Machine& m, bool against_bracket);
// Where the reach numbers come from, for the UI and the setup sheet.
std::string reach_source_label(const Machine& m);
// The X/Y offset to type into Makera's app ("Set Origin: Anchor1, X/Y offset") for a work origin at plate (px, py).
void anchor1_offset(const Machine& m, double px, double py, double& ox, double& oy);

// Calibrate reach. (a) the machine X/Y Makera's app shows with the spindle over the bracket's inside
// corner; (b) a finished test piece: the work origin's machine X/Y that was used, where the carving's left / front edge is in
// the file, the measured distances from the board's left / front edge to the carving, and where the board's front-left corner
// sat on the plate. Either gives the bracket corner's machine coordinates; (b) also ties the plate to anchor 1 directly.
struct ReachCalibration {
    bool use_jog = false;
    double jog_mx = NAN, jog_my = NAN;
    bool use_piece = false;
    double origin_mx = NAN, origin_my = NAN;   // the work origin used, machine coordinates
    double carve_x = NAN, carve_y = NAN;       // the carving's left / front edge in the file's coordinates
    double dist_left = NAN, dist_front = NAN;  // measured on the piece: board edge -> carving
    double board_x = 0, board_y = 0;           // the board's front-left corner on the plate
    std::string date;                          // "2026-11-25"
};
// Applies a calibration; false + `err` when the numbers are missing or more than 10 mm from the config (a typo).
bool apply_reach_calibration(Machine& m, const ReachCalibration& c, std::string& err);
ReachCalibration reach_calibration_from_json(const Json& j);
std::string reach_calibration_to_json(const ReachCalibration& c);  // one JSON object

// Stock positions on the bed. Returns false when the snap is not possible (no bracket).
enum class StockSnap { Free = 0, Bracket, BracketX, BracketY, Centre };
const char* stock_snap_key(StockSnap s);          // "", "bracket", "bracket_x", "bracket_y", "centre"
StockSnap stock_snap_from_key(const std::string& k);
bool stock_snap_position(const Machine& m, StockSnap s, double L, double W, double cur_x, double cur_y, double& x, double& y);
// Which snap the position matches (Free when none), within 0.01 mm.
StockSnap stock_snap_of(const Machine& m, bool bracket_on, double L, double W, double x, double y);
// A dragged stock position snapped to the bracket faces, the bed edges and a `grid` mm grid (each within `tol`).
// front > 0 = the front-edge rule (4 mm): a stock dragged against the plate's front edge (or into the strip in front of
// the rule) snaps to `front` instead; *front_snapped says so (the bracket placement is never in that strip).
void snap_stock_drag(const Machine& m, bool bracket_on, double L, double W, double& x, double& y, double grid = 5, double tol = 2.5,
                     double front = 0, bool* front_snapped = nullptr);

// the machine's config.txt ("key value  # comment" per line; '#' starts a comment, CR LF accepted): key -> value
// text. Checked against data/vectors/config_txt.json.
std::vector<std::pair<std::string, std::string>> parse_config_txt(const std::string& text);
// the value of `key` in a parse_config_txt result as a number; false when the key is missing or not a number
bool config_number(const std::vector<std::pair<std::string, std::string>>& cfg, const std::string& key, double& out);

}  // namespace z1
