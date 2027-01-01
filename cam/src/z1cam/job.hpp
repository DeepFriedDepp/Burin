// Job description (JSON) for the relief CAM. Every machining value comes from the job file;
// nothing is invented in code.
#pragma once
#include <cmath>
#include <string>
#include <vector>

#include "z1cam/rotary.hpp"
#include "z1cam/json.hpp"
#include "z1cam/machine.hpp"
#include "z1cam/origin.hpp"
#include "z1cam/reach.hpp"
#include "z1cam/routines.hpp"
#include "z1cam/scene.hpp"
#include "z1cam/tool.hpp"
#include "z1cam/twosided.hpp"

namespace z1 {

// Detail = rest finishing with a small ball (or V-bit) only where the earlier passes left more than its tolerance
// (appended last so saved enum values keep their meaning)
enum class OpType { Roughing, Finishing, Contour, Pocket, Drill, Engrave, Chamfer, VCarve, Detail,
    // cut a carved part out of its stock along the model's own outline, held by tabs (always the last operation)
    Cutout,
    Thread };  // internal threads in the design's circles, with a thread mill
inline bool is_2d(OpType t) { return t != OpType::Roughing && t != OpType::Finishing && t != OpType::Detail; }
inline bool is_finish(OpType t) { return t == OpType::Finishing || t == OpType::Detail; }
const char* op_type_key(OpType t);  // "roughing", "finishing", "contour", ...
enum class Side { Outside, Inside, On };

struct Operation {
    OpType type = OpType::Finishing;
    int face = 0;          // two-sided jobs: 0 first side, 1 second side
    std::string name;
    std::string tool_id;   // tool library id
    int tool_number = 1;   // T number written to the G-code
    double rpm = 0, feed = 0, plunge_feed = 0;
    // roughing
    double stepdown = 0, stepover = 0, stock_to_leave = 0;
    // finishing
    double scallop = NAN;      // if set, stepover is derived from it
    double sample_step = 0.05; // drop-cutter sampling along a row (mm, multiple of 0.01)
    double leave_tol = 0.01;   // max extra material allowed between kept points when simplifying
    double angle = 0;          // raster direction: 0 = rows along X, 90 = rows along Y
    double boundary_offset = 0;  // tool centre stays this far inside the model outline (>= 0 = inward)
    int air = 0;               // 0 off, 1 on (spindle-fan switch for the pass), 2 auto (Auto Blow follows the
                               // spindle); written only when the job's air_in_file is on (off: never tried on a machine)
    bool on_reach_refuse = true;
    // 2D operations (contour / pocket / drill / engrave)
    Side side = Side::Outside;   // contour: tool outside / inside the shape, or centred on its line
    double depth = 0;            // cut depth below the stock top (mm)
    std::vector<int> shapes;     // design shape ids (empty = every suitable shape)
    bool climb = true;           // climb milling (spindle M3); false = conventional
    int tabs = 0;                // contour: tabs per closed path
    double tab_width = 4, tab_height = 1;
    bool clear_edge = true;      // cut-out: the relief passes also clear a trench beside the outline, so a rounded edge is carved to its foot
    double frame_min = 5;        // cut-out: the frame of stock that must stay around the cut (mm). Its tabs / tab_width / tab_height: 0 = automatic
    double peck = 0;             // drill: peck depth (0 = one plunge)
    double ramp_angle = 0;       // contour / pocket: ramp into each level along the path at this angle (deg); 0 = vertical plunge
    double chamfer_width = 0.5;  // chamfer: width of the chamfer on the stock top (mm); the depth follows from the V-bit angle
    bool follow_surface = false; // engrave on a relief job: depth measured from the relief surface under the tool
    // Speed Mode: -1 = the job's level, 0 off, 1 fast, 2 turbo (z1/speed.hpp); set by speed_adjust:
    int speed = -1;
    double speed_scallop = NAN;  // finishing: rows spaced for this scallop on flat areas, filled in down to `stepover` on steep areas
    bool low_lifts = false;      // lifts stay low inside the in-process stock (roughing: 0.5 mm above the level cut; finishing: 1 mm above the top)
    std::string preset_material;  // fill unset rpm/feed/plunge/stepdown/stepover from the bit's Makera preset  // decision #8: refuse (default) or "limit" (leave material)
    // relief passes are planned on the stock the earlier passes leave: a spot is cut only where this pass would
    // remove more than `rest_tol` mm (NaN = the default: 0.02 roughing / finishing, 0.05 detail)
    double rest_tol = NAN;
    bool chain = true;           // plan on the earlier passes' stock (false = from the stock top)
    // slope-aware row spacing (finishing / detail). The rows keep the plane-model ridge (ridge.hpp) under
    // `ridge` mm on the relief's own slopes: base rows at the flat-ground spacing, fill-in rows where the slope across the rows
    // needs them. NaN = from the scallop (ridge_for_scallop) or 0.10 (Normal). Off = the flat-ground scallop rule alone.
    double ridge = NAN;
    bool slope_aware = true;
    double preset_stepover = NAN;  // the bit's preset stepover for the material (NaN = unknown)
    int preset_cap = 0;            // rows never wider than the preset: 0 auto (a flat-tip V-bit: never narrower than its tip), 1 on, 2 off
    // finishing keeps the tool centre inside the stock outline
    bool inside_stock = true;
    int passes = 1;                // also a thread's passes
    double thread_fit = 0;         // a thread cut this much wider (mm on the diameter) when the screw goes in too tight
    // order the runs of a run-mode pass (detail, clipped / chained finishing) to cut lifts and travel
    bool order_runs = true;
};
double op_rest_tol(const Operation& op);
double op_ridge(const Operation& op);  // the target ridge in use (mm)

// how the G-code text is written. Nothing here changes a position: every written word reads back as the same
// value, and a merged point lies exactly on the merged line in the written 0.01 mm coordinates.
// 7.1 (on): plain G-code Makera's own files already use. 7.2 "Smaller" (off until machine-tested; UNVERIFIED on the Z1):
// forms Makera's files never use.
struct GcodeFormat {
    bool merge = true;          // drop a point that lies exactly on the line between its neighbours (same motion and feed)
    bool short_markers = true;  // ";R2.37" instead of "; RESTART op 2 row 37" (rows R, levels L, rest levels P, starts S)
    bool crlf = false;          // CR LF line ends as Makera's own files (off; LF and CR LF both ran, LF is smaller)
    bool modal_motion = false;  // 7.2: G0 / G1 only when it changes (restart lines keep it)
    bool no_spaces = false;     // 7.2: "G1X12.3Z-1" instead of "G1 X12.3 Z-1"
    bool no_leading_zero = false;  // 7.2: ".5" / "-.5" instead of "0.5" / "-0.5"
    bool smaller() const { return modal_motion || no_spaces || no_leading_zero; }
    static GcodeFormat plain() {  // LF, long markers, no merge
        GcodeFormat f;
        f.merge = false;
        f.short_markers = false;
        f.crlf = false;
        return f;
    }
};

struct Design;

struct Job {
    std::string name;
    std::string kind = "relief3d";       // "relief3d", "cnc2d", "rotary4" or "cnc3d" (two sides: run_twosided)
    RotarySettings rotary;               // (rotary4): the stock is L between chuck and tailstock, W = H = its diameter
    TwoSided two;                        // (cnc3d)
    SideInfo sp;                         // ... a relief job that is one side of it (side_job)
    std::shared_ptr<const Design> design_mem;  // cnc2d: a drawing made by the program (dowel holes), already placed; `design` only names it
    std::string design;                  // cnc2d: SVG path
    std::string design_placement = "centre";  // cnc2d: "centre" or "origin"
    double L = 0, W = 0, H = 0;
    std::string model;            // STL path
    std::string placement = "top";
    ModelTransform transform;     // move / rotate / scale / mirror of the model
    bool outside_stock_top = true;
    std::string tool_library;
    std::string material_name1 = "Wood", material_name2;
    double safe_z = 15, start_z = 3;  // as in every Makera sample
    double max_feed = 1200;           // Makera's MAXFEEDRATE record; feeds above it are refused
    double rapid_feed_estimate = 0;   // mm/min for the time estimate only (0 = unknown)
    std::vector<Operation> ops;
    Json library;                     // measured tool library (data/tool_library.json)
    std::string makera_library;       // optional: inputs/makera_library.json (imported from Makera Studio)
    Json makera;                      // loaded Makera library (empty if not given)
    std::string user_library;         // optional: our own git-ignored user library (edits + custom tools)
    std::string library_fingerprint;  // changes whenever the effective tool data changes (cache keys)
    std::vector<std::string> owned_ids;  // bits you own (user library "owned"; measured bits count too)
    std::string base_dir;             // relative paths resolve against the job file's folder
    std::string machine_file;         // machine geometry (bed, keep-outs); empty = keep-outs not checked
    Machine machine;                  // loaded from machine_file
    double stock_x = 0, stock_y = 0;  // stock front-left corner on the bed (bed coordinates, mm)
    WorkOrigin origin;                // X0 Y0 Z0 of the written G-code (internal work stays in the stock frame)
    RoutineSettings routines;         // machine routines written at the top of the file
    std::vector<KeepOut> clamps;      // clamp keep-outs on the bed (bed coordinates, z_top above the bed)
    // the L-bracket (machine.bracket) is on the bed; job files without the key: off
    bool bracket_on = false;
    // relief stock = the model + this margin on every side (hand-cut stock, clamp room); NaN = not sized that way
    double stock_margin = NAN;
    // the margin per axis (NaN = stock_margin); "the model already has a border" on an axis = margin 0 there
    double margin_x = NAN, margin_y = NAN;
    bool border_x = false, border_y = false;
    double mx() const { return border_x ? 0.0 : std::isfinite(margin_x) ? margin_x : stock_margin; }
    double my() const { return border_y ? 0.0 : std::isfinite(margin_y) ? margin_y : stock_margin; }
    bool margin_known() const { return std::isfinite(mx()) || std::isfinite(my()); }
    // also simulate a hand-cut stock up to this much smaller / larger per axis (0 = off)
    double handcut_tol = 2;
    // which sides are hand-cut (a factory edge is exact): the check varies only these
    bool handcut_x = true, handcut_y = true;
    // Speed Mode for the whole job (0 off, 1 fast, 2 turbo); an operation may override it
    int speed = 0;
    // relief finishing stays within the model's footprint + the tool radius + 0.5 mm (stock-top mode only)
    bool finish_clip = true;
    // a finishing link that would run over the uncut frame between clipped runs lifts over it
    bool frame_lift = true;
    GcodeFormat gcode;  // 
    // Speed Mode keeps roughing at Normal when a later relief bit's cutting length is shorter than the relief
    // depth (faster roughing leaves bigger steps, which such a bit must take in rest pre-passes: the job gets slower)
    bool speed_rough_hold = true;
    // the stock outline out of the machine's reach is an error (a scan of the board's outline would halt) rather than a
    // note; off: which outline Makera's margin scan uses is UNVERIFIED and its controller source scans the path box
    bool reach_stock_error = false;
    // write each toolpath's air setting into the file (UNVERIFIED on the Z1: off until the air-test file passes)
    bool air_in_file = false;
    bool against_bracket() const {    // the stock's front-left corner is in the bracket's inside corner
        return bracket_on && !machine_file.empty() && stock_snap_of(machine, true, L, W, stock_x, stock_y) == StockSnap::Bracket;
    }
    // reach problems of a board placed by eye are a warning card (Fit it in / Export anyway), not a refusal; off =
    // refused. Exact placements (bracket, origin from the machine) are always refused when out of reach.
    bool reach_warn = true;
    // dragging the stock against the plate's front edge snaps it to the front-edge rule (4 mm back)
    bool front_snap = true;
    // the work origin read from the machine (`$#` pasted); when used, the placement is exact and the stock's
    // position on the plate follows from it (stock_x / stock_y are ignored for the checks)
    MachineOrigin machine_origin;
    bool use_machine_origin = false;
    PlaceCert place_cert() const {
        if (use_machine_origin && machine_origin.ok && !machine_file.empty()) return PlaceCert::Machine;
        return against_bracket() ? PlaceCert::Bracket : PlaceCert::Eye;
    }
    bool has_design() const { return !design.empty(); }  // relief jobs may carry a design for 2D ops
};

Job load_job(const std::string& path);

// the stock's front-left corner on the plate the checks use: stock_x / stock_y, or, with the origin from the machine,
// where G54 + G92 puts the work origin (plate = anchor 1's plate position + (machine - anchor 1)).
void job_stock_position(const Job& job, double& sx, double& sy);
// The tool centre's reach in the stock frame for the job's placement (no tolerance), and the tolerance kept for it.
ReachRect job_reach_stock(const Job& job);
double job_reach_tol(const Job& job);
// The G54 the job's origin gets (machine coordinates) and the same as "(x, y) from Anchor1" (G54 - anchor 1 of config.txt, the
// formula of the subtitle on Makera's Coordinates page): from the machine's paste when used, else anchor 1 + the Set Origin offset.
void job_g54(const Job& job, double& gx, double& gy, double& ax, double& ay);

// Overlay the user library on the job's libraries, in memory:
//  - every user entry goes into `library`, first (it replaces an entry with the same id there, and the
//    Makera entry with the same id is dropped, so an edited Makera bit appears once, as the user's copy);
//  - ids listed in "hidden" are removed from both;
// then `library_fingerprint` is set from the effective content.
void apply_user_library(Job& job, const Json& user);
std::string library_fingerprint(const Job& job);

// Find a tool by id in the measured library, then in the Makera library (by id "mk_<g_ID>" or by
// makera_id); measured data with the same makera_id is overlaid on a Makera entry.
Tool tool_from_library(const Job& job, const std::string& id, int number);
// The library entry for a tool id (measured first, then Makera); null if absent.
const Json* find_tool_entry(const Job& job, const std::string& id);

}  // namespace z1
