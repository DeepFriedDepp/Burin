// burin-guard: check a Z1 G-code file against model, stock and tool assembly before it runs.
// Verdict: PASS (all checks ran, none failed), FAIL (at least one error),
// UNCHECKED (no error found, but some check could not run, e.g. unknown holder geometry).
#pragma once
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "z1cam/cutout.hpp"
#include "z1cam/geom2d.hpp"
#include "z1cam/lint.hpp"
#include "z1cam/machine.hpp"
#include "z1cam/reach.hpp"
#include "z1cam/scene.hpp"
#include "z1cam/stocksim.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

enum class Outside { StockTop, Floor };

struct GuardOptions {
    std::string gcode, model, library, out_prefix;
    Json library_json;  // if an object: the effective tool library (measured + the user's edits), used instead of `library`
    std::string gcode_text;  // if set, check this text instead of loading `gcode` (which is then just a label)
    // placement of the model in G-code coordinates: "makera" (centred, Makera Studio default),
    // "dx,dy,dz" (offset of the model's bbox min corner), or "none" (use STL coords as is)
    std::string placement = "auto";
    ModelTransform model_transform;  // applied to the model before placing it (as the CAM did)
    Outside outside = Outside::StockTop;
    double gouge_tol = 0.02;   // mm below the target surface that counts as a gouge
    double gouge_step = 0.05;  // move sampling for the gouge check (mm)
    double rect_tol = 0.0;     // allowed tool-centre excursion outside the material rectangle
    SimOptions sim;
    // machine keep-outs (tool-length sensor ...), in bed coordinates (see machine.hpp). The stock's
    // front-left corner sits at bed (stock_x, stock_y), its bottom on the bed. Not checked unless
    // use_machine is set.
    // 2D jobs (no model): the regions each operation may cut and their depths. Every cutting
    // sample's tool footprint must lie inside the regions that allow its depth.
    bool design_check = false;
    std::vector<Allowed2D> design_allowed;
    bool use_machine = false;
    Machine machine;
    double stock_x = 0, stock_y = 0;
    // every move's tool centre must lie inside the machine's reach (machine_reach) by reach_tol (0 against the
    // L-bracket, the plate tolerance otherwise), and so must what Makera's app does with the file: Auto Z "Recommended" at the
    // centre of the path box, the margin scan round the path box. The stock outline (another possible scan outline,
    // UNVERIFIED) out of reach is a warning, or an error with stock_outline_error.
    double reach_tol = 0;
    bool against_bracket = false;
    bool app_checks = true;
    bool stock_outline_error = false;
    // how sure the placement is. reach_soft (placement by eye): what is out of reach is a warning (GuardReport::
    // reach_soft and ::reach), not an error: the machine's own soft limit stops a move that really is out of reach. Exact
    // placements (the bracket, the origin from the machine) keep the errors.
    PlaceCert cert = PlaceCert::Eye;
    bool reach_soft = false;
    // the Auto Z candidates checked: the path-box centre ("Recommended" on the phone app) and the path corner + this
    // offset ("Path Origin", default 5 / 5). the phone app (1.0.5) uses the centre: "Recommended"
    // and its default are Path Origin with offsets = half the path box; the corner + 5 / 5 is 1.0.0's, so it is off by default.
    bool autoz_centre = true, autoz_corner = false;
    double autoz_off_x = 5, autoz_off_y = 5;
    std::vector<KeepOut> clamps;        // job clamps (bed coordinates); checked for every move, routines included
    // relief jobs with 2D operations: these toolpath numbers are checked by the design check instead of the gouge check
    std::set<int> design_toolpaths;
    std::set<int> surface_toolpaths;  // of those, these follow the relief: their depth is measured from the surface
    // of the design toolpaths, these cut the part out: checked against the model itself (never into it) as well, and the
    // stock left at the end must still hold the part
    std::set<int> cutout_toolpaths;
    EdgeBand edge_band;               // ...and the relief passes may clear this trench around its outline
    std::map<int, std::string> op_names;  // toolpath number -> operation name (reports)
    bool rotary = false;                // the report is check_rotary's (its wording)
    double probe_tip = 2;               // stylus diameter used when a routine line gives none
    bool expand_routines = true;        // model the firmware's own routine motion (tool-change trips, probing, leveling)
    std::string op_stock_prefix;        // write the simulated stock after each toolpath: PREFIX_tp<N>.f32 + .json (checks)
    int threads = 0;           // 0 = hardware concurrency
    int max_list = 50;         // items listed per category in the text report
    bool run_sim = true;
    // the file starts on the stock earlier passes left (a partial / per-bit / resume file); null = a fresh block
    std::shared_ptr<const StockGrid> initial_stock;
    // the second side of a two-sided part: the underside of the stock (what the first side carved); null = flat
    std::shared_ptr<const StockGrid> under;
    std::string initial_note;  // what that stock is ("the stock left by T1 roughing"), for the report
    std::string dump;          // optional CSV: line,x,y,z,drop_full,drop_model for every checked sample
};

struct Violation {
    // "gouge", "stock_top", "outside_rect", "below_stock", "collision" (part: shank / collar / holder / probe / routine move),
    // "reach" (shank in material with the tip deeper than the cutting length), "rapid", "spindle_off", "keepout" (machine
    // keep-outs: the tool sensor), "clamp", "outside_bed", "routine" (a routine problem, e.g. origin mismatch), "design"
    std::string kind;
    int line;
    double x, y, z, depth;   // stock frame (GCodeFile::to_file converts to the file's coordinates)
    std::string detail;
    std::string part;        // collisions: which part touched ("shank", "collar", "holder", "probe", "routine")
    int toolpath = 0;        // 0 = before the first toolpath (routines)
    int tool = -1;
    bool fw = false;         // on a firmware routine move
    int routine = -1;
};

// Per-operation numbers for the report (index 0 = routines before the first toolpath).
struct OpReport {
    int toolpath = 0;
    std::string name;
    int tool = -1;
    double cut_s = 0, rapid_s = 0, fw_s = 0;   // G1 time, G0 time (firmware rapid model), routine time
    double zmin = NAN, zmax = NAN;             // tip Z range of the op's cutting (G1) moves (stock frame)
    double max_gouge = 0;                      // deepest model gouge on this op's moves (mm)
    double leftover_max = NAN, leftover_mean = NAN, leftover_frac = NAN;  // material above the target after this op (model area)
    int problems = 0;                          // violation lines in this op (all kinds)
    int collisions = 0;                        // of those: collision / reach / rapid / clamp / keepout
    long long moves = 0;
};

// The reader settings the guard uses for these options (the app parses with the same, so lines and
// move indices agree).
ParseEnv guard_parse_env(const GuardOptions& o);

// one threaded hole, as found in the file (thread.hpp)
struct ThreadHole {
    double x = 0, y = 0;       // stock frame
    double depth = 0;          // how deep the mill's tip goes
    double diameter = 0;       // what the last pass cuts
    double clear = 0;          // how deep the hole was open for the mill before it came
    int passes = 0, tool = 0;
};

struct GuardReport {
    std::string verdict;
    std::vector<LintItem> lint;
    std::vector<Violation> violations;  // worst per line per kind, sorted by depth
    std::vector<std::string> unchecked;
    std::vector<std::string> notes;
    std::vector<Tool> tools;
    double L = 0, W = 0, H = 0;
    double place_dx = 0, place_dy = 0, place_dz = 0;
    bool model_used = false;
    bool design_used = false;
    long long design_samples = 0;
    double gouge_max = 0, model_gouge_max = 0;
    std::vector<long long> model_gouge_hist;
    long long gouge_samples = 0, gouge_checked = 0, tangent_samples = 0;
    SimResult sim;
    double seconds_total = 0, seconds_gouge = 0;
    std::vector<ThreadHole> threads;         // the threads found in the file
    std::vector<OpReport> ops;               // per toolpath, index 0 = routines
    std::vector<RoutineEvent> routines;      // routines found in the file
    // the tallest L-bracket every move clears (lowest tool-body point above the bed within the bracket's
    // clearance of its outline, minus that clearance); +inf = nothing comes near it; NaN = no bracket checked
    double bracket_clear_h = NAN;
    V3 origin_shift{};
    std::string origin_type;
    // what Makera's app will do with this file, against the machine's reach (use_machine only)
    struct AppReach {
        bool ran = false;
        ReachRect reach;                         // tool centre, bed plate coordinates
        double tol = 0;                          // reach kept back for the placement
        double px0 = 0, py0 = 0, px1 = 0, py1 = 0;  // path box: every program move's tool centre (stock frame)
        // spare reach per side (mm; < 0 = beyond the reach; the tolerance not subtracted): path box, stock outline
        double left = 0, front = 0, right = 0, back = 0;
        double s_left = 0, s_front = 0, s_right = 0, s_back = 0;
        V3 probe{};                              // Auto Z "Recommended": the path box centre (stock frame, z = stock top)
        bool moves_ok = true, scan_ok = true, probe_ok = true, stock_ok = true;
        std::string probe_problem;               // why the probe point is not usable
        bool probe_on_cut = false;               // a file that starts after a cut: the probe point is on cut stock (Auto Z OFF)
        std::vector<std::string> lines;          // plain-language results, one per check
        std::vector<std::string> warnings;       // not errors (stock outline, overhang, origin out of reach)
        // every Auto Z candidate checked (centre first, then the path corner + offset), and the one to use
        struct AutoZ {
            AutoZPoint p;                        // stock frame
            bool ok = false, on_cut = false;
            std::string problem;
        };
        std::vector<AutoZ> autoz;
        int autoz_use = -1;                      // index into autoz of the one to use; -1 = autoz_alt (or none)
        bool autoz_alt_found = false;            // neither candidate works: this offset from the path corner does
        AutoZPoint autoz_alt;
        std::string autoz_choice;                // "Recommended" / "offsets 5 / 5" / "offsets 12 / 20": what to pick in the app
    } app;
    // every pass, the margin-scan box and the Auto Z points against the reach for this placement; with
    // GuardOptions::reach_soft the reach problems are listed in reach_soft instead of violations (they do not fail the file)
    ReachVerdict reach;
    std::vector<Violation> reach_soft;
    HoldReport hold;                         // is the part still held by its tabs (files with a cut-out)
    std::vector<std::string> routine_notes;  // routine problems found while reading (also listed as "routine" violations)
};

GuardReport run_guard(const GuardOptions& o);
void write_reports(const GuardReport& r, const GuardOptions& o);
std::string text_summary(const GuardReport& r, const GuardOptions& o);

}  // namespace z1
