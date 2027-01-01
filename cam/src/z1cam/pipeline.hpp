// The whole CAM run shared by the CLI and the GUI: toolpaths -> rest passes -> Z1 post ->
// z1guard gate -> setup sheet. Nothing is written to disk here; callers decide what to save.
#pragma once
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "z1cam/design.hpp"
#include "z1cam/guard.hpp"
#include "z1cam/mesh_index.hpp"
#include "z1cam/scene.hpp"
#include "z1cam/job.hpp"
#include "z1cam/post.hpp"
#include "z1cam/toolpath.hpp"

namespace z1 {

// the trench a job with a cut-out wants beside the model's outline (width; z = the deepest its bits and tabs allow, still to be
// limited by the model's own bottom). Off (width 0) without a cut-out, with "clear_edge": false or with the border cut to the floor.
EdgeBand wanted_edge_band(const Job& job);
// The border (mm per side) the job needs around the model, per axis: 0 without a cut-out.
void cutout_border_needed(const Job& job, double& bx, double& by);

struct PipelineResult {
    // "PASS", "UNCHECKED", "FAIL" (guard refused), "REFUSED" (an operation refused before posting),
    // "NOT CHECKED" (toolpaths only, the guard was not asked to run) or "CANCELLED"
    std::string verdict;
    std::string refusal;      // message for REFUSED / summary for FAIL
    std::string gcode;        // posted G-code (also for FAIL, for inspection; empty for REFUSED)
    GuardReport guard;        // valid when the guard ran
    bool guard_ran = false;
    PostStats stats;
    std::vector<std::string> log;  // progress lines
    std::string setup_sheet;       // markdown (empty unless PASS/UNCHECKED)
    std::string makera_steps;      // the one-line Makera-app banner for the export screen (guard ran)
    FitPlan fit;                   // what Fit it in would do (guard.reach short)
    double dx = 0, dy = 0, dz = 0; // model placement used
    std::shared_ptr<const Design> design;  // 2D jobs (and relief jobs with 2D ops): the placed design
    RoutinePlan routines;          // machine routines written into the file
    GuardOptions guard_options;    // what the guard was run with (reports, the app's parser settings)
    std::vector<std::string> op_names;     // operation names in toolpath order (toolpath n = op_names[n-1])
    // every posted toolpath, the job operation it comes from, and the stock chain: chain[n] = the simulated stock
    // before toolpath n+1 (chain[0] = the fresh block, chain.back() = after the last). Relief passes were planned on it.
    std::vector<std::shared_ptr<const OpPath>> paths;
    std::vector<int> path_op;
    std::vector<std::shared_ptr<const StockGrid>> chain;
    std::vector<std::string> skipped;      // operations with nothing left to cut (not posted)
    // material still above the target by more than the detail tolerance, per toolpath (after it): fraction of the model area
    std::vector<double> missed_after;
    double missed_tol = 0.05;
    double missed_before_first = 1;        // the fresh block: the whole model
    // the detail map on a 0.25 mm grid from the stock's front-left corner: -1 = the (last) detail pass cut here,
    // +1 = detail still missed (more than missed_tol above the target after the last pass), 0 = neither / off the model
    std::vector<float> detail_map;
    int detail_nx = 0, detail_ny = 0;
    double detail_res = 0.25;
    int detail_path = -1;                  // the detail toolpath (index into paths), -1 = none
    double detail_cut_frac = 0;            // fraction of the model area the detail pass cut
    std::set<int> design_toolpaths;        // toolpaths checked against the design (2D ops)
    std::set<int> surface_toolpaths;       // ...of which these follow the relief surface (depth from the surface)
    std::shared_ptr<const RotaryResult> rotary;  // 4th-axis jobs only (then paths and chain are empty)
    std::set<int> cutout_toolpaths;        // ...of which these cut the part out (held by tabs)
    EdgeLeft edge;                         // jobs with a cut-out: stock left above the model along its outline
    std::shared_ptr<const MPoly> outline;  // jobs with a cut-out: the model's outline
    // the job simulated on a hand-cut stock up to `tol` mm smaller / larger per axis (the difference
    // lands on the sides away from the origin corner)
    struct Handcut {
        bool ran = false;
        double tol = 0;
        bool safe = true;
        std::string line;                 // "Safe for hand-cut stock ±2 mm" or what breaks
        std::vector<std::string> problems;
    } handcut;
    // collar warnings (a bit's cut depth within 3 mm of its stick-out, measured or assumed from LS)
    std::vector<std::string> collar_warnings;
    // Speed Mode against the same job at Normal
    struct Speed {
        bool on = false;
        int level = 0;                    // highest level in use (SpeedLevel)
        double budget = 0;                // that level's accuracy budget (mm)
        double t_normal = 0, t_speed = 0; // estimated seconds (G1 length / feed + G0 at the firmware's rapid limits)
        double acc_max = 0, acc_mean = 0;   // extra material Speed leaves over the model, measured across the surface (mm)
        double acc_vmax = 0, acc_min = 0;   // the plain vertical difference (Speed - Normal): largest, smallest (- = Speed cut deeper)
        int nx = 0, ny = 0;
        double x0 = 0, y0 = 0, res = 0;
        std::vector<float> diff;          // the accuracy map: extra thickness per stock-frame cell, 0 outside the model
        std::vector<std::string> notes;   // what Speed Mode changed per operation
        std::string gcode_normal;         // the Normal job's G-code (comparison only, never exported)
        int normal_hits = 0, speed_hits = 0;  // simulation contacts in each
        std::string time_line, acc_line;  // "2 h 10 m -> 1 h 25 m, -35 %"
        // per pass, Normal -> Speed cut time ("3D Relief Finishing +39 % (2 h 06 m -> 2 h 54 m)") and the change
        std::vector<std::string> pass_lines;
        std::vector<double> pass_change;
        // roughing passes kept at Normal and why ("roughing kept at Normal: T3 has a 4 mm flute ...")
        std::vector<std::string> holds;
    } speed;
};

std::string hms(double seconds);  // "2 h 10 m" / "45 m"

// exactly what to do on the machine and in Makera's app for this job's placement, from the guard's reach checks:
// where the board goes, Set Stock, Set Origin (anchor 1 + offset, never "Current Pos"), Auto Z, the margin scan. `after_first`:
// the file starts after a cut (Auto Z OFF). `banner` (optional) gets the one-line form for the export screen:
// "Board against the L-bracket -> Set Stock: Anchor1 -> Set Origin: Anchor1, 0 / 0 -> Auto Z: Path Origin, Recommended -> margin
// scan OK".
std::vector<std::string> makera_app_steps(const Job& job, const GuardReport& gr, bool after_first, std::string* banner = nullptr);
// apply a Fit it in plan to the job (moves the model inside the stock, or the stock on the plate). False when the
// plan is not possible.
bool apply_fit(Job& job, const FitPlan& p, bool alt = false);  // alt: the plan's other way
// the first lines of an export summary (CLI and app): the reach warning when exporting anyway, the
// front-edge rule for a board placed by eye, the placement certainty.
std::vector<std::string> export_summary_lines(const Job& job, const GuardReport& gr);
// the origin lines for the setup sheet (G54 in machine coordinates, "(x, y) from Anchor1", the Set Origin sheet
// warning), markdown.
std::vector<std::string> origin_lines(const Job& job);
extern const char* const kSetOriginSheetWarning;
// the bit-swap warning every setup sheet carries.
extern const char* const kBitSwapWarning;

// the stock after one toolpath, simulated on its own from `from` (machine routines left out); max_moves > 0 stops
// before that move of the toolpath's own file (a resume point).
std::shared_ptr<const StockGrid> simulate_op(const Job& job, const OpPath& P, const StockGrid& from, size_t max_moves = 0);

// the practical collar warnings for these toolpaths ("This job cuts 12 mm deep. Check that the bit shows
// at least 15 mm below its collar."), only where a bit's deepest cut comes within `within` mm of its stick-out.
// with `chain` (chain[i] = the stock before ops[i]) the depth is local: how far the tip goes below the highest stock
// still standing within the collar's radius; without it, from the original stock top.
// per T number: the deepest a bit goes below the stock standing within its collar (or shank) radius
std::map<int, double> local_depths(const std::vector<OpPath>& ops, const std::vector<std::shared_ptr<const StockGrid>>& chain);
std::vector<std::string> collar_warnings(const std::vector<OpPath>& ops, double within = 3.0,
                                         const std::vector<std::shared_ptr<const StockGrid>>* chain = nullptr);

// Setup-sheet section for an export made with the guard's refusal overridden: every
// problem listed, with the reason given.
std::string override_section(const GuardReport& g, const std::string& reason);

using ProgressFn = std::function<void(const std::string&)>;

// the finished surface on a fine grid over a window of the stock (the whole job's G-code simulated there), and
// its ridge: per row period of the last finishing pass (its base row spacing, along its rows), the peak-to-peak height after
// the across-row slope is removed, split by the surface slope (>= 5 deg "slopes", else "flat ground").
struct FinePreview {
    bool ok = false;
    std::string error;
    double x0 = 0, y0 = 0, res = 0.03;  // stock frame
    int nx = 0, ny = 0;
    std::vector<float> z;               // the surface (stock frame; -1e9 = outside the stock)
    double pitch = 0;                   // the row period used (mm)
    bool rows_along_x = true;
    double slope_mean = NAN, slope_p99 = NAN, flat_mean = NAN, flat_p99 = NAN;
    long long slope_n = 0, flat_n = 0;
    double seconds = 0;
};
FinePreview fine_preview(const Job& job, const PipelineResult& R, double wx0, double wy0, double wx1, double wy1, double res = 0.03);

// Results kept between runs (GUI): the placed scene, each operation's toolpath (keyed by every
// setting that affects it, including the operations before a finishing op, whose stock feeds its
// rest passes) and the last guard report (keyed by the G-code text and the guard settings).
// One run at a time; entries not used by a run are dropped at its end.
struct PipelineCache {
    std::string scene_key;
    std::shared_ptr<Scene> scene;
    std::shared_ptr<MeshIndex> index;
    std::map<std::string, std::shared_ptr<const OpPath>> ops;
    std::map<std::string, std::shared_ptr<const std::vector<Allowed2D>>> allowed2d;  // 2D ops: their allowed regions
    std::string design_key;
    std::shared_ptr<Design> design;
    std::string guard_key;
    std::shared_ptr<const GuardReport> guard;
    std::map<std::string, std::shared_ptr<const StockGrid>> after;  // the stock after each cached operation
    std::shared_ptr<const std::vector<float>> target_grid;          // target heights on the missed-detail grid (scene_key)
    int ops_reused = 0, ops_built = 0;  // last run
    bool guard_reused = false;
};

// Engraving that follows the relief: cutting moves below the stock top are cut into pieces of
// at most `step` mm and lowered by the target surface under the tool (exact drop-cutter), Z rounded up to 0.01 mm.
void project_onto_surface(OpPath& P, const MeshIndex& idx, const Tool& t, double step = 0.2);

// threads <= 0: all cores. `nc_name` is only used in the setup sheet text. With `cache`, unchanged
// operations (and an unchanged G-code's guard report) are reused. With run_guard false the run
// stops after posting: verdict "NOT CHECKED", no setup sheet.
PipelineResult run_pipeline(const Job& job, int threads, const ProgressFn& progress, const std::string& nc_name = "job.nc",
                            PipelineCache* cache = nullptr, bool run_guard = true);

// --- helpers for user interfaces ---------------------------------------------------------
struct ToolChoice {
    std::string id, name, type;  // type: flat, ball, vbit, chamfer, drill, thread_mill, tapered_ball
    bool measured = false;       // has measured stick-out in the measured library
    bool metal = false;
    std::vector<std::string> materials;  // materials with a Makera preset
    double diameter = 0;   // cutting diameter (tip diameter for flat/ball/drill, max diameter for V-bits)
    double tip = 0;        // tip diameter
    double angle = 0;      // included angle (V-bits, chamfer bits)
    double flute = 0;      // cutting length
    std::string makera_id; // the Makera bit this is (same id = same physical bit)
    bool own_entry = false; // from the measured library (data/tool_library.json) or the user library
    // tool library
    std::vector<std::string> group;  // Makera group path ("Flat End", "Corn Bits"); empty = ours
    int number = 0;                  // Makera's tool Number (0 = none)
    double shank = 0, shoulder = 0, corner = 0, stickout = NAN, max_diameter = 0;
    int atc_slot = 0;                // label only (the Z1 has no tool changer; T numbers follow the job)
    bool user = false;               // from the user library (edited or custom)
    bool owned = false;              // marked as owned in the user library, or measured (measured = owned)
    double collar_d = 0, collar_h = 0, nut_d = 0, nut_h = 0;  // measured holder parts (0 = not measured)
};
std::vector<ToolChoice> list_tools(const Job& job);

// Fill rpm / feed / plunge / stepdown / stepover of `op` from the tool's Makera preset for
// `material`. Returns false (and leaves op unchanged) if there is no such preset.
bool fill_from_preset(const Job& job, Operation& op, const std::string& material);

}  // namespace z1
