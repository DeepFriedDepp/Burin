// Relief toolpath generation: drop-cutter raster finishing and z-level roughing.
// All emitted XY lie on the 0.01 mm output grid and every Z is computed at that exact XY,
// then rounded UP to 0.01 mm, so rounding never puts the tool below the target surface.
#pragma once
#include <stdexcept>
#include <string>
#include <vector>

#include "z1cam/cutout.hpp"
#include "z1cam/job.hpp"
#include "z1cam/mesh_index.hpp"
#include "z1cam/scene.hpp"
#include "z1cam/stocksim.hpp"

namespace z1 {

// An operation that cannot be done safely: refused, with the locations listed.
struct RefusedError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

struct PathPt {
    double x, y, z;
    int motion;   // 0 = G0, 1 = G1
    double feed;  // G1 feed (mm/min)
};

// a safe restart point: the tool may come straight down onto pts[pt] from above (start of a row / run,
// a roughing level, a rest-pass level or the operation). Written as "; RESTART op N <kind> <number>" before that point.
struct RestartMark {
    size_t pt = 0;
    int kind = 0;    // 0 row (finishing run), 1 level (roughing), 2 rest level (finishing pre-pass), 3 start of the operation
    int number = 0;  // 1-based within its kind
};
const char* restart_kind_name(int kind);  // "row", "level", "rest", "start"

struct OpPath {
    Operation op;
    Tool tool;
    std::vector<PathPt> pts;  // starts with the G1 plunge from start_z at the first XY
    std::vector<RestartMark> marks;  // ascending pt; marks[0].pt == 0 (the operation's start)
    bool empty = false;              // nothing left to cut on the chained stock (not posted)
    double air_skipped = 0;          // fraction of the planned samples skipped as already cut (chained planning)
    double start_x = 0, start_y = 0;
    double stepover_used = 0;
    int rows = 0, levels = 0;
    double zmin = 0;  // deepest tip Z
    // (slope-aware finishing): target ridge, base and finest row spacing, fill-in runs cut
    double ridge_target = 0, row_base = 0, row_finest = 0;
    int fill_runs = 0;
    int lifts = 0, surface_links = 0, rides = 0;  // run-mode links (for the report)
    std::vector<std::string> notes;
    std::vector<TabSpot> tabs;       // where the tabs are (contours and cut-outs)
    double frame_width = 0;          // cut-out: the narrowest side of the stock frame, hand-cut loss taken off (mm)
    // finishing only: the planned row lines, ascending along the row (for rest pre-passes)
    std::vector<std::vector<PathPt>> row_lines;
};

// `before`: the stock the earlier passes leave (null = a fresh block). With it, a spot is cut only where this
// pass removes more than op_rest_tol(op), and lifts go just over that stock instead of to start Z.
OpPath make_finishing(const Job& job, const Operation& op, const Tool& tool, const Scene& sc, const MeshIndex& idx,
                      int threads, const StockGrid* before = nullptr);
OpPath make_roughing(const Job& job, const Operation& op, const Tool& tool, const Scene& sc, const MeshIndex& idx,
                     int threads, const StockGrid* before = nullptr);

// Rest pre-passes for a finishing op: where the stock left by the previous ops (z-map `before`)
// is deeper around the tool than its cutting length allows, add passes over that area only,
// clamped to descending Z levels (each at most cutting length - margin below the last), before
// the full finishing pass. Returns the number of levels added (0 = not needed).
int add_rest_passes(const Job& job, OpPath& fin, const StockGrid& before, double margin);

// "Stay inside the stock" (finishing / detail, on by default): every tool-centre position within the stock
// outline [0,L] x [0,W], else RefusedError. The planner already keeps rows, links and lifts inside; this states and checks it.
void check_inside_stock(const Job& job, const OpPath& P);

// Scallop height -> stepover for the tool (ball / V-bit). Flat tools return NAN.
double stepover_from_scallop(const Tool& t, double scallop);

}  // namespace z1
