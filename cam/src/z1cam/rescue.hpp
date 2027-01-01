// rescue export. A job already started with a hand-set origin whose next pass hits a soft limit: the
// user pastes the MDI answer to `$#`; Burin computes the machine's reach in the file's coordinates from G54 (+ G92) and
// writes the chosen pass(es) with only the moves the machine can reach, re-approaching safely after each gap. Nothing here talks
// to the machine.
#pragma once
#include <string>
#include <vector>

#include "z1cam/export.hpp"
#include "z1cam/lint.hpp"
#include "z1cam/reach.hpp"

namespace z1 {

struct RescueOptions {
    double margin = 0.5;       // kept inside the machine's reach
    double low_z = 0.5;        // near a removed strip no rapid goes below this (file Z, 0 = stock top): lift, move, feed down
    double clear_z = NAN;      // lift height for a re-approach (file Z); NaN = the file's highest G0 Z (its safe Z)
    double plunge = NAN;       // re-approach plunge feed; NaN = the pass's own plunge feed (its last Z-only G1 down), else 300
    double strip_top = 0;      // highest material left standing in the removed strip (file Z): the shank check
    // the stock in file coordinates (for the words "a 6.81 mm strip along the front edge"); NaN = from the file's STOCK / ORIGIN
    double sx0 = NAN, sy0 = NAN, sx1 = NAN, sy1 = NAN;
};

struct RescueResult {
    bool ok = false;
    std::string refusal;            // why it cannot be rescued (shank in the uncut strip, arcs, no move in reach ...)
    std::string text;               // the rescue file (header comments not added: export_rescue adds them)
    ReachRect reach;                // the tool centre's reach in file coordinates, margin applied
    long long kept = 0, dropped = 0, reapproaches = 0, low_rapids = 0;
    double cut_len = 0, dropped_cut_len = 0;   // G1 length in the input / of the dropped moves
    double dx0 = 1e300, dy0 = 1e300, dx1 = -1e300, dy1 = -1e300;  // extent of the dropped moves' end points (file coordinates)
    std::vector<int> dropped_lines;  // input line numbers (1-based)
    bool side[4] = {false, false, false, false};  // left, front, right, back: something was removed beyond that side
    double strip[4] = {0, 0, 0, 0};               // width of the removed strip on that side, from the stock's edge (mm)
    std::vector<std::string> summary;              // plain sentences
};

// The filter itself, on any Z1 file: `reach` = the tool centre's reach in the file's coordinates (no margin; work_reach_from_origin).
RescueResult rescue_filter(const std::string& gcode, const ReachRect& reach, const RescueOptions& o);

// The comment block a rescue file carries right after its ;@MKR header (origin, what was removed, Z reference: Auto Z OFF, margin
// scan OFF, do not set the origin again), and the file with it inserted.
std::vector<std::string> rescue_block(const MachineOrigin& origin, const RescueResult& f);
std::string with_rescue_block(const std::string& text, const std::vector<std::string>& block);
// `text` with its ;@MKR|TIME record set to `seconds` (a rescue file carries its own time, not the pass's)
std::string with_time_record(const std::string& text, double seconds);

// Every motion end point of `gcode` against the reach (file coordinates): one error per line out of reach.
std::vector<LintItem> lint_reach(const std::string& gcode, const ReachRect& reach);

// The rescue file for these toolpaths of the last calculation (consecutive, as export_selection), from the machine's origin.
// The guard simulates it on the stock the passes before leave, with the stock placed where G54 puts it (exact); the reach lint
// checks every move. `E.refusal` explains a refusal.
struct RescuePart {
    ExportPart part;
    RescueResult filter;
    std::vector<LintItem> lint;     // lint_reach of the written file (empty = every move in reach)
    MachineOrigin origin;
};
RescuePart export_rescue(const Job& job, const PipelineResult& R, const std::vector<int>& paths, const MachineOrigin& origin,
                         const std::string& name, int threads, const RescueOptions& opt = RescueOptions());

}  // namespace z1
