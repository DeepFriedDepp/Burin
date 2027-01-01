// reach warnings that don't get in the way.
//
// How sure is the stock's position relative to the machine (placement certainty), what is out of reach for that placement,
// one plain sentence for it, and how to fit the job in ("Fit it in"). Also the machine's own origin (`$#` pasted from the MDI),
// which makes the placement exact, and the front-edge rule.
//
// Coordinates: "stock frame" = X/Y from the stock's front-left corner (internal); "plate" = the bed plate (machine.hpp);
// "machine" = the firmware's machine coordinates.
#pragma once
#include <cmath>
#include <string>
#include <vector>

#include "z1cam/machine.hpp"

namespace z1 {

// Placement certainty.
//  Bracket: the stock is against the L-bracket: referenced to anchor 1, what the soft limits use: exact.
//  Eye:     any other placement (measured from the plate's edges, or by eye): an estimate (the plate tolerance is kept).
//  Machine: the work origin was read from the machine (`$#`): exact.
enum class PlaceCert { Bracket = 0, Eye = 1, Machine = 2 };
const char* place_cert_key(PlaceCert c);    // "bracket", "eye", "machine"
const char* place_cert_title(PlaceCert c);  // "Against the L-bracket", "Placed by eye", "Origin from the machine"
inline bool place_exact(PlaceCert c) { return c != PlaceCert::Eye; }

// The machine's own offsets from the MDI output of `$#` (Grbl / Smoothie form: "[G54:-208.7631,-212.3094,-50.0000]").
struct MachineOrigin {
    bool ok = false;
    double g54[3] = {0, 0, 0};
    double g92[3] = {0, 0, 0};
    bool have_g92 = false;
    double tlo = NAN;
    std::string error;                  // why it could not be read
    std::vector<std::string> warnings;  // G92 non-zero, axes missing ...
    std::string text;                   // what was pasted (kept for the job file)
    bool g92_zero() const { return std::fabs(g92[0]) < 1e-6 && std::fabs(g92[1]) < 1e-6 && std::fabs(g92[2]) < 1e-6; }
    // the work origin in machine coordinates (G54 + G92: WPos = MPos - G54 - G92)
    double wx() const { return g54[0] + g92[0]; }
    double wy() const { return g54[1] + g92[1]; }
};
MachineOrigin parse_dollar_hash(const std::string& text);

// The tool centre's reach in the file's work coordinates for a work origin at machine (wx, wy): soft limits - origin.
ReachRect work_reach_from_origin(const Machine& m, double wx, double wy);

// The front-edge rule: a board placed by eye stays this far back from the plate's front edge (the unreachable strip + the
// placement tolerance, rounded up to whole mm): 2.83 + 1 -> 4 mm.
double front_rule(const Machine& m);
std::string front_rule_line(const Machine& m);  // "Keep the board at least 4 mm back from the plate's front edge."

// Something the machine has to reach: a pass's path box, the margin-scan box, an Auto Z point (x0 == x1, y0 == y1). Stock frame.
struct ReachItem {
    std::string what;  // "Relief finishing 1", "Makera's margin scan (the path box)", "Auto Z point (path box centre)"
    double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    bool point = false;
};

// The result of checking items against the reach for a placement.
struct ReachVerdict {
    bool ran = false;
    PlaceCert cert = PlaceCert::Eye;
    double tol = 0;                     // reach kept in hand for the placement (0 when exact)
    ReachRect reach;                    // the tool centre's reach, stock frame
    double need[4] = {0, 0, 0, 0};      // left, front, right, back: how far the job must move away from that side (> 0 = short)
    double beyond[4] = {0, 0, 0, 0};    // ... of which beyond the soft limit itself (> 0 = the machine halts there)
    bool short_any() const { return need[0] > 1e-6 || need[1] > 1e-6 || need[2] > 1e-6 || need[3] > 1e-6; }
    bool beyond_any() const { return beyond[0] > 1e-6 || beyond[1] > 1e-6 || beyond[2] > 1e-6 || beyond[3] > 1e-6; }
    std::vector<std::string> lines;     // one plain sentence per item that is short
    std::string headline;               // the one sentence for the card ("The front 1.2 mm of the finishing pass is out of reach")
    // a warning (estimate) or an error (exact): the card shows warnings, the guard refuses errors
    bool is_warning() const { return short_any() && !place_exact(cert); }
    bool is_error() const { return short_any() && place_exact(cert); }
};
// `reach` and the items in the stock frame.
ReachVerdict check_reach_items(PlaceCert cert, double tol, const ReachRect& reach, const std::vector<ReachItem>& items);

// The Auto Z candidates: Makera's app probes the path-box corner + an offset typed on the phone ("Path Origin", default 5 / 5 mm) or, on the phone app (1.0.5), a "Recommended" point at the path-box centre. Until the phone
// app's code settles which one it uses, both are checked.
struct AutoZPoint {
    std::string name;     // "Recommended (path-box centre)", "Path Origin + 5 / 5"
    double x = 0, y = 0;  // stock frame
    double ox = 0, oy = 0;  // the offset from the path corner to type in the app
};
std::vector<AutoZPoint> autoz_candidates(double px0, double py0, double px1, double py1, double off_x = 5, double off_y = 5);

// Fit it in: move the carving inside the stock (when the stock has room: never closer than the bit's radius to a stock
// edge), else move the stock's placement on the plate, so every item is in reach with the placement's tolerance. Never changes
// a toolpath's shape.
struct FitPlan {
    bool possible = false;
    int how = 0;               // 1 = the model moves inside the stock (job.transform.ox / oy), 2 = the stock moves on the plate
    double dx = 0, dy = 0;     // the move (mm; +x right, +y back)
    std::string sentence;      // "Carving moved 0.7 mm back on the board" / "Board moved 1 mm back on the plate"
    std::string why_not;       // when not possible
    // the other way to fit it in, when there is one (the app's second button): e.g. the carving moved although that eats into the
    // hand-cut tolerance, when the first plan moves the board
    bool alt_possible = false;
    int alt_how = 0;
    double alt_dx = 0, alt_dy = 0;
    std::string alt_sentence;
};
// model_x0..model_y1: the placed model's footprint in the stock frame (NaN = no model to move); bit_r: the largest bit radius;
// L / W the stock; stock_ok(x, y) says whether the stock may sit at plate (x, y) (on the plate, off the bracket).
struct FitInput {
    ReachVerdict v;
    double L = 0, W = 0;
    double model_x0 = NAN, model_y0 = NAN, model_x1 = NAN, model_y1 = NAN;
    bool model_movable = false;   // a relief model with nothing else tied to the stock (no 2D design)
    double bit_r = 0;
    // the hand-cut tolerance each stock side must keep (left, front, right, back; the sides a shorter hand-cut board loses, from the
    // job's hand-cut check): the carving moves toward a side only while that much board stays beyond it
    double hc[4] = {0, 0, 0, 0};
    double stock_x = 0, stock_y = 0;
    bool stock_movable = true;    // false for an exact placement (against the bracket / origin from the machine)
    const Machine* machine = nullptr;
    bool bracket_on = false;
};
FitPlan plan_fit(const FitInput& in);

}  // namespace z1
