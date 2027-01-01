// Recommended bits per toolpath: from the bits you own, chosen by the stock material
// (Makera feeds preset), the job's size and depth, the smallest feature of the relief, the op type and a quality
// setting. Advisory only: the guard checks whatever is chosen.
#pragma once
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "z1cam/design.hpp"
#include "z1cam/job.hpp"
#include "z1cam/pipeline.hpp"
#include "z1cam/scene.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

enum class Quality { Draft = 0, Normal = 1, Fine = 2 };
const char* quality_key(Quality q);   // "draft" / "normal" / "fine"
const char* quality_name(Quality q);  // "Draft" / "Normal" / "Fine"
Quality quality_from_key(const std::string& k, Quality def = Quality::Normal);
double quality_scallop(Quality q);     // finishing scallop height (mm)
double quality_detail_tol(Quality q);  // material a finishing bit may leave in valleys it cannot reach (mm)
double quality_detail_frac(Quality q); // ...over at most this fraction of the relief (sharp inside corners no ball reaches)
double scallop_stepover(const Tool& t, double scallop);  // stepover giving this scallop on a flat area
// the cap on finishing rows from the bit's preset stepover (NaN = none); mode 0 auto (a flat-tip V-bit is
// never capped below its tip width), 1 the preset as it is, 2 off
double preset_cap_for(const Tool& t, double preset_stepover, int mode = 0);

// The target surface on a grid (stock frame: Z0 = stock top, the surface at or below 0).
struct Heightfield {
    double x0 = 0, y0 = 0, g = 0.5;
    int nx = 0, ny = 0;
    std::vector<float> z;
    std::vector<unsigned char> on_model;  // 1 = inside the model's footprint
    double zmin = 0;                      // deepest target point (<= 0)
    double volume = 0;                    // material above the target (mm3) = what roughing removes
    double model_area = 0;                // mm2 of the model's footprint
    double fx0 = 0, fy0 = 0, fx1 = 0, fy1 = 0;  // model footprint bbox
    bool ok() const { return nx > 0 && ny > 0; }
};
// grid <= 0: about 400 cells along the longer side (0.2 mm minimum)
Heightfield target_heightfield(const Scene& sc, double grid = 0, int threads = 0);

// What a bit cannot reach on the relief: grid opening of the target with the bit's cutting profile.
struct Residual {
    double frac_over = 0;  // fraction of the model area where it leaves more than `tol`
    double max = 0;        // deepest material left (mm)
};
Residual relief_residual(const Heightfield& hf, const Tool& t, double tol, int threads = 0);
// Largest ball radius (0.25 .. 4 mm ladder) that leaves at most `frac` of the model area above `tol`; 0 if none.
double smallest_valley_radius(const Heightfield& hf, double tol, double frac, int threads = 0);

// the stock chain predicted on the heightfield grid (before anything is simulated): each pass lowers the
// stock to what its bit can reach (roughing: the inflated flat's opening + stock-to-leave, rounded up to its levels; finishing /
// detail: the ball or V-bit's opening of the target). Heights in the stock frame, 0 = the stock top.
struct ChainPass {
    OpType type = OpType::Finishing;
    Tool tool;
    double leave = 0, stepdown = 0;
};
std::vector<float> predict_after(const Heightfield& hf, const std::vector<float>& before, const ChainPass& p, int threads = 0);
std::vector<float> stock_top_grid(const Heightfield& hf);

// Local reach: over the cells where a pass with this bit removes more than `tol` of the stock `before`, how
// deep the tip goes below the highest material still standing within the bit's widest radius. The shank starts at the flute.
struct LocalReach {
    double need = 0;        // largest such depth (mm)
    double p995 = 0;        // 99.5th percentile (one odd cell does not decide)
    double frac_over = 0;   // fraction of the cut cells where it is deeper than the flute
    double from_top = 0;    // the deepest tip below the ORIGINAL stock top, for comparison (the simpler rule)
    long long cells = 0;    // cells this pass cuts
};
LocalReach local_reach(const Heightfield& hf, const std::vector<float>& before, const Tool& t, double tol, int threads = 0);
// The detail tolerance per quality: material a finishing pass may leave before a detail pass is worth it.
double quality_rest_tol(Quality q);
// Fraction of the model area where the stock stands more than `tol` above the target.
double missed_frac(const Heightfield& hf, const std::vector<float>& stock, double tol);

struct RecInput {
    const Job* job = nullptr;                      // libraries
    const std::vector<ToolChoice>* tools = nullptr;
    std::string material;
    OpType type = OpType::Finishing;
    Quality quality = Quality::Normal;
    double depth = 0;            // deepest cut below the stock top (mm, >= 0)
    double area_w = 0, area_d = 0;  // XY size of what the op machines (mm)
    const Heightfield* hf = nullptr;  // relief ops: the target surface
    double valley_r = NAN;            // relief: smallest_valley_radius for this quality (computed if NaN and hf given)
    double hole_d = 0;           // drilling: hole diameter
    double min_feature = 0;      // 2D: narrowest shape (mm, 0 = unknown)
    double chamfer_width = 0;    // chamfer ops
    int threads = 0;
    // optional: residuals already computed for this heightfield (key: profile + tolerance), kept between calls
    std::map<std::string, Residual>* residual_cache = nullptr;
    // the stock the earlier passes are predicted to leave (hf grid); null = the stock top (the first pass).
    // With it, reach is judged locally (below the material still standing around the bit), not from the stock top.
    const std::vector<float>* stock_before = nullptr;
    std::map<std::string, LocalReach>* reach_cache = nullptr;  // local reach per bit and stock (kept between calls)
    double finer_than = NAN;   // detail passes: only bits whose cutting radius is below this (the finishing bit before it)
    // "Fine detail first" (off by default): bits finer than the smallest feature rank first (Makera's way)
    bool fine_first = false;
};
// The cutting radius of the last finishing pass among job.ops[0, before) (NaN = none): what a detail pass must be finer than.
double finishing_radius_before(const Job& job, int before);

struct RecPick {
    int tool = -1;              // index into RecInput::tools
    bool owned = false;
    double score = 0;
    std::string reason;         // one line: "reaches 12 mm (flute 22 mm) · 3.2 mm ball suits the 1.8 mm valleys · est. 2 h 10 m"
    double est_s = NAN;         // estimated cutting time (s)
    bool reach_unchecked = false;  // stick-out not measured: the collar is not checked
    double scallop = 0;         // finishing: scallop height for the quality
    double stepover = 0;        // finishing: stepover from that scallop
    LocalReach reach;           // local reach on the predicted stock (relief ops with stock_before)
    bool might_rub = false;     // the estimate says the shank may touch somewhere (yellow; the simulation decides)
    double detail_frac = 0;     // finishing / detail: fraction of the relief where it leaves more than the quality's detail tolerance
    // ridge estimate (plane model on the relief's own slopes, rows along X, the slope-aware spacing):
    // median and 95th percentile over the slopes (>= 5 deg) and the median on flat ground (mm); the target it was planned for
    double ridge_med = NAN, ridge_p95 = NAN, ridge_flat = NAN, ridge_target = NAN;
    std::string pick_why;       // the top pick only: "smallest feature", "speed" or "smoothness"
};

struct RecResult {
    std::vector<RecPick> picks;    // from owned bits (or the whole library when none is marked owned), best first
    std::vector<RecPick> library;  // not owned, better than the best owned: "consider buying" only, never the default
    bool none_marked = false;      // no bit is marked owned: picks come from the whole library
    std::string none_reason;       // no owned bit fits: why, and what to buy
    std::string feature;           // e.g. "smallest valley about 1.8 mm wide"
};

RecResult recommend_bits(const RecInput& in, int n = 3);

// finishing rows planned to a target ridge on this relief (slope-aware, rows along X), estimated on the
// heightfield: the row length per area, and the ridge left (plane model) at the spacing each cell gets.
struct RidgeEstimate {
    double base = 0;          // base row spacing (mm)
    double finest = 0;        // finest fill-in spacing in use (mm)
    double length = 0;        // estimated row length over the model (mm)
    double length_flat = 0;   // the same with base rows only (no fill-in)
    double med = NAN, p95 = NAN, p99 = NAN, mean = NAN;  // ridge over slopes >= 5 deg (mm)
    double flat_med = NAN;    // ridge on flat ground (< 5 deg)
};
// s_flat: the flat-ground spacing (scallop rule); cap: the preset cap (NaN = none). slope_aware false: base rows everywhere.
RidgeEstimate ridge_estimate(const Heightfield& hf, const Tool& t, double target, double s_flat, double cap, bool slope_aware = true);

// The inputs for one operation of a job: depth and area from the relief's heightfield (relief ops) or the op's depth
// and the design's shapes (2D ops: hole size for drilling, narrowest shape for pockets / inside contours).
struct Design;
RecInput rec_input_for(const Job& job, const Operation& op, const std::vector<ToolChoice>& tools, const Heightfield* hf,
                       const Design* design, Quality q);
std::string fmt_duration(double seconds);  // "2 h 10 m", "14 m", "40 s"

// the stock predicted before each operation of the job (index i = before op i; the last entry = after the
// last op). 2D operations and ops whose bit cannot be read leave it unchanged.
std::vector<std::vector<float>> predicted_chain(const Job& job, const Heightfield& hf, int threads = 0);

// when the last finishing pass leaves detail in more than 1 % of the relief (above the quality's detail
// tolerance), suggest a detail pass with the owned small ball (or V-bit) that fits by local reach and misses the least.
struct DetailSuggestion {
    bool suggest = false;      // add a detail pass
    bool have_detail = false;  // the job already has one after the last finishing pass
    int after_op = -1;         // the finishing op it cleans up after
    int tool = -1;             // index into the tool list
    double tol = 0.05;
    double missed_before = 0, missed_after = 0;  // fraction of the model area above the target by more than tol
    LocalReach reach;
    double est_s = NAN;
    std::string line;          // "Your 3.2 mm ball leaves detail in 4.3 % of the relief: a detail pass with the 1 mm ball ... leaves 0.6 %"
    std::vector<std::pair<int, double>> others;  // other fitting owned bits: tool, missed after
};
DetailSuggestion suggest_detail(const Job& job, const std::vector<ToolChoice>& tools, const Heightfield& hf, Quality q, int threads = 0,
                                std::map<std::string, Residual>* residual_cache = nullptr, std::map<std::string, LocalReach>* reach_cache = nullptr);

// Constants
constexpr double kReachMargin = 1.0;       // flute must reach this far beyond the deepest cut
constexpr double kCollarClearance = 1.0;   // the collar must stay this far above the stock top (measured stick-out)
constexpr double kLocalReachMargin = 0.5;  // the flute must exceed the local reach (99.5th percentile) by this much

}  // namespace z1
