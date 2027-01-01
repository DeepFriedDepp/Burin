// Z-map stock-removal simulation of emitted G-code, processed strictly in G-code order.
// Per sample: (1) check the non-cutting envelope (G1) or the whole tool (G0) against the
// current stock, (2) remove material under the cutting profile.
#pragma once
#include <cmath>
#include <functional>
#include <map>
#include <vector>

#include "z1cam/gcode.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

struct SimHit {
    int line;
    double x, y, z;  // tool tip at the worst sample of that line
    double depth;    // mm of material inside the envelope
    Part part;       // which body part (G1); Cutting means "whole tool" for rapids
    bool rapid;      // whole-body check: a G0 move, a firmware routine move or the probe
    bool fw = false;       // a firmware routine move (probe touch, tool-change trip, leveling, trace)
    int routine = -1;      // its routine event
    int toolpath = 0;
    int tool = -1;
};

// Per-cell collision part (SimResult::hitkind)
enum HitKind : unsigned char { HK_None = 0, HK_Shank = 1, HK_Collar = 2, HK_Holder = 3, HK_Rapid = 4, HK_Probe = 5 };

struct SimResult {
    int nx = 0, ny = 0;
    double x0 = 0, y0 = 0, res = 0;
    std::vector<float> stock;    // final top heights; -1e9 = air
    std::vector<float> hitmap;   // max collision depth per cell (G1 non-cutting)
    std::vector<float> rapidmap; // max depth per cell for G0 contact
    std::vector<unsigned char> hitkind;  // HitKind of the deepest contact per cell (empty for playback views)
    std::vector<short> cut_tool;         // T number that last lowered each cell (-1 = never cut; empty if not tracked)
    std::vector<int> hitline;            // G-code line of the first contact in each cell (0 = none): live colours in playback
    std::vector<SimHit> hits;    // one per offending G-code line (worst sample)
    std::map<int, long long> samples_per_toolpath;
    long long samples = 0, collision_samples = 0, rapid_samples = 0, spindle_off_cut_samples = 0;
    std::vector<int> spindle_off_cut_lines;
    double max_depth = 0, max_rapid_depth = 0;
    double seconds = 0;
};

// a stock state (z-map, stock frame: Z0 = the original stock top, -1e9 = air) that a later pass starts from.
struct StockGrid {
    int nx = 0, ny = 0;
    double x0 = 0, y0 = 0, res = 0.1;
    std::vector<float> z;
    bool ok() const { return nx > 0 && ny > 0 && z.size() == (size_t)nx * ny; }
    // the cell containing (x, y); `outside` when (x, y) is off the grid
    float at(double x, double y, float outside = 0.f) const {
        const int i = (int)std::floor((x - x0) / res), j = (int)std::floor((y - y0) / res);
        if (i < 0 || j < 0 || i >= nx || j >= ny) return outside;
        return z[(size_t)j * nx + i];
    }
};
StockGrid stock_grid(const SimResult& r);
// Square max filter (half-size r mm) of a stock grid: every cell holds the highest stock within the square around it.
StockGrid max_filter(const StockGrid& g, double r);
// A fresh block [0,L]x[0,W] with its top at 0, on a grid like the simulator's for these tools.
StockGrid fresh_stock(double L, double W, double res = 0.1, double margin = 6.0);

struct SimOptions {
    double res = 0.1;   // z-map cell size (mm)
    double step = 0.1;  // move sampling step (mm)
    double tol = 0.05;  // ignore penetrations below this (z-map discretisation)
    // simulate only this window of the stock (wx1 > wx0): a fine grid over a small area
    double wx0 = 0, wy0 = 0, wx1 = 0, wy1 = 0;
    // called with the stock as it is when toolpath `tp` ends (before the next toolpath's first move, and at the end)
    std::function<void(int tp, const SimResult& r)> on_toolpath_end;
    // start from this stock instead of a fresh block (cells inside the stock rectangle take its value,
    // never above the stock top)
    const StockGrid* initial = nullptr;
    // stop before move index `max_moves` (0 = all moves): the stock at a resume point
    size_t max_moves = 0;
};

// stock box: [0,L]x[0,W]x[-H,0]
SimResult simulate(const GCodeFile& g, const std::vector<Tool>& tools, double L, double W, double H,
                   const SimOptions& o);

}  // namespace z1
