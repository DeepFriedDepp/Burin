// cutting a carved part out of its stock, held by tabs.
// The outline comes from the model itself (its projection seen from above), so a relief job needs no drawing. The part stays joined to
// a frame of stock by tabs at the bottom of the cut; they are placed on straight stretches of the outline, away from corners.
#pragma once
#include <string>
#include <vector>

#include "z1cam/geom2d.hpp"
#include "z1cam/mesh_index.hpp"
#include "z1cam/stocksim.hpp"

namespace z1 {

struct Job;

struct TabSpot {
    double x = 0, y = 0;      // middle of the tab, on the tool's centre path (stock frame)
    double tx = 1, ty = 0;    // direction of the path there (unit)
    double width = 0, height = 0, kerf = 0;  // along the outline, up from the stock bottom, across the cut (mm)
    double bend = 0;          // how far the path leaves a straight line over the tab (mm; 0 = straight)
    double s = 0;             // position along the ring (mm)
};

// The model's outline seen from above. Every mesh vertex lies inside it to 0.012 mm (0.25 mm grid, crossings found
// to 0.001 mm, corners taken from the mesh, then simplified); the cut keeps kOutlineGap off it, so it never reaches the model. Holes are filled: only the outside is cut. `holes` = how many (over 1 mm2) were filled.
MPoly model_outline(const Mesh& placed, const MeshIndex& idx, int* holes = nullptr);

struct TabSizes { int count = 0; double width = 0, height = 0; };
// Sensible sizes for a cut `depth` deep along a path `length` long with a bit of `bit_d` mm; values > 0 in `want` are kept.
TabSizes auto_tabs(const TabSizes& want, double depth, double length, double bit_d);
// `n` tabs on a closed path (first point repeated at the end), about evenly spread, each on the straightest stretch near its place.
std::vector<TabSpot> place_tabs(const Path2& ring, int n, double tab_width, double tab_height, double bit_d);

constexpr double kFrameMin = 5.0;     // the frame of stock that must remain around the cut (mm), hand-cut tolerance already taken off
constexpr double kOutlineGap = 0.03;  // the cut stays this far off the outline (covers the outline's own simplification)
// how much of each side a hand-cut board may lose (left, front, right, back): depends on the corner the origin is set at
void handcut_loss(const Job& job, double out[4]);
// the border a cut-out needs around the model on every side (rounded up to 0.5 mm)
double cutout_border(double bit_d, double frame, double handcut_tol);

// Is the part still held? Worked out from the simulated stock, not from the plan (the guard's check).
struct HoldReport {
    bool ran = false;
    bool held = false;            // every piece of the model is joined to the frame
    bool frame_ok = false;        // the frame is one piece touching all four sides of the stock
    int tabs = 0;                 // separate bridges between the model and the frame
    double min_width = 0, min_height = 0;  // the narrowest / thinnest of them (mm)
    double frame_width = 0;       // the narrowest place of the frame (mm)
    std::vector<V3> spots;        // one point per bridge (stock frame)
    std::string line;             // in words
};
// under: the stock's underside where it is not flat (the second side of a two-sided part), null = at -H everywhere.
HoldReport check_hold(const StockGrid& stock, const Mesh& model, const MeshIndex& model_idx, double L, double W, double H, const StockGrid* under = nullptr);

// Stock left above the model along the outline (a rounded edge the finishing bit cannot reach next to the uncut border)
struct EdgeLeft {
    bool ran = false;
    double max = 0;         // highest leftover within 3 mm of the outline (mm)
    double width = 0;       // mean width of the band with more than 0.2 mm left (mm)
    double frac = 0;        // share of the 3 mm band with more than 0.2 mm left
};
EdgeLeft edge_leftover(const StockGrid& stock, const MeshIndex& model_idx, const MPoly& outline);

}  // namespace z1
