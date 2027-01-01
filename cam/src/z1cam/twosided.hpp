// 3D CNC = a part machined from two sides. The board is carved from the top, turned over, lined up again and carved
// from the other side; a web of stock at the part's widest line stays between the two and carries the tabs, until the cut-out (the
// last toolpath of the second side) leaves only them.
//
// Each side is an ordinary relief job in its own stock frame (X0 Y0 front left, Z0 = the face that is up), planned, posted and checked
// by the relief pipeline and the guard. The second side's frame is the first one's turned over:
//   turn 0, front to back:  (x, y, z) -> (x, W - y, -H - z)     the left edge stays left
//   turn 1, left to right:  (x, y, z) -> (L - x, y, -H - z)     the front edge stays in front
// The guard gets the first side's carved face as the underside of the second side's stock, and the finished part is compared with the
// model from both height maps, with the model turned over point by point (not through the job's transform, which made the toolpaths).
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "z1cam/geom2d.hpp"
#include "z1cam/stl.hpp"
#include "z1cam/stocksim.hpp"

namespace z1 {

struct Job;
struct ModelTransform;
struct PipelineResult;
struct PipelineCache;

struct TwoSided {
    int turn = 0;               // 0 front to back (about the X direction), 1 left to right
    double web = 0;             // stock left between the two trenches (mm); 0 = automatic
    double top = -1;            // stock taken off above the part on the first side (mm); below 0 = the same on both sides
    bool pins = false;          // line up on two dowels: holes through the board into a board under it. Off = against the same corner
    double pin_d = 4;           // dowel (mm)
    double pin_depth = 5;       // how far the holes go into the board under it (mm)
};

// What makes a relief job one side of a two-sided one (set by side_job, never read from a job file).
struct SideInfo {
    int side = -1;              // 0 first, 1 second; -1 = not a side
    double trench_z = 0;        // floor of the trench round the part (stock frame, below 0)
    double frame = 0;           // stock that must stay outside the trench (mm)
    double through = 0;         // cut-out: how thick the stock is where it cuts (0 = the whole stock)
    double over = 0;            // ... and how much further it goes, into the air below: through what the first side's bits left in the corner
    std::shared_ptr<const StockGrid> under;  // underside of the stock (z per cell, this side's frame): what the first side carved
    std::string under_key;      // changes with it (cache keys)
};

struct TwoPlan {
    double mx = 0, my = 0, mz = 0;  // the part as placed
    double skim[2] = {0, 0};        // stock above the part on each side
    double web = 0;
    double depth[2] = {0, 0};       // the trench on each side
    double widest = 0;              // depth of the part's widest line below the first side's top (middle of the web)
    double over = 0;                // the cut-out goes this much below the web
    int openings = 0;               // openings through the model (not cut through: the web stays in them)
    double contact = 0;             // share of the outline where the web touches the part
    double pin_x[2] = {0, 0}, pin_y[2] = {0, 0};
};

struct FinishedPart {
    bool ran = false;
    double thin = 0;            // thinnest place of the finished part that the model has thicker than 0.5 mm (mm)
    double into = 0;            // deepest cut into the model on either side (mm; map cells, so up to 0.1 is rounding)
    double left_mean[2] = {0, 0}, left_max[2] = {0, 0};  // stock left on the model per side
    std::string line;
};

ModelTransform turned_over(const ModelTransform& t, int turn);
V3 turn_point(const V3& p, int turn, double L, double W, double H);  // its own inverse
Mesh turned_mesh(const Mesh& m, int turn, double L, double W, double H);

// One side as a relief job. `plan` = nullptr: placed right, but without trench depths (views, borders).
// `size` = the part's size after the job's transform when it is known already.
Job side_job(const Job& job, int side, const TwoPlan* plan = nullptr, const Mesh* raw = nullptr, const double* size = nullptr);
// Works out the web and the trenches; throws RefusedError when the stock or the bits do not allow the job.
TwoPlan two_plan(const Job& job, const Mesh* raw = nullptr);
// The border the stock needs round the part per axis (trench or cut, frame, pins).
void two_border(const Job& job, double& bx, double& by);
// The pin holes as a 2D job through the board and into the one under it.
Job pins_job(const Job& job, const TwoPlan& plan);

// Both sides' final stock against the model as placed on the first side, turned over point by point. `view` gets the finished part.
FinishedPart finished_part(const Job& job, const Mesh& model, const StockGrid& first, const StockGrid& second, Mesh* view = nullptr);

struct TwoSidedResult {
    TwoPlan plan;
    bool planned = false;
    std::shared_ptr<PipelineResult> side[2];
    std::shared_ptr<PipelineResult> pins;     // null without pins
    std::shared_ptr<Job> jobs[2], pin_job;
    FinishedPart finished;
    Mesh part;                                // the finished part with its tabs and frame, first side's frame (views)
    std::string verdict, refusal, sheet;      // of the whole job; the sheet tells the order of the files
};
TwoSidedResult run_twosided(const Job& job, int threads, const std::function<void(const std::string&)>& progress, const std::string& base_name,
                            PipelineCache* caches = nullptr /* two */, bool run_guard = true);

// File names of a two-sided job
inline const char* side_suffix(int side) { return side == 0 ? "_1_top" : "_2_bottom"; }
inline const char* pins_suffix() { return "_0_pins"; }

}  // namespace z1
