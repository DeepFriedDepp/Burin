// 4th axis (rotary) jobs: a model carved all round while the stock turns, held at both ends until it is sawn off.
//
// Frames. "Axis frame" (the file's own): X along the stock from the chuck's face, Y0 Z0 = the rotation axis, Z up. The bit always
// stands over the axis (Y0) and the part turns: file angle A turns the part by dir * A about +X (right-hand rule when dir = +1).
// Which way the Z1 turns for +A is UNVERIFIED: it is a setting (RotarySettings::reversed) and the test file shows it.
// "Stock frame" (views): the box around the stock, as in every other job: the axis at Y = W/2, Z = -H/2.
//
// Every pass runs along X with A standing still, and A only turns between rows. So the feed is the plain X/Z feed; the firmware's own
// rule for turning moves only touches the short links.
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "z1cam/gcode.hpp"
#include "z1cam/stl.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

struct Job;
struct GuardReport;
struct PipelineResult;

struct RotarySettings {
    bool square = false;        // a square bar (its side = the job's W = H) instead of a round one
    double neck_d = 0;          // what stays between the part and the stock at each end (diameter, mm); 0 = automatic
    double trench = 0;          // room beside each end of the part for the bit (mm along X); 0 = automatic
    double stub = 0;            // uncut stock between the chuck / tailstock and that room (mm); 0 = automatic
    double chuck_d = 0, tail_d = 0;  // measured diameters of the chuck and the tailstock; 0 = not measured: nothing may pass over them
    bool reversed = false;      // the test file showed that the part turns the other way
    bool direction_tested = false;
    double axis_plate_x = 7.5, axis_plate_y = 84.0;  // the axis on the bed plate (this machine's config.txt)
    double axis_above = 17.0;   // the axis above the surface Makera's 4-axis Auto Z touches (config.txt)
};

// The stock around the axis: radius per (x, angle) cell. Rays from the axis: what lies behind an overhang counts as stock.
struct RotaryGrid {
    int nx = 0, na = 0;
    double res = 0.2;           // mm along X; na cells around
    double r_top = 0;           // the uncut stock's largest radius
    std::vector<float> r;
    bool ok() const { return nx > 0 && na > 0 && r.size() == (size_t)nx * na; }
    float at(int i, int a) const { return r[(size_t)i * na + a]; }
    double angle(int a) const { return a * 2 * 3.14159265358979323846 / na; }
};
RotaryGrid rotary_stock(double L, double D, bool square);
// As a triangle mesh in the stock frame of a D x D x L box (views).
Mesh rotary_grid_mesh(const RotaryGrid& g, double D);

struct RotarySizes {            // what the settings work out to
    double part_len = 0, part_r = 0;       // the model: length and largest radius about the axis
    double end_r[2] = {0, 0};              // the largest circle about the axis inside the part near each end
    double neck_r = 0, trench = 0, stub = 0;
    double L = 0, D = 0;                   // the smallest stock (length between chuck and tailstock, diameter or side), rounded up
    double x0 = 0, x1 = 0;                 // where the part lies in the job's stock
    double r_out = 0;                      // the stock's largest radius
};
// The model turned and scaled as the job says, its box centred on the axis and in the middle of the stock's length (axis frame).
Mesh rotary_model(const Job& job, const Mesh* raw = nullptr);  // raw = the model file already loaded
RotarySizes rotary_sizes(const Job& job, const Mesh& part);

struct RotaryResult {
    RotarySizes sizes;
    RotaryGrid stock;           // after the last toolpath (the guard's simulation)
    GCodeFile view;             // the moves as seen on the part (stock frame), for the 3D view
    double leftover_max = 0, leftover_mean = 0;  // material left above the part (mm, along the radius)
};

// Plans, posts and checks a rotary job. Never throws RefusedError out: PipelineResult::verdict says REFUSED.
PipelineResult run_rotary(const Job& job, int threads, const std::function<void(const std::string&)>& progress, const std::string& nc_name, bool run_guard);

// The guard for rotary files: reads the G-code text alone (plus the job's tools, model, stock and settings).
// part = nullptr: no gouge and hold check (the test file).
GuardReport check_rotary(const Job& job, const std::string& gcode, const Mesh* part, int threads, RotaryResult* out = nullptr);

// A small file for scrap of the job's own diameter: two lines that show which way the part turns, and two flats whose distance shows Z0.
// `sheet` gets how to run and read it. UNVERIFIED on the machine until it is run.
std::string rotary_test_gcode(const Job& job, std::string* sheet = nullptr);

}  // namespace z1
