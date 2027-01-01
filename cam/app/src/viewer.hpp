// 3D view: Z1 work area, stock, model, toolpaths and the simulated (carved) stock.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "gfx.hpp"
#include "kerf_gl.hpp"
#include "z1cam/design.hpp"
#include "z1cam/gcode.hpp"
#include "z1cam/machine.hpp"
#include "z1cam/routines.hpp"
#include "z1cam/stl.hpp"
#include "z1cam/stocksim.hpp"
#include "z1cam/tool.hpp"

namespace z1app {

// Collision / problem colours (shank, collar and holder as in Makera Studio, D8)
struct KindColour {
    const char* key;    // violation kind or collision part
    const char* label;
    Vec3 c;
};
const std::vector<KindColour>& kind_colours();       // for the current theme (readable on its view background)
const std::vector<KindColour>& kind_colours_base();  // Makera's meaning: shank red, collar purple, holder orange, ...
double kind_contrast(Vec3 c, const float* bg);       // WCAG contrast ratio of a colour against a background
Vec3 kind_colour(const std::string& kind, const std::string& part);
Vec3 tool_colour(int tool_number);  // per-tool colouring of cut regions

struct Marker {
    Vec3 p;      // stock frame
    Vec3 c;
    float size = 2.5f;
};

class Viewer {
    const std::vector<float>* m_acc = nullptr;
    int m_acc_nx = 0, m_acc_ny = 0;
    double m_acc_x0 = 0, m_acc_y0 = 0, m_acc_res = 0, m_acc_budget = 0;
public:
    bool init();
    void set_stock(float L, float W, float H);
    // the stock turns about its middle line: a round (or square) bar, the origin on the axis, the bed lower down
    void set_rotary(bool on, bool round);
    // a carved result that is no height map (rotary, two-sided): shown wherever the simulation would be; an empty mesh clears
    void set_carved(const z1::Mesh& m);
    const z1::Mesh& carved() const { return m_carved; }
    // bed and keep-outs (bed coords); the stock's front-left corner sits at bed (sx, sy)
    void set_bed(const z1::Machine& m, float sx, float sy, bool bracket_on = false);
    void set_model(const z1::Mesh* placed);  // nullptr clears
    // 2D design drawn on the stock top; shapes in `highlight` in the accent colour (nullptr clears)
    void set_design(const z1::Design* d, const std::vector<int>& highlight);
    void set_toolpaths(const z1::GCodeFile& g, const std::vector<std::string>& op_names);
    // nullptr clears. During playback `contacts` (the guard's exact simulation) paints the cells whose first
    // contact happened at or before G-code line `up_to_line` in the part's colour.
    void set_sim(const z1::SimResult* sim, const z1::SimResult* contacts = nullptr, int up_to_line = 0);
    void render(int x, int y, int w, int h);
    // work origin (stock frame position + kind), routine overlay, clamps, problem markers
    void set_origin(const z1::WorkOrigin& o);
    void set_routines(const z1::RoutinePlan* p);  // nullptr clears
    void set_clamps(const std::vector<z1::KeepOut>& clamps);
    void set_markers(const std::vector<Marker>& m);
    // world (stock frame) -> window pixels (top-left origin) for labels; false when behind the camera.
    // scr_* is the 3D view's rectangle in window (ImGui) coordinates, set by the caller before render().
    bool project(Vec3 p, float& sx, float& sy) const;
    // the ray under window pixel (mx, my) of the 3D view rectangle (scr_*): origin and unit direction
    bool ray(float mx, float my, Vec3& o, Vec3& d) const;
    bool hover_model = false;  // tint the model a little while the mouse is over it
    float scr_x = 0, scr_y = 0, scr_w = 1, scr_h = 1;
    Vec3 origin_pos() const { return m_origin_pos; }
    bool show_origin = true, show_routines = true, show_markers = true, show_design = true;
    int sim_colour_mode = 0;  // 0 = depth + collisions, 1 = by tool + collisions, 2 = Speed Mode accuracy map, 3 = detail map
    // the accuracy map (extra material per stock-frame cell, mm) and its budget; null = none
    void set_accuracy(const std::vector<float>* map, int nx, int ny, double x0, double y0, double res, double budget) {
        m_acc = map; m_acc_nx = nx; m_acc_ny = ny; m_acc_x0 = x0; m_acc_y0 = y0; m_acc_res = res; m_acc_budget = budget;
    }

    OrbitCamera cam;
    bool show_stock = true, show_keepouts = true, show_model = true, show_paths = true, show_plunges = false, show_rapids = false, show_sim = false;
    std::vector<std::string> op_names;
    std::vector<char> op_visible;
    std::vector<char> op_stale;   // not drawn: the toolpath changed since (steps 1 and 2; set by the app every frame)
    StockLook stock_material;     // the chosen stock material, for the new look (set by the app every frame)
    bool result_markers = true;   // the problem markers belong to what this step shows
    int marker_count() const { return m_markers_n; }
    // what the last render() drew of a result (dev dump: toolpath lines, simulation, problem markers, tool)
    int drawn_paths = 0;
    bool drawn_sim = false, drawn_markers = false, drawn_tool = false;
    std::vector<Vec3> op_colors;
    long long move_limit = -1;  // show moves [0, move_limit); -1 = all
    long long move_count() const { return m_moves; }
    bool has_paths() const { return m_moves > 0; }
    bool has_sim() const { return !m_sim.empty(); }
    float stock_L() const { return m_L; }
    float stock_W() const { return m_W; }
    float stock_H() const { return m_H; }
    void frame_all();
    // model: live preview transform (while moving / rotating / scaling) and selection box
    Mat4 model_xf;
    bool model_selected = false;
    bool has_model() const { return m_have_model; }
    Vec3 model_min() const { return m_model_min; }
    Vec3 model_max() const { return m_model_max; }
    // simulation: the tool drawn at tool_pos (tip), built from the tool's profile
    void set_tool(const z1::Tool* t);
    bool show_tool = false;
    Vec3 tool_pos{0, 0, 0};
    // highlight a spot (work coords) and centre the camera on it
    void focus(float x, float y, float z);
    void clear_marker() { m_marker.release(); m_have_marker = false; }

private:
    struct PathBuffer {
        LineBuffer lines;
        std::vector<long long> seg_move;  // move index of each segment (ascending)
    };
    Renderer m_r;
    float m_L = 160, m_W = 200, m_H = 17;
    float m_bed_x = 200, m_bed_y = 200, m_sx = 0, m_sy = 0;
    std::vector<z1::KeepOut> m_keepouts;
    LineBuffer m_keepout_lines;
    LineBuffer m_marker;
    LineBuffer m_design;
    LineBuffer m_sel;
    MeshBuffer m_tool;
    bool m_have_marker = false;
    MeshBuffer m_keepout_mesh;
    KerfGL m_k;                                       // the new look's shaders
    MeshBuffer m_plate, m_block, m_bracket_mesh;      // ... the bed as a plate, the uncut stock, the L-bracket in steel
    LineBuffer m_grid, m_stock_box, m_axes;
    LineBuffer m_routine_lines, m_marker_lines, m_clamp_lines;
    MeshBuffer m_clamp_mesh;
    std::vector<z1::KeepOut> m_clamps;
    z1::WorkOrigin m_origin;
    Vec3 m_origin_pos{};
    const z1::SimResult* m_last_sim = nullptr;
    Mat4 m_vp;  // last view-projection, for project()
    void rebuild_origin();
    void rebuild_clamps();
    MeshBuffer m_model, m_sim;
    bool m_rotary = false, m_round = false;
    z1::Mesh m_carved;
    Vec3 m_model_min{}, m_model_max{};
    bool m_have_model = false;
    // per op: [0]=cuts [1]=plunges [2]=rapids
    std::vector<std::array<PathBuffer, 3>> m_paths;
    long long m_moves = 0;
    int m_markers_n = 0;
    void rebuild_static();
    void draw_paths(const PathBuffer& pb) const;
};

}  // namespace z1app
