// Application state for the Burin app: the job being edited, the bit libraries and the
// background generation (z1cam pipeline + z1guard).
#pragma once
#include <atomic>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "z1cam/pipeline.hpp"
#include "z1cam/recommend.hpp"
#include "z1cam/design.hpp"
#include "z1cam/scene.hpp"

namespace z1app {

enum class JobType { Relief3D = 0, Cnc3D, Cnc2D, Rotary4, COUNT };
struct JobTypeInfo {
    const char* key;
    const char* title;
    const char* blurb;
    bool available;
};
const JobTypeInfo& job_type_info(JobType t);

struct OpUI {
    z1::OpType type = z1::OpType::Finishing;
    bool enabled = true;
    std::string name;
    int tool = -1;  // index into AppState::tools
    double rpm = 0, feed = 0, plunge = 0;
    double stepdown = 1, stepover = 0.15, leave = 0.4;
    double scallop = 0;  // finishing: 0 = use stepover
    bool refuse_reach = true;
    int angle = 0;  // 0 = rows along X, 90 = along Y
    // 2D
    z1::Side side = z1::Side::Outside;
    double depth = 3;
    std::vector<int> shapes;  // design shape ids
    bool climb = true;
    int tabs = 0;
    double tab_width = 4, tab_height = 1.5;
    double frame_min = 5;        // cut-out: stock that stays around the cut; its tabs / width / height: 0 = automatic
    bool clear_edge = true;      // ... and the relief passes clear a trench beside the outline
    double peck = 0;
    double ramp_angle = 0;      // contour / pocket
    double chamfer_width = 0.5; // chamfer
    bool follow_surface = false; // engrave on a relief: follow the relief surface
    int quality = 1;             // 0 Draft, 1 Normal, 2 Fine (recommendations, finishing scallop)
    int speed = -1;              // Speed Mode: -1 = the job's level, 0 Off, 1 Fast, 2 Turbo
    bool chain = true;           // planned on the stock the passes above leave
    bool slope_aware = true;     // slope-aware rows (the target ridge follows the quality)
    double ridge = 0;            // target ridge mm (0 = the quality's: Draft 0.15 / Normal 0.10 / Fine 0.05)
    int preset_cap = 0;          // rows never wider than the bit's preset: 0 auto, 1 on, 2 off
    bool inside_stock = true;    // the tool centre never leaves the stock outline
    bool order_runs = true;      // runs in an optimised order, rides and low lifts
    bool fine_first = false;     // recommendations: bits finer than the smallest feature first
    int air = 0;                 // 0 off, 1 on, 2 auto (written only with the job's "air in the file" switch)
    int passes = 1;
    double thread_fit = 0;       // thread milling: cut wider by this much on the diameter
    // a default toolpath follows the recommendation until you choose its bit yourself
    bool auto_bit = false;
    std::string auto_key;        // the recommendation key last applied (re-applied only when it changes)
    std::string auto_note;       // why the recommendation is not an owned bit (shown as a card)
};

// A recommendation as the app keeps it: the engine's result plus the bits' ids (tool indices change when the library does).
struct RecView {
    z1::RecResult r;
    std::vector<std::string> pick_ids, lib_ids;
};

// Everything an undo step restores: the job, the stock and model placement, origin,
// routines, clamps, toolpaths and their bits, the machine keep-outs and the user tool library.
struct ProjectState {
    bool has_project = false;
    JobType job_type = JobType::Relief3D;
    std::string job_name;
    double L = 0, W = 0, H = 0;
    std::string model_path, model_name, design_name;
    z1::ModelTransform xf;
    bool link_height = true;
    int placement = 0, outside = 0, material = 0;
    std::vector<OpUI> ops;
    std::vector<std::string> op_tool_ids;  // ops[i].tool by id (indices change when the library changes)
    double stock_x = 0, stock_y = 0;
    z1::WorkOrigin origin;
    z1::RoutineSettings routines;
    std::vector<z1::KeepOut> clamps;
    std::string design_path;
    int design_placement = 0;
    std::vector<z1::KeepOut> machine_keepouts;
    double machine_clearance = 0;
    bool bracket_on = false;
    z1::Bracket machine_bracket;
    std::string user_lib_text;
    double margin_setting = 2.5, stock_margin = NAN, fit_L = NAN, fit_W = NAN;
    bool finish_clip = true;
    double handcut_tol = 2;
    int speed = 0;
    z1::GcodeFormat gcode;
    bool air_in_file = false, speed_rough_hold = true, reach_stock_error = false;
    double margin_x_setting = 2.5, margin_y_setting = 2.5, stock_margin_x = NAN, stock_margin_y = NAN;
    bool border_x = false, border_y = false, handcut_x = true, handcut_y = true;
    z1::RotarySettings rotary;
    z1::TwoSided two;  // two sides
    int side = 0;
    std::vector<OpUI> side_ops;
    std::vector<std::string> side_tool_ids;
};

struct Result {
    z1::PipelineResult pipe;
    z1::GCodeFile gcode;  // parsed output for the viewer
    std::vector<std::string> op_names;
    std::vector<std::string> op_signatures;  // settings of each calculated op at calculation time
    std::string setup_signature;             // stock / model / placement at calculation time
    int ops_included = 0;                    // ops [0, ops_included) were calculated
    int ops_reused = 0, ops_built = 0;       // toolpaths reused from the cache / generated
    std::string external;                    // set when this is an outside G-code file being checked (not this job's output)
    bool guard_reused = false;
    double seconds = 0;
    z1::Job job;                             // the job as calculated (partial / per-bit / resume exports use it)
    // which job it belongs to, and whether Cancel was pressed while it ran
    int epoch = 0;
    bool cancelled = false;
    // a two-sided job: this is one side; the other one, and what belongs to both. Only the side on show holds `other`.
    std::shared_ptr<Result> other;
    std::shared_ptr<z1::TwoSidedResult> two;
    std::vector<int> path_op;                // per toolpath of the file: its index in the job's toolpath list (-1 unknown)
};

class AppState {
public:
    AppState();
    ~AppState() {
        if (m_worker.joinable()) m_worker.join();
        if (m_rec_thread.joinable()) m_rec_thread.join();
    }

    // job settings
    JobType job_type = JobType::Relief3D;
    std::string job_name = "job";
    double L = 160, W = 200, H = 17;
    std::string model_path;
    std::string model_name, design_name;  // names in the object list (empty = the file name)
    z1::ModelTransform xf;          // move / rotate / scale / mirror of the model
    bool link_height = true;        // height scale follows the X/Y scale
    void scale_model_to_fit_stock();
    bool model_exceeds_stock() const;  // placed model reaches outside the stock rectangle
    int placement = 0;  // 0 top flush, 1 makera (centred), 2 none (STL coordinates), 3 floor (drop to stock)
    int outside = 0;    // 0 keep stock top, 1 cut to floor
    int material = 0;
    std::vector<OpUI> ops;
    std::string job_path;  // last saved / loaded job file
    double stock_x = 0, stock_y = 0;  // stock front-left corner on the bed (mm)
    z1::WorkOrigin origin;            // X0 Y0 Z0 of the written file
    z1::RoutineSettings routines;     // machine routines written at the top of the file
    std::vector<z1::KeepOut> clamps;  // clamp keep-outs on the bed (bed coordinates)
    bool has_design() const { return !design_path.empty(); }
    // the L-bracket on the bed (geometry in machine.bracket). new jobs: off; job files keep theirs
    bool bracket_on = false;
    // the border the stock gets around a relief (per side, 2-3 mm) and the one the current stock was fitted with
    double margin_setting = 2.5;
    double stock_margin = NAN, fit_L = NAN, fit_W = NAN;  // set by fit_stock_to_model(); stale once L / W are edited
    double margin_now() const {
        return (std::isfinite(stock_margin) && std::fabs(L - fit_L) < 1e-6 && std::fabs(W - fit_W) < 1e-6) ? stock_margin : NAN;
    }
    // the border per axis; "the model already has a border" on an axis = 0 there; which sides are hand-cut
    double margin_x_setting = 2.5, margin_y_setting = 2.5;
    bool border_x = false, border_y = false;
    bool handcut_x = true, handcut_y = true;
    double stock_margin_x = NAN, stock_margin_y = NAN;  // what the current stock was fitted with (stale once L / W change)
    double margin_now_x() const { return (std::isfinite(stock_margin_x) && std::fabs(L - fit_L) < 1e-6 && std::fabs(W - fit_W) < 1e-6) ? stock_margin_x : NAN; }
    double margin_now_y() const { return (std::isfinite(stock_margin_y) && std::fabs(L - fit_L) < 1e-6 && std::fabs(W - fit_W) < 1e-6) ? stock_margin_y : NAN; }
    bool finish_clip = true;       // (job key "finish_clip")
    z1::GcodeFormat gcode;         // the G-code text (job key "gcode")
    double handcut_tol = 2;        // (job key "handcut_check")
    int speed = 0;                 // Speed Mode for the job (0 Off, 1 Fast, 2 Turbo)
    // air commands in the file (off until the air test), Speed Mode's roughing hold, the stock outline
    // out of reach as an error (off: a warning)
    bool air_in_file = false;
    bool speed_rough_hold = true;
    bool reach_stock_error = false;
    // reach warnings for a board placed by eye (on), the front-edge snap (on), the origin read from the machine
    // with `$#` (exact placement when used)
    bool reach_warn = true, front_snap = true;
    z1::MachineOrigin machine_origin;
    bool use_machine_origin = false;
    z1::PlaceCert place_cert() const;
    std::string fit_note;             // what the last Fit it in moved ("Carving moved 0.7 mm back on the board")
    bool against_bracket() const;     // the stock is in the bracket's inside corner (origin from the bracket)
    z1::StockSnap stock_snap() const; // which snap position the stock is at (Free when none)
    // move the stock to a snap position; with the bracket corner the XY probe goes off (origin from the bracket), else on
    bool snap_stock(z1::StockSnap where);
    // place the stock on the bed where the probe can reach round it and the sensor is clear (only if the
    // current position has a problem, unless `force`)
    void auto_place_stock(bool force = false);
    // the routines as they would be written now (job extent estimated from the model / design / stock)
    z1::RoutinePlan routine_preview() const;
    // units prompt: thresholds (any axis under / over) and the answers remembered per file
    double unit_min = 30, unit_max = 300;
    double remembered_unit(const std::string& model) const;  // 0 = never answered
    void remember_unit(const std::string& model, double unit);
    bool unit_suspicious(const z1::Mesh& raw) const;
    // a refused result may be saved only with a reason; it is written on the setup sheet
    std::string override_reason;
    z1::ParseEnv parse_env() const;   // how results are read back for the viewer and the playback
    int tool_count() const;           // distinct bits in use = highest T number

    // 2D jobs: the SVG design, placed on the stock (rebuilt by update_design())
    std::string design_path;
    int design_placement = 0;  // 0 centre on the stock, 1 SVG origin at the front-left corner
    std::unique_ptr<z1::Design> design;
    std::string design_error;
    bool update_design();
    bool fit_stock_to_design(double margin = 5);
    bool is_2d() const { return job_type == JobType::Cnc2D; }  // works from a drawing, no model
    // a drawn circle this toolpath's thread mill is made for (its hole, or its nominal size)
    bool thread_circle(int tool, const z1::Shape2& q) const;
    // 3D CNC: a part machined from two sides. `ops` are the toolpaths of the side on show, `side_ops` the other side's.
    bool is_two() const { return job_type == JobType::Cnc3D; }
    z1::TwoSided two;
    int side = 0;                      // on show: 0 first, 1 second
    std::vector<OpUI> side_ops;
    double two_size[3] = {0, 0, 0};    // the part after its transform (update_scene)
    void set_side(int s);              // swaps the lists; the caller rebuilds the scene
    const std::vector<OpUI>& face_ops(int s) const { return s == side ? ops : side_ops; }
    z1::Job two_job() const;           // both sides (kind cnc3d)
    void follow_first_side();          // the second side's automatic bits are the first side's (called on the first side)
    std::string other_side_problem() const;  // "" = the other side's result fits the job and may be run
    bool ready(const OpUI& u) const { return u.tool >= 0; }  // has all it needs to be calculated
    // a 4th-axis job: L = between chuck and tailstock, W = H = the stock's diameter; its own planner and guard
    bool is_rotary() const { return job_type == JobType::Rotary4; }
    z1::RotarySettings rotary;
    z1::RotarySizes rotary_sz;         // of the model as placed now (update_scene)

    // machine (bed + keep-outs such as the tool-length sensor), from data/machine_z1.json
    z1::Machine machine;
    std::string machine_file, machine_error;
    // Calibrate reach. machine_base = the machine file as loaded; the calibration (saved in
    // %APPDATA%\Burin\reach_calibration.json, for every job) is applied on top of it
    z1::Machine machine_base;
    z1::ReachCalibration reach_cal;
    bool reach_cal_on = false;
    std::string reach_cal_path() const;
    bool set_reach_calibration(const z1::ReachCalibration& c, std::string& err);
    void clear_reach_calibration();
    // the work origin's offset from anchor 1 for Makera's app (Set Origin: Anchor1, X / Y)
    void origin_anchor_offset(double& ox, double& oy) const;
    bool save_machine(std::string& err);
    std::vector<std::string> bed_problems() const;  // stock position problems (empty = fine)

    // libraries
    z1::Job base;
    std::vector<z1::ToolChoice> tools;
    std::vector<std::string> materials;
    std::string library_status;

    // undo snapshots, deletion, visibility
    ProjectState capture() const;
    void restore(const ProjectState& p);
    std::string state_key() const;          // changes whenever an undoable edit happened
    bool model_visible = true, design_visible = true;
    // ops that need the model / the design (deleting it removes them, after one confirmation)
    std::vector<int> ops_needing_model() const;
    std::vector<int> ops_needing_design() const;
    void remove_model();                    // model + its ops; an empty step 1, not a new project
    void remove_design();
    void ensure_relief_ops();               // a relief job with a model but no relief op gets the default two
    bool replace_model(const std::string& path, std::string& err);  // keeps the transform and the ops

    // user tool library (git-ignored; edits of Makera / measured bits, custom tools, hidden bits, favourites)
    std::string user_lib_path;
    z1::Json user_lib;            // {"tools": [...], "hidden": [...], "favorites": [...], "recent": [...], "groups": [...]}
    int user_lib_version = 0;
    z1::Json raw_measured, raw_makera;  // as loaded from disk (never modified)
    void rebuild_tools();         // base libraries = raw + user overlay; tools list; ops keep their bits by id
    bool save_user_lib(std::string& err);
    const z1::Json* tool_entry(int i) const;  // the effective library entry of tools[i]
    std::string user_lib_text() const;
    void set_user_lib_text(const std::string& text);
    int find_tool(const std::string& id) const;

    // scene (model placed on the stock) for the view; rebuilt by update_scene()
    std::unique_ptr<z1::Scene> scene;
    std::string scene_error;
    int scene_version = 0;
    bool update_scene();

    // projects
    void new_project(JobType type, const std::string& model);
    bool fit_stock_to_model();
    double rec_depth(const OpUI& op) const;
    double op_depth(const OpUI& op) const { return op.type == z1::OpType::Cutout ? H : op.depth; }  // a cut-out always goes through
    int cutout_index() const;                                 // the cut-out in the list (-1 = none)
    void add_op_before_cutout(const OpUI& op, int* at = nullptr);  // new toolpaths go before it: nothing may run after
    void cutout_border(double& bx, double& by) const;          // the border it needs per axis (0 = no cut-out)
    bool stock_fits_cutout() const;                            // the stock leaves that border
    OpUI make_op(z1::OpType type) const;
    int tool_number(int op_index) const;  // T number the op gets in the output (0 = disabled / no bit)
    std::string op_signature(const OpUI& op) const;
    std::string setup_signature(int for_side = -1) const;  // two-sided jobs: of that side (-1 = the one on show)
    std::vector<std::string> recent_jobs;
    void add_recent(const std::string& path);

    // presets
    bool apply_preset(OpUI& op);
    bool tool_fits(const OpUI& op, int tool) const;
    // Bits Makera has a preset for in the current material that suit the op, best first (a
    // recommendation only; any fitting bit can be chosen).
    std::vector<int> recommend(const OpUI& op, int n = 3) const;
    bool same_bit(int a, int b) const;  // same physical bit (also a measured entry and its Makera entry)

    // bits you own and recommended bits
    void set_owned(const std::string& id, bool on);  // the user library's "owned" list (saved; undoable like other library edits)
    int owned_count() const;
    // the recommendation for ops[i]; nullptr while it is being worked out in the background (call again next frame)
    std::shared_ptr<const RecView> recommendation(int op_index);
    // the same, worked out now (blocks; used for new jobs' default toolpaths and Add toolpath)
    std::shared_ptr<const RecView> recommendation_now(const OpUI& op);
    bool rec_working() const { return m_rec_running.load(); }
    std::string rec_key(const OpUI& op) const;
    // the passes before ops[i] (what the predicted stock before it depends on)
    std::string chain_key(int op_index) const;
    int index_of(const OpUI& op) const;  // its index in ops, or ops.size() for an op not (yet) in the list
    // the yellow "might rub (estimate)" text for `tool` on ops[op_index] from its local reach on the predicted stock ("" = fits).
    // At most one new estimate per frame (call new_frame() once per frame); `pending` = not worked out yet.
    std::string reach_estimate(int op_index, int tool, bool* pending = nullptr);
    void new_frame() { m_reach_budget = 4; }
    // the detail-pass suggestion for the current job; nullptr while it is being worked out
    std::shared_ptr<const z1::DetailSuggestion> detail_suggestion();
    std::string detail_key() const;
    std::string scene_key() const;     // what the placed model depends on (model, transform, stock, placement)
    // use a recommended bit: bit + its feeds for the stock material (+ the finishing scallop for the quality)
    bool apply_pick(OpUI& op, const std::string& tool_id, const z1::RecPick& p);
    // new jobs / new toolpaths: put the top recommendation on the op (false: nothing fits, the op keeps its bit)
    bool use_recommended(OpUI& op, std::string* note = nullptr);
    // the pick a default toolpath takes from a recommendation (owned first; else the library's best); false = none
    bool apply_view(OpUI& op, const RecView& v);

    // generation
    // up_to_op -1 = all ops; check = also run the guard (else verdict "NOT CHECKED")
    void start_generate(int up_to_op = -1, bool check = true);
    // check an outside G-code file (Makera's export or an older one of ours) with the guard and show it in the
    // simulation; `model` optional; `library` empty = this job's tool library
    void start_check_file(const std::string& nc, const std::string& model, const std::string& library = std::string());
    void cancel();
    bool running() const { return m_running.load(); }
    bool cancelling() const { return m_running.load() && m_cancelled.load(); }
    // counts new / opened / closed jobs; a result calculated under an older count is not this job's
    int job_epoch = 0;
    std::string progress();                  // latest progress line (thread-safe)
    std::vector<std::string> progress_log();
    bool take_result(std::shared_ptr<Result>& out);  // new result available?
    std::shared_ptr<Result> result;          // last finished result (main thread)
    std::string generate_error;

    // files
    bool has_project = false;
    std::string job_text() const;  // the job file as it would be saved
    bool dirty() const { return has_project && job_text() != m_saved_text; }
    void mark_saved() { m_saved_text = job_text(); }
    void mark_unsaved() { m_saved_text = "\x01"; }
    bool save_job(const std::string& path, std::string& err);
    bool load_job(const std::string& path, std::string& err);
    // tolerant reader shared by Open, the recovery file and Replace: a job without a model or without
    // operations is fine here (the CLI's reader refuses those)
    bool apply_job_json(const z1::Json& j, const std::string& path, std::string& err);
    bool save_gcode(const std::string& path, std::string& err) const;

    z1::Job build_job(int up_to_op = -1) const;  // two-sided jobs: the side on show, as a relief job
    z1::Job build_list(const std::vector<OpUI>& ops, int up_to_op) const;

private:
    std::atomic<bool> m_running{false};
    std::atomic<bool> m_cancelled{false};  // Cancel was pressed for the running calculation
    std::mutex m_mx;
    std::vector<std::string> m_log;
    std::shared_ptr<Result> m_pending;
    std::thread m_worker;
    std::shared_ptr<z1::Mesh> m_raw;  // the STL as loaded (before the transform)
    std::string m_raw_path;
public:
    const z1::Mesh* raw_mesh();
private:
    z1::PipelineCache m_cache;  // used by the worker thread only
    z1::PipelineCache m_side_cache[2];
    std::string m_saved_text;
    // recommendations: results by key, one background worker, the relief's heightfield
    struct RecReq;
    std::shared_ptr<RecReq> rec_request(const OpUI& op) const;
    std::shared_ptr<RecView> rec_compute(RecReq& q);
    std::mutex m_rec_mx;
    std::map<std::string, std::shared_ptr<RecView>> m_rec;
    std::thread m_rec_thread;
    std::atomic<bool> m_rec_running{false};
    std::string m_hf_key;              // scene_key() the heightfield was built for
    std::shared_ptr<z1::Heightfield> m_hf;
    std::map<std::string, z1::Residual> m_res_cache;
    std::map<int, double> m_valley;  // per quality
    std::map<std::string, z1::LocalReach> m_reach_cache;                       // worker thread
    std::map<std::string, std::shared_ptr<const std::vector<float>>> m_chain;  // predicted stock before an op, by chain_key + hf
    std::map<std::string, z1::LocalReach> m_reach_ui;                          // main thread: estimates per (chain, bit)
    int m_reach_budget = 2;
    std::map<std::string, std::shared_ptr<const z1::DetailSuggestion>> m_detail;
    std::shared_ptr<const std::vector<float>> chain_before_ui(int op_index, const std::shared_ptr<z1::Heightfield>& hf);
};

}  // namespace z1app
