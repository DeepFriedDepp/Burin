// Burin: desktop CAM for the Makera Z1. Dear ImGui + GLFW + OpenGL 3.3 on top of
// the z1cam library (toolpaths, Z1 post-processor, z1guard safety check).
//
// Workflow: start screen (job type) -> 1 Stock & Model -> 2 Toolpaths -> 3 Simulate & Check -> 4 Export.
#include <windows.h>
#include <commdlg.h>
#include <shellapi.h>

#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cctype>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "app_state.hpp"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "imgui.h"
#include "imgui_stdlib.h"
#include "viewer.hpp"
#include "history.hpp"
#include "notify.hpp"
#include "toollib_ui.hpp"
#include "ui_common.hpp"
#include "phone_send.hpp"
#include "app_root.hpp"
#include "z1cam/thread.hpp"
#include "z1cam/qr.hpp"

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <ctime>
#include <sstream>
#include <mutex>
#include <thread>
#include "z1cam/stockplayer.hpp"
#include "z1cam/measure.hpp"
#include "z1cam/speed.hpp"
#include "z1cam/export.hpp"
#include "z1cam/rescue.hpp"
#include "app_icon.hpp"
#include "look.hpp"
#include "z1cam/mark.hpp"
#include "z1cam/sheet_html.hpp"
#include <future>
#include <functional>


namespace fs = std::filesystem;
using namespace z1app;

// ---- small helpers ---------------------------------------------------------------------------

static void write_bmp(const std::string& path, int w, int h, const std::vector<unsigned char>& bgr) {
    int row = (w * 3 + 3) & ~3;
    int size = 54 + row * h;
    std::vector<unsigned char> b(size, 0);
    auto put32 = [&](int off, int v) { for (int i = 0; i < 4; ++i) b[off + i] = (unsigned char)(v >> (8 * i)); };
    b[0] = 'B'; b[1] = 'M';
    put32(2, size); put32(10, 54); put32(14, 40); put32(18, w); put32(22, h);
    b[26] = 1; b[28] = 24; put32(34, row * h);
    for (int y = 0; y < h; ++y) std::copy_n(&bgr[(size_t)y * w * 3], w * 3, &b[54 + (size_t)y * row]);
    std::ofstream(path, std::ios::binary).write((const char*)b.data(), b.size());
}

// ---- UI --------------------------------------------------------------------------------------

enum Step { StepSetup = 0, StepToolpaths, StepSimulate, StepExport, StepCount };
static const char* kStepNames[StepCount] = {"1  Stock & Model", "2  Toolpaths", "3  Simulate & Check", "4  Export"};

struct Ui {
    AppState& s;
    Viewer& v;
    GLFWwindow* win;
    float scale = 1;
    std::string message;
    NoteLevel message_level = NoteLevel::Info;  // what the message's card looks like (new look; Classic shows every message alike)
    bool show_start = true;
    int step = StepSetup;
    int editing = -1;  // toolpath whose editor is open

    // ---- scene / result plumbing
    std::string title;
    double calc_t0 = 0;
    bool was_running = false;
    double drag_x0 = 0, drag_y0 = 0;
    int drag_clamp = -1, sel_clamp = -1;

    // ---- history, notifications, selection, autosave
    History hist;
    ProjectState committed;
    std::string committed_key, pending_label, last_message;
    Notifier notes;
    float notes_bottom_margin = 0;  // space kept free under the cards (the player bar in step 3)
    bool sel_design = false;        // the model's selection is v.model_selected
    ToolLibraryUi lib{s};           // tool library / bit picker
    bool carved_pref = true;        // show the carved result in steps 3 and 4
    bool paths_pref = true;
    float panel_scroll_x = 0;
    float panel_scroll_max = 0;         // show the toolpath lines (step 2; steps 3-4 while the carved result is off)
    double autosave_last = 0, autosave_interval = 120;
    std::string autosaved_key;
    bool gizmo_dragging = false;
    int del_what = 0;  // delete confirmation: 1 model, 2 design
    bool del_open = false;
    bool recovery_open = false;
    std::string recovery_text, recovery_job_path, recovery_time;
    int rename_what = 0;
    std::string rename_buf;

    // job-type card: a new project without a model (no file dialog; the model is chosen in step 1)
    void new_project(JobType t) {
        s.new_project(t, std::string());
        after_load();
        // on by default for new jobs (switch: the card; the older real-input suites run with BURIN_AUTO_DETAIL=0)
        detail_auto = t == JobType::Relief3D && pref_bool("auto_detail", !(std::getenv("BURIN_AUTO_DETAIL") && std::atoi(std::getenv("BURIN_AUTO_DETAIL")) == 0));
        detail_added_line.clear();
        show_start = false;
        message = "New " + std::string(job_type_info(t).title) + " project. Choose a model STL when you are ready.";
    }
    void refresh_bed() { v.set_bed(s.machine, (float)s.stock_x, (float)s.stock_y, s.bracket_on && s.machine.bracket.defined); }
    // snap the stock (buttons, right-click menus); the XY probe follows the bracket origin
    void snap_to(z1::StockSnap where) {
        static const char* kLabel[] = {"Move stock on the bed", "Stock against the L-bracket", "Stock against the bracket's X arm",
                                       "Stock against the bracket's Y arm", "Stock at the centre of the bed"};
        if (!s.snap_stock(where)) { message = "Put the L-bracket on the bed first (Bed section)."; return; }
        pending_label = kLabel[(int)where];
        refresh_bed();
        refresh_overlay();
    }
    // after a drag or a typed position: the origin follows the bracket (XY probe off against it, on away from it)
    void after_stock_moved(bool was_against) {
        const bool now = s.against_bracket();
        if (now != was_against) s.routines.xy_probe = !now;
    }
    void refresh_design() {
        if (!s.is_2d()) { v.set_design(nullptr, {}); return; }
        s.update_design();
        if (!s.design_error.empty()) message = "Design: " + s.design_error;
        refresh_highlight();
    }
    void refresh_highlight() {
        static const std::vector<int> none;
        const bool show = step == StepToolpaths && editing >= 0 && editing < (int)s.ops.size();
        v.set_design(s.design.get(), show ? s.ops[editing].shapes : none);
    }
    // click in the 3D view while a 2D toolpath's editor is open: toggle the shape under the cursor
    bool pick_shape(float mx, float my, float vx, float vy, float vw, float vh) {
        if (!s.is_2d() || !s.design || step != StepToolpaths || editing < 0 || editing >= (int)s.ops.size()) return false;
        OpUI& op = s.ops[editing];
        if (!z1::is_2d(op.type)) return false;
        const OrbitCamera& c = v.cam;
        Vec3 eye = c.eye(), f = normalize(c.target - eye), r = normalize(cross(f, {0, 0, 1})), u = cross(r, f);
        float nx = (mx - vx) / vw * 2 - 1, ny = 1 - (my - vy) / vh * 2, t = std::tan(c.fov / 2);
        Vec3 dir = normalize(f + r * (nx * t * vw / vh) + u * (ny * t));
        if (std::fabs(dir.z) < 1e-6) return false;
        float k = -eye.z / dir.z;  // plane z = 0 (stock top)
        if (k <= 0) return false;
        const double px = eye.x + dir.x * k, py = eye.y + dir.y * k;
        const double tol = 6.0 * 2 * k * t / vh;  // 6 px in mm
        int best = -1;
        double bd = tol;
        auto seg = [&](const z1::Path2& p) {
            double d = 1e300;
            for (size_t i = 1; i < p.size(); ++i) {
                double ax = p[i - 1].x(), ay = p[i - 1].y(), dx = p[i].x() - ax, dy = p[i].y() - ay;
                double tt = std::clamp(((px - ax) * dx + (py - ay) * dy) / std::max(1e-12, dx * dx + dy * dy), 0.0, 1.0);
                d = std::min(d, std::hypot(ax + tt * dx - px, ay + tt * dy - py));
            }
            return d;
        };
        for (auto& sh : s.design->shapes) {
            double d = 1e300;
            for (auto& rr : sh.rings) d = std::min(d, seg(rr));
            for (auto& l : sh.lines) d = std::min(d, seg(l));
            if (d < bd) { bd = d; best = sh.id; }
        }
        if (best < 0) {  // inside a shape: the smallest one containing the point
            double ba = 1e300;
            for (auto& sh : s.design->shapes)
                if (!sh.region.empty() && z1::bg::within(z1::P2(px, py), sh.region)) {
                    double a = z1::area(sh.region);
                    if (a < ba) { ba = a; best = sh.id; }
                }
        }
        if (best < 0) return false;
        auto it = std::find(op.shapes.begin(), op.shapes.end(), best);
        const z1::Shape2* sh = z1::find_shape(*s.design, best);
        if (it == op.shapes.end()) { op.shapes.push_back(best); std::sort(op.shapes.begin(), op.shapes.end()); message = "Added " + sh->name; }
        else { op.shapes.erase(it); message = "Removed " + sh->name; }
        refresh_highlight();
        return true;
    }

    void refresh_scene() {
        refresh_design();
        s.update_scene();
        xf_built = s.xf;
        v.model_xf = Mat4();
        v.set_rotary(s.is_rotary(), !s.rotary.square);
        v.set_stock((float)s.L, (float)s.W, (float)s.H);
        refresh_bed();
        v.set_model(s.scene ? &s.scene->model : nullptr);
        if (!s.scene_error.empty()) message = "Model: " + s.scene_error;
        refresh_overlay();
    }
    // origin marker, clamps and the routine overlay (the result's routines when it is current, else a preview)
    z1::RoutinePlan plan_shown;
    void refresh_overlay() {
        v.set_origin(s.origin);
        v.set_clamps(s.clamps);
        const bool current = s.result && s.result->setup_signature == s.setup_signature() && !s.result->pipe.gcode.empty();
        plan_shown = s.is_rotary() ? z1::RoutinePlan{} : current ? s.result->pipe.routines : s.routine_preview();
        if (!s.routines.embed) {  // no probing in the file: Makera's app probes, so no probe points in the view
            plan_shown.have_xy = plan_shown.have_z = plan_shown.have_grid = false;
            plan_shown.xy_touch.clear();
            plan_shown.grid.clear();
            plan_shown.z_moved = false;
        }
        v.set_routines(&plan_shown);
    }

    // ---- units: implausible sizes ask mm / cm / inch, with a live preview
    bool units_open = false;
    double units_pick = 1, units_before = 1;
    double raw_size[3] = {0, 0, 0};
    void check_units(bool ask_always) {
        const z1::Mesh* raw = s.raw_mesh();
        if (!raw) return;
        raw_size[0] = raw->bmax.x - raw->bmin.x;
        raw_size[1] = raw->bmax.y - raw->bmin.y;
        raw_size[2] = raw->bmax.z - raw->bmin.z;
        const double known = s.remembered_unit(s.model_path);
        if (!ask_always && known > 0) {
            if (s.xf.unit != known) { s.xf.unit = known; refresh_scene(); reconcile_result(); }
            return;
        }
        if (ask_always || s.unit_suspicious(*raw)) {
            units_before = s.xf.unit;
            units_pick = s.xf.unit;
            units_open = true;
        }
    }
    void units_modal() {
        if (units_open) { ImGui::OpenPopup("Model units"); units_open = false; }
        ImGui::SetNextWindowSize({520 * scale, 0});
        if (ImGui::BeginPopupModal("Model units", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            kerf_window();
            ImGui::TextWrapped("%s is %.2f x %.2f x %.2f in the file's own units.", fs::path(s.model_path).filename().string().c_str(), raw_size[0],
                               raw_size[1], raw_size[2]);
            ImGui::TextWrapped("A side under %.0f mm or over %.0f mm often means the file was saved in other units. Pick the units the file "
                               "was made in; the view shows the result live.", s.unit_min, s.unit_max);
            ImGui::Dummy({0, 4 * scale});
            struct U { const char* name; double f; } units[] = {{"millimetres", 1}, {"centimetres", 10}, {"inches", 25.4}};
            for (auto& u : units) {
                char b[160];
                std::snprintf(b, sizeof b, "%-12s  ->  %.1f x %.1f x %.1f mm", u.name, raw_size[0] * u.f, raw_size[1] * u.f, raw_size[2] * u.f);
                if (ImGui::RadioButton(b, units_pick == u.f)) {
                    units_pick = u.f;
                    s.xf.unit = u.f;
                    refresh_scene();
                    v.frame_all();
                }
            }
            ImGui::Dummy({0, 6 * scale});
            const bool units_ok = accent_button("Use these units", {200 * scale, 0});
            dev_rect("units_ok");
            if (units_ok) {
                s.xf.unit = units_pick;
                s.remember_unit(s.model_path, units_pick);
                if (units_pick != units_before) {
                    s.fit_stock_to_model();
                    s.auto_place_stock();
                }
                refresh_scene();
                reconcile_result();
                v.frame_all();
                message = "Units remembered for this file.";
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button("Cancel", {120 * scale, 0})) {
                s.xf.unit = units_before;
                refresh_scene();
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }
    }

    // ---- placement helpers
    std::vector<z1::FlatFace> faces_cache;
    std::vector<z1::FlatFace> current_faces(int n) {
        const z1::Mesh* raw = s.raw_mesh();
        if (!raw) return {};
        z1::Mesh m = *raw;
        z1::ModelTransform t;
        t.unit = s.xf.unit;
        std::copy(s.xf.orient, s.xf.orient + 9, t.orient);
        z1::apply_model_transform(m, t);
        return z1::flat_faces(m, n);
    }
    void lay_flat(const z1::FlatFace& f) {
        z1::ModelTransform t = s.xf;
        double D[9];
        z1::mat3_to_down(f.n, D);
        z1::mat3_mul(D, t.orient, t.orient);
        xf_edit(t, 0);
    }
    void turn(int axis, double deg) {
        z1::ModelTransform t = s.xf;
        if (axis == 2) t.rotate = std::remainder(t.rotate + deg, 360.0);
        else {
            double R[9];
            z1::mat3_axis(axis, deg, R);
            z1::mat3_mul(R, t.orient, t.orient);
        }
        xf_edit(t, 0);
    }
    double free_turn[2] = {15, 15};
    void placement_section(bool& changed) {
        ImGui::BeginDisabled(!s.scene || s.is_two());
        if (ImGui::Button("Drop to stock floor")) { s.placement = 3; changed = true; }
        why_off(!s.scene, "Drop to stock floor", "Drop to stock floor is off: add a model first (Objects).");
        ImGui::SameLine();
        if (ImGui::Button("Top flush with stock top")) { s.placement = 0; changed = true; }
        why_off(!s.scene, "Top flush with stock top", "Top flush with stock top is off: add a model first (Objects).");
        ImGui::EndDisabled();
        ImGui::BeginDisabled(!s.scene);
        const bool lf = ImGui::Button("Lay flat (largest face down)");
        why_off(!s.scene, "Lay flat (largest face down)", "Lay flat is off: add a model first (Objects).");
        if (lf) {
            auto f = current_faces(1);
            if (!f.empty()) {
                lay_flat(f[0]);
                message = "Laid flat on its largest flat face.";
            } else message = "No flat face found.";
        }
        ImGui::SameLine();
        if (ImGui::Button("Place on face...")) { faces_cache = current_faces(8); ImGui::OpenPopup("faces"); }
        why_off(!s.scene, "Place on face...", "Place on face is off: add a model first (Objects).");
        if (ImGui::BeginPopup("faces")) {
            ImGui::TextDisabled("Flat faces the model can rest on (largest first)");
            for (size_t i = 0; i < faces_cache.size(); ++i) {
                const auto& f = faces_cache[i];
                char b[160];
                std::snprintf(b, sizeof b, "%zu.  %.0f mm2, normal (%.2f, %.2f, %.2f)%s", i + 1, f.area, f.n.x, f.n.y, f.n.z,
                              f.n.z < -0.999 ? "  (already down)" : "");
                if (ImGui::Selectable(b)) lay_flat(f);
            }
            if (faces_cache.empty()) ImGui::TextUnformatted("none found");
            ImGui::EndPopup();
        }
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Turn 90:");
        const char* ax[3] = {"X", "Y", "Z"};
        for (int a = 0; a < 3; ++a) {
            for (int sg : {-1, 1}) {
                ImGui::SameLine();
                char b[16];
                std::snprintf(b, sizeof b, "%s%s##t%d%d", ax[a], sg > 0 ? "+" : "-", a, sg);
                if (ImGui::Button(b)) turn(a, 90.0 * sg);
            }
        }
        for (int a = 0; a < 2; ++a) {
            ImGui::AlignTextToFramePadding();
            ImGui::Text("Turn about %s by", ax[a]);
            ImGui::SameLine(g_label_w);
            ImGui::SetNextItemWidth(80 * scale);
            number_field((std::string("deg##ft") + ax[a]).c_str(), &free_turn[a], "%.1f");
            ImGui::SameLine();
            if (ImGui::Button((std::string("Apply##fa") + ax[a]).c_str())) turn(a, free_turn[a]);
        }
        hint("Z turns: the Model panel (R) or the Z buttons. After any turn or scale the model is grounded again.");
        if (ImGui::Button("Centre in stock")) { z1::ModelTransform c = s.xf; c.ox = c.oy = 0; xf_edit(c, 0); }
        why_off(!s.scene, "Centre in stock", "Centre in stock is off: add a model first (Objects).");
        ImGui::SameLine();
        if (ImGui::Button("Fit stock to model##2")) { s.fit_stock_to_model(); s.auto_place_stock(true); changed = true; }
        why_off(!s.scene, "Fit stock to model##2", "Fit stock to model is off: add a model first (Objects).");
        ImGui::SameLine();
        if (ImGui::Button("Units...")) check_units(true);
        why_off(!s.scene, "Units...", "Units is off: add a model first (Objects).");
        ImGui::EndDisabled();
        row_label("Leave the border uncut");
        if (ImGui::Combo("##outside", &s.outside, "Yes: keep the stock top\0No: cut it to the floor\0")) changed = true;
        anchor("outside_rule");
        tip("Around the model (the 'outside the model' rule): keep the stock top, never cut (default), or cut everything down to the "
            "stock floor.");
        if (s.scene) {  // readout: model box in stock coordinates and the gap to every stock side
            const auto& m = s.scene->model;
            ImGui::TextDisabled("Model in the stock (X0 Y0 = front-left, Z0 = top):");
            ImGui::TextDisabled("  X %.2f..%.2f   Y %.2f..%.2f   Z %.2f..%.2f", m.bmin.x, m.bmax.x, m.bmin.y, m.bmax.y, m.bmin.z, m.bmax.z);
            auto gap = [&](const char* n, double g) {
                ImGui::SameLine();
                ImGui::TextColored(g < -0.005 ? kBad : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled), "%s %.2f", n, g);
            };
            ImGui::TextDisabled("  Gaps:");
            gap("left", m.bmin.x);
            gap("right", s.L - m.bmax.x);
            gap("front", m.bmin.y);
            gap("back", s.W - m.bmax.y);
            ImGui::TextDisabled("       ");
            gap("top", -m.bmax.z);
            gap("floor", m.bmin.z + s.H);
            if (s.xf.unit != 1) hint("Units: the file is in %s (x%g).", s.xf.unit == 10 ? "centimetres" : s.xf.unit == 25.4 ? "inches" : "custom units",
                                     s.xf.unit);
        }
    }

    void origin_section() {
        heading("Work origin (X0 Y0 Z0)");
        int c = (int)s.origin.corner, z = s.origin.z_bed ? 1 : 0;
        row_label("X0 Y0 at");
        bool ch = ImGui::Combo("##ocorner", &c, "Front-left corner\0Front-right corner\0Back-left corner\0Back-right corner\0Stock centre\0");
        dev_rect("origin_corner");
        row_label("Z0 at");
        ch |= ImGui::Combo("##oz", &z, "Top of the stock\0Bed (spoilboard) under the stock\0");
        if (ch) {
            s.origin.corner = (z1::OriginCorner)c;
            s.origin.z_bed = z == 1;
            refresh_overlay();
        }
        ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
        ImGui::TextWrapped("%s", z1::origin_sentence(s.origin).c_str());
        ImGui::PopStyleColor();
        if (s.origin != z1::WorkOrigin{}) hint("Only the front-left / top origin is seen in Makera's exports; others are written with Makera's "
                                               "origin names (record id UNVERIFIED).");
    }

    void unverified_tag() {
        ImGui::SameLine();
        ImGui::TextColored(kWarn, "UNVERIFIED");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Makera sends this routine live before the job; writing it into the file is not proven on the Z1.\n"
                              "Run it alone first, lowest feed, hand on the stop button.");
    }
    void routines_section() {
        {
            auto& r = s.routines;
            bool ch = false;
            ch |= ImGui::Checkbox("Write the routines into the file", &r.embed);
            unverified_tag();
            if (!r.embed) hint("Off: these only matter with 'Write the routines into the file' (Machine setup > change...).");
            ImGui::BeginDisabled(!r.embed);
            row_label("Probe stylus dia. mm");
            number_field("##ptip", &r.probe_tip, "%.2f");
            ch |= ImGui::IsItemDeactivatedAfterEdit();
            tip("Diameter of the wired probe's stylus ball (firmware default 2 mm; measure yours). Used for face offsets and edge margins.");
            ch |= ImGui::Checkbox(s.origin.corner == z1::OriginCorner::Centre ? "XY probe: stock centre (4 faces)" : "XY probe at the origin corner",
                                  &r.xy_probe);
            unverified_tag();
            if (r.xy_probe) {
                ImGui::Indent();
                auto f = [&](const char* label, double& val) {
                    row_label(label);
                    number_field((std::string("##") + label).c_str(), &val, "%.1f");
                    ch |= ImGui::IsItemDeactivatedAfterEdit();
                };
                if (s.origin.corner != z1::OriginCorner::Centre) {
                    f("Start inset mm", r.xy_inset);
                    tip("The probe starts this far inside the corner, over the stock top.");
                }
                f(s.origin.corner == z1::OriginCorner::Centre ? "Margin past faces mm" : "Probe distance mm", r.xy_dist);
                tip("How far the probe moves out past each face before probing back towards it.");
                f("Face depth mm", r.xy_depth);
                tip("How far below the stock top the side faces are touched.");
                if (s.origin.corner == z1::OriginCorner::Centre)
                    hint("All four side faces must be square and free %.0f mm outside the stock.", r.xy_dist + 5);
                else
                    hint("Square edges needed: the %s and %s faces at that corner, %.0f mm deep and %.0f mm along; nothing within %.0f mm outside "
                         "them. Set a rough origin within %.0f mm of the corner first.",
                         z1::corner_sy(s.origin.corner) > 0 ? "FRONT" : "BACK", z1::corner_sx(s.origin.corner) > 0 ? "LEFT" : "RIGHT",
                         r.xy_depth + 1, r.xy_inset + 5, r.xy_dist - r.xy_inset + 5, std::max(1.0, r.xy_inset - r.probe_tip / 2 - 1));
                ImGui::Unindent();
            }
            ch |= ImGui::Checkbox(s.origin.z_bed ? "Z probe on the bed (Z0 = bed)" : "Z probe on the stock top", &r.z_probe);
            unverified_tag();
            if (r.z_probe) {
                ImGui::Indent();
                row_label("Point");
                static const char* kZp[] = {"centre of the stock top", "automatic", "this point"};
                if (ImGui::Combo("##zpm", &r.z_point_mode, kZp, 3)) ch = true;
                tip("Where the Z probe touches. Centre: the middle of the stock top, moved to the nearest safe point if a clamp covers "
                    "it. Automatic: the first leveling point, else 10 mm in from the origin corner. This point: the X / Y below (stock "
                    "frame), also set by dragging the red dot on the bed map.");
                if (r.z_point_mode == 2) {
                    row_label("Point X (stock) mm");
                    number_field("##zx", &r.z_x, "%.1f");
                    ch |= ImGui::IsItemDeactivatedAfterEdit();
                    row_label("Point Y (stock) mm");
                    number_field("##zy", &r.z_y, "%.1f");
                    ch |= ImGui::IsItemDeactivatedAfterEdit();
                }
                ImGui::Unindent();
            }
            ch |= ImGui::Checkbox("Surface leveling (firmware correction)", &r.level);
            unverified_tag();
            if (r.level) {
                ImGui::Indent();
                row_label("Points X x Y");
                ImGui::SetNextItemWidth(60 * scale);
                number_field_int("##lnx", &r.level_nx, num_unit(nullptr, 2, 15));
                ch |= ImGui::IsItemDeactivatedAfterEdit();
                tip("Grid points along X, both edges included (2 to 15, the firmware's limit).");
                ImGui::SameLine();
                ImGui::SetNextItemWidth(60 * scale);
                number_field_int("##lny", &r.level_ny, num_unit(nullptr, 2, 15));
                ch |= ImGui::IsItemDeactivatedAfterEdit();
                tip("Grid points along Y, both edges included (2 to 15).");
                r.level_nx = std::clamp(r.level_nx, 2, 15);
                r.level_ny = std::clamp(r.level_ny, 2, 15);
                row_label("Edge margin mm");
                number_field("##lm", &r.level_margin, "%.1f");
                ch |= ImGui::IsItemDeactivatedAfterEdit();
                tip("The grid is kept this far inside the stock and the working area.");
                row_label("Travel height mm");
                number_field("##lh", &r.level_height, "%.1f");
                ch |= ImGui::IsItemDeactivatedAfterEdit();
                tip("Height above the surface between grid points.");
                if (plan_shown.have_grid)
                    hint("Spacing %.1f x %.1f mm over %.0f x %.0f mm.", plan_shown.grid_w / std::max(1, r.level_nx - 1),
                         plan_shown.grid_d / std::max(1, r.level_ny - 1), plan_shown.grid_w, plan_shown.grid_d);
                ImGui::Unindent();
            }
            ch |= ImGui::Checkbox("Tool-length measurement at the sensor (first bit, right after the Z probe)", &r.sensor_step);
            tip("Changes to the first bit right after the probing; the firmware measures it on the tool-length sensor, so the Z0 found with "
                "the probe is right for the bit. VERIFIED dialect (T<n> M6). Every later tool change is measured the same way.");
            ch |= ImGui::Checkbox("Boundary trace before cutting", &r.trace);
            tip("Traces the working area (every toolpath + the tool radius) before cutting, so you can check it stays where you expect.");
            if (r.trace) {
                ImGui::SameLine();
                ImGui::SetNextItemWidth(-1);
                ch |= ImGui::Combo("##tmode", &r.trace_mode, "with the first bit at safe Z\0with the probe's laser (UNVERIFIED)\0");
                tip("With the bit: plain G0 moves at safe Z, spindle off (VERIFIED dialect). With the laser: the firmware's own trace (needs the probe in).");
            }
            ch |= ImGui::Checkbox("Origin from the L-bracket into the file (G10 L2 P0)", &r.bracket_origin);
            unverified_tag();
            tip("With the stock against the L-bracket, the file sets X0 Y0 from anchor 1 + the origin's offset, as Makera's app does live. "
                "Off: set it in the app before starting.");
            ImGui::EndDisabled();
            if (ch) refresh_overlay();
            for (auto& w : plan_shown.warnings) {
                ImGui::PushStyleColor(ImGuiCol_Text, kBad);
                ImGui::TextWrapped("%s", w.c_str());
                ImGui::PopStyleColor();
            }
            if (!plan_shown.warnings.empty() && !s.machine_file.empty() && ImGui::Button("Move the stock so the probe can reach")) {
                s.auto_place_stock(true);
                refresh_bed();
                refresh_overlay();
            }
            hint("In the phone app, leave Auto Z, leveling and framing OFF for files with routines.");
        }
    }

    void design_layer_section(bool& changed) {
        if (ImGui::CollapsingHeader("Design for 2D toolpaths (engrave, cut-out, drill)")) {
            ImGui::TextWrapped("%s", s.design_path.empty() ? "(none)" : fs::path(s.design_path).filename().string().c_str());
            if (ImGui::Button("Choose design (SVG or DXF)...##rd")) {
                std::string p = file_dialog(false, L"Designs (*.svg, *.dxf)\0*.svg;*.dxf\0All files\0*.*\0", s.design_path, L"svg");
                if (!p.empty()) { s.design_path = p; changed = true; }
            }
            ImGui::SameLine();
            ImGui::BeginDisabled(s.design_path.empty());
            if (ImGui::Button("Remove##rd")) { s.design_path.clear(); s.design.reset(); changed = true; }
            why_off(s.design_path.empty(), "Remove design", "Remove is off: there is no design.");
            ImGui::EndDisabled();
            row_label("Design on the stock");
            if (ImGui::Combo("##dplace2", &s.design_placement, "Centred on the stock\0SVG origin at the front-left corner\0")) changed = true;
            hint("2D toolpaths cut from the stock top down; the guard checks them against the design instead of the model.");
        }
    }
    double calc_seconds() const { return glfwGetTime() - calc_t0; }

    // ---- model transform (relief jobs): select, move / rotate / scale / mirror, undo ------------
    z1::ModelTransform xf_built, xf_drag_start;
    double rebuild_at = -1;
    bool xf_drag = false;
    double mdrag_x0 = 0, mdrag_y0 = 0;
    bool model_ok() const { return !show_start && !s.is_2d() && v.has_model(); }
    Vec3 built_centre() const {
        Vec3 a = v.model_min(), b = v.model_max();
        return {(a.x + b.x) / 2, (a.y + b.y) / 2, 0};
    }
    void xf_push(const z1::ModelTransform&) {}  // the global history records transform edits (hist_tick)
    void xf_rebuild() { rebuild_at = -1; refresh_scene(); }
    void xf_preview() {
        const auto& a = xf_built;
        const auto& b = s.xf;
        if (a.mirror != b.mirror || a.unit != b.unit || !std::equal(a.orient, a.orient + 9, b.orient)) { xf_rebuild(); return; }
        // the built mesh is already rotated by a.rotate: undo that, scale in the model's own frame, rotate by b.rotate
        const Vec3 c0 = built_centre();
        const Vec3 c1{c0.x + (float)(b.ox - a.ox), c0.y + (float)(b.oy - a.oy), 0};
        const float ra = (float)(a.rotate * M_PI / 180), rb = (float)(b.rotate * M_PI / 180);
        const float kx = (float)(b.scale / a.scale), ky = (float)(b.scale * b.stretch_y / (a.scale * a.stretch_y)), kz = (float)(b.scale_z / a.scale_z);
        v.model_xf = Mat4::translate(c1) * Mat4::rotate_z(rb) * Mat4::scale({kx, ky, kz}) * Mat4::rotate_z(-ra) * Mat4::translate({-c0.x, -c0.y, -c0.z});
    }
    // change the transform: preview now, rebuild after `delay` s (0 = now)
    void xf_set(const z1::ModelTransform& t, double delay) {
        s.xf = t;
        xf_preview();
        if (delay <= 0) xf_rebuild();
        else rebuild_at = glfwGetTime() + delay;
    }
    void xf_edit(const z1::ModelTransform& t, double delay = 0.35) {
        xf_push(s.xf);
        xf_set(t, delay);
    }
    void xf_undo() { do_undo(); }
    void xf_redo() { do_redo(); }
    // the point under the cursor on the plane z = h (work coordinates)
    bool ray_plane(double mx, double my, float vx, float vy, float vw, float vh, float h, double& px, double& py) const {
        const OrbitCamera& c = v.cam;
        Vec3 eye = c.eye(), f = normalize(c.target - eye), r = normalize(cross(f, {0, 0, 1})), u = cross(r, f);
        float nx = ((float)mx - vx) / vw * 2 - 1, ny = 1 - ((float)my - vy) / vh * 2, t = std::tan(c.fov / 2);
        Vec3 dir = normalize(f + r * (nx * t * vw / vh) + u * (ny * t));
        if (std::fabs(dir.z) < 1e-6) return false;
        float k = (h - eye.z) / dir.z;
        if (k <= 0) return false;
        px = eye.x + dir.x * k;
        py = eye.y + dir.y * k;
        return true;
    }
    // ---- send to phone (QR) ------------------------------------------------------------------
    FileServer phone;
    std::string phone_err, phone_url, phone_file;
    int phone_url_idx = 0;
    z1::QrCode phone_qr;
    void phone_start() {
        phone_err.clear();
        std::string name;
        for (char c : s.job_name) name += (std::isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_';
        if (name.empty()) name = "job";
        phone_file = name + ".nc";
        if (!phone.start(phone_file, z1::gcode_file_text(s.result->pipe.gcode, s.result->job.gcode), phone_err)) return;
        phone.started_at = glfwGetTime();
        phone_url_idx = 0;
        phone_set_url();
        message = "Serving " + phone_file + " for the phone at " + phone_url;
    }
    void phone_set_url() {
        auto u = phone.urls();
        if (u.empty()) return;
        phone_url = u[std::clamp(phone_url_idx, 0, (int)u.size() - 1)];
        try { phone_qr = z1::qr_encode(phone_url); } catch (const std::exception& e) { phone_err = e.what(); phone_qr = {}; }
    }
    void draw_qr(const z1::QrCode& q, float side_px) {
        if (q.size == 0) return;
        const int quiet = 4;
        const float px = std::floor(side_px / (q.size + 2 * quiet));
        const float side = px * (q.size + 2 * quiet);
        ImVec2 p = ImGui::GetCursorScreenPos();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p, {p.x + side, p.y + side}, IM_COL32(255, 255, 255, 255));
        for (int y = 0; y < q.size; ++y)
            for (int x = 0; x < q.size; ++x)
                if (q.dark[y][x]) {
                    ImVec2 a{p.x + (x + quiet) * px, p.y + (y + quiet) * px};
                    dl->AddRectFilled(a, {a.x + px, a.y + px}, IM_COL32(0, 0, 0, 255));
                }
        ImGui::Dummy({side, side});
    }
    void phone_panel(bool allowed) {
        heading("Send to your phone");
        if (!phone.running()) {
            ImGui::BeginDisabled(!allowed);
            if (ImGui::Button("Send to phone (QR code)", {-1, 34 * scale})) phone_start();
            why_off(!allowed, "Send to phone", "Send to phone is off: export is blocked (see the reasons above the Export button).");
            tip("Serve the checked G-code on this PC's network and show a QR code, so your phone can download the file.");
            ImGui::EndDisabled();
            if (!phone_err.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, kBad); ImGui::TextWrapped("%s", phone_err.c_str()); ImGui::PopStyleColor(); }
            hint("Your phone downloads the file from this PC over your home Wi-Fi. Then switch the phone to the Z1's Wi-Fi and open the "
                 "file in Makera's app. Or save the file above and copy it over any way you like.");
        } else {
            draw_qr(phone_qr, std::min(ImGui::GetContentRegionAvail().x, 300.0f * scale));
            ImGui::TextWrapped("%s", phone_url.c_str());
            auto u = phone.urls();
            if (u.size() > 1) {
                ImGui::SetNextItemWidth(-1);
                if (ImGui::BeginCombo("##ip", "Phone can't reach it? Try another address of this PC")) {
                    for (int i = 0; i < (int)u.size(); ++i)
                        if (ImGui::Selectable(u[i].c_str(), i == phone_url_idx)) { phone_url_idx = i; phone_set_url(); }
                    ImGui::EndCombo();
                }
            }
            const int left = (int)std::max(0.0, 900 - (glfwGetTime() - phone.started_at));
            if (phone.downloads() > 0) ImGui::TextColored(kOk, "Downloaded %d time(s). Now switch the phone to the Z1's Wi-Fi.", phone.downloads());
            else ImGui::TextColored(kWarn, "Waiting for the phone...  (stops in %d:%02d)", left / 60, left % 60);
            hint("Scan with the phone's camera while it is on the same home Wi-Fi as this PC. If Windows asks whether Burin may use "
                 "private networks, allow it.");
            if (ImGui::Button("Stop sending", {-1, 0})) { phone.stop(); message = "Stopped sending to the phone."; }
            tip("Stop serving the file to the phone.");
        }
    }

    // ---- 3D view overlays: origin sentence, triad labels, legend (always on screen) -------------
    void view_labels(float vx, float vy, float vw, float vh) {
        if (vw <= 0) return;
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        v.scr_x = vx; v.scr_y = vy; v.scr_w = vw; v.scr_h = vh;
        // origin sentence
        {
            const std::string t = s.is_rotary() ? std::string("Origin in Makera's app: 4-axis. X0 = face of the chuck; Y0 Z0 = the rotation axis, never the top of the bar.")
                                  : s.routines.embed ? z1::origin_sentence(s.origin)
                                                    : std::string("Origin in Makera's app: ") + z1::corner_words(s.origin.corner) +
                                                          " of the stock" +
                                                          (s.origin.z_bed ? "; Z0 = the bed." : "; Z0 = top of the stock.");
            // keep clear of the icon strip at the top right at any UI size: a shorter text when the line does not fit
            std::string tt = t;
            if (ImGui::CalcTextSize(tt.c_str()).x > vw - 160 * scale)
                tt = s.is_rotary() ? std::string("4-axis origin, Z0 = the rotation axis") : std::string("Origin: ") + z1::corner_words(s.origin.corner) + (s.origin.z_bed ? ", Z0 bed" : ", Z0 top");
            const ImVec2 ts = ImGui::CalcTextSize(tt.c_str());
            const ImVec2 p{vx + std::max(10 * scale, std::min((vw - ts.x) / 2, vw - ts.x - 80 * scale)), vy + 10 * scale};
            const ImVec2 pa{p.x - 10 * scale, p.y - 5 * scale}, pb{p.x + ts.x + 10 * scale, p.y + ts.y + 5 * scale};
            dl->AddRectFilled(pa, pb, pal().pill_bg, (look_new() ? kSawn : 5) * scale);
            if (look_new()) dl->AddRect(pa, pb, kerf().line, kSawn * scale);
            dl->AddText(p, pal().pill_text, tt.c_str());
            size_label(vx, vw, pb.y + 4 * scale);
        }
        if (look_new() && step == StepSetup && (s.is_2d() ? s.design_path.empty() : s.model_path.empty()) && vw > 420 * scale) {
            // the empty bench: the same words as the line at the top of the panel, where the eyes are
            const std::string t = next_step().text;
            ImFont* fb = g_big ? g_big : ImGui::GetFont();
            const float fs_ = 30 * scale;
            const ImVec2 ts = fb->CalcTextSizeA(fs_, vw - 60 * scale, 0, t.c_str());
            const ImVec2 p{vx + (vw - ts.x) / 2, vy + vh * 0.13f};
            dl->AddText(fb, fs_, p, pal().view_text, t.c_str());
            groove(dl, {p.x, p.y + ts.y + 8 * scale}, p.x + ts.x);
        }
        // triad labels at the origin
        if (v.show_origin) {
            const Vec3 o = v.origin_pos();
            const float tri = std::max(15.0f, std::min((float)s.L, (float)s.W) * 0.18f);
            const bool lt = pal().light;  // axis colours readable on either view background
            const struct { Vec3 d; const char* l; ImU32 c; } ax[3] = {{{tri + 3, 0, 0}, "X", lt ? IM_COL32(200, 30, 30, 255) : IM_COL32(250, 80, 80, 255)},
                                                                     {{0, tri + 3, 0}, "Y", lt ? IM_COL32(20, 130, 30, 255) : IM_COL32(90, 230, 90, 255)},
                                                                     {{0, 0, tri + 3}, "Z", lt ? IM_COL32(30, 70, 210, 255) : IM_COL32(100, 140, 255, 255)}};
            for (auto& a : ax) {
                float sx, sy;
                if (v.project(o + a.d, sx, sy) && sx > vx && sx < vx + vw && sy > vy && sy < vy + vh)
                    dl->AddText(g_bold, ImGui::GetFontSize() * 1.15f, {sx - 4 * scale, sy - 8 * scale}, a.c, a.l);
            }
            float sx, sy;
            if (v.project(o, sx, sy) && sx > vx && sx < vx + vw && sy > vy && sy < vy + vh)
{
                if (look_new()) {  // on a solid board the words need their own ground
                    const ImVec2 ts = ImGui::CalcTextSize("X0 Y0 Z0");
                    dl->AddRectFilled({sx + 2 * scale, sy + 2 * scale}, {sx + 10 * scale + ts.x, sy + 6 * scale + ts.y}, pal().pill_bg, kSawn * scale);
                }
                dl->AddText({sx + 6 * scale, sy + 4 * scale}, pal().pill_text, "X0 Y0 Z0");
            }
            if (v.show_routines) {
                auto lab = [&](const z1::V3& q, const char* t, ImU32 c) {
                    float qx, qy;
                    if (v.project({(float)q.x, (float)q.y, (float)q.z}, qx, qy) && qx > vx && qx < vx + vw && qy > vy && qy < vy + vh)
                        dl->AddText({qx + 6 * scale, qy - 16 * scale}, c, t);
                };
                if (plan_shown.have_xy) lab(plan_shown.xy_start, "XY probe", pal().light ? IM_COL32(10, 120, 50, 255) : IM_COL32(70, 240, 120, 255));
                if (plan_shown.have_z) lab(plan_shown.z_point, "Z probe", pal().light ? IM_COL32(0, 100, 150, 255) : IM_COL32(70, 215, 255, 255));
            }
        }
        tab_marks(vx, vy, vw, vh);
        measure_marks(vx, vy, vw, vh);
        legend(vx, vy, vw, vh);
    }
    // how big the part is, always on screen; and the distance between two clicked points
    bool measure_on = false;
    std::vector<z1::V3> measure_pts;    // stock frame, 0 - 2 points
    std::string measure_key, measure_msg;
    bool part_size(double& x, double& y, double& z) const {
        if (s.is_2d()) {
            if (!s.design || s.design->shapes.empty()) return false;
            x = s.design->x1 - s.design->x0; y = s.design->y1 - s.design->y0; z = s.H;
            return true;
        }
        if (!s.scene || s.model_path.empty() || s.scene->model.v.empty()) return false;
        const auto& m = s.scene->model;
        x = m.bmax.x - m.bmin.x; y = m.bmax.y - m.bmin.y; z = m.bmax.z - m.bmin.z;
        return true;
    }
    void size_label(float vx, float vw, float y) {
        double a, b, c;
        if (!part_size(a, b, c)) return;
        std::string t = "Part: " + z1::fmt2(a) + " mm wide (X), " + z1::fmt2(b) + " mm high (Y), " + z1::fmt2(c) + " mm thick (Z" + (s.is_2d() ? ", the stock)" : ")");
        if (ImGui::CalcTextSize(t.c_str()).x > vw - 160 * scale) t = z1::fmt2(a) + " x " + z1::fmt2(b) + " x " + z1::fmt2(c) + " mm";
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        const ImVec2 ts = ImGui::CalcTextSize(t.c_str());
        const ImVec2 p{vx + std::max(10 * scale, std::min((vw - ts.x) / 2, vw - ts.x - 80 * scale)), y + 5 * scale};
        dl->AddRectFilled({p.x - 10 * scale, p.y - 5 * scale}, {p.x + ts.x + 10 * scale, p.y + ts.y + 5 * scale}, pal().pill_bg, 5 * scale);
        dl->AddText(p, pal().pill_text, t.c_str());
    }
    void set_measure(bool on) {
        measure_on = on;
        measure_pts.clear();
        measure_msg.clear();
        if (on) gz = GzNone;
    }
    // the point under the cursor: the drawing's corners, centres and lines, the carved stock when it is on show, the model, then the stock's top
    bool measure_point(float mx, float my, z1::V3& out) {
        Vec3 o, d;
        if (!v.ray(mx, my, o, d)) return false;
        const z1::V3 O{o.x, o.y, o.z}, D{d.x, d.y, d.z};
        const double px_mm = 2.0 * std::tan(v.cam.fov / 2) / std::max(1.0f, v.scr_h);  // mm per pixel per mm of distance
        auto tol = [&](const z1::V3& p) { return 8 * scale * px_mm * z1::measure(p, O).dist; };
        Vec3 pl;
        if (s.design && s.design_visible && plane_hit(mx, my, 0, pl)) {
            const z1::V3 p{pl.x, pl.y, 0};
            if (z1::snap_to_design(*s.design, p.x, p.y, tol(p), out)) return true;
        }
        if (step == StepSimulate && v.show_sim && !v.carved().f.empty() && v.has_sim()) {
            int f = -1;
            if (z1::ray_mesh(v.carved(), O, D, out, &f)) return true;
        }
        if (step == StepSimulate && v.show_sim && s.result && s.result->pipe.guard_ran && z1::ray_stock(s.result->pipe.guard.sim, O, D, out)) return true;
        if (!s.is_2d() && s.scene && v.has_model() && s.model_visible && v.show_model) {
            int f = -1;
            if (z1::ray_mesh(s.scene->model, O, D, out, &f)) { out = z1::snap_to_triangle(s.scene->model, f, out, tol(out)); return true; }
            for (int k = 0; k < 8; ++k) {  // just beside the edge: the nearest bit of the model
                Vec3 o2, d2;
                const double a = k * M_PI / 4;
                if (!v.ray(mx + (float)(6 * scale * std::cos(a)), my + (float)(6 * scale * std::sin(a)), o2, d2)) continue;
                if (z1::ray_mesh(s.scene->model, {o2.x, o2.y, o2.z}, {d2.x, d2.y, d2.z}, out, &f)) { out = z1::snap_to_triangle(s.scene->model, f, out, 1.5 * tol(out)); return true; }
            }
        }
        if (plane_hit(mx, my, 0, pl) && pl.x >= -0.5 && pl.y >= -0.5 && pl.x <= s.L + 0.5 && pl.y <= s.W + 0.5) {
            out = {std::clamp((double)pl.x, 0.0, s.L), std::clamp((double)pl.y, 0.0, s.W), 0};
            const double t = tol(out);  // the stock's own edges
            if (out.x < t) out.x = 0;
            if (out.y < t) out.y = 0;
            if (s.L - out.x < t) out.x = s.L;
            if (s.W - out.y < t) out.y = s.W;
            return true;
        }
        return false;
    }
    void measure_click(float mx, float my) {
        z1::V3 p;
        if (!measure_point(mx, my, p)) { measure_msg = "Nothing there: click on the part, the drawing or the stock."; return; }
        measure_msg.clear();
        if (measure_pts.size() >= 2) measure_pts.clear();
        measure_pts.push_back(p);
    }
    std::string measure_text() const {
        if (measure_pts.size() < 2) return {};
        const z1::Measure m = z1::measure(measure_pts[0], measure_pts[1]);
        return z1::fmt2(m.dist) + " mm   (X " + z1::fmt2(m.dx) + "   Y " + z1::fmt2(m.dy) + "   Z " + z1::fmt2(m.dz) + ")";
    }
    void measure_marks(float vx, float vy, float vw, float vh) {
        if (!measure_on) return;
        char kb[200];  // the points belong to this model in this place
        std::snprintf(kb, sizeof kb, "%lld|%g|%g|%g|%s|%d", (long long)s.scene_version, s.L, s.W, s.H, s.design_path.c_str(), s.design_placement);
        if (measure_key != kb) { measure_key = kb; measure_pts.clear(); }
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        dl->PushClipRect({vx, vy}, {vx + vw, vy + vh}, true);
        const ImU32 c = pal().light ? IM_COL32(190, 30, 90, 255) : IM_COL32(255, 120, 170, 255);
        ImVec2 q[2];
        bool ok[2] = {false, false};
        for (size_t i = 0; i < measure_pts.size() && i < 2; ++i) {
            ok[i] = v.project({(float)measure_pts[i].x, (float)measure_pts[i].y, (float)measure_pts[i].z}, q[i].x, q[i].y);
            if (!ok[i]) continue;
            dl->AddCircle(q[i], 5 * scale, c, 0, 2 * scale);
            dl->AddCircleFilled(q[i], 1.5f * scale, c);
        }
        if (measure_pts.size() == 1 && ok[0]) dl->AddLine(q[0], ImGui::GetIO().MousePos, (c & 0x00FFFFFF) | 0x90000000, 1.5f * scale);
        if (measure_pts.size() == 2 && ok[0] && ok[1]) dl->AddLine(q[0], q[1], c, 2 * scale);
        std::string t = !measure_msg.empty() ? measure_msg
                        : measure_pts.empty() ? "Measure: click the first point. Esc ends."
                        : measure_pts.size() == 1 ? "Now click the second point."
                                                  : measure_text();
        ImFont* f = measure_pts.size() == 2 ? g_bold : ImGui::GetFont();
        const float fs_ = ImGui::GetFontSize() * (measure_pts.size() == 2 ? 1.2f : 1.0f);
        const ImVec2 ts = f->CalcTextSizeA(fs_, 1e9f, 0, t.c_str());
        const ImVec2 p{vx + (vw - ts.x) / 2, vy + 78 * scale};
        dl->AddRectFilled({p.x - 10 * scale, p.y - 6 * scale}, {p.x + ts.x + 10 * scale, p.y + ts.y + 6 * scale}, pal().pill_bg, 5 * scale);
        dl->AddRect({p.x - 10 * scale, p.y - 6 * scale}, {p.x + ts.x + 10 * scale, p.y + ts.y + 6 * scale}, c, 5 * scale);
        dl->AddText(f, fs_, p, pal().pill_text, t.c_str());
        dl->PopClipRect();
    }
    // where the tabs are, on the picture, before anything is exported
    int tabs_drawn = 0;
    void tab_marks(float vx, float vy, float vw, float vh) {
        tabs_drawn = 0;
        if (step == StepSetup || !result_fits_job()) return;
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        dl->PushClipRect({vx, vy}, {vx + vw, vy + vh}, true);
        for (auto& P : s.result->pipe.paths) {
            if (!P) continue;
            for (auto& t : P->tabs) {
                const float z = (float)(-s.H + t.height);
                const double hw = t.width / 2, hk = t.kerf / 2;
                ImVec2 q[4];
                bool ok = true;
                for (int k = 0; k < 4; ++k) {
                    const double a = (k == 0 || k == 3) ? -hw : hw, b = k < 2 ? -hk : hk;
                    ok &= v.project({(float)(t.x + a * t.tx - b * t.ty), (float)(t.y + a * t.ty + b * t.tx), z}, q[k].x, q[k].y);
                }
                if (!ok) continue;
                ++tabs_drawn;
                const ImU32 c = pal().light ? IM_COL32(170, 80, 0, 255) : IM_COL32(255, 190, 80, 255);
                dl->AddConvexPolyFilled(q, 4, (c & 0x00FFFFFF) | 0x90000000);
                dl->AddPolyline(q, 4, c, ImDrawFlags_Closed, 2 * scale);
                const std::string n = "Tab " + std::to_string(tabs_drawn);
                const ImVec2 ts = ImGui::CalcTextSize(n.c_str());
                const ImVec2 m{(q[0].x + q[2].x) / 2, (q[0].y + q[2].y) / 2};
                const ImVec2 p{m.x - ts.x / 2, m.y - ts.y - 10 * scale};
                dl->AddRectFilled({p.x - 4 * scale, p.y - 2 * scale}, {p.x + ts.x + 4 * scale, p.y + ts.y + 2 * scale}, pal().pill_bg, 3 * scale);
                dl->AddText(p, pal().pill_text, n.c_str());
            }
        }
        dl->PopClipRect();
    }
    // legend: step 3 only, only the kinds present in this job, collapsible
    static std::string kind_key(const std::string& kind, const std::string& part) {
        if (kind == "collision") return (part == "shank" || part == "collar" || part == "holder") ? part : "probe";
        if (kind == "outside_rect" || kind == "below_stock" || kind == "model_outside") return "outside";
        return kind;
    }
    void legend(float vx, float vy, float vw, float vh) {
        if (step != StepSimulate || !s.result || !s.result->pipe.guard_ran) return;
        std::set<std::string> present;
        for (auto& vv : s.result->pipe.guard.violations) present.insert(kind_key(vv.kind, vv.part));
        std::vector<std::pair<std::string, Vec3>> rows;
        for (auto& k : kind_colours())
            if (present.count(k.key)) rows.push_back({k.label, k.c});
        if (v.sim_colour_mode == 1)
            for (auto& t : player_tools)
                if (t.number > 0) rows.push_back({"T" + std::to_string(t.number) + " " + t.name.substr(0, 40), tool_colour(t.number)});
        const bool routines = plan_shown.have_xy || plan_shown.have_z || plan_shown.have_grid || plan_shown.have_trace;
        if (rows.empty() && !routines) return;
        const bool open = pref_bool("legend_open", true);
        ImGui::SetNextWindowPos({vx + 10 * scale, vy + vh - notes_bottom_margin - 10 * scale}, ImGuiCond_Always, {0, 1});
        ImGui::SetNextWindowBgAlpha(0.85f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {8 * scale, 6 * scale});
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {6 * scale, 3 * scale});
        ImGui::Begin("##legend", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove |
                                              ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing);
        char hb[64];
        std::snprintf(hb, sizeof hb, "%s Legend (%zu)", open ? "v" : ">", rows.size());
        if (ImGui::SmallButton(hb)) set_pref_bool("legend_open", !open);
        tip("Colours of the problems in this job (and of the tools when colouring by tool). Click to fold.");
        if (open) {
            for (auto& r : rows) {
                ImGui::ColorButton(("##lg" + r.first).c_str(), ImVec4{r.second.x, r.second.y, r.second.z, 1}, ImGuiColorEditFlags_NoTooltip,
                                   {11 * scale, 11 * scale});
                ImGui::SameLine();
                ImGui::TextUnformatted(r.first.c_str());
            }
            if (rows.empty()) ImGui::TextColored(kOk, "No collisions or problems.");
            if (routines && s.routines.embed) ImGui::TextDisabled("Routines: green XY probe, cyan Z probe, white grid, orange trace");
            else if (routines) ImGui::TextDisabled("Orange dashes: the path box (Makera's margin scan traces it)");
        }
        ImGui::End();
        ImGui::PopStyleVar(2);
    }

    // ---- cutting simulation (step 3) ---------------------------------------------------------
    std::unique_ptr<z1::StockPlayer> player;
    // timeline: spans per toolpath, markers for tool changes / routines / problems
    struct Mark { double t; int kind; ImU32 col; std::string tip; };  // kind 0 op start, 1 tool change, 2 routine, 3 problem
    std::vector<Mark> marks;
    std::map<int, std::pair<double, double>> op_span;   // toolpath -> start, end (s)
    std::unordered_map<int, double> line_time;          // G-code line -> time of its first move
    double play_until = -1;
    int jump_op = 0;
    int marks_for = -1;                                 // theme and look the marks were coloured for
    void build_timeline() {
        marks_for = (pal().light ? 1 : 0) + (look_new() ? 2 : 0);
        marks.clear();
        op_span.clear();
        line_time.clear();
        if (!player || !s.result) return;
        const auto& R = *s.result;
        std::map<int, size_t> routine_first;
        for (size_t i = 0; i < player->moves(); ++i) {
            const z1::Move& m = player->move(i);
            const double t0 = player->time_of_move(i), t1 = i + 1 < player->moves() ? player->time_of_move(i + 1) : player->total_time();
            auto it = op_span.find(m.toolpath);
            if (it == op_span.end()) op_span[m.toolpath] = {t0, t1};
            else it->second.second = t1;
            line_time.emplace(m.line, t0);
            if (m.routine >= 0 && !routine_first.count(m.routine)) routine_first[m.routine] = i;
        }
        for (auto& kv : op_span)
            if (kv.first > 0) {
                const std::string nm = kv.first - 1 < (int)R.pipe.op_names.size() ? R.pipe.op_names[kv.first - 1] : "toolpath";
                marks.push_back({kv.second.first, 0, IM_COL32(255, 255, 255, 255), "op " + std::to_string(kv.first) + ": " + nm});
            }
        // routines without motion of their own (the G10 origin from the bracket): marked where the next move starts
        for (int ri = 0; ri < (int)R.gcode.routines.size(); ++ri)
            if (!routine_first.count(ri) && player->moves() > 0)
                routine_first[ri] = std::min(R.gcode.routines[ri].move_begin, player->moves() - 1);
        for (auto& kv : routine_first) {
            if (kv.first >= (int)R.gcode.routines.size()) continue;
            const auto& ev = R.gcode.routines[kv.first];
            const bool tc = ev.kind == "tool_change" || ev.kind == "probe_change" || ev.kind == "sensor";
            marks.push_back({player->time_of_move(kv.second), tc ? 1 : 2, tc ? IM_COL32(250, 220, 60, 255) : IM_COL32(70, 240, 120, 255),
                             (ev.unverified ? "[UNVERIFIED] " : "") + ev.title});
        }
        if (R.pipe.guard_ran)
            for (auto& vv : R.pipe.guard.violations) {
                auto lt = line_time.find(vv.line);
                if (lt == line_time.end()) continue;
                const Vec3 c = kind_colour(vv.kind, vv.part);
                marks.push_back({lt->second, 3, IM_COL32((int)(c.x * 255), (int)(c.y * 255), (int)(c.z * 255), 255),
                                 vv.kind + (vv.part.empty() ? "" : " (" + vv.part + ")") + ", line " + std::to_string(vv.line)});
            }
    }
    void timeline_bar() {
        if (!player) return;
        if (marks_for != (pal().light ? 1 : 0) + (look_new() ? 2 : 0)) build_timeline();  // the kinds' colours follow the theme
        const double total = std::max(1e-6, player->total_time());
        const float w = ImGui::GetContentRegionAvail().x, h = 34 * scale;
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("##timeline", {w, h});
        dev_rect("timeline");
        ImDrawList* dl = ImGui::GetWindowDrawList();
        auto X = [&](double t) { return p.x + (float)(t / total) * w; };
        const bool K = look_new();
        if (K) pocket(dl, p, {p.x + w, p.y + h}, pal().timeline_bg);
        else dl->AddRectFilled(p, {p.x + w, p.y + h}, pal().timeline_bg, 3 * scale);
        for (auto& kv : op_span) {
            ImU32 c = IM_COL32(60, 200, 110, 200);  // routines (toolpath 0)
            if (kv.first > 0 && kv.first - 1 < (int)v.op_colors.size()) {
                const Vec3 oc = v.op_colors[kv.first - 1];
                c = IM_COL32((int)(oc.x * 255), (int)(oc.y * 255), (int)(oc.z * 255), 200);
            }
            if (K) {  // each pass a strip lying in the pocket, with its name when there is room
                const float x0 = X(kv.second.first), x1 = std::max(X(kv.second.second), x0 + 2);
                dl->AddRectFilled({x0, p.y + 11 * scale}, {x1 - (x1 - x0 > 4 ? 1.0f : 0.0f), p.y + 24 * scale}, c | 0xFF000000, 1 * scale);
                if (kv.first > 0 && kv.first - 1 < (int)s.result->pipe.op_names.size()) {
                    const std::string nm = std::to_string(kv.first) + "  " + s.result->pipe.op_names[kv.first - 1];
                    const float fz = 12.5f * scale;
                    if (ImGui::GetFont()->CalcTextSizeA(fz, 1e9f, 0, nm.c_str()).x < x1 - x0 - 12 * scale)
                        dl->AddText(ImGui::GetFont(), fz, {x0 + 6 * scale, p.y + 11 * scale}, IM_COL32(14, 20, 32, 255), nm.c_str());
                }
                continue;
            }
            dl->AddRectFilled({X(kv.second.first), p.y + 12 * scale}, {std::max(X(kv.second.second), X(kv.second.first) + 2), p.y + 22 * scale}, c);
        }
        if (K && play_t > 0) coat_fill(dl, {p.x + 1, p.y + 24.5f * scale}, {std::max(p.x + 2, X(play_t)), p.y + 27 * scale}, 1, 0);  // cut so far
        const Mark* hover = nullptr;
        const ImVec2 mp = ImGui::GetMousePos();
        float last_prob = -1e9f;
        for (auto& m : marks) {
            const float x = X(m.t);
            const float y0 = m.kind == 3 ? p.y + 22 * scale : p.y + 2 * scale, y1 = m.kind == 3 ? p.y + h - 1 : p.y + 12 * scale;
            dl->AddLine({x, y0}, {x, y1}, m.col, m.kind == 3 ? 1.0f : 2.0f * scale);
            if (K && m.kind == 3 && x - last_prob > 9 * scale) {  // a shape besides the colour, not one per line
                dl->AddTriangleFilled({x, y1 - 7 * scale}, {x + 4 * scale, y1}, {x - 4 * scale, y1}, m.col);
                last_prob = x;
            }
            if (ImGui::IsItemHovered() && std::fabs(mp.x - x) < 3 * scale && mp.y >= y0 - 2 && mp.y <= y1 + 2) hover = &m;
        }
        const float xp = X(play_t);
        if (K) {
            dl->AddLine({xp, p.y}, {xp, p.y + h}, IM_COL32(8, 12, 20, 255), 3.5f * scale);
            dl->AddLine({xp, p.y}, {xp, p.y + h}, IM_COL32(255, 252, 244, 255), 1.5f * scale);
            v_bit(dl, {xp, p.y + 12 * scale}, 22 * scale);
        } else {
            dl->AddTriangleFilled({xp - 5 * scale, p.y}, {xp + 5 * scale, p.y}, {xp, p.y + 7 * scale}, pal().handle_active);
            dl->AddLine({xp, p.y}, {xp, p.y + h}, pal().handle_active, 1.5f * scale);
        }
        if (hover) ImGui::SetTooltip("%s  (%s)", hover->tip.c_str(), mmss(hover->t).c_str());
        else if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s  - click or drag to scrub. Ticks: white op start, yellow tool change, green routine, "
                                                           "lower ticks problems (colour = kind)", mmss((mp.x - p.x) / w * total).c_str());
        if (ImGui::IsItemActive()) {
            play_t = std::clamp((double)(mp.x - p.x) / w * total, 0.0, total);
            playing = false;
            play_until = -1;
            sim_live = true;
        }
    }
    void seek_line(int line) {
        auto it = line_time.find(line);
        if (it == line_time.end() || !player) return;
        play_t = std::min(player->total_time(), it->second + 1e-3);
        playing = false;
        play_until = -1;
        sim_live = true;
    }
    const Result* player_for = nullptr;
    std::vector<z1::Tool> player_tools;
    std::vector<size_t> line_start;  // offsets of the G-code lines in the result text
    bool playing = false, sim_live = false, sim_show_tool = true, sim_final_shown = false;
    double play_t = 0, sim_upload_t = 0;
    int speed_idx = 3, tool_shown = -1, version_shown = -1;
    void ensure_player() {
        const auto& R = s.result;
        if (!R || R->gcode.moves.empty() || R->pipe.rotary || (show_finished && s.is_two())) { player.reset(); player_for = nullptr; return; }  // rotary: the finished part, no playback
        if (player_for == R.get()) return;
        player_tools = R->pipe.guard_ran ? R->pipe.guard.tools : z1::tools_from_header(R->gcode, &s.base.library);
        const double L = R->pipe.guard_ran ? R->pipe.guard.L : s.L, W = R->pipe.guard_ran ? R->pipe.guard.W : s.W,
                     H = R->pipe.guard_ran ? R->pipe.guard.H : s.H;
        player = std::make_unique<z1::StockPlayer>(R->gcode, player_tools, L, W, H);
        player_for = R.get();
        build_timeline();
        play_until = -1;
        play_t = player->total_time();
        playing = sim_live = sim_final_shown = false;
        tool_shown = version_shown = -1;
        line_start.clear();
        line_start.push_back(0);
        for (size_t i = 0; i < R->pipe.gcode.size(); ++i)
            if (R->pipe.gcode[i] == '\n') line_start.push_back(i + 1);
    }
    std::string gcode_line(int line) const {
        if (!s.result || line < 1 || (size_t)line > line_start.size()) return {};
        const std::string& g = s.result->pipe.gcode;
        size_t a = line_start[line - 1], b = g.find('\n', a);
        return g.substr(a, b == std::string::npos ? std::string::npos : b - a);
    }
    // contact lines of the exact result, sorted: how many has playback passed? (re-colour when it changes)
    std::vector<int> contact_lines;
    const void* contact_lines_for = nullptr;
    size_t live_contacts_shown = (size_t)-1;
    double upload_ms = 0, fps_t0 = 0;
    int fps_frames = 0;
    size_t live_contacts_now() {
        if (!s.result || !s.result->pipe.guard_ran || !player) return 0;
        if (contact_lines_for != s.result.get()) {
            contact_lines_for = s.result.get();
            contact_lines.clear();
            for (int l : s.result->pipe.guard.sim.hitline) if (l > 0) contact_lines.push_back(l);
            std::sort(contact_lines.begin(), contact_lines.end());
            contact_lines.erase(std::unique(contact_lines.begin(), contact_lines.end()), contact_lines.end());
        }
        const int line = player->move(player->current()).line;
        return (size_t)(std::upper_bound(contact_lines.begin(), contact_lines.end(), line) - contact_lines.begin());
    }
    bool sim_there = true;  // the view has caught up with the playhead
    bool resting() const { return !s.running() && !playing && (sim_there || !sim_live || !player); }
    void sim_tick(double dt) {
        if (!player) return;
        if (playing) {  // playback frame rate with the live colours (logged for the report)
            ++fps_frames;
            const double now = glfwGetTime();
            if (fps_t0 == 0) fps_t0 = now;
            if (now - fps_t0 >= 3) {
                std::fprintf(stderr, "[burin] playback %.1f fps (live part colours on, last view upload %.1f ms, %zu contact lines passed)\n",
                             fps_frames / (now - fps_t0), upload_ms, live_contacts_shown);
                std::fflush(stderr);
                fps_t0 = now;
                fps_frames = 0;
            }
        } else fps_t0 = 0, fps_frames = 0;
        static const double kSpeed[] = {1, 5, 20, 50, 200, 1000};
        const double total = player->total_time();
        if (playing) {
            play_t += dt * kSpeed[speed_idx];
            if (play_t >= total) { play_t = total; playing = false; }
            if (play_until > 0 && play_t >= play_until) { play_t = play_until; playing = false; play_until = -1; }
        }
        if (!sim_live) return;
        sim_there = player->seek_time(play_t, playing ? 12 : 40);
        const double now = glfwGetTime();
        const bool at_end = play_t >= total && !playing;
        if (at_end && s.result && s.result->pipe.guard_ran && player->time() >= total) {
            if (!sim_final_shown) {  // the guard's exact 0.1 mm result, with collision colours
                v.set_sim(&s.result->pipe.guard.sim);
                sim_final_shown = true;
            }
        } else if ((player->version() != version_shown || live_contacts_shown != live_contacts_now()) && (now - sim_upload_t > 0.1 || !playing)) {
            // live per-part colours: the guard's exact contacts up to the current line
            const z1::SimResult* contacts = s.result && s.result->pipe.guard_ran ? &s.result->pipe.guard.sim : nullptr;
            const auto T0 = std::chrono::steady_clock::now();
            v.set_sim(&player->view(), contacts, player->move(player->current()).line);
            upload_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
            live_contacts_shown = live_contacts_now();
            version_shown = player->version();
            sim_upload_t = now;
            sim_final_shown = false;
        }
        v.show_sim = true;
        v.show_tool = sim_show_tool && !at_end;
        z1::V3 tip = player->tool_tip();
        v.tool_pos = {(float)tip.x, (float)tip.y, (float)tip.z};
        if (player->tool_number() != tool_shown) {
            tool_shown = player->tool_number();
            const z1::Tool* tt = nullptr;
            for (auto& t : player_tools) if (t.number == tool_shown) tt = &t;
            v.set_tool(tt);
        }
        v.move_limit = at_end ? -1 : (long long)player->file_index(player->current()) + 1;
    }
    static std::string mmss(double sec) {
        char b[32];
        int s_ = (int)std::lround(sec);
        std::snprintf(b, sizeof b, "%d:%02d", s_ / 60, s_ % 60);
        return b;
    }
    // ---- one place where a result comes into the view, one where it leaves -----------------------
    std::vector<std::shared_ptr<Result>> parked;  // results taken away by Delete / Replace (the last two), for Ctrl+Z
    std::shared_ptr<Result> changed_ref;          // after Ctrl+Z: these toolpaths were calculated, but for another state of the job
    std::atomic<int> result_epoch{0};             // counts what was shown: an export made for an older result says nothing here
    // everything that remembers a result by its address (a later one may get the same address)
    void forget_result_refs() {
        player.reset();
        player_for = nullptr;
        marks.clear();
        op_span.clear();
        line_time.clear();
        line_start.clear();
        contact_lines.clear();
        contact_lines_for = nullptr;
        live_contacts_shown = (size_t)-1;
        playing = sim_live = sim_final_shown = false;
        play_t = 0;
        play_until = -1;
        jump_op = 0;
        tool_shown = version_shown = -1;
        coll_sel = -1;
        coll_filter = 0;
        fine.for_result = nullptr;
        fine.cx = fine.cy = NAN;
        export_tick.clear();
        export_tick_for = exported_for = reach_ack_for = nullptr;
        sheet_page_path.clear();
        extra_markers.clear();
        ++result_epoch;
        std::lock_guard<std::mutex> lk(export_mx);
        export_summary.clear();
        if (!export_busy.load()) export_lines.clear();
        resume_part.reset();
        rescue_part.reset();
        resume_note.clear();
    }
    // takes every piece of the result out of the view: toolpath lines, simulation, accuracy map, problem markers, timeline and
    // player, what steps 3 and 4 remember of it. `park`: kept for Ctrl+Z
    void clear_result(bool park) {
        if (park && s.result && s.result->external.empty()) {
            parked.push_back(s.result);
            if (parked.size() > 2) parked.erase(parked.begin());
        }
        s.result.reset();
        changed_ref.reset();
        forget_result_refs();
        v.set_toolpaths(z1::GCodeFile{}, {});
        v.set_sim(nullptr);
        if (v.sim_colour_mode >= 2) v.sim_colour_mode = 0;  // the accuracy and detail maps belong to one result
        v.set_accuracy(nullptr, 0, 0, 0, 0, 0, 0);
        v.show_sim = v.show_tool = false;
        v.move_limit = -1;
        v.clear_marker();
        v.set_markers({});
        refresh_overlay();
    }
    // new / open / close / recovery / the tour: nothing of the old job stays, not even for Ctrl+Z; a running calculation stops
    void leave_job() {
        if (s.running()) s.cancel();
        ++s.job_epoch;
        clear_result(false);
        parked.clear();
    }
    void show_result(const std::shared_ptr<Result>& r) {
        s.result = r;
        changed_ref.reset();
        forget_result_refs();
        v.set_toolpaths(r->gcode, r->op_names);
        set_markers(*r);  // problem markers (3D crosses in the kind's colour) and the routine overlay of this result
        refresh_overlay();
        if (v.sim_colour_mode >= 2) v.sim_colour_mode = 0;  // the accuracy map belongs to one result
        v.set_accuracy(nullptr, 0, 0, 0, 0, 0, 0);
        v.set_carved(r->pipe.rotary && r->pipe.guard_ran ? z1::rotary_grid_mesh(r->pipe.rotary->stock, s.W) : z1::Mesh{});
        v.set_sim(r->pipe.guard_ran ? &r->pipe.guard.sim : nullptr);
        v.show_sim = r->pipe.guard_ran;
        v.show_paths = !r->pipe.guard_ran;
        if (s.is_two() && show_finished) apply_finished();
    }
    bool same_inputs(const Result& r) const {  // the same model, design and units (the rest of the job may differ)
        return r.external.empty() && r.job.model == s.model_path && r.job.design == s.design_path && r.job.transform.unit == s.xf.unit;
    }
    // the result on show is this job's: made from it as it is now (a single toolpath's own settings are op_state()'s business)
    bool result_fits_job() const { return s.result && s.result->external.empty() && s.result->setup_signature == s.setup_signature(); }
    // after Undo / Redo / Replace / a units change: a result of another model, design or unit leaves the view; one that was
    // taken away and fits the job again comes back
    void reconcile_result() {
        changed_ref.reset();
        if (s.result && s.result->external.empty() && !same_inputs(*s.result)) clear_result(true);
        if (s.result && !s.result->external.empty()) return;  // an outside file being checked: not made from this job
        const std::string now = s.setup_signature();
        if (s.result && s.result->setup_signature == now) return;
        for (int i = (int)parked.size() - 1; i >= 0; --i)
            if (parked[i]->setup_signature == now) {
                auto r = parked[i];
                parked.erase(parked.begin() + i);
                if (s.result) clear_result(true);
                show_result(r);
                return;
            }
        if (!s.result)
            for (int i = (int)parked.size() - 1; i >= 0 && !changed_ref; --i)
                if (same_inputs(*parked[i])) changed_ref = parked[i];
    }
    // the background calculation delivered something: true when it is now shown
    bool accept_result(const std::shared_ptr<Result>& r) {
        const bool fits = r->epoch == s.job_epoch && (!r->external.empty() || r->setup_signature == s.setup_signature());
        if (r->cancelled) {  // never replaces what is shown; no second message when the job it was for is gone
            if (fits) message = "Calculation cancelled.";
            return false;
        }
        if (!fits) {
            message = "Calculation result discarded: the job changed while it ran.";
            return false;
        }
        show_result(r);
        parked.clear();
        return true;
    }
    void start_calc(int up_to, bool check) {
        if (s.running()) {
            message = s.cancelling() ? "The cancelled calculation is still stopping: try again in a moment." : "A calculation is already running.";
            return;
        }
        s.start_generate(up_to, check);
        if (!s.generate_error.empty()) message = s.generate_error;
    }

    // ---- unsaved changes: New / Open / Quit ask first
    enum class Pending { None, NewProject, OpenJob, OpenRecent, Quit, StartScreen, Close, Tour };
    Pending pending = Pending::None;
    JobType pending_type = JobType::Relief3D;
    std::string pending_path;
    bool open_unsaved = false, quit_ok = false;
    void request(Pending p) {
        if (s.dirty()) { pending = p; open_unsaved = true; }
        else perform(p);
    }
    void perform(Pending p) {
        pending = Pending::None;
        switch (p) {
            case Pending::NewProject: new_project(pending_type); break;
            case Pending::OpenJob: open_job(); break;
            case Pending::OpenRecent: open_recent(pending_path); break;
            case Pending::Quit: quit_ok = true; glfwSetWindowShouldClose(win, 1); break;
            case Pending::StartScreen: show_start = true; break;
            case Pending::Close: close_project(); break;
            case Pending::Tour: tour_begin(); break;
            default: break;
        }
    }
    void unsaved_modal() {
        if (open_unsaved) { ImGui::OpenPopup("Unsaved changes"); open_unsaved = false; }
        if (ImGui::BeginPopupModal("Unsaved changes", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            kerf_window();
            ImGui::TextUnformatted("This job has changes that are not saved.");
            ImGui::Dummy({0, 6 * scale});
            Pending p = pending;
            if (accent_button("Save job...", {140 * scale, 0})) {
                save_job();
                if (!s.dirty()) { ImGui::CloseCurrentPopup(); perform(p); }
            }
            ImGui::SameLine();
            const bool discard = ImGui::Button("Discard changes", {160 * scale, 0});
            dev_rect("unsaved_discard");
            if (discard) { ImGui::CloseCurrentPopup(); perform(p); }
            ImGui::SameLine();
            if (ImGui::Button("Cancel", {100 * scale, 0})) { pending = Pending::None; ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }
    }
    void open_recent(const std::string& path) {
        std::string err;
        if (s.load_job(path, err)) {
            after_load();
            show_start = false;
            message = "Opened " + path;
        } else message = "Could not open: " + err;
    }
    enum class OpState { NotCalculated, Calculated, Changed, Refused };
    OpState op_state(int i) const {
        const auto& R = s.result;
        if (!R && changed_ref && i < changed_ref->ops_included) return OpState::Changed;  // 
        if (!R || i >= R->ops_included) return OpState::NotCalculated;
        const std::string& vd = R->pipe.verdict;
        if (vd == "REFUSED" && R->pipe.refusal.find(s.ops[i].name) != std::string::npos) return OpState::Refused;
        if (vd == "REFUSED" || vd == "ERROR" || vd == "CANCELLED") return OpState::NotCalculated;
        if (R->setup_signature != s.setup_signature() || i >= (int)R->op_signatures.size() || R->op_signatures[i] != s.op_signature(s.ops[i]))
            return OpState::Changed;
        return OpState::Calculated;
    }
    std::string op_title(int i) const {
        int t = s.tool_number(i);
        return (t ? "[T" + std::to_string(t) + "] " : std::string("[--] ")) + s.ops[i].name;
    }

    // ---- the job mark, a small carved contour map of the relief itself (z1cam/mark.hpp): the same in the step band, on the
    // start screen, on the bed map and on the setup sheet's page
    struct MarkData { z1::JobMark m; int w = 0, h = 0; std::vector<uint8_t> px; std::vector<z1::MarkLine> lines; };
    static MarkData mark_data(z1::JobMark m) {  // off the main thread: the picture alone takes a tenth of a second
        MarkData d;
        if (!m.empty()) {
            d.w = std::max(8, (int)std::lround(320 * m.w));
            d.h = std::max(8, (int)std::lround(320 * m.h));
            d.px = z1::mark_image(m, d.w, d.h);
            d.lines = z1::mark_lines(m);
        }
        d.m = std::move(m);
        return d;
    }
    struct MarkTex {
        z1::JobMark m;
        std::vector<z1::MarkLine> lines;  // the same terraces seen from straight above (bed map)
        std::vector<z1::MarkLine> smooth;  // rounded, for drawing them large (start screen)
        GLuint tex = 0;
        std::future<MarkData> job;
        void poll() {
            if (job.valid() && job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) set(job.get());
        }
        void set(MarkData d) {
            m = std::move(d.m);
            lines = std::move(d.lines);
            smooth = lines;
            for (auto& l : smooth)
                for (int pass = 0; pass < 2 && l.p.size() > 2; ++pass) {  // corners cut twice (Chaikin)
                    std::vector<std::array<float, 2>> q{l.p.front()};
                    for (size_t i = 0; i + 1 < l.p.size(); ++i) {
                        const auto &a = l.p[i], &b = l.p[i + 1];
                        q.push_back({a[0] * 0.75f + b[0] * 0.25f, a[1] * 0.75f + b[1] * 0.25f});
                        q.push_back({a[0] * 0.25f + b[0] * 0.75f, a[1] * 0.25f + b[1] * 0.75f});
                    }
                    q.push_back(l.p.back());
                    l.p.swap(q);
                }
            if (tex) { glDeleteTextures(1, &tex); tex = 0; }
            if (m.empty()) return;
            const int w = d.w, h = d.h;
            const auto& px = d.px;
            GLint old = 0;
            glGetIntegerv(GL_TEXTURE_BINDING_2D, &old);
            glGenTextures(1, &tex);
            glBindTexture(GL_TEXTURE_2D, tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
            glGenerateMipmap(GL_TEXTURE_2D);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glBindTexture(GL_TEXTURE_2D, (GLuint)old);
        }
    };
    MarkTex mark;                              // the open job's; empty while there is no relief
    std::string mark_scene;                    // what it was made from (mark_key)
    std::string mark_saved;                    // the job file it was last remembered for
    std::map<std::string, MarkTex> recent_marks;
    static fs::path mark_file(const std::string& job) {
        const char* ad = std::getenv("APPDATA");
        std::string key = lower(fs::path(job).lexically_normal().string());
        uint64_t hash = 1469598103934665603ull;
        for (unsigned char c : key) hash = (hash ^ c) * 1099511628211ull;
        char b[24];
        std::snprintf(b, sizeof b, "%016llx.txt", (unsigned long long)hash);
        return fs::path(ad ? ad : ".") / "Burin" / "marks" / b;
    }
    // the shape only: moving the model on the stock changes nothing on its mark, turning or mirroring it does
    std::string mark_key() const {
        const z1::Mesh& m = s.scene->model;
        char b[300];
        std::snprintf(b, sizeof b, "|%zu|%.4f %.4f %.4f", m.f.size(), m.bmax.x - m.bmin.x, m.bmax.y - m.bmin.y, m.bmax.z - m.bmin.z);
        z1::ModelTransform t = s.xf;
        t.ox = t.oy = 0;
        return s.model_path + b + "|" + t.key();
    }
    void mark_tick() {
        if (mark.job.valid()) {
            mark.poll();
            if (mark.job.valid()) return;
            mark_saved.clear();
        }
        const bool have = s.has_project && !s.is_2d() && s.scene && !s.model_path.empty();
        if (!have) {
            if (!mark_scene.empty() || !mark.m.empty()) { mark_scene.clear(); mark.set({}); }
            return;
        }
        if (const std::string key = mark_key(); mark_scene != key) {
            if (xf_drag || ImGui::IsAnyItemActive()) return;  // once the hand is off the model
            mark_scene = key;
            mark.job = std::async(std::launch::async, [m = s.scene->model] { return mark_data(z1::make_mark(m)); });
            return;
        }
        // remembered for the start screen once the job is on disk as it is here
        if (!s.job_path.empty() && mark_saved != s.job_path && !mark.m.empty() && !s.dirty()) {
            mark_saved = s.job_path;
            const fs::path p = mark_file(s.job_path);
            std::error_code ec;
            fs::create_directories(p.parent_path(), ec);
            std::ofstream(p, std::ios::binary) << z1::mark_save(mark.m);
            // the start screen's copy is read again; one that is still being made is left alone (waiting for it would stop the window)
            if (auto it = recent_marks.find(s.job_path); it != recent_marks.end() && !it->second.job.valid()) { it->second.set({}); recent_marks.erase(it); }
        }
    }
    const MarkTex& recent_mark(const std::string& job) {
        auto it = recent_marks.find(job);
        if (it != recent_marks.end()) { it->second.poll(); return it->second; }
        MarkTex& t = recent_marks[job];
        t.job = std::async(std::launch::async, [job, p = mark_file(job)] {
            std::stringstream ss;
            if (std::ifstream f(p, std::ios::binary); f) ss << f.rdbuf();
            z1::JobMark m = z1::mark_load(ss.str());
            if (m.empty()) m = mark_from_job(job, p);
            return mark_data(std::move(m));
        });
        return t;
    }
    inline static std::atomic<bool> marks_stop{false};
    // a job saved before there were marks: made from its model, one job at a time, and remembered
    static z1::JobMark mark_from_job(const std::string& job, const fs::path& p) {
        static std::mutex one;
        std::lock_guard<std::mutex> lk(one);
        z1::JobMark m;
        if (marks_stop) return m;
        try {
            const z1::Job j = z1::load_job(job);
            if (j.kind != "relief3d" || j.model.empty()) return m;
            m = z1::make_mark(z1::build_scene(j.model, j.L, j.W, j.H, j.placement, j.outside_stock_top, j.transform, nullptr, true).model);
            if (m.empty()) return m;
            std::error_code ec;
            fs::create_directories(p.parent_path(), ec);
            std::ofstream(p, std::ios::binary) << z1::mark_save(m);
        } catch (...) {  // a moved model, an unreadable job: the board just has no mark
        }
        return m;
    }
    static void draw_mark(ImDrawList* dl, const MarkTex& t, ImVec2 a, ImVec2 b) {  // fitted into the box, on its middle
        if (!t.tex) return;
        const float k = std::min((b.x - a.x) / t.m.w, (b.y - a.y) / t.m.h), w = t.m.w * k, h = t.m.h * k;
        const ImVec2 p{std::floor(a.x + (b.x - a.x - w) / 2), std::floor(a.y + (b.y - a.y - h) / 2)};
        dl->AddImage((ImTextureID)(intptr_t)t.tex, p, {p.x + w, p.y + h});
    }
    // the tour's sample relief, for the 3D Relief board: two domes and a ripple, from the same formula as sample_model_path()
    MarkTex sample_mark;
    const MarkTex& sample() {
        sample_mark.poll();
        if (sample_mark.m.empty() && !sample_mark.job.valid()) {
            z1::JobMark m;
            m.nx = 96; m.ny = 64; m.w = 1; m.h = 64 / 96.0f;
            for (int j = 0; j < m.ny; ++j)
                for (int i = 0; i < m.nx; ++i) {
                    const double x = 60.0 * i / (m.nx - 1), y = 40.0 * j / (m.ny - 1);
                    const double z = 1.0 + 3.2 * std::exp(-((x - 22) * (x - 22) + (y - 20) * (y - 20)) / 70.0) +
                                     2.4 * std::exp(-((x - 43) * (x - 43) + (y - 23) * (y - 23)) / 32.0) + 0.35 * std::sin(x * 0.55) * std::cos(y * 0.45);
                    m.z.push_back((uint8_t)std::clamp((z - 0.6) / 3.9 * 255, 0.0, 255.0));
                }
            sample_mark.job = std::async(std::launch::async, [m] { return mark_data(m); });
        }
        return sample_mark;
    }
    static std::string fit_text(ImFont* f, float size, const std::string& t, float w) {  // shortened with "..." when it is too long
        if (f->CalcTextSizeA(size, 1e9f, 0, t.c_str()).x <= w) return t;
        std::string q = t;
        while (q.size() > 1 && f->CalcTextSizeA(size, 1e9f, 0, (q + "...").c_str()).x > w) {
            q.pop_back();
            while (!q.empty() && ((unsigned char)q.back() & 0xC0) == 0x80) q.pop_back();  // not in the middle of a UTF-8 letter
            if (!q.empty() && (unsigned char)q.back() >= 0xC0) q.pop_back();
        }
        return q + "...";
    }
    // the bench before a job: what to make on the left, the boards made so far on the right
    void start_screen_kerf(float W, float H) {
        const Kerf& k = kerf();
        const float mh = ImGui::GetFrameHeight();
        ImGui::SetNextWindowPos({0, mh});
        ImGui::SetNextWindowSize({W, H - mh});
        ImGui::Begin("##start", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                             ImGuiWindowFlags_NoBringToFrontOnFocus);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ground(dl, {0, mh}, {W, H}, k.view0, k.view1);
        const float mx = std::max(28 * scale, W * 0.055f), top = std::max(26 * scale, H * 0.07f) - ImGui::GetScrollY();
        const float gutter = 56 * scale, lw = std::min((W - 2 * mx - gutter) * 0.45f, 620 * scale), rx = mx + lw + gutter, rw = std::min(W - mx - rx, 1180 * scale);
        {  // cut into the bench, as faint as an old tool mark: the terraces of the last relief (the sample's on the first start)
            const MarkTex* t = &sample();
            for (auto& job : s.recent_jobs)
                if (const MarkTex& r = recent_mark(job); r.job.valid() || !r.m.empty()) { t = &r; break; }  // still being read: nothing yet, rather than another one first
            if (!t->m.empty()) {
                const float sz = std::max(H * 0.95f, W * 0.52f), w = sz * t->m.w, h = sz * t->m.h, x0 = W - w * 0.86f, y1 = H + h * 0.20f;
                std::vector<ImVec2> q;
                for (auto& l : t->smooth) {
                    const float deep = (float)l.level / z1::kMarkLevels;
                    for (int side = 0; side < 2; ++side) {  // a cut has a dark and a lit side
                        q.clear();
                        for (auto& u : l.p) q.push_back({x0 + u[0] * w + side * 1.4f * scale, y1 - u[1] * h + side * 1.4f * scale});
                        const ImU32 c = side ? mix_col(k.view1, IM_COL32_WHITE, pal().light ? 0.55f : 0.07f + 0.05f * deep) : mix_col(k.view1, IM_COL32(4, 12, 20, 255), pal().light ? 0.10f : 0.28f);
                        dl->AddPolyline(q.data(), (int)q.size(), c, 0, 1.3f * scale);
                    }
                }
            }
        }
        const ImU32 tx = ImGui::GetColorU32(ImGuiCol_Text), dim = ImGui::GetColorU32(ImGuiCol_TextDisabled);
        ImFont* big = g_big ? g_big : ImGui::GetFont();
        ImFont* sl = g_slab ? g_slab : ImGui::GetFont();
        float y = mh + top;
        dl->AddText(big, 58 * scale, {mx - 2 * scale, y}, tx, "Burin");
        y += 66 * scale;
        dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), {mx, y}, dim, "Makera Z1  |  CAM with an exact drop-cutter and a safety check on every file", nullptr, lw);
        const float ty = ImGui::CalcTextSize("Makera Z1  |  CAM with an exact drop-cutter and a safety check on every file", nullptr, false, lw).y;
        y += ty + 26 * scale;
        dl->AddText(sl, 20 * scale, {mx, y}, tx, "New project - what are you making?");
        y += 32 * scale;
        const float ch = 104 * scale, gap = 14 * scale;
        std::vector<int> planned;
        int shown = 0;
        for (int t = 0; t < (int)JobType::COUNT; ++t) {
            const JobTypeInfo& info = job_type_info((JobType)t);
            if (!info.available) { planned.push_back(t); continue; }
            ImGui::PushID(t);
            const ImVec2 a{mx, y}, b{mx + lw, y + ch};
            ImGui::SetCursorScreenPos(a);
            const bool clicked = ImGui::InvisibleButton("##card", {lw, ch});
            dev_rect(std::string("card_") + info.key);
            const bool hov = ImGui::IsItemHovered(), dn = ImGui::IsItemActive(), first = shown++ == 0;
            const float push = dn ? 2 * scale : 0;
            if (first) maple_board(dl, {a.x, a.y + push}, {b.x, b.y + push}, hov, dn, 5);
            else board(dl, {a.x, a.y + push}, {b.x, b.y + push}, hov ? k.face_hi : k.face, k.edge, dn, 4);
            const ImVec2 q0{a.x + 14 * scale, a.y + 14 * scale + push}, q1{a.x + 128 * scale, b.y - 14 * scale + push};
            if ((JobType)t == JobType::Relief3D) draw_mark(dl, sample(), q0, q1);
            else if ((JobType)t == JobType::Rotary4) {  // a turned part between two stubs, on its axis
                const float cy_ = (q0.y + q1.y) / 2, w_ = q1.x - q0.x, h_ = q1.y - q0.y;
                dl->AddLine({q0.x, cy_}, {q1.x, cy_}, dim, 1.2f * scale);
                dl->AddRectFilled({q0.x + 4 * scale, cy_ - h_ * 0.38f}, {q0.x + w_ * 0.14f, cy_ + h_ * 0.38f}, k.face);
                dl->AddRect({q0.x + 4 * scale, cy_ - h_ * 0.38f}, {q0.x + w_ * 0.14f, cy_ + h_ * 0.38f}, tx, 2 * scale, 0, 1.8f * scale);
                dl->AddRect({q1.x - w_ * 0.14f, cy_ - h_ * 0.38f}, {q1.x - 4 * scale, cy_ + h_ * 0.38f}, tx, 2 * scale, 0, 1.8f * scale);
                for (int side = -1; side <= 1; side += 2) {
                    ImVec2 p[41];
                    for (int i = 0; i <= 40; ++i) {
                        const float u = i / 40.0f;
                        p[i] = {q0.x + w_ * (0.2f + 0.6f * u), cy_ + side * h_ * (0.13f + 0.2f * std::fabs(std::sin(2 * (float)M_PI * u)))};
                    }
                    dl->AddPolyline(p, 41, tx, 0, 1.8f * scale);
                }
            } else if ((JobType)t == JobType::Cnc3D) {  // a part between two halves of a board, and the turn
                const float cy_ = (q0.y + q1.y) / 2, w_ = q1.x - q0.x, h_ = q1.y - q0.y;
                dl->AddEllipse({q0.x + w_ / 2, cy_}, {w_ * 0.27f, h_ * 0.26f}, tx, 0, 0, 1.8f * scale);
                for (int k_ = -1; k_ <= 1; k_ += 2) {
                    dl->AddRect({q0.x + w_ / 2 + k_ * w_ * 0.39f - w_ * 0.09f, cy_ - h_ * 0.26f}, {q0.x + w_ / 2 + k_ * w_ * 0.39f + w_ * 0.09f, cy_ + h_ * 0.26f}, tx, 2 * scale, 0, 1.8f * scale);
                    dl->AddLine({q0.x + w_ / 2 + k_ * w_ * 0.27f, cy_}, {q0.x + w_ / 2 + k_ * w_ * 0.30f, cy_}, tx, 3 * scale);
                    const float ty_ = cy_ + k_ * h_ * 0.42f, tip_ = q0.x + w_ / 2 + k_ * w_ * 0.16f;
                    dl->AddLine({q0.x + w_ / 2 - k_ * w_ * 0.16f, ty_}, {tip_, ty_}, dim, 1.6f * scale);
                    dl->AddLine({tip_, ty_}, {tip_ - k_ * 6 * scale, ty_ - 5 * scale}, dim, 1.6f * scale);
                    dl->AddLine({tip_, ty_}, {tip_ - k_ * 6 * scale, ty_ + 5 * scale}, dim, 1.6f * scale);
                }
            } else {  // a cut-out plate: outline, slot and holes
                const ImU32 c = tx;
                dl->AddRect(q0, q1, c, 14 * scale, 0, 2 * scale);
                for (const ImVec2& h : {ImVec2{q0.x + 16 * scale, q0.y + 16 * scale}, ImVec2{q1.x - 16 * scale, q0.y + 16 * scale}, ImVec2{q0.x + 16 * scale, q1.y - 16 * scale},
                                        ImVec2{q1.x - 16 * scale, q1.y - 16 * scale}})
                    dl->AddCircle(h, 5 * scale, c, 0, 1.6f * scale);
                dl->AddRect({q0.x + 34 * scale, (q0.y + q1.y) / 2 - 9 * scale}, {q1.x - 34 * scale, (q0.y + q1.y) / 2 + 9 * scale}, c, 9 * scale, 0, 1.6f * scale);
            }
            const ImU32 c1 = first ? k.ink : tx, c2 = first ? mix_col(k.ink, k.maple, 0.12f) : dim;
            const float x = q1.x + 18 * scale;
            dl->AddText(sl, 21 * scale, {x, a.y + 13 * scale + push}, c1, info.title);
            dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), {x, a.y + 40 * scale + push}, c2, info.blurb, nullptr, b.x - 14 * scale - x);
            if (clicked) { pending_type = (JobType)t; request(Pending::NewProject); }
            ImGui::PopID();
            y += ch + gap;
        }
        if (!planned.empty()) {  // planned: pockets with nothing in them yet
            const float pw = (lw - gap * (planned.size() - 1)) / std::max<size_t>(1, planned.size()), tw = pw - 24 * scale;
            float ph = 0;  // as high as the longest description needs
            for (int t : planned) ph = std::max(ph, ImGui::CalcTextSize(job_type_info((JobType)t).blurb, nullptr, false, tw).y);
            ph += 64 * scale;
            for (size_t i = 0; i < planned.size(); ++i) {
                const JobTypeInfo& info = job_type_info((JobType)planned[i]);
                const ImVec2 a{mx + i * (pw + gap), y}, b{a.x + pw, y + ph};
                pocket(dl, a, b, k.pocket);
                ImGui::SetCursorScreenPos(a);
                ImGui::PushID(planned[i]);
                ImGui::BeginDisabled();
                ImGui::InvisibleButton("##card", {pw, ph});
                why_off(true, std::string("card_") + info.key, std::string(info.title) + " is planned, not available yet.\n" + info.blurb);
                ImGui::EndDisabled();
                ImGui::PopID();
                dl->AddText(sl, 16 * scale, {a.x + 12 * scale, a.y + 9 * scale}, dim, fit_text(sl, 16 * scale, info.title, pw - 20 * scale).c_str());
                dl->AddText({a.x + 12 * scale, a.y + 30 * scale}, ImGui::GetColorU32(kWarn), "planned");
                dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), {a.x + 12 * scale, a.y + 52 * scale}, dim, info.blurb, nullptr, tw);
            }
            y += ph + 22 * scale;
        }
        // the right side: boards already on the shelf
        float ry = mh + top + 4 * scale;
        ImGui::SetCursorScreenPos({rx, ry});
        if (ImGui::Button("Open job...", {190 * scale, 36 * scale})) request(Pending::OpenJob);
        dev_rect("start_open");
        ImGui::SameLine(0, 12 * scale);
        if (ImGui::Button("Guided first job", {190 * scale, 36 * scale})) tour_start();
        dev_rect("start_tour");
        tip("A short click-along tour with a sample model: load, stock, bits, simulate, export, Makera's app.");
        ry += 62 * scale;
        dl->AddText(sl, 20 * scale, {rx, ry}, tx, "Recent jobs");
        groove(dl, {rx + sl->CalcTextSizeA(20 * scale, 1e9f, 0, "Recent jobs").x + 14 * scale, ry + 12 * scale}, rx + rw);
        ry += 34 * scale;
        if (s.recent_jobs.empty()) {
            const ImVec2 a{rx, ry}, b{rx + rw, ry + 150 * scale};
            pocket(dl, a, b, k.pocket);
            dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), {a.x + 22 * scale, a.y + 22 * scale}, dim,
                        "None yet. Every job you save gets a board here, with the mark of its own relief on it.", nullptr, rw - 44 * scale);
            ry += 150 * scale;
        } else {
            const int cols = std::max(1, (int)((rw + gap) / (232 * scale)));
            const float tw = (rw - gap * (cols - 1)) / cols, th = std::min(tw * 0.62f, 170 * scale) + 82 * scale;
            for (size_t i = 0; i < s.recent_jobs.size(); ++i) {
                const std::string job = s.recent_jobs[i];
                const ImVec2 a{rx + (i % cols) * (tw + gap), ry + (i / cols) * (th + gap)}, b{a.x + tw, a.y + th};
                ImGui::PushID((int)i);
                ImGui::SetCursorScreenPos(a);
                const bool clicked = ImGui::InvisibleButton("##recent", {tw, th});
                dev_rect("recent_" + std::to_string(i));
                const bool hov = ImGui::IsItemHovered(), dn = ImGui::IsItemActive();
                tip(job.c_str());
                const float push = dn ? 2 * scale : 0;
                board(dl, {a.x, a.y + push}, {b.x, b.y + push}, hov ? k.face_hi : k.face, k.edge, dn, 4);
                const ImVec2 q0{a.x + 12 * scale, a.y + 12 * scale + push}, q1{b.x - 12 * scale, b.y - 80 * scale + push};
                const MarkTex& mt = recent_mark(job);
                if (mt.tex) draw_mark(dl, mt, q0, q1);
                else {  // no mark yet (a 2D job, or one saved before there were marks)
                    pocket(dl, q0, q1, k.pocket);
                    draw_icon(dl, Icon::Model, {(q0.x + q1.x) / 2, (q0.y + q1.y) / 2}, 34 * scale, dim);
                }
                const std::string stem = fs::path(job).stem().string(), dir = fs::path(job).parent_path().string();
                dl->AddText(sl, 18 * scale, {q0.x, q1.y + 9 * scale}, tx, fit_text(sl, 18 * scale, stem, tw - 24 * scale).c_str());
                // the folder on two lines, broken behind a \\; one that is longer still loses its middle, never the job's own folder
                size_t cut = 0;
                const float dw = tw - 24 * scale;
                if (ImGui::CalcTextSize(dir.c_str()).x > dw)
                    for (size_t p = dir.find_first_of("\\/"); p != std::string::npos && ImGui::CalcTextSize(dir.substr(0, p + 1).c_str()).x <= dw; p = dir.find_first_of("\\/", p + 1)) cut = p + 1;
                std::string l1 = cut ? dir.substr(0, cut) : dir, l2 = cut ? dir.substr(cut) : std::string();
                if (ImGui::CalcTextSize(l2.c_str()).x > dw) {
                    while (!l2.empty() && ImGui::CalcTextSize(("\xE2\x80\xA6" + l2).c_str()).x > dw) {
                        l2.erase(0, 1);
                        while (!l2.empty() && ((unsigned char)l2[0] & 0xC0) == 0x80) l2.erase(0, 1);
                    }
                    l2 = "\xE2\x80\xA6" + l2;
                }
                dl->AddText({q0.x, q1.y + 31 * scale}, dim, fit_text(ImGui::GetFont(), ImGui::GetFontSize(), l1, dw).c_str());
                if (!l2.empty()) dl->AddText({q0.x, q1.y + 51 * scale}, dim, l2.c_str());
                if (clicked) { pending_path = job; request(Pending::OpenRecent); }
                ImGui::PopID();
            }
            ry += ((s.recent_jobs.size() + cols - 1) / cols) * (th + gap);
        }
        if (!message.empty()) dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), {mx, y}, dim, message.c_str(), nullptr, lw);
        ImGui::SetCursorScreenPos({mx, std::max(y + 40 * scale, ry)});
        ImGui::Dummy({1, 1});
        ImGui::End();
    }

    // ---- start screen
    void start_screen(float W, float H) {
        if (look_new()) { start_screen_kerf(W, H); return; }
        const float mh = ImGui::GetFrameHeight();  // below the menu bar, so its menus (Help, View) stay clickable
        ImGui::SetNextWindowPos({0, mh});
        ImGui::SetNextWindowSize({W, H - mh});
        ImGui::Begin("##start", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                             ImGuiWindowFlags_NoBringToFrontOnFocus);
        const float colw = std::min(W * 0.62f, 980.0f * scale);
        ImGui::SetCursorPos({(W - colw) * 0.5f, H * 0.08f});
        ImGui::BeginGroup();
        font_text(g_big, "Burin");
        ImGui::TextDisabled("Makera Z1  |  CAM with an exact drop-cutter and a safety check on every file");
        ImGui::Dummy({0, 18 * scale});
        heading("New project - what are you making?");
        ImGui::Dummy({0, 4 * scale});
        const float gap = 12 * scale, cw = (colw - 2 * gap) / 3, ch = 118 * scale;
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const int ncards = (int)JobType::COUNT, rows = (ncards + 2) / 3;
        for (int t = 0; t < ncards; ++t) {
            const JobTypeInfo& info = job_type_info((JobType)t);
            ImGui::PushID(t);
            const ImVec2 p{p0.x + (t % 3) * (cw + gap), p0.y + (t / 3) * (ch + gap)};
            ImGui::SetCursorScreenPos(p);
            ImGui::BeginDisabled(!info.available);
            bool clicked = ImGui::Button("##card", {cw, ch});
            bool hovered = ImGui::IsItemHovered();
            why_off(!info.available, std::string("card_") + info.key, std::string(info.title) + " is planned, not available yet.");
            ImGui::EndDisabled();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            if (info.available) dl->AddRect(p, {p.x + cw, p.y + ch}, ImGui::GetColorU32(hovered ? kAccentHi : kAccent), 6 * scale, 0, 2 * scale);
            ImGui::SetCursorScreenPos({p.x + 14 * scale, p.y + 12 * scale});
            ImGui::PushStyleColor(ImGuiCol_Text, info.available ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            font_text(g_bold, info.title);
            ImGui::PopStyleColor();
            if (!info.available) {
                ImGui::SetCursorScreenPos({p.x + cw - 70 * scale, p.y + 12 * scale});
                ImGui::TextColored(kWarn, "planned");
            }
            ImGui::SetCursorScreenPos({p.x + 14 * scale, p.y + 40 * scale});
            ImGui::PushTextWrapPos(p.x + cw - 14 * scale - ImGui::GetWindowPos().x);
            ImGui::TextDisabled("%s", info.blurb);
            ImGui::PopTextWrapPos();
            if (clicked) { pending_type = (JobType)t; request(Pending::NewProject); }
            ImGui::PopID();
        }
        ImGui::SetCursorScreenPos({p0.x, p0.y + rows * (ch + gap)});
        ImGui::Dummy({0, 10 * scale});
        heading("Open");
        if (ImGui::Button("Open job...", {220 * scale, 0})) request(Pending::OpenJob);
        if (!s.recent_jobs.empty()) {
            ImGui::Dummy({0, 10 * scale});
            heading("Recent jobs");
            for (size_t i = 0; i < s.recent_jobs.size(); ++i) {
                ImGui::PushID((int)i);
                std::string label = fs::path(s.recent_jobs[i]).filename().string() + "    " + fs::path(s.recent_jobs[i]).parent_path().string();
                if (ImGui::Selectable(label.c_str())) { pending_path = s.recent_jobs[i]; request(Pending::OpenRecent); }
                ImGui::PopID();
            }
        }
        if (!message.empty()) {
            ImGui::Dummy({0, 10 * scale});
            ImGui::TextDisabled("%s", message.c_str());
        }
        ImGui::EndGroup();
        ImGui::End();
    }

    const char* step_name(int i) const { return i == StepSetup && s.is_2d() ? "1  Stock & Design" : kStepNames[i]; }

    // ---- step bar
    // the new look: a band of the bench with one maple board on it, which slides to the step you are on; finished steps have a tick
    void step_bar_kerf(float y, float W, float h) {
        const Kerf& k = kerf();
        ImGui::SetNextWindowPos({0, y});
        ImGui::SetNextWindowSize({W, h});
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {0, 0});
        ImGui::Begin("##steps", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
        ImGui::PopStyleVar();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ground(dl, {0, y}, {W, y + h}, k.ground0, k.ground1);
        dl->AddLine({0, y + h - 0.5f}, {W, y + h - 0.5f}, IM_COL32(4, 8, 16, 150), 1);
        ImFont* sl = g_slab ? g_slab : ImGui::GetFont();
        const std::string type = job_type_info(s.job_type).title;
        const float x0 = 10 * scale, gap = 6 * scale, title_w = std::min(330 * scale, W * 0.25f);
        const float bw = std::min(222 * scale, (W - title_w - 2 * x0 - 3 * gap) / 4), bh = h - 14 * scale, by = y + 5 * scale;
        const float pos = glide("stepboard", (float)step);
        const bool held = ImGui::IsMouseDown(0) && ImGui::IsMouseHoveringRect({x0 + step * (bw + gap), by}, {x0 + step * (bw + gap) + bw, by + bh});
        maple_board(dl, {x0 + pos * (bw + gap), by}, {x0 + pos * (bw + gap) + bw, by + bh}, false, held, 4);
        std::fill_n(done, (int)StepCount, 2);
        for (auto& it : list_seen.empty() ? list_seen = checklist_items() : list_seen) done[it.step] = std::min(done[it.step], !it.done ? 0 : it.warn.empty() ? 2 : 1);  // as the checklist below last drew it
        if (s.result && s.result->pipe.verdict != "PASS") done[StepSimulate] = std::min(done[StepSimulate], 1);  // UNCHECKED: nothing failed, not everything could be verified
        for (int i = 0; i < StepCount; ++i) {
            const ImVec2 a{x0 + i * (bw + gap), by}, b{a.x + bw, by + bh};
            ImGui::SetCursorScreenPos(a);
            const bool tab = ImGui::InvisibleButton(step_name(i), {bw, bh});
            dev_rect("tab" + std::to_string(i + 1));
            const bool on = std::fabs(pos - i) < 0.5f;
            if (ImGui::IsItemHovered() && !on) dl->AddRectFilled(a, b, IM_COL32(255, 255, 255, 20), kSawn * scale);
            const int nv = i == StepSimulate ? violations_count() : 0;
            char nb[16] = "";
            float right = 12 * scale;
            if (nv >= 10000) std::snprintf(nb, sizeof nb, "%dk", nv / 1000);
            else if (nv > 0) std::snprintf(nb, sizeof nb, "%d", nv);
            const float ic = ImGui::GetTextLineHeight();
            if (nv > 0) right += ImGui::CalcTextSize(nb).x + ic + 12 * scale;
            else if (done[i]) right += ic + 4 * scale;
            // number and name, a little smaller when the band is narrow (big UI sizes)
            const std::string full = step_name(i), num = full.substr(0, 1), name = full.substr(3);
            float fz = 18 * scale;
            const float avail = bw - 40 * scale - right, need = sl->CalcTextSizeA(fz, 1e9f, 0, name.c_str()).x;
            if (need > avail) fz = std::max(11 * scale, fz * avail / need);
            const float cy = (a.y + b.y) / 2;
            const ImU32 c = on ? k.ink : k.band_text, cn = on ? mix_col(k.ink, k.maple, 0.25f) : k.band_dim;
            dl->AddText(sl, 23 * scale, {a.x + 14 * scale, cy - 12.5f * scale}, cn, num.c_str());
            dl->PushClipRect(a, {b.x - right + 8 * scale, b.y}, true);
            dl->AddText(sl, fz, {a.x + 35 * scale, cy - fz * 0.53f}, c, name.c_str());
            dl->PopClipRect();
            if (nv > 0) {
                const ImVec2 ts = ImGui::CalcTextSize(nb);
                const float x = b.x - ts.x - ic - 14 * scale;
                dl->AddRectFilled({x - 5 * scale, cy - ic / 2 - 3 * scale}, {b.x - 6 * scale, cy + ic / 2 + 3 * scale}, IM_COL32(150, 32, 28, 255), kSawn * scale);
                draw_icon(dl, Icon::Error, {x + ic / 2 - 1 * scale, cy}, ic * 0.9f, IM_COL32(255, 255, 255, 255));
                dl->AddText({x + ic + 2 * scale, cy - ts.y / 2}, IM_COL32(255, 255, 255, 255), nb);
            } else if (done[i]) draw_icon(dl, done[i] == 2 ? Icon::Check : Icon::Warn, {b.x - 8 * scale - ic / 2, cy}, ic * 0.95f,
                                          on ? k.ink : done[i] == 2 ? IM_COL32(116, 219, 160, 255) : IM_COL32(255, 208, 66, 255));
            tip(nv > 0 ? "Problems the safety check found (listed in step 3)." : done[i] == 2 ? "Everything in the checklist for this step is done."
                : done[i] == 1 && i == StepSimulate ? "No check failed, but some items could not be verified (listed in step 3)." : done[i] == 1 ? "Done, with a warning: see the checklist." : "");
            if (tab) {
                step = i;
                refresh_highlight();
                if (i == StepSimulate && v.has_sim()) v.show_paths = false;
            }
        }
        // the job: its mark, its name, its kind
        const float tx0 = x0 + 4 * (bw + gap) + 12 * scale, rx = W - 12 * scale;
        dl->PushClipRect({tx0, y}, {W, y + h}, true);
        float tr = rx;
        if (mark.tex) {
            const float mh_ = h - 8 * scale, mw = std::min(mh_ * mark.m.w / std::max(0.1f, mark.m.h), 92 * scale);
            draw_mark(dl, mark, {rx - mw, y + 4 * scale}, {rx, y + 4 * scale + mh_});
            ImGui::SetCursorScreenPos({rx - mw, y + 4 * scale});
            ImGui::InvisibleButton("##jobmark", {mw, mh_});
            dev_rect("job_mark");
            anchor("job_mark");
            tip("This job's mark: a contour map of its own relief, front edge at the bottom. The setup sheet's page and the start screen show the same one, "
                "so a sheet with another mark belongs to another relief. (Jobs of the same relief have the same mark.)");
            tr = rx - mw - 12 * scale;
        }
        const float nw = tr - tx0, small_px = 13.5f * scale;
        const std::string nm = fit_text(sl, 18 * scale, s.job_name.empty() ? std::string("-") : s.job_name, nw);
        dl->AddText(sl, 18 * scale, {tr - sl->CalcTextSizeA(18 * scale, 1e9f, 0, nm.c_str()).x, y + 5 * scale}, k.band_text, nm.c_str());
        dl->AddText(ImGui::GetFont(), small_px, {tr - ImGui::GetFont()->CalcTextSizeA(small_px, 1e9f, 0, type.c_str()).x, y + 26 * scale}, k.band_dim, type.c_str());
        dl->PopClipRect();
        ImGui::End();
    }
    void step_bar(float y, float W, float h) {
        if (look_new()) { step_bar_kerf(y, W, h); return; }
        ImGui::SetNextWindowPos({0, y});
        ImGui::SetNextWindowSize({W, h});
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {10 * scale, 6 * scale});
        ImGui::Begin("##steps", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
        ImGui::PopStyleVar();
        // the four tabs and the job title share the width at any UI size
        const std::string title_txt = std::string(job_type_info(s.job_type).title) + "  |  " + s.job_name;
        const float title_w = std::min(ImGui::CalcTextSize(title_txt.c_str()).x + 30 * scale, W * 0.25f);
        const float bw = std::min(210 * scale, (W - title_w - 20 * scale - 3 * 6 * scale) / 4), bh = h - 12 * scale;
        for (int i = 0; i < StepCount; ++i) {
            if (i) ImGui::SameLine(0, 6 * scale);
            bool cur = step == i;
            if (cur) {
                ImGui::PushStyleColor(ImGuiCol_Button, kAccent);
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, kAccentHi);
            }
            const int nv = i == StepSimulate ? violations_count() : 0;
            const bool tab = ImGui::Button(step_name(i), {bw, bh});
            dev_rect("tab" + std::to_string(i + 1));
            if (tab) {
                step = i;
                refresh_highlight();
                if (i == StepSimulate && v.has_sim()) v.show_paths = false;
            }
            if (cur) ImGui::PopStyleColor(2);
            if (nv > 0) {  // "3 Simulate & Check  /!\ 4"
                const ImVec2 b1 = ImGui::GetItemRectMax(), b0 = ImGui::GetItemRectMin();
                char nb[16];
                if (nv >= 10000) std::snprintf(nb, sizeof nb, "%dk", nv / 1000);  // compact, so the tab's name stays readable
                else std::snprintf(nb, sizeof nb, "%d", nv);
                const ImVec2 ts = ImGui::CalcTextSize(nb);
                const float ic = ImGui::GetTextLineHeight(), x = b1.x - ts.x - ic - 14 * scale, y = (b0.y + b1.y) / 2;
                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddRectFilled({x - 4 * scale, y - ic / 2 - 2 * scale}, {b1.x - 6 * scale, y + ic / 2 + 2 * scale}, IM_COL32(150, 40, 35, 255), 4 * scale);
                draw_icon(dl, Icon::Warn, {x + ic / 2, y}, ic * 0.85f, IM_COL32(255, 220, 120, 255));
                dl->AddText({x + ic + 2 * scale, y - ts.y / 2}, IM_COL32(255, 255, 255, 255), nb);
                tip("Problems the safety check found (listed in step 3).");
            }
        }
        ImGui::SameLine(0, 24 * scale);
        ImGui::AlignTextToFramePadding();
        ImGui::PushClipRect(ImGui::GetCursorScreenPos(), {W - 6 * scale, y + h}, true);
        ImGui::TextDisabled("%s", title_txt.c_str());
        ImGui::PopClipRect();
        ImGui::End();
    }

    // ---- step 1
    // ---- step 1 (essentials only; everything else in remembered More... / Advanced sections)
    static const char* origin_short(const z1::WorkOrigin& o) {
        static const char* c[] = {"front-left corner", "front-right corner", "back-left corner", "back-right corner", "stock centre"};
        return c[(int)o.corner];
    }
    void origin_line() {
        ImGui::AlignTextToFramePadding();
        icon_inline(Icon::Origin, pal().pill_text);
        ImGui::Text("Origin: %s, %s%s", origin_short(s.origin), s.origin.z_bed ? "bed" : "top",
                    s.against_bracket() ? " \xC2\xB7 XY from the L-bracket" : "");
        tip(s.against_bracket() ? (z1::origin_sentence(s.origin) + " The stock is against the L-bracket: X0 Y0 is set from the bracket's corner "
                                                                     "(no XY probing). UNVERIFIED until the bracket is measured.").c_str()
                                : z1::origin_sentence(s.origin).c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton("change...##origin")) ImGui::OpenPopup("##originpop");
        dev_rect("origin_change");
        anchor("origin_change");
        tip("Where X0 Y0 Z0 of the file is: a stock corner or the centre, on the stock top or on the bed.");
        ImGui::SetNextWindowSize({460 * scale, 0});  // the combos fill a fixed width (an auto-sized popup squeezes them)
        if (ImGui::BeginPopup("##originpop")) {
            origin_section();
            ImGui::EndPopup();
        }
    }
    std::string bed_summary() const {
        if (s.machine_file.empty()) return "Bed: no machine file";
        char b[160];
        double gap = 1e9;
        for (auto& z : s.machine.keepouts) {
            const double gx = std::max({z.x0 - (s.stock_x + s.L), s.stock_x - z.x1, 0.0}), gy = std::max({z.y0 - (s.stock_y + s.W), s.stock_y - z.y1, 0.0});
            gap = std::min(gap, std::hypot(gx, gy));
        }
        const z1::StockSnap sn = s.stock_snap();
        const char* where = sn == z1::StockSnap::Bracket ? "against the L-bracket" : sn == z1::StockSnap::BracketX ? "on the bracket's X arm"
                            : sn == z1::StockSnap::BracketY ? "on the bracket's Y arm" : sn == z1::StockSnap::Centre ? "centre of the bed" : nullptr;
        char at[80];
        std::snprintf(at, sizeof at, "at X%.0f Y%.0f", s.stock_x, s.stock_y);
        std::snprintf(b, sizeof b, "Bed: stock %s, sensor gap %.0f mm%s", where ? where : at, gap,
                      s.clamps.empty() ? "" : (", " + std::to_string(s.clamps.size()) + " clamp" + (s.clamps.size() > 1 ? "s" : "")).c_str());
        return b;
    }
    // a number that is 0 until it is known
    bool rotary_number(const char* label, const char* id, double& val, const char* tt, double hi = 200) {
        row_label(label);
        ImGui::SetNextItemWidth(-1);
        NumOpt o = num_unit("mm", 0, hi);
        o.live = false;
        const bool ch = number_field((std::string("##") + id).c_str(), &val, "%.2f", o);
        dev_rect(id);
        tip(tt);
        return ch;
    }
    void panel_setup_rotary() {
        bool changed = false;
        object_list();
        ImGui::Separator();
        heading("Stock on the 4th axis");
        help_marker("The bar between the chuck and the tailstock. The part is carved all the way round in its middle and stays joined to the bar by a core "
                    "at both ends, which you saw through afterwards.");
        {
            const float sp = ImGui::GetStyle().ItemSpacing.x, w = (ImGui::GetContentRegionAvail().x - sp) / 2;
            NumOpt o = num_unit("mm", 1, 2000);
            o.live = false;
            o.prefix = "L";
            ImGui::SetNextItemWidth(w);
            if (number_field("##L", &s.L, "%.1f", o)) changed = true;
            dev_rect("stock_L");
            anchor("stock_size");
            tip("The free length between the face of the chuck and the tailstock, in mm.");
            ImGui::SameLine();
            o.prefix = s.rotary.square ? "Side" : "Dia";
            ImGui::SetNextItemWidth(w);
            if (number_field("##W", &s.W, "%.2f", o)) { s.H = s.W; changed = true; }
            dev_rect("stock_W");
            tip(s.rotary.square ? "The side of the square bar, in mm." : "The bar's diameter, in mm.");
        }
        {
            const float bw = 120 * scale;
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - bw - ImGui::GetStyle().ItemSpacing.x);
            if (ImGui::BeginCombo("##mat", s.materials[s.material].c_str())) {
                for (int i = 0; i < (int)s.materials.size(); ++i)
                    if (ImGui::Selectable(s.materials[i].c_str(), i == s.material)) {
                        s.material = i;
                        for (auto& op : s.ops) s.apply_preset(op);
                    }
                ImGui::EndCombo();
            }
            dev_rect("material");
            anchor("material");
            tip("Stock material: every toolpath takes its bit's feeds for this material.");
            ImGui::SameLine();
            const int fit = blocked_button("Fit to model", {bw, 0}, !s.model_path.empty(), "Fit to model is off: add a model first (Objects).");
            dev_rect("fit_stock");
            anchor("fit_stock");
            if (fit == 1) { pending_label = "Fit stock"; s.fit_stock_to_model(); changed = true; }
            tip("The shortest and thinnest bar this model can be carved from with these bits: the part, a cut at each end for the bit, and a rest at the chuck and the tailstock.");
        }
        {
            int k = s.rotary.square;
            row_label("Shape");
            ImGui::SetNextItemWidth(-1);
            if (ImGui::Combo("##rotshape", &k, "Round bar\0Square bar\0")) { s.rotary.square = k == 1; pending_label = "Shape of the bar"; changed = true; }
            dev_rect("rot_shape");
        }
        changed |= rotary_number("Core at the ends", "rot_core", s.rotary.neck_d, "What holds the part at each end until you saw it off: its diameter. 0 = automatic (about a third of the part, 5 to 10 mm).", 60);
        if (s.scene) {
            const auto& q = s.rotary_sz;
            hint("The part is %s mm long and turns in a %s mm circle. Core %s mm, a %s mm cut at each end, %s mm of bar left at the chuck and the tailstock.", z1::fmt2(q.part_len).c_str(),
                 z1::fmt2(2 * q.part_r).c_str(), z1::fmt2(2 * q.neck_r).c_str(), z1::fmt2(q.trench).c_str(), z1::fmt2(q.stub).c_str());
            hint("Clamp a bar with %s mm free between the chuck and the tailstock.", z1::fmt2(s.L).c_str());
        }
        ImGui::Separator();
        heading("The part");
        {  // which way the part's long side runs
            const float sp = ImGui::GetStyle().ItemSpacing.x, w = (ImGui::GetContentRegionAvail().x - 2 * sp) / 3;
            const char* n[3] = {"Turn about X", "Turn about Y", "Turn about Z"};
            for (int a = 0; a < 3; ++a) {
                if (a) ImGui::SameLine();
                if (blocked_button(n[a], {w, 0}, (bool)s.scene, "Add a model first (Objects).") == 1) {
                    pending_label = std::string(n[a]) + " by 90 degrees";
                    turn90(a);
                    changed = true;
                }
                dev_rect("rot_turn" + std::to_string(a));
                tip("Turn the model a quarter turn. Its long middle line must lie along X, the way the bar lies.");
            }
            double pct = s.xf.scale * 100;
            row_label("Size %");
            ImGui::SetNextItemWidth(-1);
            NumOpt o = num_unit("%", 1, 10000);
            o.live = false;
            if (number_field("##rotscale", &pct, "%.1f", o)) { s.xf.scale = s.xf.scale_z = pct / 100; pending_label = "Size of the part"; changed = true; }
            dev_rect("rot_scale");
        }
        ImGui::Separator();
        heading("The rotary module");
        ImGui::TextColored(kWarn, "Not run on the machine yet (UNVERIFIED).");
        changed |= rotary_number("Chuck mm", "rot_chuck", s.rotary.chuck_d, "Its diameter: measure across the chuck. 0 = not measured. Until you do, no part of the bit or its holder passes over it, so the bar has to be longer.");
        changed |= rotary_number("Tailstock mm", "rot_tail", s.rotary.tail_d, "Its diameter: measure across the tailstock where it is thickest near the bar. 0 = not measured.");
        if (ImGui::Checkbox("The part turns the other way", &s.rotary.reversed)) { pending_label = "Direction of the 4th axis"; changed = true; }
        dev_rect("rot_reversed");
        tip("The rotary test file shows it. The wrong way round carves a mirror image.");
        if (ImGui::Checkbox("Direction tested on the machine", &s.rotary.direction_tested)) { pending_label = "Direction of the 4th axis"; changed = true; }
        dev_rect("rot_tested");
        tip("Tick it after the rotary test file on scrap came out as its sheet says.");
        const int tf = blocked_button("Save the rotary test file...", {-1, 0}, !s.ops.empty() && s.ops[0].tool >= 0, "It uses the first toolpath's bit: add a toolpath first.");
        dev_rect("rot_test");
        anchor("rot_test");
        tip("A small job for scrap of this size: two lines that show which way the part turns and two flats that show whether Z0 is on the axis.");
        if (tf == 1) save_rotary_test();
        if (changed) { refresh_scene(); refresh_bed(); refresh_overlay(); }
    }
    void turn90(int axis) {
        auto& o = s.xf.orient;
        double r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        const int a = (axis + 1) % 3, b = (axis + 2) % 3;
        r[a * 3 + a] = 0; r[a * 3 + b] = -1; r[b * 3 + a] = 1; r[b * 3 + b] = 0;
        double q[9];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                q[i * 3 + j] = 0;
                for (int k = 0; k < 3; ++k) q[i * 3 + j] += r[i * 3 + k] * o[k * 3 + j];
            }
        for (int i = 0; i < 9; ++i) o[i] = std::round(q[i] * 1e12) / 1e12;
    }
    void save_rotary_test() {
        try {
            std::string sheet;
            z1::Job j = s.build_job();
            const std::string g = z1::rotary_test_gcode(j, &sheet);
            j.ops.resize(1);
            const z1::GuardReport r = z1::check_rotary(j, g, nullptr, 0);
            if (r.verdict == "FAIL") { message = "The rotary test file was not made: " + (r.violations.empty() ? std::string("the check refused it") : r.violations[0].detail) + "."; return; }
            std::string p = file_dialog(true, L"Z1 G-code (*.nc)\0*.nc\0", (fs::path(s.model_path).parent_path() / "rotary_test.nc").string(), L"nc");
            if (p.empty()) return;
            fs::path fp = p;
            if (fp.extension() != ".nc") fp += ".nc";
            std::ofstream a(fp, std::ios::binary), b(fs::path(fp).replace_extension(".setup.md"), std::ios::binary);
            a << z1::gcode_file_text(g, s.gcode);
            b << sheet;
            a.close(); b.close();
            message = a.fail() || b.fail() ? "The rotary test file could not be written." : "Saved " + fp.string() + " and how to read it (.setup.md).";
        } catch (const std::exception& e) { message = e.what(); }
    }
    void panel_setup() {
        if (s.is_rotary()) { panel_setup_rotary(); return; }
        bool changed = false;
        object_list();
        if (s.is_2d() && s.design) {
            const auto& d = *s.design;
            int circles = 0, open = 0;
            for (auto& sh : d.shapes) { circles += sh.circle; open += sh.region.empty(); }
            hint("%zu shapes (%d circles, %d open paths), %.1f x %.1f mm", d.shapes.size(), circles, open, d.x1 - d.x0, d.y1 - d.y0);
        }
        ImGui::Separator();
        heading("Stock");
        help_marker("The block you carve. Fit to model sizes it to the model plus the border on every side, so a board cut by hand "
                    "(within +-2 mm) still holds the whole model. The material sets every toolpath's feeds.");
        {
            const float sp = ImGui::GetStyle().ItemSpacing.x, w = (ImGui::GetContentRegionAvail().x - 2 * sp) / 3;
            double* val[3] = {&s.L, &s.W, &s.H};
            const char* id[3] = {"##L", "##W", "##H"};
            const char* fmt[3] = {"%.1f", "%.1f", "%.2f"};
            const char* letter[3] = {"L", "W", "H"};
            const char* tt[3] = {"Stock length along X (left to right), in mm.", "Stock width along Y (front to back), in mm.",
                                 "Stock thickness (Z), in mm."};
            for (int k = 0; k < 3; ++k) {
                if (k) ImGui::SameLine();
                ImGui::SetNextItemWidth(w);
                NumOpt o = num_unit("mm", 0.1, 2000);
                o.prefix = letter[k];
                o.live = false;  // the stock changes once, when the number is finished
                if (number_field(id[k], val[k], fmt[k], o)) changed = true;
                dev_rect(std::string("stock_") + "LWH"[k]);
                if (k == 0) anchor("stock_size");
                tip(tt[k]);
            }
        }
        {
            const float bw = 120 * scale;
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - bw - ImGui::GetStyle().ItemSpacing.x);
            if (ImGui::BeginCombo("##mat", s.materials[s.material].c_str())) {
                for (int i = 0; i < (int)s.materials.size(); ++i)
                    if (ImGui::Selectable(s.materials[i].c_str(), i == s.material) || (dev_rect("mat_" + std::to_string(i)), false)) {
                        s.material = i;
                        int n = 0;
                        for (auto& op : s.ops) n += s.apply_preset(op) ? 1 : 0;
                        message = "Material " + s.materials[i] + ": presets applied to " + std::to_string(n) + " toolpath(s).";
                    }
                ImGui::EndCombo();
            }
            dev_rect("material");
            anchor("material");
            tip("Stock material: every toolpath takes its bit's feeds for this material.");
            ImGui::SameLine();
            const bool has = s.is_2d() ? !s.design_path.empty() : !s.model_path.empty();
            const int fit = blocked_button(s.is_2d() ? "Fit to design" : "Fit to model", {bw, 0}, has,
                                           s.is_2d() ? "Fit to design is off: add a design first (Objects)." : "Fit to model is off: add a model first (Objects).");
            dev_rect("fit_stock");
            anchor("fit_stock");
            if (fit == 1) {
                pending_label = "Fit stock";
                if (s.is_2d()) s.fit_stock_to_design();
                else { s.fit_stock_to_model(); s.auto_place_stock(true); }
                changed = true;
            }
            if (has)
                tip(s.is_2d() ? "Size the stock to the design plus 5 mm each side."
                              : "Size the stock to the model + the border on every side (rounded up to whole mm), model centred, 1 mm under it.");
        }
        if (!s.is_2d()) {  // the border around a relief, per axis (hand-cut tolerance, clamp room)
            auto refit = [&](const char* label) {
                if (s.model_path.empty()) return;
                pending_label = label;
                s.fit_stock_to_model();
                s.auto_place_stock(true);
                changed = true;
            };
            row_label("Border X / Y mm");
            {
                const float sp = ImGui::GetStyle().ItemSpacing.x, w = (ImGui::GetContentRegionAvail().x - sp) / 2;
                bool done = false;
                NumOpt ox = num_unit("mm"), oy = num_unit("mm");
                ox.prefix = "X";
                oy.prefix = "Y";
                ImGui::BeginDisabled(s.border_x);
                ImGui::SetNextItemWidth(w);
                slider_number("##margin_x", &s.margin_x_setting, 0, 5, "%.1f", ox, &done);
                if (done) refit("Border along X");
                dev_rect("stock_margin");
                dev_rect("stock_margin_x");
                anchor("stock_margin");
                ImGui::EndDisabled();
                tip("Stock beyond the model on the left and right (X), each side. A factory edge (a board bought to width) needs little; "
                    "a hand-cut side 2-3 mm. It is never cut. Changing it fits the stock again.");
                ImGui::SameLine();
                ImGui::BeginDisabled(s.border_y);
                ImGui::SetNextItemWidth(w);
                slider_number("##margin_y", &s.margin_y_setting, 0, 5, "%.1f", oy, &done);
                if (done) refit("Border along Y");
                dev_rect("stock_margin_y");
                ImGui::EndDisabled();
                tip("Stock beyond the model at the front and back (Y), each side. It is never cut.");
            }
            row_label("Model has its own border");
            {
                bool bx = s.border_x, by = s.border_y;
                if (ImGui::Checkbox("X##bx", &bx)) { s.border_x = bx; refit(bx ? "Model has its own border in X" : "Border along X"); }
                dev_rect("border_x");
                anchor("model_border");
                tip("The model already has a border (a sloped rim) along X: no extra stock on the left and right.");
                ImGui::SameLine();
                if (ImGui::Checkbox("Y##by", &by)) { s.border_y = by; refit(by ? "Model has its own border in Y" : "Border along Y"); }
                dev_rect("border_y");
                tip("The model already has a border along Y: no extra stock at the front and back.");
            }
            if (!s.is_two()) row_label("Hand-cut sides");
            if (!s.is_two()) {
                bool hx = s.handcut_x, hy = s.handcut_y;
                if (ImGui::Checkbox("Width (X)##hx", &hx)) { s.handcut_x = hx; pending_label = "Hand-cut sides"; changed = true; }
                dev_rect("handcut_x");
                anchor("handcut_sides");
                tip("Ticked: you cut the width yourself, so it may be off by up to 2 mm (checked). Unticked: a factory edge, exact.");
                ImGui::SameLine();
                if (ImGui::Checkbox("Length (Y)##hy", &hy)) { s.handcut_y = hy; pending_label = "Hand-cut sides"; changed = true; }
                dev_rect("handcut_y");
                tip("Ticked: you cut the length yourself (checked for +-2 mm). Unticked: a factory edge.");
            }
            if (!s.model_path.empty()) {
                const double mx = s.margin_now_x(), my = s.margin_now_y();
                const char* tol = s.is_two() ? "Then measure it and type its real size here." : s.handcut_x && s.handcut_y ? "Anything within +-2 mm works."
                                  : s.handcut_y          ? "Cut the length within +-2 mm; the width is the board's factory edge."
                                  : s.handcut_x          ? "Cut the width within +-2 mm; the length is a factory edge."
                                                         : "Both sides are factory edges.";
                if (std::isfinite(mx) && std::isfinite(my))
                    hint("Cut your stock to %s x %s mm (the model + %s mm each side in X, %s mm in Y), %s mm thick. %s", z1::fmt2(s.L).c_str(),
                         z1::fmt2(s.W).c_str(), z1::fmt2(mx).c_str(), z1::fmt2(my).c_str(), z1::fmt2(s.H).c_str(), tol);
                else
                    hint("Cut your stock to %s x %s x %s mm (set by hand; Fit to model adds the border).", z1::fmt2(s.L).c_str(), z1::fmt2(s.W).c_str(),
                         z1::fmt2(s.H).c_str());
            }
        }
        {  // the L-bracket is opt-in, visible here
            bool on = s.bracket_on;
            const bool can = s.machine.bracket.defined && !s.machine_file.empty();
            ImGui::BeginDisabled(!can);
            if (ImGui::Checkbox("L-bracket on the bed", &on)) {
                const bool was = s.against_bracket();
                s.bracket_on = on;
                pending_label = on ? "Put the L-bracket on the bed" : "Take the L-bracket off the bed";
                if (on) s.snap_stock(z1::StockSnap::Bracket);
                else if (!s.bed_problems().empty() || was) s.snap_stock(z1::StockSnap::Centre);
                after_stock_moved(was);
                refresh_bed();
                refresh_overlay();
            }
            dev_rect("bracket_on");
            anchor("bracket_on");
            ImGui::EndDisabled();
            tip(can ? "Makera's L-bracket at the front-left of the bed (measured: 100 x 15 mm arms, 4.94 mm thick). Off (the default): it is "
                      "not drawn or checked and the stock sits in the middle of the bed. On: push the stock into its corner; the guard keeps every "
                      "move clear of it."
                    : "The L-bracket is off: the machine file has no bracket.");
        }
        ImGui::Separator();
        if (!s.is_2d()) {
            if (s.is_two()) two_sided_section(changed);
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(s.is_two() ? "Model" : "Placement");
            ImGui::SameLine();
            const float bw = 90 * scale;
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - bw - ImGui::GetStyle().ItemSpacing.x);
            if (s.is_two()) ImGui::Dummy({ImGui::GetContentRegionAvail().x - bw - ImGui::GetStyle().ItemSpacing.x, 0});
            else if (ImGui::Combo("##place", &s.placement, "Top flush with stock top\0Centred (like Makera Studio)\0STL coordinates\0Dropped to the stock floor\0"))
                changed = true;
            anchor("placement");
            if (!s.is_two()) tip("How deep the model sits in the stock: top flush (default), centred, its own coordinates, or on the stock floor.");
            ImGui::SameLine();
            if (blocked_button("Lay flat", {bw, 0}, (bool)s.scene, "Lay flat is off: add a model first (Objects).") == 1) {
                auto f = current_faces(1);
                if (!f.empty()) { pending_label = "Lay flat"; lay_flat(f[0]); message = "Laid flat on its largest flat face."; }
                else message = "No flat face found.";
            }
            anchor("lay_flat");
            if (s.scene) tip("Put the model on its largest flat face (or on its feet). F in the view picks any face.");
            if (more_section("More placement...###moreplace", "more_place")) placement_section(changed);
        } else {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted("Design");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(-1);
            if (ImGui::Combo("##dplace", &s.design_placement, "Centred on the stock\0SVG origin at the front-left corner\0")) changed = true;
            tip("Where the drawing sits on the stock.");
        }
        ImGui::Separator();
        origin_line();
        if (changed) { refresh_scene(); refresh_bed(); refresh_overlay(); }
        const std::string bh = bed_summary() + "###morebed";
        if (more_section(bh.c_str(), "more_bed")) panel_bed();
    }

    // stock position on the Z1 bed + keep-outs (tool-length sensor)
    void panel_bed() {
        if (s.machine_file.empty()) {
            ImGui::TextColored(kBad, "No machine file: keep-outs are not checked.");
            if (!s.machine_error.empty()) ImGui::TextWrapped("%s", s.machine_error.c_str());
            return;
        }
        const auto& M = s.machine;
        bool moved = false;
        // map: bed seen from above, back at the top
        // the map shows the bed plate and the machine's reach round it (the reach starts 2.83 mm behind the plate's
        // front edge and ends beyond its back and right edges), with room for a board that overhangs the plate
        const z1::ReachRect RR = z1::machine_reach(M);
        const double vx0 = std::min(-8.0, RR.x0 - 5), vx1 = std::max(M.bed_x + 8, RR.x1 + 5);
        const double vy0 = std::min(-8.0, RR.y0 - 5), vy1 = std::max(M.bed_y + 8, RR.y1 + 5);
        const float w = ImGui::GetContentRegionAvail().x;
        const float k = w / (float)(vx1 - vx0), h = (float)(vy1 - vy0) * k;
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("##bedmap", {w, h});
        anchor("bedmap");
        bedmap_p = {p.x + (float)(-vx0) * k, p.y + h + (float)vy0 * k};  // bed (0, 0) on screen, and pixels per mm (self-tests)
        bedmap_k = k;
        if (ImGui::IsItemActivated()) {
            drag_x0 = s.stock_x; drag_y0 = s.stock_y;
            drag_was_against = s.against_bracket();
            // a click on a clamp drags that clamp instead of the stock; on the Z-probe dot, the probe point
            const ImVec2 mp = ImGui::GetMousePos();
            const double bx = vx0 + (mp.x - p.x) / k, by = vy0 + (p.y + h - mp.y) / k;
            drag_clamp = -1;
            drag_zpoint = false;
            if (plan_shown.have_z && !s.origin.z_bed &&
                std::hypot(bx - (s.stock_x + plan_shown.z_point.x), by - (s.stock_y + plan_shown.z_point.y)) * k < 7 * scale) {
                drag_zpoint = true;
                drag_x0 = plan_shown.z_point.x;
                drag_y0 = plan_shown.z_point.y;
            }
            for (int i = (int)s.clamps.size() - 1; i >= 0 && !drag_zpoint; --i)
                if (bx >= s.clamps[i].x0 && bx <= s.clamps[i].x1 && by >= s.clamps[i].y0 && by <= s.clamps[i].y1) {
                    drag_clamp = i;
                    sel_clamp = i;
                    drag_x0 = s.clamps[i].x0;
                    drag_y0 = s.clamps[i].y0;
                    break;
                }
        }
        if (ImGui::IsItemActive()) {
            ImVec2 d = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left, 0);
            double nx = std::round(drag_x0 + d.x / k), ny = std::round(drag_y0 - d.y / k);
            if (drag_zpoint) {  // the Z-probe point, on the stock top (stock frame, 0.5 mm steps)
                const double zx = std::clamp(std::round((drag_x0 + d.x / k) * 2) / 2, 0.0, s.L);
                const double zy = std::clamp(std::round((drag_y0 - d.y / k) * 2) / 2, 0.0, s.W);
                if (s.routines.z_point_mode != 2 || zx != s.routines.z_x || zy != s.routines.z_y) {
                    s.routines.z_point_mode = 2;
                    s.routines.z_x = zx;
                    s.routines.z_y = zy;
                    pending_label = "Move the Z probe point";
                    refresh_overlay();
                }
            } else if (drag_clamp >= 0 && drag_clamp < (int)s.clamps.size()) {
                auto& c = s.clamps[drag_clamp];
                const double cw = c.x1 - c.x0, chh = c.y1 - c.y0;
                if (nx != c.x0 || ny != c.y0) { c.x0 = nx; c.y0 = ny; c.x1 = nx + cw; c.y1 = ny + chh; moved = true; }
            } else {
                // snapping: the bracket faces, the bed edges and centre, a 5 mm grid; never onto the bracket
                double fx = drag_x0 + d.x / k, fy = drag_y0 - d.y / k;
                // against the plate's front edge -> the front-edge rule (4 mm back), with a note
                bool front_snapped = false;
                z1::snap_stock_drag(M, s.bracket_on && M.bracket.defined, s.L, s.W, fx, fy, 5.0, 2.5, s.front_snap ? z1::front_rule(M) : 0.0,
                                    &front_snapped);
                if (front_snapped) drag_front_note = true;
                // the board may overhang the plate; its middle stays on it
                nx = std::clamp(std::round(fx * 10) / 10, -s.L / 2, M.bed_x - s.L / 2);
                ny = std::clamp(std::round(fy * 10) / 10, -s.W / 2, M.bed_y - s.W / 2);
                if (nx != s.stock_x || ny != s.stock_y) { s.stock_x = nx; s.stock_y = ny; moved = true; }
                ImGui::SetTooltip("X %.1f  Y %.1f%s%s", s.stock_x, s.stock_y, s.against_bracket() ? "  against the L-bracket" : "",
                                  front_snapped ? "\nSnapped back from the plate's front edge: the machine can't reach the front of the plate" : "");
            }
        }
        if (ImGui::IsItemDeactivated()) {
            after_stock_moved(drag_was_against);
            if (drag_front_note) {
                front_note = "Snapped " + z1::fmt2(z1::front_rule(M)) + " mm back from the plate's front edge: the machine can't reach the plate's front " +
                             z1::fmt2(z1::machine_reach(M).y0) + " mm (+ " + z1::fmt2(M.reach.plate_tol) + " mm for a board placed by eye).";
                drag_front_note = false;
            }
        }
        if (ImGui::IsItemActivated()) { drag_front_note = false; front_note.clear(); s.fit_note.clear(); }
        if (ImGui::IsItemHovered() && !ImGui::IsItemActive())
            ImGui::SetTooltip("Drag to move the stock (it snaps to the L-bracket, the bed edges and a 5 mm grid), a clamp, or the cyan Z-probe dot");
        ImDrawList* dl = ImGui::GetWindowDrawList();
        auto P = [&](double bx, double by) { return ImVec2{p.x + (float)(bx - vx0) * k, p.y + h - (float)(by - vy0) * k}; };
        const Palette& PL = pal();
        const bool K = look_new();
        if (K) {  // a pocket with the bed plate lying in it
            pocket(dl, p, {p.x + w, p.y + h}, kerf().pocket);
            board(dl, P(0, M.bed_y), P(M.bed_x, 0), PL.map_bg, kerf().edge, false, 2);
        } else dl->AddRectFilled(p, {p.x + w, p.y + h}, PL.map_bg, 4 * scale);
        for (int i = 10; i < (int)M.bed_x; i += 10)
            dl->AddLine(P(i, 0), P(i, M.bed_y), i % 50 ? PL.map_grid : PL.map_grid_major);
        for (int j = 10; j < (int)M.bed_y; j += 10)
            dl->AddLine(P(0, j), P(M.bed_x, j), j % 50 ? PL.map_grid : PL.map_grid_major);
        dl->AddRect(P(0, M.bed_y), P(M.bed_x, 0), PL.map_grid_major, 0, 0, 1.5f * scale);  // the bed plate
        // out of the machine's reach (tool centre) = red; the reach outline
        const ImU32 kOutReach = PL.light ? IM_COL32(215, 45, 35, 60) : IM_COL32(230, 55, 45, 70);
        auto shade_out = [&](double x0, double y0, double x1, double y1, ImU32 col) {  // the part of [x0,x1]x[y0,y1] outside the reach
            auto box = [&](double a0, double b0, double a1, double b1) {
                a0 = std::max(a0, x0); b0 = std::max(b0, y0); a1 = std::min(a1, x1); b1 = std::min(b1, y1);
                if (a1 > a0 && b1 > b0) dl->AddRectFilled(P(a0, b1), P(a1, b0), col);
            };
            box(-1e9, -1e9, RR.x0, 1e9);
            box(RR.x1, -1e9, 1e9, 1e9);
            box(RR.x0, -1e9, RR.x1, RR.y0);
            box(RR.x0, RR.y1, RR.x1, 1e9);
        };
        shade_out(vx0, vy0, vx1, vy1, kOutReach);
        {  // the plate's front strip: unreachable (2.83 mm) + the estimate tolerance = the front-edge rule (4 mm)
            const double fr = z1::front_rule(M);
            const ImU32 hatch = PL.light ? IM_COL32(200, 40, 30, 120) : IM_COL32(240, 90, 70, 130);
            dl->AddRectFilled(P(0, fr), P(M.bed_x, 0), PL.light ? IM_COL32(215, 45, 35, 40) : IM_COL32(230, 55, 45, 45));
            const ImVec2 a = P(0, fr), b = P(M.bed_x, 0);
            dl->PushClipRect(a, b, true);
            for (float x = a.x - (b.y - a.y); x < b.x; x += 6 * scale) dl->AddLine({x, b.y}, {x + (b.y - a.y), a.y}, hatch, 1.0f * scale);
            dl->PopClipRect();
            dl->AddLine(P(0, fr), P(M.bed_x, fr), hatch, 1.2f * scale);
        }
        const ImU32 kReachLine = PL.light ? IM_COL32(20, 140, 70, 255) : IM_COL32(90, 215, 130, 255);
        auto fixed = [&] {  // the reach, the bracket and the sensor: under Classic's see-through stock, over the new look's board
        dl->AddRect(P(RR.x0, RR.y1), P(RR.x1, RR.y0), kReachLine, 0, 0, 1.3f * scale);
        const double rtol = z1::reach_tol(M, s.against_bracket());
        if (rtol > 0)  // the reach kept back for a board placed by the plate's edges
            dl->AddRect(P(RR.x0 + rtol, RR.y1 - rtol), P(RR.x1 - rtol, RR.y0 + rtol), (kReachLine & 0x00FFFFFF) | 0x70000000, 0, 0, 1.0f * scale);
        {
            const char* lbl = "reach";
            dl->AddText({P(RR.x1, RR.y0).x - ImGui::CalcTextSize(lbl).x - 3 * scale, P(RR.x1, RR.y0).y - ImGui::GetTextLineHeight() - 1 * scale},
                        kReachLine, lbl);
        }
        if (s.bracket_on && M.bracket.defined)  // the L-bracket (Makera's anchor), grey
            for (auto& z : z1::bracket_keepouts(M.bracket)) {
                dl->AddRectFilled(P(z.x0, z.y1), P(z.x1, z.y0), PL.light ? IM_COL32(150, 154, 164, 230) : IM_COL32(150, 155, 165, 200));
                dl->AddRect(P(z.x0, z.y1), P(z.x1, z.y0), PL.light ? IM_COL32(60, 64, 74, 255) : IM_COL32(205, 210, 220, 255), 0, 0, 1.2f * scale);
            }
        if (s.bracket_on && M.bracket.defined) {
            const ImVec2 c = P(M.bracket.x0 + M.bracket.arm_x * 0.55, M.bracket.y0 + M.bracket.width / 2);
            const char* lbl = M.bracket.measured ? "L-bracket" : "L-bracket (UNVERIFIED)";
            ImVec2 ts = ImGui::CalcTextSize(lbl);
            dl->AddText({c.x - ts.x / 2, c.y - ts.y / 2}, IM_COL32(25, 25, 30, 255), lbl);
        }
        for (auto& z : M.keepouts) {
            dl->AddRectFilled(P(z.x0, z.y1), P(z.x1, z.y0), look_new() ? IM_COL32(160, 42, 36, 255) : IM_COL32(200, 55, 45, 150));  // solid: the word on it reads in both themes
            dl->AddRect(P(z.x0, z.y1), P(z.x1, z.y0), IM_COL32(240, 80, 60, 255), 0, 0, 1.5f * scale);
            ImVec2 c = P((z.x0 + z.x1) / 2, (z.y0 + z.y1) / 2);
            const char* lbl = "sensor";
            ImVec2 ts = ImGui::CalcTextSize(lbl);
            dl->AddText({c.x - ts.x / 2, c.y - ts.y / 2}, look_new() ? IM_COL32(255, 255, 255, 255) : IM_COL32(255, 230, 220, 255), lbl);
        }
        };
        const auto probs = s.bed_problems();
        if (!K) fixed();
        // the model's (or design's) footprint on the stock, so the map and the 3D view agree
        {
            double fx0 = 0, fy0 = 0, fx1 = 0, fy1 = 0;
            bool have = false;
            if (!s.is_2d() && s.scene) { fx0 = s.scene->fx0; fy0 = s.scene->fy0; fx1 = s.scene->fx1; fy1 = s.scene->fy1; have = true; }
            if (s.is_2d() && s.design) { fx0 = s.design->x0; fy0 = s.design->y0; fx1 = s.design->x1; fy1 = s.design->y1; have = true; }
            if (have) {
                const bool out = fx0 < -0.01 || fy0 < -0.01 || fx1 > s.L + 0.01 || fy1 > s.W + 0.01;
                ImU32 c = out ? IM_COL32(240, 90, 60, 255) : IM_COL32(120, 180, 240, 255);
                if (K) { map_foot = {P(s.stock_x + fx0, s.stock_y + fy1), P(s.stock_x + fx1, s.stock_y + fy0), out, true}; }
                else {
                dl->AddRectFilled(P(s.stock_x + fx0, s.stock_y + fy1), P(s.stock_x + fx1, s.stock_y + fy0), out ? IM_COL32(240, 90, 60, 50) : IM_COL32(120, 180, 240, 40));
                dl->AddRect(P(s.stock_x + fx0, s.stock_y + fy1), P(s.stock_x + fx1, s.stock_y + fy0), c, 0, 0, 1.5f * scale);
                }
            }
        }
        if (K) {  // the board in its own material, with the job's mark where the model is: which way round it lies is plain to see
            const StockLook sl = stock_look(s.materials.empty() ? std::string() : s.materials[std::clamp(s.material, 0, (int)s.materials.size() - 1)]);
            const ImVec2 a = P(s.stock_x, s.stock_y + s.W), b = P(s.stock_x + s.L, s.stock_y);
            const ImU32 face = ImGui::ColorConvertFloat4ToU32({sl.base.x, sl.base.y, sl.base.z, 0.93f}), rim = ImGui::ColorConvertFloat4ToU32({sl.dark.x * 0.7f, sl.dark.y * 0.7f, sl.dark.z * 0.7f, 1});
            dl->AddRectFilled({a.x + 2 * scale, a.y + 3 * scale}, {b.x + 3 * scale, b.y + 4 * scale}, IM_COL32(4, 8, 16, 90), kSawn * scale);
            dl->AddRectFilled(a, b, face, 1 * scale);
            if (map_foot.have) {
                if (!map_foot.out) {
                    const ImU32 lc = (rim & 0x00FFFFFF) | 0xB4000000;
                    const float mw = map_foot.b.x - map_foot.a.x, mh_ = map_foot.b.y - map_foot.a.y;
                    std::vector<ImVec2> q;
                    for (auto& l : mark.lines) {
                        q.clear();
                        for (auto& u : l.p) q.push_back({map_foot.a.x + u[0] * mw, map_foot.b.y - u[1] * mh_});
                        dl->AddPolyline(q.data(), (int)q.size(), lc, 0, 1.0f * scale);
                    }
                }
                if (map_foot.out) dl->AddRectFilled(map_foot.a, map_foot.b, IM_COL32(215, 40, 30, 70));
                dl->AddRect(map_foot.a, map_foot.b, map_foot.out ? IM_COL32(190, 30, 24, 255) : rim, 0, 0, (map_foot.out ? 2.0f : 1.0f) * scale);
                map_foot.have = false;
            }
            if (!probs.empty()) dl->AddRectFilled(a, b, IM_COL32(225, 40, 32, 110));
            dl->AddRect(a, b, probs.empty() ? rim : IM_COL32(190, 24, 20, 255), 1 * scale, 0, (probs.empty() ? 1.5f : 2.5f) * scale);
        } else {
        ImU32 sc = probs.empty() ? IM_COL32(237, 107, 33, 120) : IM_COL32(240, 60, 50, 140);
        dl->AddRectFilled(P(s.stock_x, s.stock_y + s.W), P(s.stock_x + s.L, s.stock_y), sc);
        dl->AddRect(P(s.stock_x, s.stock_y + s.W), P(s.stock_x + s.L, s.stock_y), IM_COL32(255, 150, 80, 255), 0, 0, 1.5f * scale);
        }
        shade_out(s.stock_x, s.stock_y, s.stock_x + s.L, s.stock_y + s.W, IM_COL32(235, 35, 30, 175));  // board out of reach
        if (K) fixed();
        // the calculated file's path box (Makera's margin scan), when it is for this placement
        if (s.result && s.result->external.empty() && s.result->pipe.guard.app.ran && std::fabs(s.result->job.stock_x - s.stock_x) < 1e-9 &&
            std::fabs(s.result->job.stock_y - s.stock_y) < 1e-9) {
            const auto& A = s.result->pipe.guard.app;
            const double a0 = s.stock_x + A.px0, b0 = s.stock_y + A.py0, a1 = s.stock_x + A.px1, b1 = s.stock_y + A.py1;
            dl->AddRect(P(a0, b1), P(a1, b0), PL.light ? IM_COL32(40, 40, 46, 220) : IM_COL32(240, 240, 240, 200), 0, 0, 1.0f * scale);
            if (!A.scan_ok) shade_out(a0, b0, a1, b1, IM_COL32(255, 20, 20, 220));
        }
        // clamps (manual rectangles)
        for (size_t i = 0; i < s.clamps.size(); ++i) {
            const auto& c = s.clamps[i];
            dl->AddRectFilled(P(c.x0, c.y1), P(c.x1, c.y0), K ? IM_COL32(44, 66, 168, 235) : IM_COL32(60, 90, 230, 150));
            dl->AddRect(P(c.x0, c.y1), P(c.x1, c.y0), (int)i == sel_clamp ? IM_COL32(255, 255, 255, 255) : IM_COL32(120, 150, 255, 255), 0, 0,
                        1.5f * scale);
            ImVec2 cc = P((c.x0 + c.x1) / 2, (c.y0 + c.y1) / 2);
            const char* lbl = "clamp";
            ImVec2 ts = ImGui::CalcTextSize(lbl);
            dl->AddText({cc.x - ts.x / 2, cc.y - ts.y / 2}, IM_COL32(230, 235, 255, 255), lbl);
        }
        // routine points on the map: XY probe (green), Z probe (cyan), leveling grid (white), trace (orange)
        {
            auto B = [&](const z1::V3& q) { return P(s.stock_x + q.x, s.stock_y + q.y); };
            const ImU32 xyc = PL.light ? IM_COL32(10, 140, 60, 255) : IM_COL32(60, 240, 110, 255);
            for (size_t i = 1; i < plan_shown.xy_touch.size(); ++i) dl->AddCircleFilled(B(plan_shown.xy_touch[i]), 2.5f * scale, xyc);
            if (plan_shown.have_xy) dl->AddCircle(B(plan_shown.xy_start), 3.5f * scale, xyc, 0, 1.5f * scale);
            if (plan_shown.have_z) {
                dl->AddCircleFilled(B(plan_shown.z_point), 4.0f * scale, PL.light ? IM_COL32(0, 130, 200, 255) : IM_COL32(60, 210, 255, 255));
                dl->AddCircle(B(plan_shown.z_point), 6.0f * scale, IM_COL32(20, 20, 20, 255), 0, 1.2f * scale);
                if (plan_shown.z_moved) dl->AddCircle(B(plan_shown.z_wanted), 4.0f * scale, IM_COL32(60, 210, 255, 160), 0, 1.0f * scale);
            }
            for (auto& g : plan_shown.grid) dl->AddCircleFilled(B(g), 1.6f * scale, PL.light ? IM_COL32(60, 60, 66, 220) : IM_COL32(235, 235, 235, 220));
            if (plan_shown.have_trace)
                dl->AddRect(B({plan_shown.ex0, plan_shown.ey1, 0}), B({plan_shown.ex1, plan_shown.ey0, 0}), IM_COL32(255, 150, 40, 255), 0, 0, 1.0f * scale);
        }
        // the work origin
        {
            const z1::V3 o = z1::origin_in_stock(s.origin, s.L, s.W, s.H);
            const ImVec2 op = P(s.stock_x + o.x, s.stock_y + o.y);
            dl->AddCircleFilled(op, 4.0f * scale, IM_COL32(255, 220, 40, 255));
            dl->AddCircle(op, 6.0f * scale, IM_COL32(20, 20, 20, 255), 0, 1.5f * scale);
        }
        {  // the strip's label, drawn last (a board near the front would cover it), under the plate's front edge
            const char* lbl = "machine can't reach";
            const ImVec2 ts = ImGui::CalcTextSize(lbl);
            const ImVec2 c = P(M.bed_x - 2, 0);
            const ImVec2 a{c.x - ts.x - 4 * scale, c.y + 1 * scale};
            dl->AddRectFilled({a.x - 3 * scale, a.y}, {a.x + ts.x + 3 * scale, a.y + ts.y}, PL.map_bg, 2 * scale);
            dl->AddRect({a.x - 3 * scale, a.y}, {a.x + ts.x + 3 * scale, a.y + ts.y}, PL.light ? IM_COL32(200, 40, 30, 200) : IM_COL32(240, 90, 70, 200),
                        2 * scale);
            dl->AddText(a, PL.light ? IM_COL32(170, 30, 25, 255) : IM_COL32(255, 140, 120, 255), lbl);
        }
        dl->AddText({p.x + 4 * scale, p.y + h - ImGui::GetTextLineHeight() - 2 * scale}, PL.map_text, "front");
        dl->AddText({p.x + 4 * scale, p.y + 2 * scale}, PL.map_text, "back");
        {
            const bool was = s.against_bracket();
            row_label("Stock X on bed mm");
            number_field("##sx", &s.stock_x, "%.1f");
            dev_rect("stock_x");
            tip("The stock's front-left corner, from the front-left corner of the bed plate (X to the right).");
            if (ImGui::IsItemDeactivatedAfterEdit()) { moved = true; after_stock_moved(was); }
            row_label("Stock Y on bed mm");
            number_field("##sy", &s.stock_y, "%.1f");
            dev_rect("stock_y");
            tip("The stock's front-left corner, from the front-left corner of the bed plate (Y to the back).");
            if (ImGui::IsItemDeactivatedAfterEdit()) { moved = true; after_stock_moved(was); }
        }
        {  // how sure the placement is
            const z1::PlaceCert pc = s.place_cert();
            const ImVec4 col = pc == z1::PlaceCert::Eye ? kWarn : kOk;
            icon_inline(pc == z1::PlaceCert::Eye ? Icon::Warn : Icon::Ok, ImGui::GetColorU32(col));
            ImGui::PushStyleColor(ImGuiCol_Text, col);
            if (pc == z1::PlaceCert::Bracket)
                ImGui::TextWrapped("Placement: against the L-bracket: exact (the reach is measured from the bracket's corner).");
            else if (pc == z1::PlaceCert::Machine)
                ImGui::TextWrapped("Placement: origin from the machine ($#: G54 X %.3f, Y %.3f): exact.", s.machine_origin.g54[0], s.machine_origin.g54[1]);
            else
                ImGui::TextWrapped("Placement: by eye: an estimate (%s mm of reach kept in hand). %s", z1::fmt2(M.reach.plate_tol).c_str(),
                                   z1::front_rule_line(M).c_str());
            ImGui::PopStyleColor();
            dev_rect("place_cert");
            tip(pc == z1::PlaceCert::Eye
                    ? "Where the board sits is a guess (the spoilboard has no marks). Out of reach is a warning, not a refusal: the machine's own "
                      "soft limit stops a move it cannot reach. Snap to bracket makes it exact."
                    : pc == z1::PlaceCert::Bracket ? "The board is in the bracket's corner: anchor 1, what the soft limits use. Out of reach is refused."
                                                   : "The work origin pasted from the machine ($#, in Export > Resume a pass). Out of reach is refused.");
            if (pc == z1::PlaceCert::Machine) {
                ImGui::SameLine();
                if (ImGui::SmallButton("Forget it##mo")) { s.use_machine_origin = false; pending_label = "Forget the machine's origin"; }
                tip("Back to the board's position on the plate (the origin read from the machine stays in the job, unused).");
            }
            if (!front_note.empty()) {
                ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
                ImGui::TextWrapped("%s", front_note.c_str());
                ImGui::PopStyleColor();
                dev_rect("front_note");
            }
        }
        {  // the machine's reach, the board's edges against it, the origin as Makera's app takes it
            ImGui::TextWrapped("Reach (tool centre): X %.2f to %.2f, Y %.2f to %.2f on the plate.", RR.x0, RR.x1, RR.y0, RR.y1);
            dev_rect("reach_line");
            tip(("Where the machine can move the tool centre before its soft limits halt it. Source: " + z1::reach_source_label(M) +
                 ". Red on the map: out of reach. Machine > Calibrate reach measures it.").c_str());
            const double sl = s.stock_x - RR.x0, sf = s.stock_y - RR.y0, sr = RR.x1 - (s.stock_x + s.L), sb = RR.y1 - (s.stock_y + s.W);
            std::string out;
            char b[160];
            auto side = [&](double v, const char* nm) {
                if (v >= -1e-6) return;
                std::snprintf(b, sizeof b, "%sthe %s %.1f mm", out.empty() ? "" : ", ", nm, -v);
                out += b;
            };
            side(sl, "left");
            side(sf, "front");
            side(sr, "right");
            side(sb, "back");
            if (!out.empty()) {
                ImGui::TextColored(kWarn, "Board edge out of reach: %s. Never probe or scan there.", out.c_str());
                dev_rect("board_out");
                tip("Auto Z at that edge, or a scan of the board's outline, halts the machine. The file itself is "
                    "checked in step 3: its moves, Makera's Auto Z point and margin-scan box must be in reach.");
            }
            double ox = 0, oy = 0;
            s.origin_anchor_offset(ox, oy);
            if (s.against_bracket())
                ImGui::TextColored(kOk, "Makera's app: Set Stock Anchor1, Set Origin Anchor1 %s / %s", z1::fmt2(ox).c_str(), z1::fmt2(oy).c_str());
            else
                ImGui::TextWrapped("Makera's app: Set Origin \xE2\x86\x92 Anchor1, X offset %s, Y offset %s (never \"Current Pos\")",
                                   z1::fmt2(ox).c_str(), z1::fmt2(oy).c_str());
            dev_rect("anchor_offset");
            tip("The work origin as an offset from anchor 1 (the L-bracket's inside corner), to type into Makera's app. Jogging to the board's "
                "corner can halt the machine when that corner is out of reach.");
        }
        hint(s.bracket_on ? "L-bracket: on (Stock section). Snap to bracket puts the stock in its corner: the reach is then exact."
                          : "L-bracket: off. Snap to bracket puts it on the bed and the stock in its corner.");
        {
            const float bw = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
            const bool br = s.bracket_on && M.bracket.defined;
            const std::string off = "Off: tick 'L-bracket on the bed' in the Stock section first.";
            if (br) {
                if (blocked_button("Snap to bracket", {bw, 0}, br, off) == 1) snap_to(z1::StockSnap::Bracket);
                dev_rect("snap_bracket");
                tip("Stock's front-left corner in the bracket's inside corner (anchor 1). The default placement: the machine's reach is "
                    "referenced to that corner, and Makera's app sets the origin at Anchor1 0 / 0.");
                ImGui::SameLine();
                if (ImGui::Button("Centre of the bed", {bw, 0})) snap_to(z1::StockSnap::Centre);
                dev_rect("snap_centre");
                tip("Stock in the middle of the bed plate.");
                if (blocked_button("Bracket's X arm only", {bw, 0}, br, off) == 1) snap_to(z1::StockSnap::BracketX);
                dev_rect("snap_xarm");
                tip("Front face against the bracket's X arm; keeps the stock's X position.");
                ImGui::SameLine();
                if (blocked_button("Bracket's Y arm only", {bw, 0}, br, off) == 1) snap_to(z1::StockSnap::BracketY);
                dev_rect("snap_yarm");
                tip("Left face against the bracket's Y arm; keeps the stock's Y position.");
            } else {
                if (M.bracket.defined && ImGui::Button("Snap to bracket##nb", {bw, 0})) {  // puts the bracket on too
                    s.bracket_on = true;
                    refresh_bed();
                    snap_to(z1::StockSnap::Bracket);
                    pending_label = "Snap to bracket";
                }
                dev_rect("snap_bracket");
                tip("Puts the L-bracket on the bed and the stock's front-left corner in its inside corner (anchor 1).");
                if (M.bracket.defined) ImGui::SameLine();
                if (ImGui::Button("Centre of the bed##nb", {M.bracket.defined ? bw : -1, 0})) snap_to(z1::StockSnap::Centre);
                dev_rect("snap_centre");
                tip("Stock in the middle of the bed plate.");
            }
        }
        hint("Yellow dot: the work origin. Grey: L-bracket. Green line: the machine's reach (tool centre); red: out of reach. White box: "
             "the calculated path box (Makera's margin scan). Cyan: Z probe. Blue: clamps. Measured from the bed plate's front-left corner.");
        // clamps
        const bool clamps_open = ImGui::TreeNodeEx("Clamps (keep-outs)", ImGuiTreeNodeFlags_DefaultOpen);
        anchor("clamps");
        if (clamps_open) {
            const bool add_clamp = ImGui::Button("+ Add clamp");
            dev_rect("add_clamp");
            if (add_clamp) {
                // the measured clamp bar (65.08 x 18 mm), across the stock's left edge, on top of the stock: its top is
                // the stock + 5.07 mm bar + 6 mm screw head (ASSUMED)
                const auto& CS = s.machine.clamp;
                z1::KeepOut c;
                c.id = "clamp" + std::to_string(s.clamps.size() + 1);
                c.name = c.id;
                c.x0 = std::max(0.0, s.stock_x - CS.length + 8); c.x1 = c.x0 + CS.length;
                c.y0 = s.stock_y + s.W / 2 - CS.width / 2; c.y1 = c.y0 + CS.width;
                c.z_top = s.H + CS.stack();
                s.clamps.push_back(c);
                sel_clamp = (int)s.clamps.size() - 1;
                moved = true;
            }
            for (int i = 0; i < (int)s.clamps.size(); ++i) {
                auto& c = s.clamps[i];
                ImGui::PushID(i);
                bool open = ImGui::TreeNodeEx("##c", (i == sel_clamp ? ImGuiTreeNodeFlags_DefaultOpen : 0) | ImGuiTreeNodeFlags_SpanAvailWidth,
                                              "%s  X %.0f..%.0f  Y %.0f..%.0f  H %s", c.name.c_str(), c.x0, c.x1, c.y0, c.y1,
                                              std::isnan(c.z_top) ? "?" : std::to_string((int)std::lround(c.z_top)).c_str());
                if (ImGui::IsItemClicked()) sel_clamp = i;
                if (open) {
                    auto f = [&](const char* label, double& val) {
                        row_label(label);
                        number_field((std::string("##cl") + label).c_str(), &val, "%.1f");
                        moved |= ImGui::IsItemDeactivatedAfterEdit();
                    };
                    f("Left X mm", c.x0);
                    tip("The clamp's left edge on the bed (from the front-left corner of the bed plate).");
                    dev_rect("clamp_x0");
                    f("Right X mm", c.x1);
                    tip("The clamp's right edge on the bed.");
                    dev_rect("clamp_x1");
                    f("Front Y mm", c.y0);
                    tip("The clamp's front edge on the bed.");
                    dev_rect("clamp_y0");
                    f("Back Y mm", c.y1);
                    tip("The clamp's back edge on the bed.");
                    dev_rect("clamp_y1");
                    double ht = std::isnan(c.z_top) ? 0 : c.z_top;
                    row_label("Height above bed mm");
                    number_field("##clh", &ht, "%.1f");
                    if (ImGui::IsItemDeactivatedAfterEdit()) { c.z_top = ht > 0 ? ht : NAN; moved = true; }
                    tip("Top of the clamp above the bed; 0 = unknown, treated as full height (nothing may pass over it).");
                    if (c.x1 <= c.x0) c.x1 = c.x0 + 1;
                    if (c.y1 <= c.y0) c.y1 = c.y0 + 1;
                    if (ImGui::Button("Delete clamp")) { s.clamps.erase(s.clamps.begin() + i); sel_clamp = -1; moved = true; ImGui::TreePop(); ImGui::PopID(); break; }
                    ImGui::TreePop();
                }
                ImGui::PopID();
            }
            hint("The guard checks every move, routines included, against each clamp (height 0 = unknown = full height). A new clamp is "
                 "the measured bar, %.2f x %.0f mm, %.2f mm thick + a %.0f mm screw head (ASSUMED) on top of the stock.", s.machine.clamp.length,
                 s.machine.clamp.width, s.machine.clamp.thickness, s.machine.clamp.screw_head);
            ImGui::TreePop();
        }
        for (auto& pr : probs) {
            ImGui::PushStyleColor(ImGuiCol_Text, kBad);
            ImGui::TextWrapped("%s", pr.c_str());
            ImGui::PopStyleColor();
        }
        for (auto& z : M.keepouts) {
            double gx = std::max({z.x0 - (s.stock_x + s.L), s.stock_x - z.x1, 0.0});
            double gy = std::max({z.y0 - (s.stock_y + s.W), s.stock_y - z.y1, 0.0});
            if (probs.empty()) hint("Gap to the %s: %.1f mm (the guard checks every tool move).", z.name.c_str(), std::hypot(gx, gy));
        }
        if (moved) { refresh_bed(); refresh_overlay(); }
        if (more_section("Advanced: machine measurements###facts", "more_facts")) machine_facts();
        if (more_section("Advanced: L-bracket (machine)###bracketadv", "more_bracket")) bracket_section();
        if (std::getenv("BURIN_EXPAND")) ImGui::SetNextItemOpen(true, ImGuiCond_Once);  // self-test
        const bool sensor_open = more_section("Advanced: tool-length sensor (machine)###sensoradv", "more_sensor");
        anchor("sensor_adv");
        if (sensor_open) {
            if (s.machine.keepouts.empty()) return;
            auto& z = s.machine.keepouts[0];
            if (!z.measured) ImGui::TextColored(kWarn, "Provisional size: measure it on your Z1, enter it here and tick Measured.");
            else hint("Measured: the housing (about 20 x 20 mm) holding the 9 mm pad at (%.0f, %.0f); every tool part keeps %.0f mm from it. "
                      "Height not measured: treated as full height.", s.machine.sensor_x, s.machine.sensor_y, s.machine.clearance);
            bool e = false;
            auto f = [&](const char* label, double& val) {
                row_label(label);
                std::string id = std::string("##k") + label;
                number_field(id.c_str(), &val, "%.1f");
                e |= ImGui::IsItemDeactivatedAfterEdit();
            };
            f("Left edge X mm", z.x0);
            tip("The sensor's left edge, from the front-left corner of the bed plate.");
            f("Right edge X mm", z.x1);
            tip("The sensor's right edge, from the front-left corner of the bed plate.");
            f("Front edge Y mm", z.y0);
            tip("The sensor's front edge, from the front-left corner of the bed plate.");
            f("Back edge Y mm", z.y1);
            tip("The sensor's back edge, from the front-left corner of the bed plate.");
            bool hk = !std::isnan(z.z_top);
            row_label("Height known");
            if (ImGui::Checkbox("##hk", &hk)) { z.z_top = hk ? 20.0 : NAN; e = true; }
            tip("Off: the sensor is treated as full height (nothing may pass over it).");
            if (hk) { f("Height above bed mm", z.z_top); tip("Top of the sensor above the bed."); }
            row_label("Measured");
            e |= ImGui::Checkbox("##meas", &z.measured);
            tip("Tick once the numbers come from your Z1: the guard then stops reporting the sensor as UNCHECKED.");
            f("Clearance mm", s.machine.clearance);
            tip("Distance every tool part keeps from the sensor and the clamps.");
            hint("Edges from the front-left corner of the bed plate. Unknown height = treated as full height.");
            if (e) {
                if (z.x1 <= z.x0) z.x1 = z.x0 + 1;
                if (z.y1 <= z.y0) z.y1 = z.y0 + 1;
                refresh_bed();
            }
            if (ImGui::Button("Save to machine file", {-1, 0})) {
                std::string err;
                message = s.save_machine(err) ? "Saved " + s.machine_file : "Could not save: " + err;
            }
            tip("Write the sensor, bracket and clearance to data/machine_z1.json (used by every job).");
        }
    }
    // what was measured on one Z1 and how (data/machine_z1.json "facts")
    void machine_facts() {
        const auto& F = s.machine.facts;
        anchor("machine_facts");
        if (F.empty()) { hint("The machine file lists no measurements."); return; }
        if (ImGui::BeginTable("##facts", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("Item", ImGuiTableColumnFlags_WidthStretch, 1.0f);
            ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch, 1.3f);
            ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthFixed, 82 * scale);
            ImGui::TableHeadersRow();
            for (size_t i = 0; i < F.size(); ++i) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextWrapped("%s", F[i].item.c_str());
                ImGui::TableNextColumn();
                ImGui::TextWrapped("%s", F[i].value.c_str());
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("Source: %s", F[i].source.c_str());
                ImGui::TableNextColumn();
                const std::string& st = F[i].status;
                ImGui::TextColored(st == "Measured" ? kOk : (st == "Firmware" ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : kWarn), "%s",
                                   st == "Assumed" ? "ASSUMED" : st == "Unverified" ? "UNVERIFIED" : st.c_str());
            }
            ImGui::EndTable();
        }
        hint("Hover a value for its source. Measured on one machine (calipers where stated, the rest from photos with a steel rule, +-1-2 mm): check yours.");
    }
    // the L-bracket's size and place, and anchor 1's machine coordinates (for the G10 L2 origin)
    void bracket_section() {
        auto& B = s.machine.bracket;
        if (!B.defined) { hint("The machine file has no L-bracket."); return; }
        if (!B.measured) ImGui::TextColored(kWarn, "UNVERIFIED: not measured. Measure it and tick Measured.");
        else hint("Thickness %.2f mm (caliper), arms %.0f x %.0f mm (photo). Measured on one machine: check yours.", B.height, B.arm_x, B.width);
        bool e = false;
        auto f = [&](const char* label, double& val, const char* tt) {
            row_label(label);
            number_field((std::string("##bk") + label).c_str(), &val, "%.2f");
            e |= ImGui::IsItemDeactivatedAfterEdit();
            tip(tt);
        };
        f("Outer corner X mm", B.x0, "Where the bracket's outer corner sits, from the front-left corner of the bed plate.");
        f("Outer corner Y mm", B.y0, "Where the bracket's outer corner sits, from the front-left corner of the bed plate.");
        f("X arm length mm", B.arm_x, "Length of the arm along X (Makera: 100 mm).");
        f("Y arm length mm", B.arm_y, "Length of the arm along Y (Makera: 100 mm).");
        f("Arm width mm", B.width, "Width of each arm (Makera: 15 mm). The inside corner = outer corner + this.");
        f("Height above bed mm", B.height, "Top of the bracket above the bed. Not in any Makera source: measure it.");
        f("Clearance mm", B.clearance, "Distance tool parts keep from the bracket (small: the stock is pushed against it).");
        row_label("Measured");
        e |= ImGui::Checkbox("##bkmeas", &B.measured);
        tip("Tick once the size and height come from your bracket.");
        ImGui::Separator();
        f("Anchor 1 machine X", B.anchor_mx, "Anchor 1 (the bracket's inside corner) in machine coordinates: the machine's reach and "
                                             "G10 L2 P0 use it. This machine's config.txt: -189.55 (the firmware default is -192.4). Use "
                                             "Machine > Calibrate reach to measure it.");
        f("Anchor 1 machine Y", B.anchor_my, "Anchor 1 in machine coordinates. This machine's config.txt: -193.83 (firmware default -194.3).");
        row_label("Anchor checked");
        e |= ImGui::Checkbox("##ancmeas", &B.anchor_measured);
        tip("Tick once you checked anchor 1 on your Z1 (for example: go to anchor 1 in Makera's app and read the machine position).");
        hint("Inside corner (anchor 1) on the bed: X %.1f Y %.1f. The firmware measures tools at anchor 1 + (181, 181).", B.ix(), B.iy());
        if (e) {
            B.width = std::max(1.0, B.width);
            B.arm_x = std::max(B.width + 1, B.arm_x);
            B.arm_y = std::max(B.width + 1, B.arm_y);
            B.height = std::max(0.5, B.height);
            if (!s.machine.sensor_explicit) { s.machine.sensor_x = B.ix() + 181; s.machine.sensor_y = B.iy() + 181; }
            pending_label = "Edit the L-bracket";
            refresh_bed();
            refresh_overlay();
        }
        if (ImGui::Button("Save to machine file##bk", {-1, 0})) {
            std::string err;
            message = s.save_machine(err) ? "Saved " + s.machine_file : "Could not save: " + err;
        }
        tip("Write the bracket (and the sensor) to data/machine_z1.json, used by every job.");
    }

    // ---- step 2
    bool bit_picker(const char* id, OpUI& op) {
        bool changed = false;
        std::string label = op.tool >= 0 ? "[" + s.tools[op.tool].type + "] " + s.tools[op.tool].name : "(choose a bit)";
        ImGui::SetNextItemWidth(-1);
        if (ImGui::BeginCombo(id, label.c_str(), ImGuiComboFlags_HeightLarge)) {
            static std::string filter;
            if (ImGui::IsWindowAppearing()) { filter.clear(); ImGui::SetKeyboardFocusHere(); }
            ImGui::SetNextItemWidth(-1);
            ImGui::InputTextWithHint("##filter", "search: name, type, size...", &filter);
            const auto rec = s.recommend(op, 3);
            if (!rec.empty() && filter.empty()) {
                ImGui::TextDisabled("Recommended for %s", s.materials[s.material].c_str());
                for (int i : rec) {
                    const auto& t = s.tools[i];
                    std::string item = "* [" + t.type + "] " + t.name + (t.measured ? "   (measured)" : "") + "##rec" + t.id;
                    if (ImGui::Selectable(item.c_str(), op.tool == i)) { op.tool = i; changed = true; }
                }
                ImGui::Separator();
                ImGui::TextDisabled("All bits that fit this toolpath");
            }
            for (int i = 0; i < (int)s.tools.size(); ++i) {
                if (!s.tool_fits(op, i)) continue;
                const auto& t = s.tools[i];
                if (!icontains(t.name, filter) && !icontains(t.type, filter)) continue;
                std::string item = "[" + t.type + "] " + t.name + (t.measured ? "   (measured)" : "") + "##" + t.id;
                if (ImGui::Selectable(item.c_str(), op.tool == i)) { op.tool = i; changed = true; }
            }
            ImGui::EndCombo();
        }
        return changed;
    }

    // ---- step 2: one-line toolpath cards ------------------------------------------------
    static Icon op_icon(z1::OpType t) {
        switch (t) {
            case z1::OpType::Roughing: return Icon::Rough;
            case z1::OpType::Finishing: return Icon::Finish;
            case z1::OpType::Contour: return Icon::Contour;
            case z1::OpType::Pocket: return Icon::Pocket;
            case z1::OpType::Drill: return Icon::Drill;
            case z1::OpType::Thread: return Icon::Drill;
            case z1::OpType::Engrave: return Icon::Engrave;
            case z1::OpType::Chamfer: return Icon::Chamfer;
            case z1::OpType::VCarve: return Icon::VCarve;
            case z1::OpType::Detail: return Icon::Finish;
            case z1::OpType::Cutout: return Icon::Contour;
        }
        return Icon::Tool;
    }
    int op_toolpath(int i) const {  // toolpath number of op i in the output (0 = not in it)
        int n = 0;
        for (int k = 0; k <= i && k < (int)s.ops.size(); ++k)
            if (s.ops[k].enabled && s.ops[k].tool >= 0) {
                ++n;
                if (k == i) return n;
            }
        return 0;
    }
    // simulated rubbing lines of op i in the current result (0 = none or not calculated)
    int sim_rub(int i) const {
        const auto& R = s.result;
        if (!R || !R->external.empty() || !R->pipe.guard_ran || op_state(i) != OpState::Calculated) return 0;
        const int jo = op_toolpath(i) - 1;
        int tp = 0;
        for (size_t k = 0; k < R->pipe.path_op.size(); ++k)
            if (R->pipe.path_op[k] == jo) tp = (int)k + 1;
        if (!tp) return 0;
        int n = 0;
        for (auto& vv : R->pipe.guard.violations) n += vv.toolpath == tp && (vv.kind == "collision" || vv.kind == "reach");
        return n;
    }
    std::string op_time(int i) const {
        const int tp = op_toolpath(i);
        if (!tp || !s.result || !s.result->pipe.guard_ran || !s.result->external.empty()) return "--:--";
        for (auto& o : s.result->pipe.guard.ops)
            if (o.toolpath == tp) return mmss(o.cut_s + o.rapid_s + o.fw_s);
        return "--:--";
    }
    std::string tool_short(int t) const {
        if (t < 0 || t >= (int)s.tools.size()) return "choose a bit";
        const auto& c = s.tools[t];
        char b[200];
        std::snprintf(b, sizeof b, "%s", c.name.c_str());
        return b;
    }
    int picker_for = -1;  // op whose Tool field opened the tool library (picker mode)
    bool drag_zpoint = false, drag_was_against = false;  // bed map: dragging the Z-probe point; was the stock against the bracket
    struct { ImVec2 a{0, 0}, b{0, 0}; bool out = false, have = false; } map_foot;  // the model's place on the bed map (new look: drawn on the board)
    ImVec2 bedmap_p{0, 0};
    float bedmap_k = 0;
    void toolpath_card(int i, float w) {
        OpUI& op = s.ops[i];
        ImGui::PushID(i);
        // the top recommended bit, as a chip when it is not the bit in use
        std::shared_ptr<const RecView> rec = step == StepToolpaths ? s.recommendation(i) : nullptr;
        std::string rec_id;
        const z1::RecPick* rec_pick = nullptr;
        bool rec_owned = true;
        if (rec) {
            // the best owned bit that fits is the recommendation (a better bit you do not own is only a note)
            const bool own_fit = !rec->r.picks.empty() && (rec->r.none_marked || rec->r.picks[0].owned);
            if (own_fit) { rec_id = rec->pick_ids[0]; rec_pick = &rec->r.picks[0]; }
            else if (!rec->r.library.empty()) { rec_id = rec->lib_ids[0]; rec_pick = &rec->r.library[0]; rec_owned = false; }
            else if (!rec->r.picks.empty()) { rec_id = rec->pick_ids[0]; rec_pick = &rec->r.picks[0]; }
        }
        const int rec_t = rec_id.empty() ? -1 : s.find_tool(rec_id);
        const bool chip = rec_t >= 0 && !s.same_bit(rec_t, op.tool);
        const bool rec_line = step == StepToolpaths && !s.is_rotary();  // always there in step 2, so the cards never jump when it is worked out
        const float h = ImGui::GetFrameHeight() * (rec_line ? 2.0f : 1.0f) + (rec_line ? 14 : 10) * scale;
        const bool sel = editing == i;
        const bool K = look_new();
        ImGui::PushStyleColor(ImGuiCol_Border, sel && K && pal().light ? ImGui::ColorConvertU32ToFloat4(kerf().maple_edge) : sel ? kAccent : ImGui::GetStyleColorVec4(ImGuiCol_Border));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {(K ? 13 : 6) * scale, 5 * scale});
        ImGui::BeginChild("##card", {w, h}, ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
        if (K) {  // the colour this pass has in the 3D view and on the timeline (once it is calculated)
            ImU32 c = kerf().line;
            if (s.result && s.result->external.empty())
                for (size_t q = 0; q < s.result->path_op.size() && q < v.op_colors.size(); ++q)
                    if (s.result->path_op[q] == i) { const Vec3 o = v.op_colors[q]; const float g = pal().light ? 0.62f : 1.0f; c = ImGui::ColorConvertFloat4ToU32({o.x * g, o.y * g, o.z * g, 1}); }
            const ImVec2 a = ImGui::GetWindowPos();
            ImGui::GetWindowDrawList()->AddRectFilled({a.x + 1, a.y + 1}, {a.x + 6 * scale, a.y + h - 1}, c, 1 * scale);
        }
        ImGui::AlignTextToFramePadding();
        icon_inline(op_icon(op.type), ImGui::GetColorU32(op.enabled ? ImGuiCol_Text : ImGuiCol_TextDisabled));
        const int t = s.tool_number(i);
        const std::string title = (t ? "T" + std::to_string(t) + " " : std::string("-- ")) + op.name + (op.enabled ? "" : "  (off)");
        const float right = 96 * scale, tool_w = std::max(60.0f * scale, w * 0.33f);
        const float name_w = ImGui::GetContentRegionAvail().x - tool_w - right;
        {
            const ImVec2 p = ImGui::GetCursorScreenPos();
            ImGui::InvisibleButton("##sel", {std::max(10.0f, name_w), ImGui::GetFrameHeight()});
            dev_rect("op_name_" + std::to_string(i));
            if (ImGui::IsItemClicked()) { editing = sel ? -1 : i; refresh_highlight(); }
            if (ImGui::IsItemClicked(ImGuiMouseButton_Right)) ImGui::OpenPopup("##opctx");
            tip("Open its settings (click again to close). Right-click: on/off, duplicate, move, delete.");
            if (ImGui::BeginPopup("##opctx")) {
                if (ImGui::MenuItem(op.enabled ? "Turn off (leave out of the job)" : "Turn on")) op.enabled = !op.enabled;
                dev_rect("opctx_onoff");
                if (ImGui::MenuItem("Settings...")) { editing = i; refresh_highlight(); }
                dev_rect("opctx_settings");
                if (ImGui::MenuItem("Duplicate")) { pending_label = "Duplicate " + op.name; s.ops.insert(s.ops.begin() + i + 1, s.ops[i]); }
                dev_rect("opctx_dup");
                if (ImGui::MenuItem("Move up", nullptr, false, i > 0)) { pending_label = "Reorder toolpaths"; std::swap(s.ops[i], s.ops[i - 1]); }
                dev_rect("opctx_up");
                if (ImGui::MenuItem("Move down", nullptr, false, i + 1 < (int)s.ops.size())) { pending_label = "Reorder toolpaths"; std::swap(s.ops[i], s.ops[i + 1]); }
                dev_rect("opctx_down");
                const bool del_op = ImGui::MenuItem("Delete");
                dev_rect("opctx_delete");
                if (del_op) { pending_label = "Delete toolpath " + op.name; s.ops.erase(s.ops.begin() + i); editing = -1; ImGui::EndPopup(); ImGui::EndChild(); ImGui::PopStyleVar(); ImGui::PopStyleColor(); ImGui::PopID(); return; }
                ImGui::EndPopup();
            }
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->PushClipRect(p, {p.x + name_w, p.y + ImGui::GetFrameHeight()}, true);
            dl->AddText(g_bold, ImGui::GetFontSize(), {p.x + 2 * scale, p.y + (ImGui::GetFrameHeight() - ImGui::GetFontSize()) / 2},
                        ImGui::GetColorU32(op.enabled ? ImGuiCol_Text : ImGuiCol_TextDisabled), title.c_str());
            dl->PopClipRect();
        }
        ImGui::SameLine();
        const int rub = sim_rub(i);
        const std::string rp = op.tool >= 0 ? reach_problem(op, op.tool) : std::string();
        const bool reach_warn = !rp.empty();
        if (rub || reach_warn) ImGui::PushStyleColor(ImGuiCol_Text, rub ? kBad : kWarn);
        if (ImGui::Button((tool_short(op.tool) + "##tool").c_str(), {tool_w, 0})) open_picker(i);
        dev_rect("op_tool_" + std::to_string(i));
        if (rub || reach_warn) ImGui::PopStyleColor();
        if (rub) tip(("Will rub (simulated): " + std::to_string(rub) + " line(s) in step 3's list." + (reach_warn ? "\n" + rp : std::string())).c_str());
        else tip(reach_warn ? rp.c_str() : "The bit. Click to choose it in the tool library (filtered to bits that suit this toolpath).");
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", op_time(i).c_str());
        tip("Estimated time of this toolpath (after Calculate).");
        ImGui::SameLine();
        const OpState st = op_state(i);
        const Icon ic = st == OpState::Calculated ? Icon::Ok : st == OpState::Changed ? Icon::Warn : st == OpState::Refused ? Icon::Error : Icon::Unchecked;
        const ImVec4 col = st == OpState::Calculated ? kOk : st == OpState::Changed ? kWarn : st == OpState::Refused ? kBad
                                                                                                       : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
        icon_inline(ic, ImGui::GetColorU32(col));
        ImGui::Dummy({0, 0});
        tip(st == OpState::Calculated ? "Calculated and current." : st == OpState::Changed ? "Changed since it was calculated: calculate again."
            : st == OpState::Refused ? "Refused: see step 3." : "Not calculated yet.");
        if (rec_line && !rec) {
            ImGui::TextDisabled("Recommended bit: working it out...");
        } else if (rec_line && !chip && rec_t >= 0) {
            icon_inline(Icon::StarOn, ImGui::GetColorU32(kOk));
            ImGui::TextDisabled("This is the recommended bit");
            if (rec_pick) tip(rec_pick->reason.c_str());
        } else if (rec_line && rec_t < 0) {
            ImGui::TextDisabled("No recommended bit fits (see its settings)");
        }
        if (chip && rec_pick) {
            const std::string lbl = "Recommended: " + s.tools[rec_t].name + "##recchip";
            ImGui::PushStyleColor(ImGuiCol_Button, pal().light ? ImVec4{0.80f, 0.92f, 0.82f, 1} : ImVec4{0.20f, 0.36f, 0.25f, 1});
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, pal().light ? ImVec4{0.72f, 0.88f, 0.75f, 1} : ImVec4{0.26f, 0.46f, 0.31f, 1});
            if (ImGui::SmallButton(lbl.c_str())) {
                pending_label = "Recommended bit for " + op.name;
                s.apply_pick(op, rec_id, *rec_pick);
                op.auto_bit = false;
                message = s.tools[rec_t].name + " for " + op.name + ": " + rec_pick->reason;
            }
            ImGui::PopStyleColor(2);
            dev_rect("op_rec_" + std::to_string(i));
            tip(("One click: use this bit with its " + s.materials[std::max(0, s.material)] + " feeds." + (rec_owned ? "" : " (Not marked as yours.)") +
                 "\n" + rec_pick->reason).c_str());
        }
        ImGui::EndChild();
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();
        ImGui::PopID();
    }
    // when the finishing bit leaves detail in more than 1 % of the relief, suggest a detail pass with the best owned
    // small ball that fits; new jobs get it added (on by default), with a card saying so
    bool detail_auto = false;          // set for a new relief job: add the suggested detail pass once it is known
    std::string detail_dismissed;      // detail_key() the card was closed for
    std::string detail_added_line;     // shown after the pass was added automatically
    void detail_card(float w) {
        if (s.is_2d() || s.is_rotary() || !s.scene || step != StepToolpaths) return;
        bool has_fin = false, has_detail = false;
        for (auto& o : s.ops) { has_fin |= o.type == z1::OpType::Finishing; has_detail |= o.type == z1::OpType::Detail; }
        if (!has_fin) return;
        auto ds = s.detail_suggestion();
        if (!ds) {
            if (!has_detail) hint("Checking whether the finishing bit leaves detail...");
            return;
        }
        auto add_detail = [&](const char* label) {
            OpUI o = s.make_op(z1::OpType::Detail);
            if (ds->tool >= 0 && ds->tool < (int)s.tools.size()) {
                const int t = s.find_tool(s.tools[ds->tool].id);
                if (t >= 0) o.tool = t;
            }
            s.apply_preset(o);
            o.scallop = 0.01;
            o.auto_bit = true;
            pending_label = label;
            s.add_op_before_cutout(o);
        };
        if (detail_auto && !has_detail) {
            detail_auto = false;
            if (ds->suggest) {
                add_detail("Add the suggested detail pass");
                detail_added_line = ds->line;
                return;
            }
        }
        detail_auto = false;
        const std::string key = s.detail_key();
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {6 * scale, 5 * scale});
        if (has_detail && !detail_added_line.empty()) {
            ImGui::BeginChild("##detailcard", {w, 0}, ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
            icon_inline(Icon::Ok, ImGui::GetColorU32(kOk));
            ImGui::TextWrapped("Detail pass added: %s", detail_added_line.c_str());
            if (ImGui::SmallButton("OK##detailok")) detail_added_line.clear();
            dev_rect("detail_card_ok");
            ImGui::SameLine();
            bool ad = pref_bool("auto_detail", true);
            if (ImGui::Checkbox("Add it by itself for new jobs", &ad)) set_pref_bool("auto_detail", ad);
            dev_rect("auto_detail");
            anchor("auto_detail");
            tip("On (the default): a new relief job gets the suggested detail pass by itself. Off: the card only suggests it.");
            ImGui::EndChild();
        } else if (ds->suggest && !has_detail && detail_dismissed != key && !(s.is_two() && ds->missed_after > 0.9 * ds->missed_before)) {  // the web stays: a small bit cannot help there
            ImGui::BeginChild("##detailcard", {w, 0}, ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
            icon_inline(Icon::Warn, ImGui::GetColorU32(kWarn));
            ImGui::TextWrapped("%s", ds->line.c_str());
            if (ImGui::Button("Add detail pass")) add_detail("Add detail pass");
            dev_rect("detail_card_add");
            anchor("detail_pass");
            tip("Adds a detail pass after the finishing pass: the recommended owned small ball cuts only where the finishing left material.");
            ImGui::SameLine();
            if (ImGui::SmallButton("Not now")) detail_dismissed = key;
            if (!s.is_two()) {  // new two-sided jobs never add it by themselves
                ImGui::SameLine();
                bool ad = pref_bool("auto_detail", true);
                if (ImGui::Checkbox("Add it by itself for new jobs", &ad)) set_pref_bool("auto_detail", ad);
                dev_rect("auto_detail");
            }
            ImGui::EndChild();
        } else if (!ds->suggest && !ds->line.empty() && !has_detail && ds->tool < 0 && ds->missed_before > 0.01) {
            hint("%s", ds->line.c_str());
        }
        ImGui::PopStyleVar();
    }
    void add_op(z1::OpType t) {
        OpUI o = s.make_op(t);
        if (z1::is_2d(t)) {
            const double depth = o.depth, stepdown = o.stepdown, stepover = o.stepover;
            s.apply_preset(o);
            o.depth = depth;
            if (t == z1::OpType::Engrave) o.stepdown = stepdown;
            if (t == z1::OpType::VCarve) o.stepover = stepover;
        } else s.apply_preset(o);
        pending_label = "Add toolpath " + o.name;
        o.auto_bit = true;  // takes the recommended bit (auto_bits_tick) until you choose one
        const bool fitted = std::isfinite(s.margin_now_x()) && std::isfinite(s.margin_now_y());
        s.add_op_before_cutout(o, &editing);
        if (t == z1::OpType::Cutout && fitted && !s.stock_fits_cutout()) {  // the stock was sized without it: size it again
            s.fit_stock_to_model();
            s.auto_place_stock(true);
            refresh_scene();
            reconcile_result();
            cutout_note = "The stock is now " + z1::fmt2(s.L) + " x " + z1::fmt2(s.W) + " mm: room for the cut and a frame that holds the part.";
        }
        refresh_highlight();
    }
    std::string cutout_note;
    void panel_toolpaths() {
        heading("Toolpaths");
        const float w = ImGui::GetContentRegionAvail().x;
        if (s.ops.empty()) hint(s.model_path.empty() && s.design_path.empty() ? "Add a model or a design in step 1 first." : "No toolpaths yet: add one.");
        for (int i = 0; i < (int)s.ops.size(); ++i) toolpath_card(i, w);
        detail_card(w);
        if (ImGui::Button("+ Add toolpath", {-1, 0}) || add_op_popup_req) { ImGui::OpenPopup("add_op"); add_op_popup_req = false; }
        dev_rect("add_op");
        anchor("add_op");
        tip("Add a roughing, finishing, engraving, cut-out or drilling toolpath.");
        if (ImGui::BeginPopup("add_op")) {
            struct It { const char* label; z1::OpType t; const char* tt; bool relief; };
            static const It items[] = {
                {"Relief roughing", z1::OpType::Roughing, "Clears the bulk in flat levels with a flat end mill.", true},
                {"Relief finishing", z1::OpType::Finishing, "Follows the surface (drop-cutter) with a ball or V-bit.", true},
                {"Detail pass (rest finishing)", z1::OpType::Detail,
                 "A small ball (or V-bit) cuts only where the passes before it left material: valleys, inside corners, fine detail.", true},
                {"Cut the part out (tabs)", z1::OpType::Cutout,
                 "Cuts round the carved part along its own outline and leaves tabs to saw off. No drawing needed. Always the last toolpath.", true},
                {"Contour (cut out / hole)", z1::OpType::Contour, "Cuts along a shape, outside, inside or on the line, with tabs.", false},
                {"Pocket", z1::OpType::Pocket, "Clears the inside of closed shapes to a depth.", false},
                {"Drill", z1::OpType::Drill, "Drills the circles of the design.", false},
                {"Thread (M3, M5, ...)", z1::OpType::Thread, "Cuts a screw thread into holes that an earlier toolpath made, with a thread mill.", false},
                {"Engrave (on the line)", z1::OpType::Engrave, "Follows the lines at a small depth.", false},
                {"Chamfer an edge", z1::OpType::Chamfer, "Bevels an edge with a V-bit.", false},
                {"V-carve", z1::OpType::VCarve, "Carves shapes with a V-bit, deeper where they are wider.", false}};
            for (auto& it : items) {
                const bool rot = s.is_rotary() && (it.t == z1::OpType::Roughing || it.t == z1::OpType::Finishing);
                if (s.is_rotary() && !rot) continue;
                if (it.relief && !rot && s.job_type != JobType::Relief3D && !s.is_two()) continue;
                if (s.is_two() && (!it.relief || (it.t == z1::OpType::Cutout && s.side == 0))) continue;
                if (it.t == z1::OpType::Thread && !s.is_2d()) continue;
                const bool second = it.t == z1::OpType::Cutout && s.cutout_index() >= 0;
                const bool ok = !second && (it.relief || s.is_2d() || s.has_design());
                ImGui::BeginDisabled(!ok);
                icon_inline(op_icon(it.t), ImGui::GetColorU32(ok ? ImGuiCol_Text : ImGuiCol_TextDisabled));
                if (ImGui::MenuItem(rot ? (it.t == z1::OpType::Roughing ? "Rotary roughing" : "Rotary finishing") : it.label)) add_op(it.t);
                dev_rect(std::string("add_op:") + it.label);
                dev_rect(std::string("addop_") + z1::op_type_key(it.t));
                ImGui::EndDisabled();
                tip(ok ? it.tt : second ? "This job already cuts the part out." : "Needs a design: add one in step 1 (Objects > + Design).");
            }
            ImGui::EndPopup();
        }
        ImGui::Dummy({0, 6 * scale});
        if (!s.is_rotary()) speed_section();
        ImGui::Dummy({0, 6 * scale});
        calc_controls(-1, "Calculate all + safety check", true);
        hint("Unchanged toolpaths are reused, so only what you edited is recalculated.");
    }
    // Speed Mode for the job (each toolpath can override it in its settings)
    void speed_section() {
        heading("Speed Mode");
        help_marker("Trade a little accuracy for time. Fast: ridges up to 0.10 mm, up to 0.15 mm more material, feeds up to 1.25x. "
                    "Turbo: 0.25 / 0.30 mm, feeds up to 1.5x and deeper roughing. Steep areas keep Normal's passes; spindle speed, bits and "
                    "every safety check stay the same.");
        int sp = s.speed;
        ImGui::BeginGroup();
        bool ch = ImGui::RadioButton("Off", &sp, 0);
        dev_rect("speed_0");
        ImGui::SameLine();
        ch |= ImGui::RadioButton("Fast", &sp, 1);
        dev_rect("speed_1");
        ImGui::SameLine();
        ch |= ImGui::RadioButton("Turbo", &sp, 2);
        dev_rect("speed_2");
        ImGui::EndGroup();
        anchor("speed_mode");
        tip("Off (Normal) / Fast / Turbo for the whole job.");
        if (ch && sp != s.speed) {
            s.speed = sp;
            pending_label = std::string("Speed Mode: ") + (sp == 2 ? "Turbo" : sp == 1 ? "Fast" : "Off");
        }
        if (s.speed > 0) {
            const z1::SpeedBudget b = z1::speed_budget((z1::SpeedLevel)s.speed);
            hint("Budget: ridges up to %s mm, up to %s mm more material, feeds up to x%s (never above %s mm/min; not for bits under 2 mm; "
                 "plunge never faster).", z1::fmt2(b.scallop).c_str(), z1::fmt2(b.extra).c_str(), z1::fmt2(b.feed_mult).c_str(), "1200");
        }
        if (s.speed > 0) {  // roughing kept at Normal when a later bit has a short flute
            const z1::Job jb = s.build_job();
            const double depth = s.scene ? (s.outside == 0 ? std::max(0.0, -s.scene->model.bmin.z) : s.H) : s.H;
            for (size_t i = 0; i < jb.ops.size(); ++i) {
                const std::string h = z1::speed_rough_hold(jb, i, depth);
                if (h.empty()) continue;
                ImGui::TextColored(kWarn, "%s", (jb.ops[i].name + ": " + h).c_str());
                dev_rect("speed_hold");
                tip("faster roughing leaves bigger steps, which a short-flute bit must take in extra rest pre-passes, so the job gets "
                    "slower. Switch: Export > Advanced: G-code size (Speed Mode roughing hold).");
            }
        }
        if (s.result && s.result->external.empty() && s.result->pipe.speed.on && !s.result->pipe.speed.time_line.empty()) {
            const auto& S = s.result->pipe.speed;
            ImGui::TextColored(kOk, "Estimated time: %s", S.time_line.c_str());
            dev_rect("speed_time");
            for (size_t k = 0; k < S.pass_lines.size(); ++k) {  // per pass, so a slower pass is not hidden
                const bool slower = k < S.pass_change.size() && S.pass_change[k] > 0.005;
                ImGui::TextColored(slower ? kWarn : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled), "  %s", S.pass_lines[k].c_str());
            }
            tip("Normal -> Speed Mode, from the calculated files (cutting at their feeds, rapids at the firmware's limits). The accuracy map is "
                "in step 3.");
        } else if (s.speed > 0)
            hint("Calculate to see the time Normal -> Speed Mode and the accuracy map (step 3).");
    }

    void calc_controls(int up_to, const char* label, bool check) {
        if (s.running()) {
            ImGui::TextColored(kWarn, "Calculating...  %.0f s", calc_seconds());
            ImGui::TextWrapped("%s", s.progress().c_str());
            if (ImGui::Button("Cancel", {-1, 32 * scale})) s.cancel();
        } else {
            // new look: once the job is checked, going on is the maple board, not calculating it again
            const bool calm = look_new() && up_to < 0 && s.result && next_now().level == 0;
            if (calm && g_slab) ImGui::PushFont(g_slab, g_slab->LegacySize);
            const bool go = calm ? ImGui::Button(label, {-1, 38 * scale}) : accent_button(label, {-1, 38 * scale});
            if (calm && g_slab) ImGui::PopFont();
            if (go) start_calc(up_to, check);
            dev_rect(up_to < 0 ? "calc_all" : "calc_one");
            if (up_to < 0) anchor("calc_all");
        }
    }

    // the cut-out's settings
    template <class Field>
    void editor_cutout(OpUI& op, Field& field) {
        hint("Cuts round the part along its own outline, through the whole stock (%s mm). Tabs hold it until you saw them off.", z1::fmt2(s.H).c_str());
        if (!cutout_note.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, kOk);
            ImGui::TextWrapped("%s", cutout_note.c_str());
            ImGui::PopStyleColor();
        }
        double bx = 0, by = 0;
        s.cutout_border(bx, by);
        if (!s.stock_fits_cutout()) {
            ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
            ImGui::TextWrapped("The stock is too small to hold the part well: it needs %s mm of stock beyond the model on the left and right and %s mm at the front and back.",
                               z1::fmt2(bx).c_str(), z1::fmt2(by).c_str());
            ImGui::PopStyleColor();
            if (ImGui::Button("Fit the stock to the cut-out")) {
                pending_label = "Fit stock to the cut-out";
                s.fit_stock_to_model();
                s.auto_place_stock(true);
                refresh_scene();
                reconcile_result();
            }
            dev_rect("cutout_fit");
        }
        if (editing + 1 < (int)s.ops.size()) {
            ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
            ImGui::TextWrapped("Toolpaths after this one would run on a part that is already cut free. Move the cut-out to the end.");
            ImGui::PopStyleColor();
            if (ImGui::Button("Move it to the end")) {
                pending_label = "Move the cut-out to the end";
                const OpUI o = op;
                s.ops.erase(s.ops.begin() + editing);
                s.ops.push_back(o);
                editing = (int)s.ops.size() - 1;
                return;
            }
            dev_rect("cutout_last");
        }
        heading("Tabs");
        row_label("Number (0 = auto)");
        NumOpt to = num_unit(nullptr, 0, 32);
        to.step = 1;
        number_field_int("##tabs", &op.tabs, to);
        dev_rect("cutout_tabs");
        op.tabs = std::clamp(op.tabs, 0, 32);
        if (op.tabs == 1) hint("One tab lets the part swing into the bit: use 2 or more.");
        field("Width mm (0 = auto)", op.tab_width, "%.2f");
        dev_rect("cutout_tab_width");
        field("Thickness mm (0 = auto)", op.tab_height, "%.2f");
        dev_rect("cutout_tab_height");
        op.tab_width = std::max(0.0, op.tab_width);
        op.tab_height = std::max(0.0, op.tab_height);
        {
            const z1::TabSizes a = z1::auto_tabs({op.tabs, op.tab_width, op.tab_height}, s.H, s.scene ? 2 * (s.scene->fx1 - s.scene->fx0 + s.scene->fy1 - s.scene->fy0) : 300,
                                                 op.tool >= 0 ? s.tools[op.tool].diameter : 3.175);
            hint("About %d tabs, %s mm wide and %s mm thick, at the bottom of the cut. They go where the outline is straight, not on corners.", a.count,
                 z1::fmt2(a.width).c_str(), z1::fmt2(a.height).c_str());
        }
        heading("Cutting");
        field("Stepdown mm", op.stepdown, "%.3f");
        field("Ramp angle deg (0 = plunge)", op.ramp_angle, "%.1f");
        op.ramp_angle = std::clamp(op.ramp_angle, 0.0, 45.0);
        field("Frame of stock to keep mm", op.frame_min, "%.1f");
        op.frame_min = std::clamp(op.frame_min, 2.0, 50.0);
        tip("How much stock must stay around the cut on every side, even on a board cut 2 mm short. It holds the part: 5 mm or more in wood.");
        ImGui::Checkbox("Carve the edge down to its foot", &op.clear_edge);
        dev_rect("cutout_edge");
        tip("The relief passes also clear a trench beside the outline, so a rounded edge is carved. Off: the stock beside the outline stays, and a rounded edge "
            "keeps a rim that you sand off.");
        row_label("Direction");
        int c = op.climb ? 0 : 1;
        if (ImGui::Combo("##climb", &c, "Climb\0Conventional\0")) op.climb = c == 0;
    }

    // which shapes of the drawing a toolpath works on
    void shapes_section(OpUI& op) {
        if (ImGui::CollapsingHeader("Shapes", ImGuiTreeNodeFlags_DefaultOpen)) {
            if (!s.design) {
                hint("Choose a design in step 1 first.");
            } else {
                bool ch = false;
                if (ImGui::SmallButton("All suitable")) {
                    op.shapes.clear();
                    for (auto& sh : s.design->shapes) {
                        bool fits = op.type == z1::OpType::Thread ? s.thread_circle(op.tool, sh) : op.type == z1::OpType::Drill ? sh.circle : (op.type == z1::OpType::Engrave || (op.type == z1::OpType::Contour && op.side == z1::Side::On)) ? true : !sh.region.empty();
                        if (fits) op.shapes.push_back(sh.id);
                    }
                    ch = true;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("None")) { op.shapes.clear(); ch = true; }
                ImGui::SameLine();
                ImGui::TextDisabled("or click shapes in the 3D view");
                ImGui::BeginChild("##shapes", {-1, std::min(220.0f * scale, (float)s.design->shapes.size() * ImGui::GetFrameHeightWithSpacing() + 8)},
                                  ImGuiChildFlags_Borders);
                for (auto& sh : s.design->shapes) {
                    bool on = std::find(op.shapes.begin(), op.shapes.end(), sh.id) != op.shapes.end();
                    char lb[200];
                    if (sh.circle) std::snprintf(lb, sizeof lb, "#%d %s   circle %.2f mm", sh.id, sh.name.c_str(), 2 * sh.r);
                    else std::snprintf(lb, sizeof lb, "#%d %s   %s %.1f x %.1f mm", sh.id, sh.name.c_str(), sh.region.empty() ? "open path" : "closed",
                                       sh.x1 - sh.x0, sh.y1 - sh.y0);
                    if (ImGui::Checkbox(lb, &on)) {
                        if (on) op.shapes.push_back(sh.id);
                        else op.shapes.erase(std::remove(op.shapes.begin(), op.shapes.end(), sh.id), op.shapes.end());
                        std::sort(op.shapes.begin(), op.shapes.end());
                        ch = true;
                    }
                }
                ImGui::EndChild();
                if (ch) refresh_highlight();
            }
        }
    }
    template <class Field>
    void editor_2d(OpUI& op, Field& field) {
        if (op.type == z1::OpType::Cutout) { editor_cutout(op, field); return; }
        shapes_section(op);
        if (ImGui::CollapsingHeader("Cutting", ImGuiTreeNodeFlags_DefaultOpen)) {
            if (op.type == z1::OpType::Thread) {
                field("Depth mm", op.depth, "%.2f");
                dev_rect("thread_depth");
                tip("How deep the mill goes. The hole must be open that far: a drill's point leaves the last bit narrower (0.7 mm for a 2.5 mm drill).");
                field("Fit mm", op.thread_fit, "%.2f");
                dev_rect("thread_fit");
                op.thread_fit = std::clamp(op.thread_fit, 0.0, 0.3);
                tip("Cuts the thread wider by this much on the diameter. Start with 0; when a real screw goes in too tight, add 0.05 at a time.");
                row_label("Passes");
                NumOpt np = num_unit(nullptr, 1, 10);
                np.step = 1;
                number_field_int("##thread_passes", &op.passes, np);
                op.passes = std::clamp(op.passes, 1, 10);
                tip("The thread is cut in this many steps outwards. More for metal.");
                if (op.tool >= 0) {
                    try {
                        const z1::Tool t = z1::tool_from_library(s.base, s.tools[op.tool].id, 1);
                        hint("%s: make the holes %s mm first (Drill, or Contour inside), above this toolpath in the list. Cut one in scrap and try a screw.", z1::thread_name(t).c_str(),
                             z1::fmt2(t.thread_drill).c_str());
                    } catch (...) {}
                }
                return;
            }
            if (op.type == z1::OpType::Chamfer) {
                field("Chamfer width mm", op.chamfer_width, "%.2f");
                row_label("Edge");
                int sd = op.side == z1::Side::Inside ? 1 : 0;
                if (ImGui::Combo("##cside", &sd, "Outside edge of a part\0Edge of a hole\0")) op.side = sd ? z1::Side::Inside : z1::Side::Outside;
                if (op.tool >= 0) {
                    try {
                        z1::Tool t = z1::tool_from_library(s.base, s.tools[op.tool].id, 1);
                        if (t.tan_ha > 0) hint("Depth %.3f mm (from the bit's %.0f deg angle).", op.chamfer_width / t.tan_ha, 2 * t.half_angle);
                    } catch (...) {}
                }
                field("Stepdown mm", op.stepdown, "%.3f");
            } else if (op.type == z1::OpType::VCarve) {
                field("Depth limit mm (0 = none)", op.depth, "%.2f");
                hint("The depth follows the shape: the V-bit just touches the edges. Wider areas than the limit allows get a flat bottom.");
                field("Row spacing mm (0 = auto)", op.stepover, "%.3f");
            } else {
                field("Depth mm", op.depth, "%.2f");
                if (op.depth >= s.H - 1e-9) hint("Through the stock (%.2f mm): the part comes free unless it has tabs.", s.H);
                if (op.type != z1::OpType::Drill) field("Stepdown mm", op.stepdown, "%.3f");
            }
            if (op.type == z1::OpType::Contour && op.side != z1::Side::On || op.type == z1::OpType::Pocket) {
                field("Ramp angle deg (0 = plunge)", op.ramp_angle, "%.1f");
                op.ramp_angle = std::clamp(op.ramp_angle, 0.0, 45.0);
            }
            if (op.type == z1::OpType::Contour) {
                row_label("Tool side");
                int sd = (int)op.side;
                if (ImGui::Combo("##side", &sd, "Outside (cut a part out)\0Inside (cut a hole)\0On the line\0")) op.side = (z1::Side)sd;
            }
            if (op.type == z1::OpType::Pocket) field("Stepover mm", op.stepover, "%.3f");
            if (op.type != z1::OpType::Drill && op.type != z1::OpType::VCarve) {
                row_label("Direction");
                int c = op.climb ? 0 : 1;
                if (ImGui::Combo("##climb", &c, "Climb\0Conventional\0")) op.climb = c == 0;
            }
            if (op.type == z1::OpType::Engrave && !s.is_2d()) {
                ImGui::Checkbox("Follow the relief surface", &op.follow_surface);
                tip("On: the groove keeps its depth below the carved relief (the bit rides the surface). Off: depth from the flat stock top.");
                if (op.follow_surface) hint("Depth is measured from the relief surface under the bit; the safety check measures it the same way.");
            }
            if (op.type == z1::OpType::Drill) {
                field("Peck depth mm (0 = none)", op.peck, "%.2f");
                hint("Each circle is drilled at its centre; holes of another size than the bit are noted.");
            }
            if (op.type == z1::OpType::Contour && op.side != z1::Side::On) {
                row_label("Tabs per path");
                NumOpt to = num_unit(nullptr, 0, 32);
                to.step = 1;
                number_field_int("##tabs", &op.tabs, to);
                op.tabs = std::clamp(op.tabs, 0, 32);
                if (op.tabs > 0) {
                    field("Tab width mm", op.tab_width, "%.2f");
                    field("Tab height mm", op.tab_height, "%.2f");
                }
            }
        }
    }

    void toolpath_editor(float x, float y, float w, float maxh) {
        if (editing < 0 || editing >= (int)s.ops.size() || step != StepToolpaths) return;
        OpUI& op = s.ops[editing];
        const bool rough = op.type == z1::OpType::Roughing;
        ImGui::SetNextWindowPos({x, y}, ImGuiCond_Always);
        ImGui::SetNextWindowSizeConstraints({w, 0}, {w, maxh});
        bool open = true;
        std::string title = op_title(editing) + "###editor";
        ImGui::Begin(title.c_str(), &open, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        if (!open) { editing = -1; refresh_highlight(); ImGui::End(); return; }
        g_label_w = 170 * scale;
        ImGui::Checkbox("Include in the job", &op.enabled);
        tip("Off: the toolpath stays in the list but is not machined (also on the card's right-click menu).");
        row_label("Name");
        ImGui::InputText("##name", &op.name);
        heading("Tool");
        {
            static const char* kFits[] = {"Flat end mills", "Ball, V-bit, chamfer and flat bits", "Flat, ball, V-bit and chamfer bits",
                                          "Flat and ball end mills", "Drills and flat end mills", "V-bits, chamfer, flat and ball bits",
                                          "V-bits and chamfer bits", "V-bits and chamfer bits", "Small balls and V-bits (finer than the finishing bit)", "Flat end mills", "Thread mills"};
            ImGui::TextDisabled("%s", kFits[(int)op.type]);
            {
                row_label("Quality");
                if (ImGui::Combo("##quality", &op.quality, "Draft\0Normal\0Fine\0")) pending_label = "Change quality of " + op.name;
                dev_rect("op_quality");
                anchor("op_quality");
                tip("Draft / Normal / Fine: which bits are recommended (detail they must reach) and, for finishing, the ridge height "
                    "the rows are planned for on the relief's slopes (0.15 / 0.10 / 0.05 mm) and on flat ground (0.03 / 0.01 / 0.004 mm).");
                if (op.type == z1::OpType::Finishing) {  // 
                    if (ImGui::Checkbox("Fine detail first", &op.fine_first)) pending_label = "Fine detail first for " + op.name;
                    anchor("op_finefirst");
        dev_rect("op_finefirst");
                    tip("Off (the default): the fastest bit at the quality's ridge height comes first. On: bits finer than the relief's "
                        "smallest feature come first, the way Makera's app ranks them.");
                }
                auto rv = s.recommendation(editing);
                if (!rv) hint("Working out the recommended bits...");
                else {
                    if (!rv->r.feature.empty()) hint("Relief: %s.", rv->r.feature.c_str());
                    int k = 0;
                    for (size_t j = 0; j < rv->r.picks.size(); ++j) {
                        const int t = s.find_tool(rv->pick_ids[j]);
                        if (t < 0) continue;
                        ImGui::PushID((int)j);
                        const bool same = s.same_bit(t, op.tool);
                        ImGui::TextWrapped("%d. %s%s", ++k, s.tools[t].name.c_str(), same ? "  (in use)" : "");
                        // new look: the button stands in the name's row, at the right (after a long reason it was cut off)
                        const bool in_row = look_new() && !same;
                        if (in_row) ImGui::SameLine(ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize("Use").x - 2 * ImGui::GetStyle().FramePadding.x);
                        else hint("%s", rv->r.picks[j].reason.c_str());
                        if (!same) {
                            if (!in_row) ImGui::SameLine();
                            if (ImGui::SmallButton("Use")) {
                                pending_label = "Recommended bit for " + op.name;
                                s.apply_pick(op, rv->pick_ids[j], rv->r.picks[j]);
                                op.auto_bit = false;
                            }
                            dev_rect("drawer_use_" + std::to_string(j));
                        }
                        if (in_row) hint("%s", rv->r.picks[j].reason.c_str());
                        ImGui::PopID();
                    }
                    if (!rv->r.none_reason.empty()) {
                        ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
                        ImGui::TextWrapped("%s", rv->r.none_reason.c_str());
                        ImGui::PopStyleColor();
                    }
                    if (rv->r.none_marked) hint("No bit is marked as yours: these come from the whole library. Mark the bits you own in the tool library.");
                }
            }
            if (ImGui::Button(("Tool library: " + tool_short(op.tool) + "...").c_str(), {-1, 0})) open_picker(editing);
            anchor("op_tool");
            tip("Choose the bit in the tool library (filtered to bits that suit this toolpath, with this material's feeds).");
            if (op.tool >= 0) {
                const std::string rp = reach_problem(op, op.tool);
                if (!rp.empty()) ImGui::TextColored(kWarn, "%s", rp.c_str());
            }
            if (false && bit_picker("##bit", op)) {
                message = s.apply_preset(op) ? "Feeds and steps filled from the " + s.materials[s.material] + " preset."
                                             : "No preset for this bit in " + s.materials[s.material] + ": set feeds by hand.";
            }
            if (op.tool >= 0 && s.tools[op.tool].metal) ImGui::TextDisabled("metal bit");
            if (ImGui::Button("Use the material preset")) {
                if (!s.apply_preset(op)) message = "No preset for this bit in " + s.materials[s.material] + ".";
            }
        }
        auto field = [&](const char* label, double& val, const char* fmt) {
            row_label(label);
            std::string id = std::string("##") + label;
            number_field(id.c_str(), &val, fmt);
        };
        if (!s.is_rotary()) {  // Speed Mode per toolpath
            row_label("Speed Mode");
            int sv = op.speed + 1;
            const std::string job_lvl = std::string("Same as the job (") + (s.speed == 2 ? "Turbo" : s.speed == 1 ? "Fast" : "Off") + ")";
            const char* items[] = {job_lvl.c_str(), "Off", "Fast", "Turbo"};
            if (ImGui::Combo("##opspeed", &sv, items, 4)) { op.speed = sv - 1; pending_label = "Speed Mode of " + op.name; }
            anchor("op_speed");
            tip("Speed Mode for this toolpath only (the job's level is set in step 2).");
        }
        if (s.is_rotary()) {
            heading("Cutting");
            hint("Every row runs along the bar; it turns a little between rows.");
            field("Stepover mm", op.stepover, "%.3f");
            tip("How far apart the rows are, measured round the part at its widest place.");
            if (rough) {
                field("Stepdown mm", op.stepdown, "%.3f");
                tip("How deep each level goes towards the axis.");
                field("Leave for finishing mm", op.leave, "%.3f");
                tip("Material roughing leaves on the part for the finishing rows.");
            } else {
                field("Ridge mm (0 = stepover)", op.scallop, "%.4f");
                tip("The height of the ridges between rows; when set, the row spacing follows from it and the bit.");
            }
        } else if (z1::is_2d(op.type)) {
            editor_2d(op, field);
        } else {
            heading("Cutting");
            if (op.type == z1::OpType::Detail)
                hint("Planned on the stock the passes above it leave: it cuts only where they left more than 0.05 mm, and lifts over the rest.");
            else if (editing > 0)
                hint("Planned on the stock the passes above it leave: it skips what they already cut.");
            field("Stepover mm", op.stepover, "%.3f");
            anchor("op_stepover");
            tip("How far apart the passes are (stepover).");
            if (rough) {
                field("Stepdown mm", op.stepdown, "%.3f");
                anchor("op_stepdown");
                tip("How deep each roughing level goes (stepdown).");
            }
            if (more_section("Advanced###opadv", "more_opadv")) {
                if (rough) {
                    field("Leave for finishing mm", op.leave, "%.3f");
                    tip("Material roughing leaves on the surface for the finishing pass (stock to leave).");
                } else {
                    field("Flat-ground ridge mm (0 = off)", op.scallop, "%.4f");
                    tip("Height of the ridges left between passes on flat ground (scallop); when set, the base row spacing follows from it.");
                    // slope-aware rows
                    if (ImGui::Checkbox("Slope-aware rows", &op.slope_aware)) pending_label = "Slope-aware rows of " + op.name;
                    anchor("op_slope");
        dev_rect("op_slope");
                    tip("On (the default): fill-in rows wherever the relief's slope across the rows would leave a taller ridge than the "
                        "target (plane ridge model). Off: one spacing everywhere, from the flat-ground ridge.");
                    if (op.slope_aware) {
                        field("Target ridge mm (0 = quality)", op.ridge, "%.3f");
                        tip("The tallest ridge the rows may leave on slopes. 0 = the quality's: Draft 0.15, Normal 0.10, Fine 0.05 mm.");
                        row_label("Preset cap");
                        if (ImGui::Combo("##presetcap", &op.preset_cap, "Auto\0The bit's preset\0Off\0")) pending_label = "Preset cap of " + op.name;
                        tip("Rows are never wider than the bit's preset stepover. Auto: a flat-tip V-bit is never capped below its tip width "
                            "(Makera's V-bit preset is half the tip, which leaves no less ridge on flat ground). The bit's preset: the "
                            "preset as it is. Off: no cap.");
                    }
                    if (ImGui::Checkbox("Stay inside the stock", &op.inside_stock)) pending_label = "Stay inside the stock for " + op.name;
                    anchor("op_inside");
        dev_rect("op_inside");
                    tip("The tool centre never leaves the stock outline (refused otherwise). The rows already stop at the model's edge "
                        "plus the bit's cutting radius at the stock top.");
                    if (ImGui::Checkbox("Fewer lifts (order the runs)", &op.order_runs)) pending_label = "Run order of " + op.name;
                    anchor("op_order");
        dev_rect("op_order");
                    tip("On (the default): the runs are cut in an optimised order, lifts go just over the stock the passes above leave, "
                        "and a detail pass rides to its next run over that stock (removing nothing) when that is quicker than a lift.");
                }
                {  // the switch for chained planning (on by default)
                    bool ch = op.chain;
                    if (ImGui::Checkbox("Plan on the stock the passes above leave", &ch)) { op.chain = ch; pending_label = "Chained planning of " + op.name; }
                    anchor("op_chain");
                    tip("On (the default): this pass skips what the passes above it already cut and lifts just over the stock that is "
                        "really there. Off: planned from the stock top, as before (a detail pass always needs it on).");
                }
                row_label("Pass direction");
                int dir = op.angle == 90 ? 1 : 0;
                if (ImGui::Combo("##dir", &dir, "Along X\0Along Y\0")) op.angle = dir ? 90 : 0;
                tip("Which way the passes run (raster direction).");
                if (!rough) {
                    row_label("Out of reach");
                    int r = op.refuse_reach ? 0 : 1;
                    if (ImGui::Combo("##reach", &r, "Refuse (list spots)\0Leave material\0")) op.refuse_reach = r == 0;
                    tip("Where the bit cannot reach: refuse the toolpath and list the spots, or leave material there.");
                }
                {  // air for this pass, written only with Export > Advanced: air in the file (off until the air test)
                    row_label("Air");
                    ImGui::BeginDisabled(!s.air_in_file);
                    int a = op.air;
                    if (ImGui::Combo("##air", &a, "Off\0On (whole pass)\0Auto (with the spindle)\0") && a != op.air) {
                        op.air = a;
                        pending_label = "Air for " + op.name;
                    }
                    ImGui::EndDisabled();
                    anchor("op_air");
                    dev_rect("op_air");
                    tip(s.air_in_file ? "UNVERIFIED on the Z1. Auto: Makera's Auto Blow follows the spindle (on with M3, off with M5, so never during "
                                        "tool changes or probing). On: the spindle-fan air for the whole pass. Off: nothing in the file."
                                      : "Not written: turn on Export > Advanced: air in the file (after the air-test file ran on the machine). "
                                        "Until then use Auto Blow in Makera's app.");
                    if (!s.air_in_file) hint("Air: Makera's app (Auto Blow). The file's air is off until the air test.");
                }
            }
        }
        heading("Feeds and speeds");
        field("Spindle rpm", op.rpm, "%.0f");
        anchor("op_rpm");
        tip("How fast the bit spins (spindle speed, S).");
        field("Feed mm/min", op.feed, "%.0f");
        anchor("op_feed");
        tip("How fast the bit moves while cutting (feed rate, F).");
        field("Plunge feed mm/min", op.plunge, "%.0f");
        anchor("op_plunge");
        tip("How fast the bit goes down into the material (plunge feed).");
        ImGui::Separator();
        if (ImGui::SmallButton("Move up") && editing > 0) { std::swap(s.ops[editing], s.ops[editing - 1]); --editing; }
        ImGui::SameLine();
        if (ImGui::SmallButton("Move down") && editing + 1 < (int)s.ops.size()) { std::swap(s.ops[editing], s.ops[editing + 1]); ++editing; }
        ImGui::SameLine();
        if (ImGui::SmallButton("Duplicate")) { s.ops.insert(s.ops.begin() + editing + 1, s.ops[editing]); }
        ImGui::SameLine();
        if (ImGui::SmallButton("Delete")) { s.ops.erase(s.ops.begin() + editing); editing = -1; ImGui::End(); return; }
        ImGui::Dummy({0, 4 * scale});
        if (z1::is_2d(op.type)) hint("Calculates this toolpath and shows it. The safety check runs from step 3 or with Calculate all.");
        else hint("Calculates this toolpath (and any changed ones above it, which its rest passes need) and shows it. "
                  "The safety check runs from step 3 or with Calculate all.");
        calc_controls(editing, "Calculate this toolpath", false);
        ImGui::End();
        g_label_w = 160 * scale;
    }

    // the verdict as a plate: shape, colour, edge and word all say it (new look); Classic: the big word
    void verdict_plate(const std::string& vd, const ImVec4& col) {
        if (!look_new()) {
            ImGui::PushStyleColor(ImGuiCol_Text, col);
            font_text(g_big, vd.c_str());
            ImGui::PopStyleColor();
            return;
        }
        const int lv = vd == "PASS" ? 0 : vd == "UNCHECKED" || vd == "NOT CHECKED" ? 1 : 2;
        const float w = ImGui::GetContentRegionAvail().x, h = 46 * scale;
        const ImVec2 a = ImGui::GetCursorScreenPos(), b{a.x + w, a.y + h};
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImU32 c = ImGui::GetColorU32(col);
        dl->AddRectFilled(a, b, (c & 0x00FFFFFF) | (lv == 2 ? 0x30000000 : 0x1C000000), kSawn * scale);
        const ImVec2 e{a.x + (lv ? 12 : 4) * scale, b.y};
        if (lv == 1) hazard(dl, a, e, c);
        else dl->AddRectFilled(a, e, c, kSawn * scale, ImDrawFlags_RoundCornersLeft);
        dl->AddRect(a, b, (c & 0x00FFFFFF) | 0x90000000, kSawn * scale, 0, lv == 2 ? 2 * scale : 1);
        draw_icon(dl, lv == 0 ? Icon::Ok : lv == 1 ? Icon::Warn : Icon::Error, {a.x + 34 * scale, (a.y + b.y) / 2}, 30 * scale, c);
        const float fz = 27 * scale;
        dl->AddText(g_big ? g_big : ImGui::GetFont(), fz, {a.x + 58 * scale, (a.y + b.y) / 2 - fz * 0.52f}, c, vd.c_str());
        ImGui::Dummy({w, h});
    }
    // ---- step 3
    void checks_block() {
        auto& R = s.result;
        const std::string& vd = R->pipe.verdict;
        ImVec4 col = vd == "PASS" ? kOk : (vd == "UNCHECKED" || vd == "NOT CHECKED") ? kWarn : kBad;
        verdict_plate(vd, col);
        anchor("verdict");
        if (vd == "PASS") ImGui::TextWrapped("Every check ran and passed.");
        if (vd == "UNCHECKED") ImGui::TextWrapped("No check failed, but these could not be verified. Not cleared to run until they are:");
        if (vd == "UNCHECKED" && (s.is_rotary() || s.is_two() || !R->pipe.guard.threads.empty()) && R->external.empty())
            for (auto& u : R->pipe.guard.unchecked) { ImGui::Bullet(); ImGui::TextWrapped("%s", u.c_str()); }
        if (vd == "FAIL") ImGui::TextWrapped("The guard refused this toolpath. Locations below; red/magenta in the simulation.");
        if (vd == "FAIL") {  // a thread's reason says what to do about it
            std::set<std::string> told;
            for (auto& x : R->pipe.guard.violations)
                if ((x.kind == "thread" || x.kind == "finished" || x.kind == "hold") && told.insert(x.detail).second) { ImGui::Bullet(); ImGui::TextWrapped("%s", (x.detail + ".").c_str()); }
        }
        if (vd == "REFUSED" || vd == "ERROR" || vd == "CANCELLED") ImGui::TextWrapped("%s", R->pipe.refusal.c_str());
        if (vd == "NOT CHECKED") {
            ImGui::TextWrapped("Toolpaths are calculated (%d of %d), but the safety check has not run yet.", R->ops_included, (int)s.ops.size());
            ImGui::Dummy({0, 4 * scale});
            calc_controls(-1, "Run the safety check", true);
            return;
        }
        if (!R->pipe.guard_ran) return;
        if (s.is_two() && R->two && R->external.empty()) {
            const auto& T = *R->two;
            heading("Finished part");
            const bool fits = T.finished.ran && T.finished.into <= 0.15;
            ImGui::TextColored(fits ? kOk : kBad, "%s", fits ? "Both sides together make the model." : "The two sides do not make the model.");
            if (T.side[1]->guard.hold.ran) { ImGui::Bullet(); ImGui::TextWrapped("%s", T.side[1]->guard.hold.line.c_str()); }
            if (T.finished.ran) { ImGui::Bullet(); ImGui::TextWrapped("Thinnest place %s mm. Left on it: %s mm on the first side, %s mm on the second (average).", z1::fmt2(T.finished.thin).c_str(), z1::fmt2(T.finished.left_mean[0]).c_str(), z1::fmt2(T.finished.left_mean[1]).c_str()); }
            if (const std::string o = s.other_side_problem(); !o.empty()) ImGui::TextColored(kWarn, "Other side: %s.", o.c_str());
            ImGui::BeginDisabled(!T.finished.ran);
            if (ImGui::Checkbox("Show the finished part in the view", &show_finished)) apply_finished();
            ImGui::EndDisabled();
            dev_rect("show_finished");
            tip("Both sides as one part, with its tabs and the frame round it. Turn the view to see the back.");
        }
        if (R->pipe.handcut.ran) {  // 
            const auto& HC = R->pipe.handcut;
            icon_inline(HC.safe ? Icon::Check : Icon::Warn, ImGui::GetColorU32(HC.safe ? kOk : kWarn));
            ImGui::TextColored(HC.safe ? kOk : kWarn, "%s", HC.line.c_str());
            anchor("handcut");
            tip("The file simulated again on a stock cut 2 mm short and 2 mm long (the difference on the sides away from the origin "
                "corner): the model must still fit and nothing may touch material the nominal stock does not have.");
            for (auto& p : HC.problems) { ImGui::Bullet(); ImGui::TextWrapped("%s", p.c_str()); }
        }
        if (R->external.empty() && !R->pipe.missed_after.empty()) detail_block();
        if (R->pipe.speed.on) {  // 
            const auto& S = R->pipe.speed;
            heading((std::string("Speed Mode: ") + (S.level == 2 ? "Turbo" : "Fast")).c_str());
            if (!S.time_line.empty()) ImGui::Text("Time: %s", S.time_line.c_str());
            const bool within = S.acc_max <= S.budget + 1e-9;
            ImGui::TextColored(within ? kOk : kWarn, "Accuracy vs Normal: max %.3f mm, mean %.3f mm (budget %s mm)%s", S.acc_max, S.acc_mean,
                               z1::fmt2(S.budget).c_str(), within ? "" : " - OVER");
            dev_rect("speed_acc");
            tip("Extra material Speed Mode leaves over the model compared with the same job at Normal, measured across the surface on the "
                "simulated results (0.1 mm grid).");
            bool show = v.sim_colour_mode == 2;
            if (ImGui::Checkbox("Show the accuracy map in the view", &show)) {
                v.sim_colour_mode = show ? 2 : 0;
                v.set_accuracy(show ? &S.diff : nullptr, S.nx, S.ny, S.x0, S.y0, S.res, S.budget);
                // the map belongs to the finished result: show that (stop a playback in progress)
                playing = false;
                sim_live = false;
                version_shown = -1;
                v.set_sim(&s.result->pipe.guard.sim);
                v.show_sim = true;
                sim_final_shown = true;
            }
            anchor("accuracy");
            tip("Colours the carved result: grey = as Normal, yellow to red = more material left, up to the budget and beyond.");
        }
        std::map<std::string, std::pair<int, double>> cnt;
        for (auto& vv : R->pipe.guard.violations) {
            auto& c = cnt[vv.kind];
            c.first++;
            c.second = std::max(c.second, vv.depth);
        }
        {  // "will rub" comes only from the simulation (red, with locations); "might rub" in step 2 is an estimate
            int rub = 0;
            for (auto& vv : R->pipe.guard.violations) rub += vv.kind == "collision" || vv.kind == "reach";
            if (rub) {
                icon_inline(Icon::Error, ImGui::GetColorU32(kBad));
                ImGui::TextColored(kBad, "Will rub (simulated): %d line(s) where the shank, collar or holder meets material.", rub);
                anchor("will_rub");
                tip("Found by simulating the file on the stock (not an estimate). The list below gives the pass, the tool part and the place; "
                    "click a row to jump to it.");
            } else if (R->pipe.guard_ran) {
                icon_inline(Icon::Check, ImGui::GetColorU32(kOk));
                ImGui::TextColored(kOk, "%s", "Nothing rubs (simulated): every bit reaches where it cuts.");
                anchor("will_rub");
            }
        }
        {
            char b[200];
            std::snprintf(b, sizeof b, "%zu kind%s of problem, %zu item%s not verified", cnt.size(), cnt.size() == 1 ? "" : "s",
                          R->pipe.guard.unchecked.size(), R->pipe.guard.unchecked.size() == 1 ? "" : "s");
            ImGui::TextColored(cnt.empty() ? kOk : kBad, "%s", cnt.empty() ? "All checks passed." : "Some checks failed.");
            hint("%s", b);
        }
        if (!more_section("Check details###checkdet", "more_checks")) {
            if (R->external.empty()) hint("%lld lines  |  cutting %.0f min", R->pipe.stats.lines, R->pipe.stats.cut_seconds / 60);
            return;
        }
        for (auto& u : R->pipe.guard.unchecked) {
            ImGui::Bullet();
            ImGui::TextWrapped("%s", u.c_str());
        }
        ImGui::Dummy({0, 6 * scale});
        heading("Checks");
        auto row = [&](const char* kind, const char* label) {
            auto it = cnt.find(kind);
            if (it == cnt.end()) ImGui::TextColored(kOk, "ok    %s", label);
            else ImGui::TextColored(kBad, "FAIL  %s: %d lines, worst %.3f mm", label, it->second.first, it->second.second);
        };
        if (R->pipe.guard.design_used) {
            row("design", "only the design's areas are cut");
            if (!R->pipe.guard.threads.empty() || cnt.count("thread")) row("thread", "threads: right-handed, one pitch per turn, in holes that are open");
        } else {
            row("gouge", "model surface not cut");
            if (!s.is_rotary()) row("stock_top", "stock top outside the model kept");
        }
        if (!s.is_rotary() && (!R->pipe.guard.design_used || R->pipe.guard.model_used)) row("model_outside", "the model lies on the stock");
        if (s.is_rotary()) {
            row("hold", "the part is still held at both ends");
            row("collision", "shank / collar / holder clear of material");
            row("rapid", "rapids clear of material");
            row("below_stock", "never below the rotation axis");
            row("spindle_off", "no cutting with the spindle off");
            row("keepout", "clear of the chuck and the tailstock");
        } else {
        row("outside_rect", "tool centre stays inside the stock");
        row("collision", "shank / collar / holder / probe clear of material");
        row("reach", "tools long enough for their depth");
        row("rapid", "rapids clear of material");
        row("below_stock", "never below the stock bottom");
        row("spindle_off", "no cutting with the spindle off");
        row("keepout", "clear of the tool-length sensor");
        row("clamp", "clear of the clamps");
        row("outside_bed", "inside the machine's reach");
        row("app_scan", "Makera's margin scan in reach");
        row("app_probe", "Makera's Auto Z point usable");
        row("routine", "machine routines consistent with the origin");
        }
        ImGui::Dummy({0, 6 * scale});
        if (R->external.empty()) ImGui::Text("%lld lines  |  cutting %.0f min", R->pipe.stats.lines, R->pipe.stats.cut_seconds / 60);
        else {
            double cut = 0;
            for (auto& o : R->pipe.guard.ops) cut += o.cut_s;
            ImGui::Text("%d lines  |  cutting %.0f min", R->gcode.n_lines, cut / 60);
        }
    }

    // ---- detail missed per pass, what the detail pass cut, and the map
    void detail_block() {
        const auto& P = s.result->pipe;
        heading("Detail");
        anchor("detail");
        for (size_t k = 0; k < P.paths.size() && k < P.missed_after.size(); ++k) {
            const auto& op = P.paths[k]->op;
            if (!z1::is_finish(op.type)) continue;
            ImGui::TextWrapped("After T%d %s: detail missed in %.1f %% of the relief (more than %s mm left)", op.tool_number, op.name.c_str(),
                               100 * P.missed_after[k], z1::fmt2(P.missed_tol).c_str());
        }
        if (P.detail_path >= 0) ImGui::TextWrapped("The detail pass cut %.1f %% of the relief.", 100 * P.detail_cut_frac);
        for (auto& sk : P.skipped) { ImGui::Bullet(); ImGui::TextWrapped("%s", sk.c_str()); }
        bool show = v.sim_colour_mode == 3;
        if (ImGui::Checkbox("Show where the detail pass cut / detail still missed", &show)) {
            v.sim_colour_mode = show ? 3 : 0;
            v.set_accuracy(show ? &P.detail_map : nullptr, P.detail_nx, P.detail_ny, 0, 0, P.detail_res, 1);
            playing = false;
            sim_live = false;
            version_shown = -1;
            v.set_sim(&s.result->pipe.guard.sim);
            v.show_sim = true;
            sim_final_shown = true;
        }
        anchor("detail_map");
        tip("Colours the carved result: teal = the detail pass cut there, red = still more than the detail tolerance above the model, "
            "grey = finished by the earlier passes.");
    }

    // ---- collision list: every problem with op, tool, line, XYZ and kind
    int coll_filter = 0;
    int coll_sel = -1;
    void collision_list() {
        auto& R = s.result;
        if (!R || !R->pipe.guard_ran) return;
        const auto& V = R->pipe.guard.violations;
        char hb[96];
        std::snprintf(hb, sizeof hb, "Collisions and problems (%zu)###colls", V.size());
        if (jump_wants("collisions")) ImGui::SetNextItemOpen(true);
        const bool coll_open = ImGui::CollapsingHeader(hb, V.empty() ? 0 : ImGuiTreeNodeFlags_DefaultOpen);
        anchor("collisions");
        if (!coll_open) return;
        if (V.empty()) { ImGui::TextColored(kOk, "None. Every move, routines included, is clear."); return; }
        std::vector<std::string> kinds{"all"};
        for (auto& vv : V) {
            const std::string k = vv.kind == "collision" ? "collision: " + vv.part : vv.kind;
            if (std::find(kinds.begin(), kinds.end(), k) == kinds.end()) kinds.push_back(k);
        }
        coll_filter = std::clamp(coll_filter, 0, (int)kinds.size() - 1);
        ImGui::SetNextItemWidth(-1);
        if (ImGui::BeginCombo("##cf", ("Show: " + kinds[coll_filter]).c_str())) {
            for (size_t i = 0; i < kinds.size(); ++i)
                if (ImGui::Selectable(kinds[i].c_str(), (int)i == coll_filter)) coll_filter = (int)i;
            ImGui::EndCombo();
        }
        hint("Click a row: the view and the timeline jump to it. X Y Z in the file's coordinates.");
        const z1::V3 sh = R->pipe.guard.origin_shift;
        std::vector<int> rows;
        for (int i = 0; i < (int)V.size(); ++i) {
            const auto& vv = V[i];
            const std::string k = vv.kind == "collision" ? "collision: " + vv.part : vv.kind;
            if (coll_filter == 0 || k == kinds[coll_filter]) rows.push_back(i);
        }
        if (ImGui::BeginTable("##ct", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit,
                              {-1, std::min(260.0f * scale, (rows.size() + 1.5f) * ImGui::GetTextLineHeightWithSpacing())})) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Kind");
            ImGui::TableSetupColumn("Op");
            ImGui::TableSetupColumn("Tool");
            ImGui::TableSetupColumn("Line");
            ImGui::TableSetupColumn("X / Y / Z");
            ImGui::TableSetupColumn("mm");
            ImGui::TableHeadersRow();
            ImGuiListClipper clip;
            clip.Begin((int)rows.size());
            while (clip.Step())
                for (int ri = clip.DisplayStart; ri < clip.DisplayEnd; ++ri) {
                    const auto& vv = V[rows[ri]];
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    const Vec3 c = kind_colour(vv.kind, vv.part);
                    if (look_new()) {  // a badge: the crossed circle of a problem, in the colour its marker has in the view
                        const float bs = ImGui::GetTextLineHeight();
                        const ImVec2 q = ImGui::GetCursorScreenPos();
                        ImGui::Dummy({bs, bs});
                        const ImVec2 m{q.x + bs / 2, q.y + bs / 2};
                        ImDrawList* bl = ImGui::GetWindowDrawList();
                        bl->AddCircleFilled(m, bs * 0.46f, IM_COL32((int)(c.x * 255), (int)(c.y * 255), (int)(c.z * 255), 255));
                        const float d = bs * 0.17f;
                        const ImU32 xc = 0.3f * c.x + 0.59f * c.y + 0.11f * c.z > 0.55f ? IM_COL32(20, 16, 16, 255) : IM_COL32_WHITE;
                        bl->AddLine({m.x - d, m.y - d}, {m.x + d, m.y + d}, xc, 1.8f * scale);
                        bl->AddLine({m.x + d, m.y - d}, {m.x - d, m.y + d}, xc, 1.8f * scale);
                    } else
                    ImGui::ColorButton(("##k" + std::to_string(ri)).c_str(), ImVec4{c.x, c.y, c.z, 1}, ImGuiColorEditFlags_NoTooltip,
                                       {10 * scale, 10 * scale});
                    ImGui::SameLine();
                    const std::string k = vv.kind == "collision" ? "will rub: " + vv.part : vv.kind == "reach" ? "will rub: shank (reach)" : vv.kind;
                    if (ImGui::Selectable((k + "##r" + std::to_string(ri)).c_str(), coll_sel == rows[ri], ImGuiSelectableFlags_SpanAllColumns)) {
                        coll_sel = rows[ri];
                        v.focus((float)vv.x, (float)vv.y, (float)vv.z);
                        seek_line(vv.line);
                        message = vv.detail;
                    }
                    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", vv.detail.c_str());
                    ImGui::TableNextColumn();
                    ImGui::Text("%d", vv.toolpath);
                    ImGui::TableNextColumn();
                    if (vv.tool >= 0) ImGui::Text("T%d", vv.tool); else ImGui::TextUnformatted("-");
                    ImGui::TableNextColumn();
                    ImGui::Text("%d", vv.line);
                    ImGui::TableNextColumn();
                    ImGui::Text("%.2f %.2f %.2f", vv.x - sh.x, vv.y - sh.y, vv.z - sh.z);
                    ImGui::TableNextColumn();
                    ImGui::Text("%.3f", vv.depth);
                }
            ImGui::EndTable();
        }
    }

    // ---- per-op report with the whole-job summary above it
    void op_report_body() {
        auto& R = s.result;
        if (!R || !R->pipe.guard_ran || R->pipe.guard.ops.empty()) { hint("No report: the safety check has not run."); return; }
        const auto& ops = R->pipe.guard.ops;
        double tt = 0, gmax = 0;
        int probs = 0;
        for (auto& o : ops) { tt += o.cut_s + o.rapid_s + o.fw_s; gmax = std::max(gmax, o.max_gouge); probs += o.problems; }
        ImGui::Text("Whole job: %s, max gouge %.3f mm, %d problem line(s), %d tool(s)", mmss(tt).c_str(), gmax, probs, s.tool_count());
        hint("Time: G1 at the programmed feed, G0 at the firmware's limits, probing at firmware speeds; manual tool changes not timed.");
        if (ImGui::BeginTable("##opr", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit)) {
            for (const char* h : {"Op", "Tool", "Time", "Z min/max", "Gouge", "Leftover", "Coll."}) ImGui::TableSetupColumn(h);
            ImGui::TableHeadersRow();
            for (auto& o : ops) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted((std::to_string(o.toolpath) + " " + o.name.substr(0, 26)).c_str());
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", o.name.c_str());
                ImGui::TableNextColumn();
                if (o.tool >= 0) ImGui::Text("T%d", o.tool); else ImGui::TextUnformatted("-");
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(mmss(o.cut_s + o.rapid_s + o.fw_s).c_str());
                ImGui::TableNextColumn();
                if (std::isnan(o.zmin)) ImGui::TextUnformatted("-"); else ImGui::Text("%.2f/%.2f", o.zmin, o.zmax);
                ImGui::TableNextColumn();
                ImGui::TextColored(o.max_gouge > 0 ? kBad : ImGui::GetStyleColorVec4(ImGuiCol_Text), "%.3f", o.max_gouge);
                ImGui::TableNextColumn();
                if (std::isnan(o.leftover_max)) ImGui::TextUnformatted("-");
                else {
                    ImGui::Text("%.2f", o.leftover_max);
                    if (ImGui::IsItemHovered())
                        ImGui::SetTooltip("Material above the model after this op: max %.3f mm, mean %.3f mm, %.1f %% of the model area over 0.1 mm",
                                          o.leftover_max, o.leftover_mean, o.leftover_frac * 100);
                }
                ImGui::TableNextColumn();
                ImGui::TextColored(o.collisions ? kBad : kOk, "%d", o.collisions);
            }
            ImGui::EndTable();
        }
        // the tools and their manual changes (the Z1 has no tool changer)
        if (ImGui::TreeNode("Tools and changes")) {
            for (auto& t : player_tools) {
                if (t.number <= 0) continue;
                std::string ops_using;
                for (auto& o : ops)
                    if (o.tool == t.number) ops_using += std::to_string(o.toolpath) + " ";
                ImGui::BulletText("T%d  %s  (ops %s)", t.number, t.name.c_str(), ops_using.c_str());
            }
            int changes = 0;
            for (auto& ev : R->gcode.routines) changes += ev.kind == "tool_change" || ev.kind == "probe_change";
            ImGui::TextDisabled("%d manual change(s), each measured on the tool sensor by the firmware. T numbers 1..%d (Makera's sender limit).",
                                changes, s.machine.max_tool_number);
            ImGui::TreePop();
        }
    }

    // ---- export override: explicit, with a reason, logged on the setup sheet
    bool override_open = false;
    std::string override_text;
    bool override_ack = false;
    void override_modal() {
        if (override_open) { ImGui::OpenPopup("Override the guard"); override_open = false; }
        ImGui::SetNextWindowSize({560 * scale, 0});
        if (ImGui::BeginPopupModal("Override the guard", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            kerf_window();
            const auto& R = s.result;
            ImGui::PushStyleColor(ImGuiCol_Text, kBad);
            ImGui::TextWrapped("The guard refused this file: %zu problem line(s). Saving it anyway can crash the machine or ruin the part.",
                               R ? R->pipe.guard.violations.size() : 0);
            ImGui::PopStyleColor();
            ImGui::TextWrapped("Every problem will be listed on the setup sheet under GUARD OVERRIDE together with your reason.");
            ImGui::InputTextMultiline("##ovr", &override_text, {-1, 70 * scale});
            ImGui::Checkbox("I have read every problem in the list and accept the risk", &override_ack);
            const bool ok = override_ack && override_text.size() >= 10;
            ImGui::BeginDisabled(!ok);
            const bool ov = accent_button("Override and save...", {220 * scale, 0});
            why_off(!ok, "Override and save", "Off: write a reason (10 characters or more) and tick the box first.");
            if (ov) {
                s.override_reason = override_text;
                ImGui::CloseCurrentPopup();
                save_gcode();
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            if (ImGui::Button("Cancel", {120 * scale, 0})) ImGui::CloseCurrentPopup();
            if (!ok) hint("Write a reason (10 characters or more) and tick the box.");
            ImGui::EndPopup();
        }
    }

    // ---- step 4
    // ---- reach: can the bit get to the job's depth? (shown before the guard runs)
    double op_depth_needed(const OpUI& op, int t) const {
        switch (op.type) {
            case z1::OpType::Roughing:
            case z1::OpType::Finishing:
                return s.scene ? std::max(0.0, -s.scene->model.bmin.z) : 0.0;
            case z1::OpType::Chamfer: {
                if (t < 0 || s.tools[t].angle <= 0) return 0;
                return op.chamfer_width / std::tan(s.tools[t].angle / 2 * M_PI / 180);
            }
            case z1::OpType::VCarve: return op.depth > 0 ? op.depth : s.H;
            default: return s.op_depth(op);
        }
    }
    // relief passes are judged by their local reach on the stock the passes before them are predicted to leave
    // (yellow, an estimate: the bit can still be picked; the simulation decides). 2D passes keep the depth rule.
    std::string reach_problem(const OpUI& op, int t) {
        if (t < 0 || t >= (int)s.tools.size()) return {};
        const int oi = s.index_of(op);
        if (!z1::is_2d(op.type) && oi < (int)s.ops.size() && s.scene) {
            bool pending = false;
            const std::string w = s.reach_estimate(oi, t, &pending);
            return w;  // pending: nothing yet (the estimate fills in over the next frames; the old stock-top rule would be wrong here)
        }
        const auto& c = s.tools[t];
        const double need = op_depth_needed(op, t);
        char b[200];
        if (c.flute > 0 && need > c.flute + 1e-6) {
            std::snprintf(b, sizeof b, "Might rub (estimate from the stock top): needs %.1f mm, flute %.1f mm.", need, c.flute);
            return b;
        }
        if (!std::isnan(c.stickout) && need > c.stickout + 1e-6) {
            std::snprintf(b, sizeof b, "Might rub (estimate from the stock top): needs %.1f mm, stick-out %.1f mm (collar).", need, c.stickout);
            return b;
        }
        return {};
    }
    void open_picker(int i) {
        editing = i;
        refresh_highlight();
        picker_for = i;
        open_tool_library(i);
    }

    // ---- step 3: verdict, checks summary, collisions, report; the player bar sits at the bottom of the view
    int violations_count() const {
        return s.result && s.result->pipe.guard_ran ? (int)s.result->pipe.guard.violations.size() : 0;
    }
    void panel_simulate() {
        if (!s.result) {
            ImGui::TextWrapped("Nothing calculated yet. This step plays the cut and lists every problem the safety check finds, once the "
                               "toolpaths are calculated.");
            calc_controls(-1, "Calculate all + safety check", true);
            return;
        }
        if (!s.result->external.empty()) {
            ImGui::TextColored(kWarn, "Outside file: %s", fs::path(s.result->external).filename().string().c_str());
            hint("Checked with the guard as it is (origin from its ORIGIN record, tools from its TOOL records + the tool library).");
        }
        checks_block();
        ImGui::Separator();
        collision_list();
        if (!s.is_rotary()) fine_preview_section();
        if (more_section("Report (per operation)###report", "more_report")) op_report_body();
        if (more_section("Toolpaths shown###tpshown", "more_tpshown")) {
            for (size_t i = 0; i < v.op_names.size() && i < v.op_visible.size(); ++i) {
                ImGui::PushID((int)i);
                bool b = v.op_visible[i] != 0;
                ImGui::AlignTextToFramePadding();
                ImGui::ColorButton("##c", ImVec4{v.op_colors[i].x, v.op_colors[i].y, v.op_colors[i].z, 1}, ImGuiColorEditFlags_NoTooltip, {14 * scale, 14 * scale});
                ImGui::SameLine();
                if (ImGui::Checkbox(v.op_names[i].c_str(), &b)) v.op_visible[i] = b;
                tip("Show or hide this toolpath's lines in the view.");
                ImGui::PopID();
            }
        }
    }
    // the finished surface on a 0.03 mm grid over a small area (rendered on demand), with its ridge numbers.
    // The 3D view keeps the 0.1 mm grid for the whole job: it shows ridges at about half their height.
    struct FineView {
        std::thread th;
        std::atomic<bool> running{false};
        std::mutex mx;
        std::shared_ptr<z1::FinePreview> res;
        std::chrono::steady_clock::time_point t0;
        unsigned tex = 0;
        int tw = 0, thh = 0;
        bool dirty = false;
        double cx = NAN, cy = NAN;
        int size_i = 1;  // 10 / 20 / 40 mm
        const void* for_result = nullptr;
        ~FineView() {
            if (th.joinable()) th.join();
        }
    } fine;
    void fine_from_view() {  // the part of the stock in the 3D view (corner rays onto the stock top), at most 40 mm
        double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
        const float px[4] = {v.scr_x, v.scr_x + v.scr_w, v.scr_x, v.scr_x + v.scr_w}, py[4] = {v.scr_y, v.scr_y, v.scr_y + v.scr_h, v.scr_y + v.scr_h};
        for (int k = 0; k < 4; ++k) {
            Vec3 o, d;
            if (!v.ray(px[k], py[k], o, d) || std::fabs(d.z) < 1e-6) continue;
            const double t = -o.z / d.z;
            if (t < 0) continue;
            x0 = std::min(x0, (double)(o.x + t * d.x)); x1 = std::max(x1, (double)(o.x + t * d.x));
            y0 = std::min(y0, (double)(o.y + t * d.y)); y1 = std::max(y1, (double)(o.y + t * d.y));
        }
        const auto& J = s.result->job;
        if (!(x1 > x0)) { x0 = 0; x1 = J.L; y0 = 0; y1 = J.W; }
        x0 = std::max(0.0, x0); y0 = std::max(0.0, y0); x1 = std::min(J.L, x1); y1 = std::min(J.W, y1);
        fine.cx = 0.5 * (x0 + x1);
        fine.cy = 0.5 * (y0 + y1);
        const double w = std::max(x1 - x0, y1 - y0);
        fine.size_i = w <= 12 ? 0 : w <= 25 ? 1 : 2;
    }
    void fine_upload() {  // hillshade of the fine surface (height x4 for the shading only)
        std::shared_ptr<z1::FinePreview> F;
        {
            std::lock_guard<std::mutex> lk(fine.mx);
            F = fine.res;
        }
        if (!F || !F->ok) return;
        std::vector<unsigned char> px((size_t)F->nx * F->ny * 4, 40);
        const double lx = -0.5, ly = 0.5, lz = 0.7071;
        for (int j = 0; j < F->ny; ++j)
            for (int i = 0; i < F->nx; ++i) {
                const size_t q = (size_t)j * F->nx + i;
                unsigned char g = 45;
                const float zc = F->z[q];
                if (zc > -1e8f) {
                    const int i0 = std::max(0, i - 1), i1 = std::min(F->nx - 1, i + 1), j0 = std::max(0, j - 1), j1 = std::min(F->ny - 1, j + 1);
                    const float a = F->z[(size_t)j * F->nx + i0], b = F->z[(size_t)j * F->nx + i1], c = F->z[(size_t)j0 * F->nx + i], d = F->z[(size_t)j1 * F->nx + i];
                    const double gx = (a > -1e8f && b > -1e8f) ? 4 * (b - a) / ((i1 - i0) * F->res) : 0;
                    const double gy = (c > -1e8f && d > -1e8f) ? 4 * (d - c) / ((j1 - j0) * F->res) : 0;
                    const double nn = std::sqrt(gx * gx + gy * gy + 1);
                    const double sh = std::max(0.0, (-gx * lx - gy * ly + lz) / nn);
                    g = (unsigned char)std::clamp(30.0 + 225.0 * sh, 0.0, 255.0);
                }
                const size_t o = ((size_t)(F->ny - 1 - j) * F->nx + i) * 4;  // +Y up in the picture
                px[o] = px[o + 1] = px[o + 2] = g;
                px[o + 3] = 255;
            }
        if (!fine.tex) glGenTextures(1, &fine.tex);
        glBindTexture(GL_TEXTURE_2D, fine.tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, F->nx, F->ny, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindTexture(GL_TEXTURE_2D, 0);
        fine.tw = F->nx;
        fine.thh = F->ny;
    }
    void fine_preview_section() {
        if (!s.result || !s.result->external.empty() || !s.result->pipe.guard_ran) return;
        if (!more_section("Fine preview (true ridge height)###finepv", "more_finepv")) {
            hint("The 3D view shows the stock on a 0.1 mm grid: ridges look about half their height. Zoom in and open the fine preview "
                 "for the true ridge height.");
            return;
        }
        if (fine.for_result != (const void*)s.result.get()) {  // a new calculation: the old picture no longer applies
            if (!fine.running) {
                std::lock_guard<std::mutex> lk(fine.mx);
                fine.res.reset();
                fine.for_result = s.result.get();
                fine.tw = 0;
            }
        }
        hint("The 3D view shows the whole job on a 0.1 mm grid (ridges at about half their height). Here the part in view, or the "
             "area you set, is simulated again on a 0.03 mm grid.");
        if (std::isnan(fine.cx)) fine_from_view();
        if (ImGui::Button("Use the part in view")) fine_from_view();
        anchor("fine_view");
        dev_rect("fine_view");
        tip("Centre and size from what the 3D view shows (at most 40 mm).");
        row_label("Area mm");
        ImGui::Combo("##finesize", &fine.size_i, "10 x 10\0" "20 x 20\0" "40 x 40\0");
        row_label("Centre X / Y");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.48f);
        number_field("##finecx", &fine.cx, "%.1f");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-1);
        number_field("##finecy", &fine.cy, "%.1f");
        tip("Stock coordinates (from the stock's front-left corner), mm.");
        if (fine.running) {
            ImGui::TextColored(kWarn, "Rendering at 0.03 mm...  %.0f s",
                               std::chrono::duration<double>(std::chrono::steady_clock::now() - fine.t0).count());
            hint("The whole job is simulated over this area; 20 x 20 mm takes about a minute.");
        } else {
            if (fine.th.joinable()) fine.th.join();
            if (accent_button("Render at 0.03 mm", {-1, 32 * scale})) {
                const double half = fine.size_i == 0 ? 5 : fine.size_i == 1 ? 10 : 20;
                const z1::Job job = s.result->job;
                auto res = s.result;
                const double cx = fine.cx, cy = fine.cy;
                fine.running = true;
                fine.t0 = std::chrono::steady_clock::now();
                fine.th = std::thread([this, job, res, cx, cy, half]() {
                    auto F = std::make_shared<z1::FinePreview>();
                    try {  // never let an exception leave this thread (it would end the app)
                        *F = z1::fine_preview(job, res->pipe, cx - half, cy - half, cx + half, cy + half, 0.03);
                    } catch (const std::exception& e) {
                        F->ok = false;
                        F->error = std::string("Fine preview failed: ") + e.what();
                    } catch (...) {
                        F->ok = false;
                        F->error = "Fine preview failed.";
                    }
                    {
                        std::lock_guard<std::mutex> lk(fine.mx);
                        fine.res = F;
                        fine.dirty = true;
                    }
                    fine.running = false;
                });
            }
            anchor("fine_render");
        dev_rect("fine_render");
        }
        std::shared_ptr<z1::FinePreview> F;
        bool upload = false;
        {
            std::lock_guard<std::mutex> lk(fine.mx);
            F = fine.res;
            if (fine.dirty && !fine.running) { fine.dirty = false; upload = true; }
        }
        // outside the lock: fine_upload() takes fine.mx itself (a second lock on the same std::mutex from this thread throws
        // resource_deadlock_would_occur and ended the app when a render finished)
        if (upload) fine_upload();
        if (!F) return;
        // the text below wraps at the panel's edge (the coordinates line was cut off at 100 % UI size)
        ImGui::PushTextWrapPos(0.0f);
        if (!F->ok) {
            ImGui::TextColored(kWarn, "%s", F->error.c_str());
            ImGui::PopTextWrapPos();
            return;
        }
        const float w = ImGui::GetContentRegionAvail().x;
        const float hgt = fine.tw > 0 ? w * fine.thh / (float)fine.tw : 0;
        if (fine.tex && fine.tw > 0) ImGui::Image((ImTextureID)(intptr_t)fine.tex, {w, hgt});
        dev_rect("fine_image");
        ImGui::TextDisabled("X %.1f-%.1f, Y %.1f-%.1f mm at 0.03 mm (shading: height x4); rows %.2f mm apart, along %s",
                            F->x0, F->x0 + F->nx * F->res, F->y0, F->y0 + F->ny * F->res, F->pitch, F->rows_along_x ? "X" : "Y");
        if (F->slope_n > 0)
            ImGui::Text("Ridges on slopes: mean %.3f mm, 99 %% under %.3f mm", F->slope_mean, F->slope_p99);
        else
            ImGui::TextDisabled("No slopes (5 deg or more) in this area.");
        if (F->flat_n > 0)
            ImGui::Text("Ridges on flat ground: mean %.3f mm, 99 %% under %.3f mm", F->flat_mean, F->flat_p99);
        ImGui::PopTextWrapPos();
        dev_rect("fine_numbers");
        tip("Ridge = the peak-to-peak height inside one row period after the slope across the rows is removed (sharp creases of the "
            "relief itself count too). Measured on this simulated area only.");
    }
    // the player: like a video player, along the bottom of the 3D view
    float player_bar(float vx, float vy, float vw, float vh) {
        if (step != StepSimulate || !s.result) return 0;
        ensure_player();
        if (!player) return 0;
        const float bh = 112 * scale, pad = 10 * scale;
        ImGui::SetNextWindowPos({vx + pad, vy + vh - bh - pad}, ImGuiCond_Always);
        ImGui::SetNextWindowSize({vw - 2 * pad, bh});
        ImGui::SetNextWindowBgAlpha(0.92f);
        ImGui::Begin("##player", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                              ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoScrollbar);
        const double total = player->total_time();
        const float b = ImGui::GetFrameHeight();
        if (icon_button("##play", playing ? Icon::Pause : Icon::Play, playing ? "Pause." : "Play the whole job (material comes off as it runs).", true, b)) {
            if (!playing && play_t >= total) play_t = 0;
            playing = !playing;
            sim_live = true;
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(80 * scale);
        ImGui::Combo("##speed", &speed_idx, "1x\0" "5x\0" "20x\0" "50x\0" "200x\0" "1000x\0");
        tip("Playback speed, in machining time.");
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
        if (sim_live) {
            const z1::Move& m = player->move(player->current());
            ImGui::Text("%s / %s   T%d   line %d", mmss(player->time()).c_str(), mmss(total).c_str(), m.tool, m.line);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", gcode_line(m.line).c_str());
        } else ImGui::Text("total %s", mmss(total).c_str());
        // op jump
        std::vector<std::string> names;
        std::vector<int> tps;
        for (auto& kv : op_span) {
            tps.push_back(kv.first);
            names.push_back(kv.first == 0 ? std::string("Routines")
                                          : "Op " + std::to_string(kv.first) + ": " +
                                                (kv.first - 1 < (int)s.result->pipe.op_names.size() ? s.result->pipe.op_names[kv.first - 1] : std::string()));
        }
        const float right_w = 520 * scale;
        ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 10 * scale, ImGui::GetWindowWidth() - right_w));
        if (!tps.empty()) {
            jump_op = std::clamp(jump_op, 0, (int)tps.size() - 1);
            ImGui::SetNextItemWidth(190 * scale);
            if (ImGui::BeginCombo("##jop", names[jump_op].c_str())) {
                for (size_t i = 0; i < names.size(); ++i)
                    if (ImGui::Selectable(names[i].c_str(), (int)i == jump_op)) {
                        jump_op = (int)i;
                        play_t = op_span[tps[i]].first;
                        playing = false;
                        sim_live = true;
                    }
                ImGui::EndCombo();
            }
            tip("Jump to the start of an operation.");
            const auto span = op_span[tps[jump_op]];
            ImGui::SameLine();
            if (ImGui::Button("...##playermore")) ImGui::OpenPopup("##playeropts");
            tip("More: restart, jump to the end, play only this op, the stock after it, the tool, colours.");
            if (ImGui::BeginPopup("##playeropts")) {
                if (ImGui::MenuItem("Restart")) { play_t = 0; playing = true; sim_live = true; }
                if (ImGui::MenuItem("Jump to the end (exact result)")) { play_t = total; playing = false; sim_live = true; }
                if (ImGui::MenuItem("Play only this op")) { play_t = span.first; play_until = span.second; playing = true; sim_live = true; }
                if (ImGui::MenuItem("Stock after this op")) { play_t = span.second; playing = false; play_until = -1; sim_live = true; }
                ImGui::Separator();
                ImGui::MenuItem("Show the tool", nullptr, &sim_show_tool);
                int cm = v.sim_colour_mode;
                if (ImGui::MenuItem("Colour by depth", nullptr, cm == 0)) cm = 0;
                if (ImGui::MenuItem("Colour by tool", nullptr, cm == 1)) cm = 1;
                if (cm != v.sim_colour_mode) {
                    v.sim_colour_mode = cm;
                    version_shown = -1;
                    if (sim_final_shown && s.result) v.set_sim(&s.result->pipe.guard.sim);
                }
                ImGui::EndPopup();
            }
        }
        timeline_bar();
        ImGui::End();
        return bh + pad;
    }

    // ---- step 4: one big Export button, blocked reasons with links, setup sheet, machine setup
    void machine_setup_section() {
        auto& r = s.routines;
        std::string sum;
        auto add = [&](bool on, const char* t) { if (on) sum += (sum.empty() ? "" : " \xC2\xB7 ") + std::string(t); };
        if (r.embed) {
            add(r.xy_probe, s.origin.corner == z1::OriginCorner::Centre ? "XY centre probe" : "XY probe");
            add(r.z_probe, "Z probe");
            char lv[40];
            std::snprintf(lv, sizeof lv, "%dx%d leveling", r.level_nx, r.level_ny);
            add(r.level, lv);
            add(r.trace, "trace");
            if (sum.empty()) sum = "no routines";
        } else sum = "No routines in the file (Makera's app probes)";
        heading("Machine setup");
        ImGui::AlignTextToFramePadding();
        ImGui::TextWrapped("%s", sum.c_str());
        tip("What the file does before cutting. Every routine except the tool change and the trace is UNVERIFIED in a file on the Z1.");
        ImGui::SameLine();
        if (ImGui::SmallButton("change...##routines") || routines_popup_req) { ImGui::OpenPopup("##routinepop"); routines_popup_req = false; }
        dev_rect("routines_change");
        tip("Advanced: write probing and other routines into the file (UNVERIFIED).");
        if (ImGui::BeginPopup("##routinepop")) {
            bool ch = false;
            ch |= ImGui::Checkbox("Write the routines into the file (UNVERIFIED)", &r.embed);
            dev_rect("routines_embed");
            anchor("routines_embed");
            tip("Off (default): the file has only the cutting and Makera's app probes (Auto Z, margin scan, Auto Blow). On: the file "
                "probes, measures and traces by itself (UNVERIFIED in a file on the Z1); then leave those options off in the app.");
            if (!r.embed) hint("Tick the box above to choose what the file does; off, Makera's app does it.");
            ImGui::BeginDisabled(!r.embed);
            ch |= ImGui::Checkbox(s.origin.corner == z1::OriginCorner::Centre ? "XY probe: stock centre" : "XY probe at the origin corner", &r.xy_probe);
            why_off(!r.embed, "routine_xy", "Off: tick 'Write the routines into the file' first.");
            unverified_tag();
            ch |= ImGui::Checkbox(s.origin.z_bed ? "Z probe on the bed" : "Z probe on the stock top", &r.z_probe);
            unverified_tag();
            ch |= ImGui::Checkbox("Surface leveling", &r.level);
            dev_rect("routine_level");
            unverified_tag();
            ch |= ImGui::Checkbox("Tool-length measurement at the sensor", &r.sensor_step);
            tip("Right after the Z probe: change to the first bit; the firmware measures it on the sensor, so the probed Z0 is right "
                "for the bit. (Every later tool change is measured too.)");
            ch |= ImGui::Checkbox("Boundary trace before cutting", &r.trace);
            tip("Traces the working area (every toolpath + the tool radius) at safe height with the first bit, spindle off.");
            ch |= ImGui::Checkbox("Origin from the L-bracket into the file", &r.bracket_origin);
            unverified_tag();
            tip("With the stock against the L-bracket: G10 L2 P0 sets X0 Y0 from anchor 1 (as Makera's app does). Off: set it in the app.");
            ImGui::EndDisabled();
            if (ch) refresh_overlay();
            ImGui::EndPopup();
        }
        job_start_list();
        if (more_section("Advanced: routine settings###routadv", "more_routines")) routines_section();
        if (more_section("Advanced: G-code size###gcadv", "more_gcode")) gcode_section();
        if (more_section("Advanced: air in the file (UNVERIFIED)###airadv", "more_air")) air_section();
    }
    // per-toolpath air written into the file; off until tried on a machine
    void air_section() {
        bool on = s.air_in_file;
        if (ImGui::Checkbox("Write each toolpath's air into the file", &on)) {
            s.air_in_file = on;
            pending_label = on ? "Air in the file on" : "Air in the file off";
        }
        anchor("air_in_file");
        dev_rect("air_in_file");
        tip("UNVERIFIED on the Z1: leave off until the air-test file has run. Each toolpath's Air (Off / On / Auto, its Advanced section) "
            "is then written: Auto = Makera's Auto Blow mode around the pass's spindle start / stop (M331.1 / M332.1); On = the "
            "spindle-fan air for the whole pass (M811 S100, off with M812 once its moves are done).");
        unverified_tag();
        int n = 0;
        for (auto& o : s.ops) n += o.enabled && o.air;
        if (s.air_in_file)
            hint(n ? "%d toolpath(s) switch the air. Leave Auto Blow off in Makera's app." : "No toolpath asks for air yet (each toolpath's Advanced).", n);
        else
            hint("Off: the file has no air commands; Auto Blow in Makera's app as you like.");
        if (ImGui::Button("Save the air-test files...", {-1, 0})) {
            std::string p = file_dialog(true, L"G-code (*.nc)\0*.nc\0", "air_test.nc", L"nc");
            if (!p.empty()) {
                std::string stem = p;
                if (stem.size() > 3 && (stem.substr(stem.size() - 3) == ".nc" || stem.substr(stem.size() - 3) == ".NC")) stem.resize(stem.size() - 3);
                std::ofstream a(stem + ".nc", std::ios::binary), b(stem + "_auto.nc", std::ios::binary);
                a << z1::air_test_gcode(false);
                b << z1::air_test_gcode(true);
                message = (a && b) ? "Saved " + stem + ".nc (spindle off) and " + stem + "_auto.nc (Auto Blow, spindle on)" : "Could not save the air-test files";
            }
        }
        dev_rect("air_test");
        tip("Two short files, no X / Y motion: (1) spindle off, Z 20 mm over your work origin, air on 5 s, off, on 5 s, off; (2) Auto Blow "
            "with a 5 s spindle run at 20 mm. Run them with no bit cutting and note whether the air starts and stops.");
    }
    // the G-code text. 7.1 on (forms Makera's own files use); 7.2 "Smaller" off until machine-tested
    void gcode_section() {
        auto& G = s.gcode;
        bool ch = false;
        ch |= ImGui::Checkbox("Merge points on a straight line", &G.merge);
        anchor("gc_merge");
        dev_rect("gc_merge");
        tip("A point that lies exactly on the straight line between its neighbours (in the file's 0.01 mm numbers, same feed) is "
            "left out: the machine moves along the very same line.");
        ch |= ImGui::Checkbox("Short restart markers (;R2.37)", &G.short_markers);
        tip("Restart points as ';R2.37' (pass 2, row 37) instead of '; RESTART op 2 row 37'. Resume reads both.");
        ch |= ImGui::Checkbox("CR LF line ends (as Makera's files)", &G.crlf);
        dev_rect("gc_crlf");
        tip("Off (the default): LF, one byte shorter per line. Both LF and CR LF files have run on the Z1; Makera's own "
            "files use CR LF.");
        ImGui::Spacing();
        ImGui::TextDisabled("Smaller (forms Makera's files never use):");
        unverified_tag();
        ch |= ImGui::Checkbox("G0 / G1 only when it changes", &G.modal_motion);
        tip("UNVERIFIED on the Z1: leave off until a machine test. The firmware should keep the last motion mode (standard G-code).");
        ch |= ImGui::Checkbox("No spaces between words", &G.no_spaces);
        tip("UNVERIFIED on the Z1: 'G1X12.3Z-1'. Leave off until a machine test.");
        ch |= ImGui::Checkbox("No leading zero (.5)", &G.no_leading_zero);
        tip("UNVERIFIED on the Z1: '.5' for '0.5'. Leave off until a machine test.");
        if (G.smaller()) ImGui::TextColored(kWarn, "Smaller forms are on: not machine-tested (UNVERIFIED).");
        if (ch) pending_label = "G-code size settings";
        ImGui::Spacing();
        {  // switches (job keys "speed_rough_hold", "reach_stock_error")
            bool h = s.speed_rough_hold;
            if (ImGui::Checkbox("Speed Mode: keep roughing at Normal for short-flute bits", &h)) {
                s.speed_rough_hold = h;
                pending_label = "Speed Mode roughing hold";
            }
            dev_rect("speed_hold_switch");
            tip("On (the default): when a later bit's cutting length is shorter than the relief depth, roughing stays at Normal under Speed "
                "Mode (faster roughing would leave that bit more to clear in extra pre-passes).");
            bool e = s.reach_stock_error;
            if (ImGui::Checkbox("Refuse when the stock outline is out of reach", &e)) {
                s.reach_stock_error = e;
                pending_label = "Stock outline reach check";
            }
            dev_rect("reach_stock_error");
            tip("Off (the default): a board edge out of the machine's reach is a warning (Makera's margin scan follows the path box, which is "
                "always checked). On: an error.");
            // switches (job keys "reach_warn", "front_snap"), on by default
            bool rw = s.reach_warn;
            if (ImGui::Checkbox("Board placed by eye: out of reach is a warning (Fit it in / Export anyway)", &rw)) {
                s.reach_warn = rw;
                pending_label = "Reach warning";
            }
            dev_rect("reach_warn");
            tip("On (the default): where a board placed by eye sits is a guess, so out of reach is a warning card, not a refusal; the "
                "machine's own soft limit stops a move that really is out of reach. Off: refused, as before. Against the bracket or with the "
                "origin from the machine it is always refused.");
            bool fs = s.front_snap;
            if (ImGui::Checkbox("Snap the stock 4 mm back from the plate's front edge", &fs)) {
                s.front_snap = fs;
                pending_label = "Front-edge snap";
            }
            dev_rect("front_snap");
            tip("Dragging the stock against the plate's front edge puts it at the front-edge rule instead: the machine can't reach the "
                "plate's front 2.83 mm, + 1 mm for a board placed by eye.");
        }
    }
    // the job's opening routines in file order, the working area and its check
    void job_start_list() {
        const auto& P = plan_shown;
        if (!s.routines.embed) return;
        ImGui::TextDisabled("Job start, in this order:");
        int n = 0;
        for (auto& st : P.steps) {
            ImGui::Text("%d.", ++n);
            ImGui::SameLine();
            ImGui::TextUnformatted(st.title.c_str());
            if (ImGui::IsItemHovered()) {
                std::string t = st.detail + "\n\n";
                for (auto& l : st.gcode) t += l + "\n";
                t += st.verified ? "VERIFIED: " : "UNVERIFIED: ";
                t += st.evidence;
                ImGui::SetTooltip("%s", t.c_str());
            }
            if (!st.verified) {
                ImGui::SameLine();
                ImGui::TextColored(kWarn, "UNVERIFIED");
            }
        }
        ImGui::Text("%d.", ++n);
        ImGui::SameLine();
        ImGui::TextUnformatted("The cutting toolpaths");
        if (P.bracket_origin_manual)
            ImGui::TextColored(kWarn, "Set the work origin (%.1f, %.1f) from anchor 1 in the app before starting.", P.origin_dx, P.origin_dy);
        if (P.area_known) {
            std::string line = P.area_line;
            const std::string tick = " \xE2\x9C\x93";  // the UI font has no check mark: an icon instead
            const bool has_tick = line.size() >= tick.size() && line.compare(line.size() - tick.size(), tick.size(), tick) == 0;
            if (has_tick) line.erase(line.size() - tick.size());
            if (has_tick) icon_inline(Icon::Check, ImGui::GetColorU32(kOk));  // the icon first: the text wraps under it
            ImGui::PushStyleColor(ImGuiCol_Text, P.area_fits ? kOk : kBad);
            ImGui::TextWrapped("%s", line.c_str());
            ImGui::PopStyleColor();
            dev_rect("area_line");
            tip("Bed coordinates of every toolpath plus the tool radius (the boundary trace), checked against the Z1's travel. The guard checks "
                "each move against the bracket, the clamps and the sensor.");
            for (auto& nt : P.area_notes) hint("%s.", nt.c_str());
        }
        const bool cur = s.result && s.result->external.empty() && s.result->pipe.guard_ran;
        if (cur && s.bracket_on && !std::isnan(s.result->pipe.guard.bracket_clear_h)) {
            const double c = s.result->pipe.guard.bracket_clear_h, hb = s.machine.bracket.height;
            if (std::isinf(c)) hint("L-bracket: no move comes near it.");
            else {
                ImGui::PushStyleColor(ImGuiCol_Text, s.machine.bracket.measured ? kOk : kWarn);
                ImGui::TextWrapped("L-bracket: every move clears a bracket up to %.1f mm tall (checked with %.1f mm%s).", c, hb,
                                   s.machine.bracket.measured ? ", measured" : ", UNVERIFIED: measure yours");
                ImGui::PopStyleColor();
                dev_rect("bracket_clear");
                tip("The lowest any part of a bit comes near the bracket's outline. If your bracket is taller than this, do not run the file "
                    "(enter its real height under Bed > Advanced: L-bracket).");
            }
        }
    }
    // what to set in Makera's app, the sender
    void makera_checklist() {
        heading("In Makera's app");
        anchor("makera_checklist");
        help_marker("Makera's app sends the file and runs the machine. It probes the origin, measures Z (Auto Z), traces the path box "
                    "(margin scan) and blows chips (Auto Blow). The file starts at the first bit's tool change.");
        if (s.routines.embed) {
            ImGui::TextColored(kWarn, "The routines are in this file: leave Auto Z, leveling and the margin scan OFF in the app.");
            return;
        }
        auto item = [&](const std::string& t) {
            ImGui::Bullet();
            std::string u = t;  // the sheet's **bold** marks are not shown here
            for (size_t q; (q = u.find("**")) != std::string::npos;) u.erase(q, 2);
            ImGui::TextWrapped("%s", u.c_str());
        };
        if (s.is_rotary()) {
            ImGui::TextColored(kWarn, "UNVERIFIED on the machine: run the rotary test file first (step 1).");
            item("Set Stock: 4-axis, " + z1::fmt2(s.L) + " mm long, " + z1::fmt2(s.W) + " mm across");
            item("Set Origin: 4-axis origin, offsets 0 / 0. X0 is the face of the chuck, Y0 the rotation axis");
            item("Auto Z ON (4-axis: it touches a fixed place). **Z0 is the rotation axis, never the top of the bar**");
            item("No leveling and no margin scan on the 4th axis");
            item("Turn the bar by hand once round before you start: it must clear the bed and the L-bracket");
        }
        // the exact steps for this placement, from the guard's reach checks of the calculated file
        const bool cur = s.result && s.result->external.empty() && s.result->pipe.guard_ran && !s.result->pipe.makera_steps.empty();
        if (cur) {
            const auto& P = s.result->pipe;
            const bool ok = P.guard.app.ran && P.guard.app.scan_ok && P.guard.app.probe_ok;
            ImGui::PushStyleColor(ImGuiCol_Text, ok ? kOk : kBad);
            ImGui::TextWrapped("%s", P.makera_steps.c_str());
            ImGui::PopStyleColor();
            dev_rect("makera_banner");
            tip("What to do in Makera's app for this placement, checked against the machine's reach (Machine > Calibrate reach).");
            for (auto& l : z1::makera_app_steps(s.result->job, P.guard, false)) item(l);
            for (auto& w : P.guard.app.warnings) {
                icon_inline(Icon::Warn, ImGui::GetColorU32(kWarn));
                ImGui::TextWrapped("%s", w.c_str());
            }
        } else if (!s.is_rotary()) {
            double ox = 0, oy = 0;
            s.origin_anchor_offset(ox, oy);
            if (!s.machine_file.empty()) {
                item(s.against_bracket() ? std::string("Board against the L-bracket; Set Stock: Anchor1")
                                         : "Board at bed X " + z1::fmt2(s.stock_x) + ", Y " + z1::fmt2(s.stock_y) + " (not against the L-bracket)");
                item("Set Origin: Anchor1, X offset " + z1::fmt2(ox) + ", Y offset " + z1::fmt2(oy) + " (" + (s.origin.z_bed ? "Z0 on the bed" : "Z0 = top") +
                     "); never \"Current Pos\"");
            } else {
                item(std::string("Origin at the stock's ") + origin_short(s.origin) + ", " + (s.origin.z_bed ? "Z0 on the bed" : "top"));
            }
            item("Auto Z and the margin scan: calculate first (the check says whether Makera's Auto Z point and scan box are in reach)");
            item("Auto Blow as you like");
        }
        if (s.is_two()) item(s.side == 0 ? std::string("This list is for the first side. Keep the board's position: the second side uses it again")
                                         : std::string("This list is for the second side: turn the board ") + (s.two.turn ? "left to right" : "front to back") + ", same corner, then set Z0 on its new top");
        std::string order;
        std::set<std::string> seen;
        for (int i = 0; i < (int)s.ops.size(); ++i) {
            const auto& o = s.ops[i];
            if (!o.enabled || o.tool < 0) continue;
            if (!seen.insert(s.tools[o.tool].id).second) continue;
            order += (order.empty() ? "" : ", ") + ("T" + std::to_string(s.tool_number(i)) + " " + tool_short(o.tool));
        }
        item("Bits in order: " + (order.empty() ? std::string("(no toolpath yet)") : order));
        item(z1::kBitSwapWarning);  // 
        if (s.result && s.result->external.empty())
            for (auto& w : s.result->pipe.collar_warnings) {
                icon_inline(Icon::Warn, ImGui::GetColorU32(kWarn));
                ImGui::TextWrapped("%s", w.c_str());
            }
    }
    void panel_export() {
        auto& R = s.result;
        struct Reason { std::string text; std::string link; std::function<void()> go; };
        std::vector<Reason> reasons;
        bool ok = false;
        if (!R) reasons.push_back({"Nothing calculated yet.", "Calculate", [this] { step = StepToolpaths; start_calc(-1, true); }});
        else if (!R->external.empty())
            reasons.push_back({"Step 3 shows an outside file being checked; export saves this job's own output.", "Calculate this job",
                               [this] { step = StepToolpaths; start_calc(-1, true); }});
        else {
            const std::string& vd = R->pipe.verdict;
            ok = vd == "PASS" || vd == "UNCHECKED";
            const bool complete = R->ops_included >= (int)s.ops.size();
            bool stale = false;
            for (int i = 0; i < (int)s.ops.size(); ++i) stale |= op_state(i) == OpState::Changed;
            if (!complete)
                reasons.push_back({"Only " + std::to_string(R->ops_included) + " of " + std::to_string(s.ops.size()) + " toolpaths are calculated.",
                                   "Calculate all", [this] { start_calc(-1, true); }});
            if (stale) reasons.push_back({"Settings changed after calculating.", "Recalculate", [this] { start_calc(-1, true); }});
            if (vd == "NOT CHECKED") reasons.push_back({"The safety check has not run.", "Run it", [this] { step = StepSimulate; start_calc(-1, true); }});
            else if (vd == "FAIL") reasons.push_back({"The guard refused this result: " + std::to_string(R->pipe.guard.violations.size()) + " problem lines.",
                                                      "Go to problem", [this] { step = StepSimulate; }});
            else if (!ok) reasons.push_back({R->pipe.refusal.empty() ? vd : R->pipe.refusal, "Go to step 3", [this] { step = StepSimulate; }});
            if (!complete || stale) ok = false;
            if (const std::string o = s.other_side_problem(); ok && !o.empty()) {
                ok = false;
                reasons.push_back({"Not ready: " + o + ".", "Show it", [this] { side_wanted = 1 - s.side; step = StepSimulate; }});
            }
            verdict_plate(vd, vd == "PASS" ? kOk : (ok || vd == "NOT CHECKED") ? kWarn : kBad);
            if (vd == "UNCHECKED" && ok) hint("Some items could not be verified (listed in step 3); the file may be saved, not yet cleared to run.");
        }
        // a board placed by eye that is short of reach: a warning card, not a refusal
        const bool card = R && R->external.empty() && R->pipe.guard_ran && s.reach_warn && R->pipe.guard.reach.is_warning() && ok;
        if (card) reach_card(*R);
        if (!card && !s.fit_note.empty() && R && R->external.empty() && R->pipe.guard_ran) {
            icon_inline(Icon::Ok, ImGui::GetColorU32(kOk));
            ImGui::TextColored(kOk, "%s Everything is in reach now.", s.fit_note.c_str());
            dev_rect("fit_note");
        }
        {
            std::string why;
            export_ok(&why);
            const bool card_open = card && reach_ack_for != R.get();
            if (card_open) why = "the reach warning above: Fit it in, or Export anyway";
            const int ex = blocked_button(s.is_two() ? "Export both sides + setup sheets..." : "Export G-code + setup sheet...", {-1, 52 * scale}, ok && !card_open, "Export is off: " + why + ". Click to go there.", true);
            dev_rect("export");
            anchor("export");
            if (ex == 1) save_gcode();
            if (ex == 2) {
                if (card_open) request_jump("reach_card");
                else if (R && R->external.empty() && R->pipe.verdict == "FAIL") { step = StepSimulate; request_jump("collisions"); }
                else if (!R || !reasons.empty()) { step = StepToolpaths; request_jump("calc_all"); }
            }
            if (ok) tip("Save the checked G-code and its setup sheet.");
        }
        for (auto& r : reasons) {
            ImGui::AlignTextToFramePadding();
            icon_inline(Icon::Warn, ImGui::GetColorU32(kWarn));
            ImGui::TextWrapped("%s", r.text.c_str());
            ImGui::SameLine();
            if (ImGui::SmallButton((r.link + "##" + r.text).c_str())) r.go();
        }
        if (R && R->external.empty() && !s.is_two() && R->pipe.verdict == "FAIL" && R->ops_included >= (int)s.ops.size()) {
            ImGui::PushStyleColor(ImGuiCol_Button, pal().light ? ImVec4{0.97f, 0.80f, 0.78f, 1} : ImVec4{0.45f, 0.12f, 0.10f, 1});
            if (ImGui::Button("Override the guard and save anyway...", {-1, 0})) { override_open = true; override_ack = false; }
            ImGui::PopStyleColor();
            tip("Only with a written reason; every problem is listed on the setup sheet.");
        }
        if (s.is_two()) {
            ImGui::Checkbox("Also one file per bit", &export_per_bit_on);
            dev_rect("two_per_bit");
            tip("Each side also as separate files, one per bit, each checked on the stock it starts on.");
        } else if (!s.is_rotary()) export_options();
        if (ImGui::Button("Save job", {-1, 0})) save_job();
        tip("Save the job file (Ctrl+S).");
        ImGui::Separator();
        anchor("sender");
        phone_panel(ok);
        ImGui::Separator();
        makera_checklist();
        ImGui::Separator();
        if (!s.is_rotary()) {
            machine_setup_section();
            ImGui::Separator();
        }
        const bool sheet_open = R && !R->pipe.setup_sheet.empty() && more_section("Setup sheet preview###sheet", "more_sheet", true);
        if (R && !R->pipe.setup_sheet.empty()) anchor("sheet");
        if (sheet_open) {
            ImGui::BeginChild("##sheet", {-1, 240 * scale}, ImGuiChildFlags_Borders);
            if (s.is_two() && R->two) { ImGui::TextWrapped("%s", R->two->sheet.c_str()); ImGui::Separator(); }
            ImGui::TextWrapped("%s", R->pipe.setup_sheet.c_str());
            ImGui::EndChild();
        }
    }

    // ---- the view's compact icon strip ------------------------------------------------
    void view_overlay(float x, float y) {
        ImGui::SetNextWindowPos({x, y}, ImGuiCond_Always, {1, 0});
        ImGui::SetNextWindowBgAlpha(0.80f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {5 * scale, 5 * scale});
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {4 * scale, 4 * scale});
        ImGui::Begin("##view", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove |
                                            ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing);
        const float b = 30 * scale;
        auto tog = [&](const char* id, Icon ic, bool& val, const char* tt, bool enabled = true) {
            ImGui::BeginDisabled(!enabled);
            if (icon_button(id, ic, tt, val && enabled, b)) val = !val;
            ImGui::EndDisabled();
            why_off(!enabled, id, std::string(tt) + " - off: nothing of this kind to show in this step yet.");
        };
        if (icon_button("##vframe", Icon::Frame, "Zoom to the selection, or everything (Z)", false, b)) zoom_to_selection();
        if (icon_button("##vmeasure", Icon::Ruler, "Measure: click two points (D). Esc ends.", measure_on, b)) set_measure(!measure_on);
        dev_rect("measure");
        const bool open = pref_bool("view_strip_open", false);
        if (icon_button("##vmore", Icon::Eye, open ? "Fold the view toggles" : "View toggles for this step (all of them are also in the View menu)", open, b))
            set_pref_bool("view_strip_open", !open);
        if (open) {
            if (step == StepSetup) {
                tog("##vstock", Icon::Box, v.show_stock, "Stock box");
                tog("##vkeep", Icon::Sensor, v.show_keepouts, "Tool sensor and clamps");
                tog("##vmodel", s.is_2d() ? Icon::Design : Icon::Model, s.is_2d() ? s.design_visible : s.model_visible, s.is_2d() ? "Design" : "Model");
            } else if (step == StepToolpaths) {
                tog("##vmodel", s.is_2d() ? Icon::Design : Icon::Model, s.is_2d() ? s.design_visible : s.model_visible, s.is_2d() ? "Design" : "Model");
                tog("##vpaths", Icon::Paths, paths_pref, "Toolpaths", v.has_paths());
                tog("##vplunge", Icon::Plunge, v.show_plunges, "Plunges", v.has_paths());
                tog("##vrapid", Icon::Rapid, v.show_rapids, "Rapids", v.has_paths());
            } else {
                tog("##vcarved", Icon::Carved, carved_pref, "Carved result", v.has_sim());
                tog("##vpaths", Icon::Paths, paths_pref, "Toolpaths (while the carved result is off)", v.has_paths());
                tog("##vkeep", Icon::Sensor, v.show_keepouts, "Tool sensor and clamps");
            }
        }
        ImGui::End();
        ImGui::PopStyleVar(2);
    }

    // ---- undo / redo of every edit ------------------------------------------------------
    // A snapshot is committed when nothing is being edited (no active widget, drag or pending rebuild) and the
    // project differs from the last snapshot; the action name comes from pending_label or from the difference.
    // default toolpaths take the recommended bit whenever what it depends on changes (material, model,
    // quality, owned bits). Not an undo step of its own: it is folded into the state the user's last edit made.
    void auto_bits_tick() {
        if (s.running() || !editable_step() || ImGui::IsAnyItemActive()) return;
        if (s.is_two() && s.side == 1) {  // its automatic bits are the first side's, unless only this side has such a toolpath
            for (auto& o : s.ops) {
                bool there = o.type == z1::OpType::Cutout;
                for (auto& a : s.side_ops) there |= a.type == o.type;
                if (there) continue;
                if (o.auto_bit && s.rec_key(o) != o.auto_key)
                    if (auto rv = s.recommendation_now(o)) { s.apply_view(o, *rv); o.auto_key = s.rec_key(o); committed = s.capture(); committed_key = s.state_key(); }
            }
            return;
        }
        for (int i = 0; i < (int)s.ops.size(); ++i) {
            OpUI& op = s.ops[i];
            if (!op.auto_bit) continue;
            const std::string k = s.rec_key(op);
            if (k == op.auto_key) continue;
            auto rv = s.recommendation(i);
            if (!rv) return;  // being worked out
            hist_tick();      // the user's own edit first, as its own step
            s.apply_view(op, *rv);
            op.auto_key = k;
            // an owned bit whenever one fits; the note says what it misses and what to consider buying
            op.auto_note.clear();
            if (op.tool >= 0 && !s.tools[op.tool].owned && s.owned_count() > 0)
                op.auto_note = rv->r.none_reason + " Using " + s.tools[op.tool].name + " from the library (not marked owned).";
            else if (!rv->r.none_reason.empty()) op.auto_note = rv->r.none_reason;
            committed = s.capture();
            committed_key = s.state_key();
            refresh_overlay();
        }
        if (s.is_two() && s.scene) {
            const std::string before = s.state_key();
            hist_tick();
            s.follow_first_side();
            if (s.state_key() != before) { committed = s.capture(); committed_key = s.state_key(); }
        }
    }
    // ---- two sides
    bool show_finished = false;
    void show_side(int k) {
        if (!s.is_two() || k == s.side || s.running()) return;
        hist_tick();
        playing = false;
        s.set_side(k);
        editing = -1;
        committed = s.capture();  // looking at the other side is not an edit
        committed_key = s.state_key();
        refresh_scene();
        swap_result();
    }
    // the result on show follows the side on show
    void swap_result() {
        if (!s.is_two() || !s.result || !s.result->other || s.result->setup_signature.find("|two" + std::to_string(s.side) + ",") != std::string::npos) return;
        auto o = s.result->other;
        s.result->other.reset();
        o->other = s.result;
        const bool sim = v.show_sim, paths = v.show_paths;
        show_result(o);
        v.show_sim = sim;
        v.show_paths = paths;
        apply_finished();
    }
    void apply_finished() {  // both sides' stock as one part, turned as the board lies now
        const bool on = show_finished && s.is_two() && s.result && s.result->two && s.result->two->finished.ran;
        if (!on) {
            v.set_carved(z1::Mesh{});
            if (s.result && s.result->pipe.guard_ran) v.set_sim(&s.result->pipe.guard.sim);
            player.reset();
            player_for = nullptr;
            return;
        }
        playing = false;
        player.reset();
        player_for = nullptr;
        static const z1::SimResult none;  // no height map: the view draws the mesh
        const z1::Mesh& p = s.result->two->part;
        v.set_carved(s.side == 0 ? p : z1::turned_mesh(p, s.two.turn, s.L, s.W, s.H));
        v.set_sim(&none);
        v.show_sim = true;
    }
    void side_switch() {
        static const char* const nm[2] = {"First side (top)", "Second side (bottom)"};
        for (int k = 0; k < 2; ++k) {
            if (k) ImGui::SameLine();
            const bool on = s.side == k;
            ImGui::BeginDisabled(s.running() && !on);
            if (ImGui::RadioButton(nm[k], on)) side_wanted = k;
            ImGui::EndDisabled();
            dev_rect(k ? "side_second" : "side_first");
            tip(k ? "The board turned over: what is carved then, and the cut-out." : "The board as it is first clamped.");
        }
        ImGui::Dummy({0, 4 * scale});
    }
    int side_wanted = -1;
    void side_tick() {
        if (!s.is_two()) { side_wanted = -1; show_finished = false; return; }
        if (step == StepSetup) side_wanted = 0;  // the model and the stock are set up on the first side
        if (side_wanted >= 0) show_side(side_wanted);
        if (!s.running()) side_wanted = -1;
        swap_result();  // after Undo / Redo
    }
    void two_sided_section(bool& changed) {
        row_label("Part in the board");
        ImGui::SetNextItemWidth(-1);
        int at = s.two.top < 0 ? 0 : 1;
        if (ImGui::Combo("##two_top", &at, "In the middle\0Top flush with the board\0")) { s.two.top = at ? 0 : -1; pending_label = "Part in the board"; changed = true; }
        dev_rect("two_top");
        tip("In the middle: both faces are carved clean. Top flush: the highest point keeps the board's own surface.");
        row_label("Turn over");
        ImGui::SetNextItemWidth(-1);
        if (ImGui::Combo("##two_turn", &s.two.turn, "Front to back\0Left to right\0")) { pending_label = "Turn over"; changed = true; }
        dev_rect("two_turn");
        tip("Front to back: the left edge stays on the left. Left to right: the front edge stays in front.");
        row_label("Line up with");
        ImGui::SetNextItemWidth(-1);
        int how = s.two.pins;
        if (ImGui::Combo("##two_pins", &how, "The same corner\0Two dowels\0")) { s.two.pins = how == 1; pending_label = "Line up the sides"; changed = true; }
        dev_rect("two_pins");
        tip("The same corner: push the turned board into the same stop. Its measured size must be right and its corners square.\n"
            "Two dowels: the first file makes two holes through the board into a scrap board under it.");
        if (s.two.pins) {
            if (rotary_number("Dowel", "two_pin_d", s.two.pin_d, "The dowels' diameter. The cut-out's bit makes the holes, 0.1 mm wider.", 12)) { pending_label = "Dowel"; changed = true; }
            if (rotary_number("Into the board below", "two_pin_depth", s.two.pin_depth, "How deep the holes go into the scrap board under the stock.", 20)) { pending_label = "Dowel depth"; changed = true; }
            ImGui::TextColored(kWarn, "The dowel file cuts %s mm below the stock.", z1::fmt2(s.two.pin_depth).c_str());
            hint("Fix a scrap board of at least %s mm under the stock.", z1::fmt2(s.two.pin_depth + 3).c_str());
        } else hint("Measure the board: a %s that is wrong by 0.5 mm shifts the sides by 0.5 mm.", s.two.turn ? "length (X)" : "width (Y)");
        if (rotary_number("Web, 0 = auto", "two_web", s.two.web, "Stock left between the two sides round the part. The tabs are made of it.", 20)) { pending_label = "Web"; changed = true; }
    }
    void save_two(const fs::path& to) {
        auto R = s.result;
        const std::string dir = to.parent_path().string(), base = to.stem().string();
        const auto& T = *R->two;
        const std::shared_ptr<Result> side[2] = {s.side == 0 ? R : R->other, s.side == 0 ? R->other : R};
        const SheetPage page = page_now();
        sheet_page_path.clear();
        std::string bad;
        int n = 0;
        auto put = [&](const std::string& name, const std::string& text) {
            std::ofstream f(fs::path(dir) / name, std::ios::binary);
            f << text;
            f.close();
            if (!f) bad = name;
            else if (fs::path(name).extension() == ".nc") ++n;
        };
        auto sheet = [&](const std::string& name, const std::string& text, bool main) {
            put(name, text);
            const std::string md = (fs::path(dir) / name).string();
            if (!write_sheet_page(md, page)) notes.info("The setup sheet's page could not be written; the .setup.md is there.", NoteLevel::Warn);
            else if (page.on && main) sheet_page_path = fs::path(md).replace_extension(".html").string();
        };
        if (T.pins) {
            put(base + z1::pins_suffix() + ".nc", z1::gcode_file_text(T.pins->gcode, R->job.gcode));
            sheet(base + z1::pins_suffix() + ".setup.md", T.pins->setup_sheet, false);
        }
        for (int k = 0; k < 2; ++k) {
            put(base + z1::side_suffix(k) + ".nc", z1::gcode_file_text(side[k]->pipe.gcode, side[k]->job.gcode));
            sheet(base + z1::side_suffix(k) + ".setup.md", side[k]->pipe.setup_sheet, false);
        }
        std::string order = T.sheet;  // it names the files as they were calculated
        for (const std::string& suf : {std::string(z1::pins_suffix()), std::string(z1::side_suffix(0)), std::string(z1::side_suffix(1))}) {
            const std::string was = "`" + s.job_name + suf + ".nc`", now = "`" + base + suf + ".nc`";
            for (size_t q = 0; (q = order.find(was, q)) != std::string::npos; q += now.size()) order.replace(q, was.size(), now);
        }
        sheet(base + ".setup.md", order, true);
        message = bad.empty() ? "Saved " + std::to_string(n) + " files and " + base + ".setup.md (the order of work) in " + dir : "Could not save " + bad;
        {
            std::lock_guard<std::mutex> lk(export_mx);
            export_summary = z1::export_summary_lines(R->job, R->pipe.guard);
            export_summary.push_back(message);
        }
        if (!bad.empty()) return;
        exported_for = R.get();
        if (export_per_bit_on) start_export(dir, base, {}, true, {{side[0], base + z1::side_suffix(0)}, {side[1], base + z1::side_suffix(1)}});
    }
    void hist_reset() {
        hist.clear();
        committed = s.capture();
        committed_key = s.state_key();
        pending_label.clear();
    }
    bool hist_idle() const { return (!ImGui::IsAnyItemActive() || number_field_resting()) && !xf_drag && rebuild_at < 0 && !gizmo_dragging; }
    void hist_tick() {
        if (!hist_idle()) return;
        const std::string k = s.state_key();
        if (k == committed_key) return;
        ProjectState now = s.capture();
        std::string label = pending_label.empty() ? describe_change(committed, now) : pending_label;
        hist.push(label, std::move(committed));
        committed = std::move(now);
        committed_key = k;
        pending_label.clear();
    }
    void apply_restore(const ProjectState& p) {
        s.restore(p);
        if (editing >= (int)s.ops.size()) editing = -1;
        if (s.model_path.empty()) v.model_selected = false;
        if (s.design_path.empty()) sel_design = false;
        rebuild_at = -1;
        refresh_scene();
        refresh_highlight();
        reconcile_result();
        committed = s.capture();
        committed_key = s.state_key();
    }
    void do_undo() {
        hist_tick();
        if (!hist.can_undo()) { message = "Nothing to undo."; return; }
        std::string lbl;
        ProjectState p = hist.undo(s.capture(), &lbl);
        apply_restore(p);
        message = "Undone: " + lbl;
    }
    void do_redo() {
        hist_tick();
        if (!hist.can_redo()) { message = "Nothing to redo."; return; }
        std::string lbl;
        ProjectState p = hist.redo(s.capture(), &lbl);
        apply_restore(p);
        message = "Redone: " + lbl;
    }

    // ---- selection --------------------------------------------------------------------------------------
    void select_all() {
        v.model_selected = !s.model_path.empty() && s.scene;
        sel_design = !s.design_path.empty();
    }
    void deselect() {
        v.model_selected = false;
        sel_design = false;
    }
    void delete_selected() {
        if (v.model_selected && !s.model_path.empty()) request_delete(1);
        else if (sel_design && !s.design_path.empty()) request_delete(2);
    }

    // ---- object list: models and designs, eye, rename, delete ---------------------------
    std::string object_name(int what) const {
        const std::string& nm = what == 1 ? s.model_name : s.design_name;
        const std::string& p = what == 1 ? s.model_path : s.design_path;
        return nm.empty() ? fs::path(p).stem().string() : nm;
    }
    void object_row(int what) {
        const bool is_model = what == 1;
        bool& vis = is_model ? s.model_visible : s.design_visible;
        const bool sel = is_model ? v.model_selected : sel_design;
        ImGui::PushID(what);
        const float bw = ImGui::GetFrameHeight(), sp = ImGui::GetStyle().ItemSpacing.x;
        if (icon_button("##eye", vis ? Icon::Eye : Icon::EyeOff, vis ? "Hide it in the 3D view (it is still machined)." : "Show it in the 3D view.")) {
            vis = !vis;
        }
        ImGui::SameLine();
        ImGui::AlignTextToFramePadding();
        icon_inline(is_model ? Icon::Model : Icon::Design, ImGui::GetColorU32(sel ? kAccentHi : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled)));
        std::string size;
        if (is_model && s.scene) {
            const auto& m = s.scene->model;
            char b[80];
            std::snprintf(b, sizeof b, "%.1f x %.1f x %.1f", m.bmax.x - m.bmin.x, m.bmax.y - m.bmin.y, m.bmax.z - m.bmin.z);
            size = b;
        } else if (!is_model && s.design) {
            char b[80];
            std::snprintf(b, sizeof b, "%zu shapes", s.design->shapes.size());
            size = b;
        }
        const float w = ImGui::GetContentRegionAvail().x - 2 * (bw + sp);
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        if (ImGui::Selectable(("##name" + std::to_string(what)).c_str(), sel, ImGuiSelectableFlags_AllowDoubleClick, {w, bw})) {
            const bool add = ImGui::GetIO().KeyCtrl;
            if (!add) deselect();
            if (is_model) v.model_selected = add ? !v.model_selected : true;
            else sel_design = add ? !sel_design : true;
            if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) { rename_what = what; rename_buf = object_name(what); ImGui::OpenPopup("Rename"); }
        }
        tip(is_model ? "The relief model. Click to select it (then M/R/S/F in the 3D view); double-click to rename."
                     : "The 2D design. Click to select it; double-click to rename.");
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float ty = p0.y + (bw - ImGui::GetTextLineHeight()) / 2;
        dl->PushClipRect(p0, {p0.x + w, p0.y + bw}, true);
        dl->AddText({p0.x + 4 * scale, ty}, ImGui::GetColorU32(vis ? ImGuiCol_Text : ImGuiCol_TextDisabled), object_name(what).c_str());
        const ImVec2 ts = ImGui::CalcTextSize(size.c_str());
        dl->AddText({p0.x + w - ts.x - 6 * scale, ty}, ImGui::GetColorU32(ImGuiCol_TextDisabled), size.c_str());
        dl->PopClipRect();
        ImGui::SameLine();
        if (icon_button("##ren", Icon::Pencil, "Rename it (the file is not changed).")) {
            rename_what = what;
            rename_buf = object_name(what);
            ImGui::OpenPopup("Rename");
        }
        ImGui::SameLine();
        if (icon_button("##del", Icon::Trash, "Delete it from the job. Toolpaths that need it are listed first; Ctrl+Z brings it back."))
            request_delete(what);
        dev_rect("obj_del_" + std::to_string(what));
        if (ImGui::BeginPopup("Rename")) {
            ImGui::TextUnformatted("Name in this job");
            if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
            const bool enter = ImGui::InputText("##rn", &rename_buf, ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::SameLine();
            if (ImGui::Button("OK") || enter) {
                pending_label = std::string("Rename ") + (rename_what == 1 ? "model" : "design");
                (rename_what == 1 ? s.model_name : s.design_name) = rename_buf;
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }
        ImGui::PopID();
    }
    void object_list() {
        heading("Objects");
        anchor("objects");
        help_marker("The relief model (STL) and, if you want, a 2D design (SVG / DXF) for engraving or cut-outs. The eye hides one in the "
                    "view; it is still machined. Click the model in the view to move, turn or scale it.");
        const bool has_model = !s.model_path.empty(), has_design = !s.design_path.empty();
        if (!s.is_2d() && has_model) object_row(1);
        if (has_design) object_row(2);
        if (!has_model && !has_design) {
            if (accent_button(s.is_2d() ? "Add design (SVG or DXF)..." : "Add model STL...", {-1, 34 * scale})) {
                if (s.is_2d()) open_design();
                else open_model();
            }
            dev_rect("obj_add");
            tip(s.is_2d() ? "Choose the drawing to cut; the stock is fitted to it." : "Choose the relief model; the stock is fitted to it.");
            hint(s.is_2d() ? "Nothing here yet: start with a drawing (SVG or DXF). The stock is sized to it."
                           : "Nothing here yet: start with the relief model (STL) you want to carve. The stock is sized to it, with a "
                             "2.5 mm border. A 2D design for engraving can be added too.");
            return;
        }
        const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
        if (!s.is_2d()) {
            if (ImGui::Button(has_model ? "Replace STL..." : "+ Model STL...", {half, 0})) {
                if (has_model) replace_model();
                else open_model();
            }
            dev_rect("obj_model_btn");
            tip(has_model ? "Load another STL in its place: the placement and the toolpaths are kept, then checked again."
                          : "Load the relief model.");
            ImGui::SameLine();
        }
        if (s.is_rotary() || s.is_two()) { ImGui::NewLine(); return; }  // drawings are not used here
        if (ImGui::Button(has_design ? "Replace design..." : "+ Design...", {s.is_2d() ? -1.0f : half, 0})) open_design();
        tip("A 2D drawing (SVG or DXF) for engraving, cut-out and drilling toolpaths.");
    }
    void replace_model() {
        std::string p = file_dialog(false, L"STL model (*.stl)\0*.stl\0All files\0*.*\0", s.model_path, L"stl");
        if (!p.empty()) replace_model_file(p);
    }
    void replace_model_file(const std::string& p) {
        const std::string old = fs::path(s.model_path).filename().string();
        std::string err;
        const ProjectState before = s.capture();
        if (!s.replace_model(p, err)) { message = "Could not replace the model: " + err; return; }
        pending_label = "Replace model with " + fs::path(p).filename().string();
        const bool stopped = s.running();
        refresh_scene();
        if (!s.scene) {  // could not place it at all: put the old one back
            s.restore(before);
            refresh_scene();
            message = "Could not place " + fs::path(p).filename().string() + ": " + s.scene_error;
            return;
        }
        // the old model's toolpaths and simulation are not the new one's
        if (stopped) s.cancel();
        clear_result(true);
        reconcile_result();
        std::string warn;
        if (s.scene->too_tall) warn += " It is taller than the stock.";
        if (s.model_exceeds_stock()) warn += " It reaches outside the stock.";
        message = "Replaced " + old + " with " + fs::path(p).filename().string() + ": placement and toolpaths kept." +
                  (warn.empty() ? " It fits the stock." : warn + " See the warning card.") + (stopped ? " The running calculation was cancelled." : "");
        if (s.remembered_unit(p) <= 0) check_units(false);
    }

    // ---- deleting a model / design: one confirmation when toolpaths depend on it -------------
    void request_delete(int what) {
        const auto deps = what == 1 ? s.ops_needing_model() : s.ops_needing_design();
        if (deps.empty()) { do_delete(what); return; }
        del_what = what;
        del_open = true;
    }
    void do_delete(int what) {
        const std::string nm = object_name(what);
        pending_label = std::string(what == 1 ? "Delete model " : "Delete design ") + nm;
        const bool stopped = s.running();
        if (stopped) s.cancel();  // first the calculation, then the model it was for
        clear_result(true);
        if (what == 1) { s.remove_model(); v.model_selected = false; s.model_name.clear(); }
        else { s.remove_design(); sel_design = false; s.design_name.clear(); }
        editing = -1;
        refresh_scene();
        refresh_highlight();
        message = std::string(what == 1 ? "Model " : "Design ") + nm + " deleted. Ctrl+Z brings it back." + (stopped ? " The running calculation was cancelled." : "");
    }
    void delete_modal() {
        if (del_open) { ImGui::OpenPopup("Delete?"); del_open = false; }
        ImGui::SetNextWindowSize({480 * scale, 0});
        if (ImGui::BeginPopupModal("Delete?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            kerf_window();
            const auto deps = del_what == 1 ? s.ops_needing_model() : s.ops_needing_design();
            ImGui::TextWrapped("Delete the %s \"%s\"? These toolpaths need it and are removed with it:", del_what == 1 ? "model" : "design",
                               object_name(del_what).c_str());
            for (int i : deps) ImGui::BulletText("%s", s.ops[i].name.c_str());
            hint("Edit > Undo (Ctrl+Z) brings everything back.");
            char b[120];
            std::snprintf(b, sizeof b, "Delete %s and %zu toolpath%s", del_what == 1 ? "model" : "design", deps.size(), deps.size() == 1 ? "" : "s");
            if (accent_button(b, {0, 0})) { do_delete(del_what); ImGui::CloseCurrentPopup(); }
            dev_rect("del_confirm");
            ImGui::SameLine();
            if (ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
    }
    void close_project() {
        leave_job();
        s.has_project = false;
        hist.clear();
        recovery_clear();
        show_start = true;
        message = "Project closed.";
    }

    // ---- autosave and crash recovery -------------------------------------
    static fs::path recovery_dir() {
        const char* ad = std::getenv("APPDATA");
        return fs::path(ad ? ad : ".") / "Burin" / "recovery";
    }
    void autosave_tick() {
        if (!s.has_project || show_start) return;
        const double now = glfwGetTime();
        if (autosave_last == 0) { autosave_last = now; return; }
        if (now - autosave_last < autosave_interval) return;
        autosave_last = now;
        if (!s.dirty()) return;
        const std::string k = s.state_key();
        if (k == autosaved_key) return;
        std::error_code ec;
        fs::create_directories(recovery_dir(), ec);
        {
            std::ofstream f(recovery_dir() / "recovery_job.json", std::ios::binary);
            f << s.job_text();
        }
        char tb[64];
        const std::time_t t = std::time(nullptr);
        std::strftime(tb, sizeof tb, "%Y-%m-%d %H:%M:%S", std::localtime(&t));
        {
            std::ofstream f(recovery_dir() / "recovery.info", std::ios::binary);
            f << GetCurrentProcessId() << "\n" << tb << "\n" << s.job_path << "\n";
        }
        autosaved_key = k;
        std::fprintf(stderr, "[burin] autosaved to %s at %s\n", (recovery_dir() / "recovery_job.json").string().c_str(), tb);
        std::fflush(stderr);
    }
    void recovery_clear() {
        std::error_code ec;
        fs::remove(recovery_dir() / "recovery_job.json", ec);
        fs::remove(recovery_dir() / "recovery.info", ec);
        autosaved_key.clear();
    }
    static bool process_alive(DWORD pid) {
        if (pid == 0 || pid == GetCurrentProcessId()) return false;
        HANDLE h = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, pid);
        if (!h) return false;
        DWORD code = 0;
        const bool alive = GetExitCodeProcess(h, &code) && code == STILL_ACTIVE;
        CloseHandle(h);
        return alive;
    }
    void recovery_check_at_start() {
        std::ifstream info(recovery_dir() / "recovery.info");
        if (!info) return;
        std::string pid_s, when, path;
        std::getline(info, pid_s);
        std::getline(info, when);
        std::getline(info, path);
        if (process_alive((DWORD)std::strtoul(pid_s.c_str(), nullptr, 10))) return;  // another Burin is running and owns it
        std::ifstream f(recovery_dir() / "recovery_job.json", std::ios::binary);
        std::stringstream ss;
        ss << f.rdbuf();
        recovery_text = ss.str();
        if (recovery_text.empty()) return;
        recovery_time = when;
        recovery_job_path = path;
        recovery_open = true;
    }
    void recovery_modal() {
        if (recovery_open) { ImGui::OpenPopup("Recover unsaved work?"); recovery_open = false; }
        ImGui::SetNextWindowSize({520 * scale, 0});
        if (ImGui::BeginPopupModal("Recover unsaved work?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            kerf_window();
            ImGui::TextWrapped("Burin did not close properly last time. A project was autosaved at %s%s%s.", recovery_time.c_str(),
                               recovery_job_path.empty() ? "" : " (", recovery_job_path.empty() ? "" : (fs::path(recovery_job_path).filename().string() + ")").c_str());
            hint("Recover opens it as unsaved changes; Discard deletes the recovery file.");
            const bool rec = accent_button("Recover", {140 * scale, 0});
            dev_rect("recover");
            if (rec) {
                std::string err;
                try {
                    const z1::Json j = z1::parse_json(recovery_text);
                    const std::string at = recovery_job_path.empty() ? (recovery_dir() / "recovery_job.json").string() : recovery_job_path;
                    if (s.apply_job_json(j, at, err)) {
                        s.job_path = recovery_job_path;
                        s.mark_unsaved();
                        after_load();
                        show_start = false;
                        message = "Recovered the project autosaved at " + recovery_time + ". Save it to keep it.";
                    } else message = "Could not recover: " + err;
                } catch (const std::exception& e) {
                    message = std::string("Could not recover: ") + e.what();
                }
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button("Discard", {140 * scale, 0})) {
                recovery_clear();
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }
    }

    // ---- notification cards from the project's state ---------------------------------
    // how far the placed model is over the stock: "15.0 mm over along X, 3.2 mm past the back" ("" = it fits)
    std::string overhang_text(bool height) const {
        if (!s.scene) return {};
        const auto& S = *s.scene;
        std::string t;
        if (s.is_rotary()) {
            const auto& q = s.rotary_sz;
            const double need = std::ceil(q.part_len + 2 * (q.trench + q.stub) - 1e-9);
            if (q.part_r > s.W / 2 + 1e-6) t = "the part turns in a " + z1::fmt2(2 * q.part_r) + " mm circle, the bar is " + z1::fmt2(s.W) + " mm";
            if (need > s.L + 1e-6) t += (t.empty() ? "" : "; ") + z1::fmt2(need) + " mm needed between chuck and tailstock, " + z1::fmt2(s.L) + " mm there";
            return t;
        }
        auto add = [&](double mm, const char* what) {
            char b[96];
            std::snprintf(b, sizeof b, "%s%.*f mm %s", t.empty() ? "" : ", ", mm < 0.1 ? 2 : 1, mm, what);
            t += b;
        };
        const double e = 0.01, w = S.fx1 - S.fx0, d = S.fy1 - S.fy0;
        if (w > s.L + e) add(w - s.L, "over along X");
        else {
            if (S.fx0 < -e) add(-S.fx0, "past the left side");
            if (S.fx1 > s.L + e) add(S.fx1 - s.L, "past the right side");
        }
        if (d > s.W + e) add(d - s.W, "over along Y");
        else {
            if (S.fy0 < -e) add(-S.fy0, "past the front");
            if (S.fy1 > s.W + e) add(S.fy1 - s.W, "past the back");
        }
        if (height && S.too_tall) add(S.model.bmax.z - S.model.bmin.z - s.H, "too tall");
        return t;
    }
    void scale_model_into_stock() {  // uniform, never larger: fits length, width and height
        if (!s.scene) return;
        const auto& m = s.scene->model;
        const double w = m.bmax.x - m.bmin.x, d = m.bmax.y - m.bmin.y, h = m.bmax.z - m.bmin.z;
        double k = 1;
        if (w > 0) k = std::min(k, s.L / w);
        if (d > 0) k = std::min(k, s.W / d);
        if (h > 0) k = std::min(k, s.H / h);
        if (s.is_rotary()) {  // the circle it turns in, and the room at both ends
            const auto& q = s.rotary_sz;
            k = std::min({1.0, (s.L - 2 * (q.trench + q.stub)) / std::max(1e-6, q.part_len), s.W / std::max(1e-6, 2 * q.part_r)});
            if (!(k > 0.01)) { message = "This bar is too short for any part with these bits: Fit to model sizes it."; return; }
        }
        k = std::floor(k * 1000) / 1000;
        z1::ModelTransform t = s.xf;
        t.scale *= k;
        t.scale_z *= k;
        t.ox = t.oy = 0;
        pending_label = "Scale model to the stock";
        xf_edit(t, 0);
        xf_rebuild();
        if (s.scene && s.model_exceeds_stock()) {  // placed by its STL coordinates: small enough now, but still off to a side
            t.ox += s.L / 2 - (s.scene->fx0 + s.scene->fx1) / 2;
            t.oy += s.W / 2 - (s.scene->fy0 + s.scene->fy1) / 2;
            xf_set(t, 0);
            xf_rebuild();
        }
        char b[120];
        std::snprintf(b, sizeof b, "Model scaled to %.1f %% to fit the %s x %s x %s mm stock.", 100 * k, z1::fmt2(s.L).c_str(), z1::fmt2(s.W).c_str(),
                      z1::fmt2(s.H).c_str());
        message = k < 1 ? std::string(b) : "Model centred in the stock (it was small enough).";
    }
    void report_conditions() {
        notes.begin_frame();
        if (s.running()) {
            char b[96];
            std::snprintf(b, sizeof b, "Calculating... %.0f s\n", calc_seconds());
            if (s.cancelling()) notes.condition("busy", NoteLevel::Busy, "Stopping the calculation...");
            else notes.condition("busy", NoteLevel::Busy, b + s.progress(), {{"Cancel", [this] { s.cancel(); }, "Stop the calculation (within about a second)."}});
        }
        if (s.scene && s.scene->too_tall) {
            const auto& m = s.scene->model;
            const double mz = m.bmax.z - m.bmin.z;
            char b[200];
            std::snprintf(b, sizeof b, "Model is taller than the stock (%.2f mm on a %.2f mm stock).", mz, s.H);
            notes.condition("too_tall", NoteLevel::Warn, b,
                            {{"Fit stock height", [this, mz] { pending_label = "Fit stock height"; s.H = std::ceil(mz) + 1; refresh_scene(); },
                              "Make the stock 1 mm taller than the model (rounded up)."},
                             {"Scale model to stock", [this] { scale_model_into_stock(); }, "Shrink the model evenly until it fits the stock."}});
        }
        if (s.scene && s.is_rotary() && s.model_exceeds_stock())
            notes.condition("exceeds", NoteLevel::Warn, "The bar is too small for this part: " + overhang_text(false) + ".",
                            {{"Fit stock to model", [this] { fit_stock_now(); }, "The smallest bar this part can be carved from."},
                             {"Scale the model to this stock", [this] { scale_model_into_stock(); }, "Shrink the model evenly until it fits this bar."}});
        else if (s.scene && s.model_exceeds_stock()) {
            const auto& m = s.scene->model;
            char b[300];
            std::snprintf(b, sizeof b, "The model (%.1f x %.1f mm) reaches outside the %s x %s mm stock: %s. Only the part over the stock is carved.",
                          m.bmax.x - m.bmin.x, m.bmax.y - m.bmin.y, z1::fmt2(s.L).c_str(), z1::fmt2(s.W).c_str(), overhang_text(false).c_str());
            notes.condition("exceeds", NoteLevel::Warn, b,
                            {{"Scale the model to this stock", [this] { scale_model_into_stock(); }, "Shrink the model evenly until it fits this stock."},
                             {"Fit stock to model", [this] { pending_label = "Fit stock to model"; s.fit_stock_to_model(); s.auto_place_stock(); refresh_scene(); },
                              "Size the stock to the model and centre the model."}});
        }
        if (!s.scene_error.empty() && !s.model_path.empty()) notes.condition("scene", NoteLevel::Error, "Model: " + s.scene_error);
        if (!s.design_error.empty() && !s.design_path.empty()) notes.condition("design", NoteLevel::Error, "Design: " + s.design_error);
        const auto bp = s.bed_problems();
        if (!bp.empty()) {
            std::string t;
            for (auto& p : bp) t += (t.empty() ? "" : "\n") + p;
            std::vector<NoteAction> acts = {{s.bracket_on ? "Put it against the L-bracket" : "Move it to the centre of the bed",
                                             [this] { pending_label = "Move stock on the bed"; s.auto_place_stock(true); refresh_bed(); refresh_overlay(); },
                                             "Place the stock where it fits: against the L-bracket when it is on, else in the middle of the bed."}};
            if (s.bracket_on) {
                acts.push_back({"Turn the bracket off", [this] { pending_label = "Take the L-bracket off the bed"; s.bracket_on = false; refresh_bed(); refresh_overlay(); },
                                "Take the bracket off the bed for this job."});
                acts.push_back({"Move the stock off the bracket", [this] { snap_to(z1::StockSnap::Centre); }, "Move the stock to the centre of the bed."});
            }
            notes.condition("bed", NoteLevel::Error, t, acts);
        }
        if (plan_shown.z_moved && !plan_shown.z_note.empty() && (!s.model_path.empty() || !s.design_path.empty()))
            notes.condition("zprobe", NoteLevel::Warn, plan_shown.z_note,
                            {{"Show the bed", [this] { step = StepSetup; set_pref_bool("more_bed", true); }, "Open the bed map (the cyan dot is the probe point)."}});
        if (step == StepToolpaths && !s.tools.empty() && s.owned_count() == 0)
            notes.condition("owned", NoteLevel::Info, "Mark the bits you own for better recommendations.",
                            {{"Open the tool library", [this] { open_tool_library(-1); }, "Tick Owned on the bits you have (or measure them)."}});
        if (step == StepToolpaths) {  // one card for every default toolpath whose recommended bit is not yours (step 2 only)
            std::string t;
            int first = -1;
            for (int i = 0; i < (int)s.ops.size(); ++i) {
                const auto& op = s.ops[i];
                if (!op.auto_bit || op.auto_note.empty()) continue;
                if (first < 0) first = i;
                t += (t.empty() ? "" : "\n") + op.name + ": " + op.auto_note;
            }
            if (first >= 0)
                notes.condition("autobit", NoteLevel::Warn, t,
                                {{"Choose the bit", [this, first] { open_picker(first); }, "Open the tool library for this toolpath."}});
        }
        const bool outside_file = s.result && !s.result->external.empty();
        if (!plan_shown.warnings.empty() && s.routines.embed && !outside_file && (!s.model_path.empty() || !s.design_path.empty())) {
            std::string t;
            for (auto& w : plan_shown.warnings)
                if (w != plan_shown.z_note) t += (t.empty() ? "" : "\n") + w;
            if (!t.empty()) notes.condition("routines", NoteLevel::Warn, t,
                            {{"Move the stock so the probe can reach", [this] { pending_label = "Move stock on the bed"; s.auto_place_stock(true); refresh_bed(); refresh_overlay(); },
                              "Place the stock with room round it for the probe."}});
        }
        // refused for the L-bracket -> the two fixes as buttons and the heights in one line
        if (s.bracket_on && s.result && s.result->external.empty() && s.result->pipe.verdict == "FAIL") {
            int nb = 0;
            for (auto& vv : s.result->pipe.guard.violations) nb += vv.detail.find("L-bracket") != std::string::npos;
            if (nb > 0) {
                char b[300];
                std::snprintf(b, sizeof b, "The L-bracket is in the way: %d move%s come%s too close to it.\nThe stock is %s mm tall; the bracket is %s mm%s.",
                              nb, nb == 1 ? "" : "s", nb == 1 ? "s" : "", z1::fmt2(s.H).c_str(), z1::fmt2(s.machine.bracket.height).c_str(),
                              s.machine.bracket.measured ? " (measured)" : " (UNVERIFIED)");
                notes.condition("bracket_refused", NoteLevel::Error, b,
                                {{"Turn the bracket off", [this] { pending_label = "Take the L-bracket off the bed"; s.bracket_on = false; refresh_bed(); refresh_overlay(); message = "L-bracket off: calculate again."; },
                                  "Take the bracket off the bed for this job (it is then not drawn or checked)."},
                                 {"Move the stock off the bracket", [this] { snap_to(z1::StockSnap::Centre); message = "Stock moved to the centre of the bed: calculate again."; },
                                  "Move the stock to the centre of the bed, away from the bracket."}});
            }
        }
        // the collar, only when a cut comes within 3 mm of the bit's stick-out
        if (s.result && s.result->external.empty() && !s.result->pipe.collar_warnings.empty()) {
            std::string t;
            for (auto& w : s.result->pipe.collar_warnings) t += (t.empty() ? "" : "\n") + w;
            notes.condition("collar", NoteLevel::Warn, t, {{"Show the bits", [this] { step = StepExport; request_jump("makera_checklist"); }, "The bits in order (step 4)."}});
        }
        // Turbo, once
        bool turbo = s.speed == 2;
        for (auto& o : s.ops) turbo |= o.speed == 2;
        if (turbo && !pref_bool("turbo_card_seen", false))
            notes.condition("turbo", NoteLevel::Warn, "Turbo raises feeds up to 1.5x and cuts deeper per pass. Try it on scrap first, and stay near the stop button.",
                            {{"Got it", [] { set_pref_bool("turbo_card_seen", true); }, "Do not show this again."}});
        if (s.result && s.result->external.empty() && s.result->pipe.verdict == "FAIL" && step != StepSimulate)
            notes.condition("fail", NoteLevel::Error,
                            "The safety check refused this job (" + std::to_string(s.result->pipe.guard.violations.size()) + " problem lines).",
                            {{"Show them", [this] { step = StepSimulate; }, "Open step 3 with the list of problems."}});
    }
    // ---- direct manipulation in the 3D view (PrusaSlicer keymap) ---------------------------
    enum { GzNone = 0, GzMove, GzRotate, GzScale, GzFace };
    int gz = GzNone;
    int gz_hover = -1;   // handle under the mouse: 0 X arrow, 1 Y arrow, 2 move centre, 10 ring, 20-23 corners,
                         // 24/25 X+/X-, 26/27 Y+/Y-, 28 Z (height), 100+i face i
    int drag_kind = 0;   // 0 none, 1 orbit, 2 pan, 3 model body, 4 handle
    int drag_handle = -1;
    float press_x = -1, press_y = -1;
    int press_button = -1;
    bool press_moved = false, press_on_model = false;
    z1::ModelTransform drag_t0;
    Vec3 drag_p0{}, drag_c{};
    float drag_plane_z = 0, drag_my0 = 0, drag_pxmm = 1, drag_h0 = 1;
    std::string gz_readout;
    bool open_ctx = false, show_keys = false;
    int mf_version = -1;  // model-frame extents (per-axis scale handles), per scene version
    float mf_a = 0, mf_b = 0;
    Vec3 mf_c{};
    int ff_version = -1;  // flat faces of the placed model (place on face), per scene version
    std::vector<z1::FlatFace> ff;
    int face_hover = -1;

    bool editable_step() const { return step == StepSetup || step == StepToolpaths; }  // the second side: the view turns to step 1 first (gizmo_side)
    bool gizmo_side() const { return !s.is_two() || s.side == 0; }
    Vec3 shown(Vec3 p) const { return v.model_xf.apply(p); }  // built geometry -> as shown (live preview)
    Vec3 top_centre() const {
        const Vec3 a = v.model_min(), b = v.model_max();
        return {(a.x + b.x) / 2, (a.y + b.y) / 2, b.z};
    }
    float model_span() const {
        const Vec3 a = v.model_min(), b = v.model_max();
        return std::max(b.x - a.x, b.y - a.y);
    }
    void ensure_mf() {
        if (!s.scene || mf_version == s.scene_version) return;
        mf_version = s.scene_version;
        const auto& m = s.scene->model;
        const double th = xf_built.rotate * M_PI / 180, c = std::cos(th), sn = std::sin(th);
        double u0 = 1e300, u1 = -1e300, w0 = 1e300, w1 = -1e300;
        for (auto& p : m.v) {
            const double u = p.x * c + p.y * sn, w = -p.x * sn + p.y * c;
            u0 = std::min(u0, u); u1 = std::max(u1, u);
            w0 = std::min(w0, w); w1 = std::max(w1, w);
        }
        mf_a = (float)(u1 - u0) / 2;
        mf_b = (float)(w1 - w0) / 2;
        const double uc = (u0 + u1) / 2, wc = (w0 + w1) / 2;
        mf_c = {(float)(uc * c - wc * sn), (float)(uc * sn + wc * c), v.model_max().z};
    }
    void ensure_faces() {
        if (!s.scene || ff_version == s.scene_version) return;
        ff_version = s.scene_version;
        ff = z1::flat_faces(s.scene->model, 30);
        if (!ff.empty()) {
            const double big = ff[0].area;
            ff.erase(std::remove_if(ff.begin(), ff.end(), [&](const z1::FlatFace& f) { return f.area < 0.02 * big; }), ff.end());
        }
    }
    // the point on the horizontal plane z = h under window pixel (mx, my)
    bool plane_hit(float mx, float my, float h, Vec3& p) const {
        Vec3 o, d;
        if (!v.ray(mx, my, o, d) || std::fabs(d.z) < 1e-6f) return false;
        const float k = (h - o.z) / d.z;
        if (k <= 0) return false;
        p = o + d * k;
        return true;
    }
    // ray against the shown model mesh (exact triangles)
    bool pick_model(float mx, float my, Vec3& hit) const {
        if (!s.scene || !v.has_model() || !s.model_visible) return false;
        Vec3 o, d;
        if (!v.ray(mx, my, o, d)) return false;
        const Mat4 inv = v.model_xf.inverse();
        const Vec3 lo = inv.apply(o), ld = inv.apply_dir(d);
        {  // bounding box first
            const Vec3 a = v.model_min(), b = v.model_max();
            float t0 = 0, t1 = 1e30f;
            const float O[3] = {lo.x, lo.y, lo.z}, D[3] = {ld.x, ld.y, ld.z}, A[3] = {a.x, a.y, a.z}, B[3] = {b.x, b.y, b.z};
            for (int k = 0; k < 3; ++k) {
                if (std::fabs(D[k]) < 1e-12f) { if (O[k] < A[k] || O[k] > B[k]) return false; continue; }
                float ta = (A[k] - O[k]) / D[k], tb = (B[k] - O[k]) / D[k];
                if (ta > tb) std::swap(ta, tb);
                t0 = std::max(t0, ta);
                t1 = std::min(t1, tb);
                if (t0 > t1) return false;
            }
        }
        const auto& m = s.scene->model;
        double best = 1e300;
        const double ox = lo.x, oy = lo.y, oz = lo.z, dx = ld.x, dy = ld.y, dz = ld.z;
        for (auto& f : m.f) {
            const z1::V3 &A = m.v[f[0]], &B = m.v[f[1]], &C = m.v[f[2]];
            const double e1x = B.x - A.x, e1y = B.y - A.y, e1z = B.z - A.z, e2x = C.x - A.x, e2y = C.y - A.y, e2z = C.z - A.z;
            const double px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x;
            const double det = e1x * px + e1y * py + e1z * pz;
            if (std::fabs(det) < 1e-14) continue;
            const double inv_det = 1 / det, tx = ox - A.x, ty = oy - A.y, tz = oz - A.z;
            const double u = (tx * px + ty * py + tz * pz) * inv_det;
            if (u < 0 || u > 1) continue;
            const double qx = ty * e1z - tz * e1y, qy = tz * e1x - tx * e1z, qz = tx * e1y - ty * e1x;
            const double w = (dx * qx + dy * qy + dz * qz) * inv_det;
            if (w < 0 || u + w > 1) continue;
            const double t = (e2x * qx + e2y * qy + e2z * qz) * inv_det;
            if (t > 1e-6 && t < best) best = t;
        }
        if (best >= 1e300) return false;
        hit = v.model_xf.apply(lo + ld * (float)best);
        return true;
    }
    bool hit_design(float mx, float my) const {
        if (!s.design || !s.design_visible) return false;
        Vec3 p;
        if (!plane_hit(mx, my, 0, p)) return false;
        Vec3 o, d;
        v.ray(mx, my, o, d);
        const float dist = std::sqrt(dot(p - o, p - o));
        const double tol = 8.0 * 2 * dist * std::tan(v.cam.fov / 2) / std::max(1.0f, v.scr_h);
        for (auto& sh : s.design->shapes) {
            auto near_path = [&](const z1::Path2& q) {
                for (size_t i = 1; i < q.size(); ++i) {
                    const double ax = q[i - 1].x(), ay = q[i - 1].y(), ex = q[i].x() - ax, ey = q[i].y() - ay;
                    const double t = std::clamp(((p.x - ax) * ex + (p.y - ay) * ey) / std::max(1e-12, ex * ex + ey * ey), 0.0, 1.0);
                    if (std::hypot(ax + t * ex - p.x, ay + t * ey - p.y) < tol) return true;
                }
                return false;
            };
            for (auto& r : sh.rings) if (near_path(r)) return true;
            for (auto& l : sh.lines) if (near_path(l)) return true;
        }
        return false;
    }

    // ---- handles: positions (as shown), drawing and hit test -----------------------------------------------
    struct Handle { int id; Vec3 a, b; int shape; };  // shape 0 arrow a->b, 1 square at a, 2 ring (a centre, b.x radius)
    std::vector<Handle> handles() {
        std::vector<Handle> h;
        if (!model_ok() || !v.model_selected || !editable_step() || !s.model_visible) return h;
        const Vec3 c = shown(top_centre());
        const float span = std::max(4.0f, model_span());
        if (gz == GzMove) {
            const float L = std::max(12.0f, span * 0.35f);
            h.push_back({0, c, c + Vec3{L, 0, 0}, 0});
            h.push_back({1, c, c + Vec3{0, L, 0}, 0});
            h.push_back({2, c, c, 1});
        } else if (gz == GzRotate) {
            const Vec3 a = v.model_min(), b = v.model_max();
            const float r = 0.5f * std::hypot(b.x - a.x, b.y - a.y) + 4;
            h.push_back({10, c, {r, 0, 0}, 2});
        } else if (gz == GzScale) {
            ensure_mf();
            const Vec3 b = v.model_max();
            const double th = xf_built.rotate * M_PI / 180;
            const Vec3 ux{(float)std::cos(th), (float)std::sin(th), 0}, uy{-(float)std::sin(th), (float)std::cos(th), 0};
            const Vec3 mc{mf_c.x, mf_c.y, b.z};
            const float sx[4] = {-1, 1, 1, -1}, sy[4] = {-1, -1, 1, 1};
            for (int k = 0; k < 4; ++k) {
                const Vec3 q = shown(mc + ux * (sx[k] * mf_a) + uy * (sy[k] * mf_b));
                h.push_back({20 + k, q, q, 1});
            }
            h.push_back({24, shown(mc + ux * (mf_a + 3)), shown(mc + ux * (mf_a + 3)), 1});
            h.push_back({25, shown(mc - ux * (mf_a + 3)), shown(mc - ux * (mf_a + 3)), 1});
            h.push_back({26, shown(mc + uy * (mf_b + 3)), shown(mc + uy * (mf_b + 3)), 1});
            h.push_back({27, shown(mc - uy * (mf_b + 3)), shown(mc - uy * (mf_b + 3)), 1});
            const float L = std::max(10.0f, span * 0.3f);
            h.push_back({28, c, c + Vec3{0, 0, L}, 0});
        }
        return h;
    }
    static float seg_dist(ImVec2 p, ImVec2 a, ImVec2 b) {
        const float ex = b.x - a.x, ey = b.y - a.y, l2 = ex * ex + ey * ey;
        const float t = l2 > 0 ? std::clamp(((p.x - a.x) * ex + (p.y - a.y) * ey) / l2, 0.0f, 1.0f) : 0.0f;
        return std::hypot(a.x + t * ex - p.x, a.y + t * ey - p.y);
    }
    int gizmo_hit(float mx, float my) {
        const ImVec2 m{mx, my};
        int best = -1;
        float bd = 9 * scale;
        for (auto& h : handles()) {
            float d = 1e9f, ax, ay, bx, by;
            if (!v.project(h.a, ax, ay)) continue;
            if (h.shape == 0 && v.project(h.b, bx, by)) d = seg_dist(m, {ax, ay}, {bx, by});
            else if (h.shape == 1) d = std::hypot(mx - ax, my - ay) - 2 * scale;
            else if (h.shape == 2) {
                float px0 = 0, py0 = 0;
                for (int k = 0; k <= 72; ++k) {
                    const float t = k * 6.2831853f / 72;
                    float px, py;
                    if (!v.project(h.a + Vec3{h.b.x * std::cos(t), h.b.x * std::sin(t), 0}, px, py)) continue;
                    if (k) d = std::min(d, seg_dist(m, {px0, py0}, {px, py}));
                    px0 = px; py0 = py;
                }
            }
            if (d < bd) { bd = d; best = h.id; }
        }
        if (best < 0 && gz == GzFace && v.model_selected && editable_step()) {
            ensure_faces();
            face_hover = -1;
            float bestz = 1e30f;
            for (int i = 0; i < (int)ff.size(); ++i) {
                if (ff[i].n.z < -0.999) continue;  // already lying on it
                std::vector<ImVec2> poly;
                for (auto& q : ff[i].outline) {
                    float px, py;
                    if (v.project(shown({(float)q.x, (float)q.y, (float)q.z}), px, py)) poly.push_back({px, py});
                }
                if (poly.size() < 3) continue;
                bool in = false;
                for (size_t a = 0, b = poly.size() - 1; a < poly.size(); b = a++)
                    if ((poly[a].y > my) != (poly[b].y > my) && mx < (poly[b].x - poly[a].x) * (my - poly[a].y) / (poly[b].y - poly[a].y) + poly[a].x) in = !in;
                if (!in) continue;
                // nearest face to the camera wins
                Vec3 cen{};
                for (auto& q : ff[i].outline) cen = cen + Vec3{(float)q.x, (float)q.y, (float)q.z};
                cen = cen * (1.0f / ff[i].outline.size());
                const Vec3 e = v.cam.eye();
                const float dz = dot(cen - e, cen - e);
                if (dz < bestz) { bestz = dz; best = 100 + i; }
            }
        }
        return best;
    }
    void draw_gizmo() {
        if (!model_ok() || !v.model_selected || !editable_step() || !s.model_visible) return;
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        dl->PushClipRect({v.scr_x, v.scr_y}, {v.scr_x + v.scr_w, v.scr_y + v.scr_h}, true);
        const int active = drag_kind == 4 ? drag_handle : gz_hover;
        auto colour = [&](int id) -> ImU32 {
            if (id == active) return pal().handle_active;
            if (id == 0 || id == 24 || id == 25) return IM_COL32(240, 80, 80, 255);
            if (id == 1 || id == 26 || id == 27) return IM_COL32(90, 220, 90, 255);
            if (id == 28) return IM_COL32(110, 150, 255, 255);
            return look_new() ? (pal().light ? kerf().maple_edge : kerf().maple_hi) : IM_COL32(255, 170, 60, 255);
        };
        for (auto& h : handles()) {
            float ax, ay, bx, by;
            if (!v.project(h.a, ax, ay)) continue;
            const ImU32 col = colour(h.id);
            if (h.shape == 0 && v.project(h.b, bx, by)) {
                dl->AddLine({ax, ay}, {bx, by}, col, 3 * scale);
                const float dx = bx - ax, dy = by - ay, l = std::max(1.0f, std::hypot(dx, dy)), ux = dx / l, uy = dy / l, hs = 9 * scale;
                dl->AddTriangleFilled({bx + ux * hs, by + uy * hs}, {bx - uy * hs * 0.6f, by + ux * hs * 0.6f}, {bx + uy * hs * 0.6f, by - ux * hs * 0.6f}, col);
            } else if (h.shape == 1) {
                const float r = (h.id == 2 ? 7.0f : 6.0f) * scale;
                dl->AddRectFilled({ax - r, ay - r}, {ax + r, ay + r}, col, 2 * scale);
                dl->AddRect({ax - r, ay - r}, {ax + r, ay + r}, IM_COL32(20, 20, 24, 255), 2 * scale, 0, 1.5f * scale);
            } else if (h.shape == 2) {
                std::vector<ImVec2> pts;
                for (int k = 0; k <= 96; ++k) {
                    const float t = k * 6.2831853f / 96;
                    float px, py;
                    if (v.project(h.a + Vec3{h.b.x * std::cos(t), h.b.x * std::sin(t), 0}, px, py)) pts.push_back({px, py});
                }
                dl->AddPolyline(pts.data(), (int)pts.size(), col, 0, 3 * scale);
                for (int k = 0; k < 24; ++k) {  // 15 degree snap marks
                    const float t = k * 6.2831853f / 24, r0 = h.b.x, r1 = h.b.x + (k % 6 == 0 ? 4.0f : 2.0f);
                    float px, py, qx, qy;
                    if (v.project(h.a + Vec3{r0 * std::cos(t), r0 * std::sin(t), 0}, px, py) && v.project(h.a + Vec3{r1 * std::cos(t), r1 * std::sin(t), 0}, qx, qy))
                        dl->AddLine({px, py}, {qx, qy}, col, 1.5f * scale);
                }
            }
        }
        if (gz == GzFace) {
            ensure_faces();
            for (int i = 0; i < (int)ff.size(); ++i) {
                std::vector<ImVec2> poly;
                for (auto& q : ff[i].outline) {
                    float px, py;
                    if (v.project(shown({(float)q.x, (float)q.y, (float)q.z}), px, py)) poly.push_back({px, py});
                }
                if (poly.size() < 3) continue;
                const bool down = ff[i].n.z < -0.999, hov = active == 100 + i;
                const ImU32 mp = look_new() ? kerf().maple & 0x00FFFFFF : IM_COL32(255, 160, 60, 0);
                const ImU32 fill = down ? IM_COL32(120, 120, 130, 40) : hov ? mp | 0x96000000 : mp | 0x37000000;
                dl->AddConvexPolyFilled(poly.data(), (int)poly.size(), fill);
                dl->AddPolyline(poly.data(), (int)poly.size(), hov ? IM_COL32(255, 255, 255, 255) : look_new() ? (pal().light ? kerf().maple_edge : kerf().maple_hi) : IM_COL32(255, 170, 70, 200), ImDrawFlags_Closed,
                                (hov ? 2.5f : 1.2f) * scale);
            }
        }
        if (!gz_readout.empty() && drag_kind >= 3) {
            const ImVec2 m = ImGui::GetMousePos();
            const ImVec2 ts = ImGui::CalcTextSize(gz_readout.c_str());
            dl->AddRectFilled({m.x + 16 * scale, m.y + 14 * scale}, {m.x + 24 * scale + ts.x, m.y + 20 * scale + ts.y}, pal().pill_bg, 4 * scale);
            dl->AddText({m.x + 20 * scale, m.y + 17 * scale}, pal().pill_text, gz_readout.c_str());
        }
        dl->PopClipRect();
    }

    // ---- dragging --------------------------------------------------------------------------------------
    void begin_xf_drag(int kind, int handle, float mx, float my, float plane_z) {
        drag_kind = kind;
        drag_handle = handle;
        drag_t0 = s.xf;
        drag_plane_z = plane_z;
        drag_c = shown(top_centre());
        drag_my0 = my;
        plane_hit(mx, my, plane_z, drag_p0);
        if (handle == 28) {  // pixels per mm along Z at the handle
            float ax, ay, bx, by;
            drag_pxmm = (v.project(drag_c, ax, ay) && v.project(drag_c + Vec3{0, 0, 1}, bx, by)) ? std::max(0.05f, std::hypot(bx - ax, by - ay)) : 1.0f;
            drag_h0 = std::max(0.01f, v.model_max().z - v.model_min().z);
        }
        if (handle >= 24 && handle <= 27) ensure_mf();
        xf_drag = true;
        gz_readout.clear();
    }
    void update_xf_drag(float mx, float my, bool shift) {
        z1::ModelTransform t = drag_t0;
        Vec3 p;
        const bool have = plane_hit(mx, my, drag_plane_z, p);
        char b[120] = "";
        if (drag_kind == 3 || drag_handle == 0 || drag_handle == 1 || drag_handle == 2) {
            if (!have) return;
            double dx = p.x - drag_p0.x, dy = p.y - drag_p0.y;
            if (drag_handle == 0) dy = 0;
            if (drag_handle == 1) dx = 0;
            if (drag_kind == 3 && shift) { if (std::fabs(dx) > std::fabs(dy)) dy = 0; else dx = 0; }  // Shift: one axis
            if (drag_kind == 4 && shift) { dx = std::round(dx); dy = std::round(dy); }                 // Shift on the gizmo: 1 mm
            t.ox += dx;
            t.oy += dy;
            std::snprintf(b, sizeof b, "X %+.2f  Y %+.2f mm", dx, dy);
        } else if (drag_handle == 10) {
            if (!have) return;
            const double a0 = std::atan2(drag_p0.y - drag_c.y, drag_p0.x - drag_c.x), a1 = std::atan2(p.y - drag_c.y, p.x - drag_c.x);
            double d = std::remainder((a1 - a0) * 180 / M_PI, 360.0);
            if (shift) d = std::round(d / 15) * 15;
            t.rotate = std::remainder(drag_t0.rotate + d, 360.0);
            std::snprintf(b, sizeof b, "%+.1f deg  (now %.1f)%s", d, t.rotate, shift ? "  snap 15" : "");
        } else if (drag_handle >= 20 && drag_handle <= 23) {
            if (!have) return;
            const double r0 = std::hypot(drag_p0.x - drag_c.x, drag_p0.y - drag_c.y), r1 = std::hypot(p.x - drag_c.x, p.y - drag_c.y);
            if (r0 < 0.5) return;
            double k = std::clamp(r1 / r0, 0.02, 50.0);
            double sc = drag_t0.scale * k;
            if (shift) sc = std::max(0.05, std::round(sc * 20) / 20);
            k = sc / drag_t0.scale;
            t.scale = sc;
            if (s.link_height) t.scale_z = drag_t0.scale_z * k;
            std::snprintf(b, sizeof b, "%.1f %%%s", sc * 100, s.link_height ? "" : " (X/Y only)");
        } else if (drag_handle >= 24 && drag_handle <= 27) {
            if (!have) return;
            const double th = drag_t0.rotate * M_PI / 180;
            const bool xaxis = drag_handle <= 25;
            const double ux = xaxis ? std::cos(th) : -std::sin(th), uy = xaxis ? std::sin(th) : std::cos(th);
            const double d0 = (drag_p0.x - drag_c.x) * ux + (drag_p0.y - drag_c.y) * uy, d1 = (p.x - drag_c.x) * ux + (p.y - drag_c.y) * uy;
            if (std::fabs(d0) < 0.5) return;
            double k = std::clamp(d1 / d0, 0.02, 50.0);
            if (shift) k = std::max(0.05, std::round(k * 20) / 20);
            if (xaxis) { t.scale = drag_t0.scale * k; t.stretch_y = drag_t0.stretch_y / k; }
            else t.stretch_y = drag_t0.stretch_y * k;
            std::snprintf(b, sizeof b, "%s %.1f %%", xaxis ? "X" : "Y", (xaxis ? t.scale : t.scale * t.stretch_y) * 100);
        } else if (drag_handle == 28) {
            const double dz = -(my - drag_my0) / drag_pxmm;
            double k = std::clamp((drag_h0 + dz) / drag_h0, 0.02, 50.0);
            if (shift) k = std::max(0.05, std::round(k * 20) / 20);
            t.scale_z = drag_t0.scale_z * k;
            std::snprintf(b, sizeof b, "height %.2f mm (%.1f %%)", drag_h0 * k, t.scale_z * 100);
        }
        gz_readout = b;
        s.xf = t;
        xf_preview();
    }
    void end_xf_drag() {
        xf_drag = false;
        gz_readout.clear();
        const auto& a = drag_t0;
        const auto& b = s.xf;
        if (a.ox != b.ox || a.oy != b.oy || a.rotate != b.rotate || a.scale != b.scale || a.scale_z != b.scale_z || a.stretch_y != b.stretch_y) xf_rebuild();
        drag_kind = 0;
        drag_handle = -1;
    }
    void place_face(int i) {
        if (i < 0 || i >= (int)ff.size()) return;
        // the face normal back into the frame where `orient` applies: n_o ~ Mirror * Scale * Rz(-rotate) * n
        const z1::V3 n = ff[i].n;
        const double th = -s.xf.rotate * M_PI / 180, c = std::cos(th), sn = std::sin(th);
        z1::V3 r{n.x * c - n.y * sn, n.x * sn + n.y * c, n.z};
        r = {r.x * s.xf.scale, r.y * s.xf.scale * s.xf.stretch_y, r.z * s.xf.scale_z};
        if (s.xf.mirror) r.x = -r.x;
        z1::FlatFace f;
        f.n = r;
        pending_label = "Place on face";
        lay_flat(f);
        message = ff[i].feet() ? "Placed on its feet (support area " + std::to_string((int)ff[i].area) + " mm2)." : "Placed on the chosen face.";
    }

    // ---- mouse in the 3D view ----------------------------------------------------------------------------
    void zoom_to_cursor(ImVec2 mp, float wheel) {
        Vec3 o, d, pt{};
        bool have = false;
        if (v.ray(mp.x, mp.y, o, d) && std::fabs(d.z) > 1e-6f) {
            const float k = (v.cam.target.z - o.z) / d.z;
            if (k > 0) { pt = o + d * k; have = true; }
        }
        const float before = v.cam.distance;
        v.cam.zoom(wheel);
        const float f = v.cam.distance / before;
        if (have) v.cam.target = pt + (v.cam.target - pt) * f;
    }
    void view_input(float vx, float vy, float vw, float vh) {
        ImGuiIO& io = ImGui::GetIO();
        const ImVec2 mp = io.MousePos;
        const bool in_view = vw > 0 && mp.x > vx && mp.x < vx + vw && mp.y > vy && mp.y < vy + vh;
        const bool free = !io.WantCaptureMouse;
        if (drag_kind == 0) {
            gz_hover = (in_view && free && !measure_on) ? gizmo_hit(mp.x, mp.y) : -1;
            v.hover_model = false;
            if (in_view && free && gz_hover < 0 && model_ok() && editable_step()) {  // cheap: the model's box under the cursor
                Vec3 p;
                if (plane_hit(mp.x, mp.y, v.model_max().z, p)) {
                    const Vec3 a = shown(v.model_min()), b = shown(v.model_max());
                    v.hover_model = p.x >= std::min(a.x, b.x) && p.x <= std::max(a.x, b.x) && p.y >= std::min(a.y, b.y) && p.y <= std::max(a.y, b.y);
                }
            }
        }
        for (int btn = 0; btn < 3; ++btn) {
            if (!(in_view && free && ImGui::IsMouseClicked(btn)) || press_button >= 0) continue;
            press_x = mp.x; press_y = mp.y;
            press_button = btn;
            press_moved = false;
            press_on_model = false;
            if (btn != 0) { drag_kind = 2; continue; }
            if (measure_on) { drag_kind = 1; continue; }  // a click measures, a drag turns the view; the model stays put
            if (gz_hover >= 0 && gz_hover < 100) {
                begin_xf_drag(4, gz_hover, mp.x, mp.y, shown(top_centre()).z);
                continue;
            }
            Vec3 hit;
            if (gz_hover < 100 && editable_step() && model_ok() && pick_model(mp.x, mp.y, hit)) {
                press_on_model = true;
                if (io.KeyCtrl) v.model_selected = !v.model_selected;
                else {
                    if (!v.model_selected) sel_design = false;
                    v.model_selected = true;
                }
                if (v.model_selected) begin_xf_drag(3, -1, mp.x, mp.y, hit.z);
                else drag_kind = 1;
            } else drag_kind = gz_hover >= 100 ? 0 : 1;
        }
        if (press_button >= 0 && std::hypot(mp.x - press_x, mp.y - press_y) > 3 * scale) press_moved = true;
        if (drag_kind == 1 && ImGui::IsMouseDown(0) && press_moved) v.cam.orbit(io.MouseDelta.x, io.MouseDelta.y);
        if (drag_kind == 2 && press_moved && (ImGui::IsMouseDown(1) || ImGui::IsMouseDown(2))) v.cam.pan(io.MouseDelta.x, io.MouseDelta.y, vh);
        if ((drag_kind == 3 && press_moved) || drag_kind == 4)
            if (ImGui::IsMouseDown(0)) update_xf_drag(mp.x, mp.y, io.KeyShift);
        if (press_button >= 0 && ImGui::IsMouseReleased(press_button)) {
            const int btn = press_button;
            if (drag_kind == 3 || drag_kind == 4) end_xf_drag();
            if (btn == 0 && !press_moved && measure_on) measure_click(mp.x, mp.y);
            else if (btn == 0 && !press_moved && !press_on_model) {
                if (gz_hover >= 100) place_face(gz_hover - 100);
                else if (pick_shape(mp.x, mp.y, vx, vy, vw, vh)) {}
                else if (editable_step() && hit_design(mp.x, mp.y)) {
                    if (!io.KeyCtrl) v.model_selected = false;
                    sel_design = true;
                } else if (!io.KeyCtrl) {
                    deselect();
                    gz = GzNone;
                }
            }
            if (btn == 1 && !press_moved && editable_step() && !measure_on) {
                Vec3 hit;
                if (model_ok() && pick_model(mp.x, mp.y, hit)) {
                    v.model_selected = true;
                    open_ctx = true;
                } else if (plane_hit(mp.x, mp.y, 0, hit) && hit.x >= 0 && hit.x <= s.L && hit.y >= 0 && hit.y <= s.W) {
                    open_stock_ctx = true;  // right-click on the stock
                }
            }
            press_button = -1;
            drag_kind = 0;
        }
        if (in_view && free && io.MouseWheel != 0) zoom_to_cursor(mp, io.MouseWheel);
    }

    // ---- keys (PrusaSlicer keymap) ---------------------------------------------------------------
    void zoom_to_selection() {
        if (v.model_selected && v.has_model()) {
            const Vec3 a = shown(v.model_min()), b = shown(v.model_max());
            v.cam.frame({std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}, {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)});
        } else v.frame_all();
    }
    void zoom_to_bed() {
        v.cam.frame({(float)-s.stock_x, (float)-s.stock_y, (float)-s.H}, {(float)(s.machine.bed_x - s.stock_x), (float)(s.machine.bed_y - s.stock_y), 0});
    }
    void set_gizmo(int g) {
        if (!model_ok()) { message = "Add a model first (step 1, Objects)."; return; }
        if (s.is_rotary() && g == GzMove) { message = "On the 4th axis the part always sits in the middle of the bar, round its own middle line."; return; }
        if (!editable_step() || !gizmo_side()) { step = StepSetup; refresh_highlight(); }
        v.model_selected = true;
        measure_on = false;
        gz = gz == g ? GzNone : g;
        if (gz == GzFace) ensure_faces();
    }
    void nudge(int dx, int dy, bool shift, bool alt) {
        z1::ModelTransform t = s.xf;
        if (gz == GzRotate) {
            const double step_deg = shift ? 90 : (alt ? 1 : 15);
            t.rotate = std::remainder(t.rotate + (dy - dx) * step_deg, 360.0);
        } else if (gz == GzScale) {
            const double f = 1 + (dx + dy) * (shift ? 0.25 : (alt ? 0.01 : 0.05));
            t.scale = std::max(0.001, t.scale * f);
            if (s.link_height) t.scale_z = std::max(0.001, t.scale_z * f);
        } else {
            const double k = shift ? 10 : (alt ? 0.1 : 1);
            t.ox += dx * k;
            t.oy += dy * k;
        }
        xf_edit(t);
    }
    void view_keys() {
        const ImGuiIO& io = ImGui::GetIO();
        if (io.KeyCtrl || lib.is_open()) return;
        if ((io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Slash, false)) || ImGui::IsKeyPressed(ImGuiKey_F1, false)) show_keys = !show_keys;
        static const ImGuiKey nums[7] = {ImGuiKey_0, ImGuiKey_1, ImGuiKey_2, ImGuiKey_3, ImGuiKey_4, ImGuiKey_5, ImGuiKey_6};
        static const ImGuiKey pad[7] = {ImGuiKey_Keypad0, ImGuiKey_Keypad1, ImGuiKey_Keypad2, ImGuiKey_Keypad3, ImGuiKey_Keypad4, ImGuiKey_Keypad5, ImGuiKey_Keypad6};
        for (int k = 0; k < 7; ++k)
            if (ImGui::IsKeyPressed(nums[k], false) || ImGui::IsKeyPressed(pad[k], false)) v.cam.view(k);
        if (ImGui::IsKeyPressed(ImGuiKey_Z, false)) zoom_to_selection();
        if (ImGui::IsKeyPressed(ImGuiKey_B, false)) zoom_to_bed();
        if (ImGui::IsKeyPressed(ImGuiKey_D, false)) set_measure(!measure_on);
        if (measure_on && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) { set_measure(false); return; }
        if (!editable_step() || !model_ok()) {
            if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) { gz = GzNone; show_keys = false; }
            return;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_M, false)) {
            if (io.KeyShift) { z1::ModelTransform t = s.xf; t.mirror = !t.mirror; pending_label = "Mirror model"; xf_edit(t, 0); v.model_selected = true; }
            else set_gizmo(GzMove);
        }
        if (ImGui::IsKeyPressed(ImGuiKey_R, false)) set_gizmo(GzRotate);
        if (ImGui::IsKeyPressed(ImGuiKey_S, false)) set_gizmo(GzScale);
        if (ImGui::IsKeyPressed(ImGuiKey_F, false)) set_gizmo(GzFace);
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
            if (show_keys) show_keys = false;
            else if (gz != GzNone) gz = GzNone;
            else deselect();
        }
        if (!v.model_selected) return;
        const int dx = (ImGui::IsKeyPressed(ImGuiKey_RightArrow) ? 1 : 0) - (ImGui::IsKeyPressed(ImGuiKey_LeftArrow) ? 1 : 0);
        const int dy = (ImGui::IsKeyPressed(ImGuiKey_UpArrow) ? 1 : 0) - (ImGui::IsKeyPressed(ImGuiKey_DownArrow) ? 1 : 0);
        if (dx || dy) nudge(dx, dy, io.KeyShift, io.KeyAlt);
        if (ImGui::IsKeyPressed(ImGuiKey_PageUp) || ImGui::IsKeyPressed(ImGuiKey_PageDown)) {
            z1::ModelTransform t = s.xf;
            t.rotate = std::remainder(t.rotate + (ImGui::IsKeyPressed(ImGuiKey_PageUp) ? 45 : -45), 360.0);
            xf_edit(t);
        }
    }

    // ---- right-click menu on the model -------------------------------------------------------------
    // the stock's place on the bed: items shared by the stock menu and the model menu
    void stock_snap_items() {
        const bool br = s.bracket_on && s.machine.bracket.defined && !s.machine_file.empty();
        if (ImGui::MenuItem("Against the L-bracket", nullptr, s.stock_snap() == z1::StockSnap::Bracket, br)) snap_to(z1::StockSnap::Bracket);
        dev_rect("ctx_snap_bracket");
        if (ImGui::MenuItem("Against the bracket's X arm", nullptr, s.stock_snap() == z1::StockSnap::BracketX, br)) snap_to(z1::StockSnap::BracketX);
        dev_rect("ctx_snap_xarm");
        if (ImGui::MenuItem("Against the bracket's Y arm", nullptr, s.stock_snap() == z1::StockSnap::BracketY, br)) snap_to(z1::StockSnap::BracketY);
        dev_rect("ctx_snap_yarm");
        if (ImGui::MenuItem("Centre of the bed", nullptr, s.stock_snap() == z1::StockSnap::Centre, !s.machine_file.empty())) snap_to(z1::StockSnap::Centre);
        dev_rect("ctx_snap_centre");
    }
    bool open_stock_ctx = false;
    void stock_context_menu() {
        if (s.is_rotary()) open_stock_ctx = false;  // the rotary module holds it: nowhere to move it to
        if (open_stock_ctx) { ImGui::OpenPopup("##stockctx"); open_stock_ctx = false; }
        if (!ImGui::BeginPopup("##stockctx")) return;
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) { ImGui::CloseCurrentPopup(); ImGui::EndPopup(); return; }
        ImGui::TextDisabled("Stock %.0f x %.0f x %.1f mm", s.L, s.W, s.H);
        ImGui::Separator();
        stock_snap_items();
        ImGui::EndPopup();
    }
    void context_menu() {
        stock_context_menu();
        if (open_ctx) { ImGui::OpenPopup("##modelctx"); open_ctx = false; }
        if (!ImGui::BeginPopup("##modelctx")) return;
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) { ImGui::CloseCurrentPopup(); ImGui::EndPopup(); return; }
        ImGui::TextDisabled("%s", object_name(1).c_str());
        ImGui::Separator();
        if (ImGui::MenuItem("Delete", "Del")) request_delete(1);
        dev_rect("ctx_delete");
        if (ImGui::MenuItem("Replace STL...")) replace_model();
        dev_rect("ctx_replace");
        ImGui::Separator();
        if (ImGui::MenuItem("Centre on stock")) { z1::ModelTransform t = s.xf; t.ox = t.oy = 0; pending_label = "Centre on stock"; xf_edit(t, 0); }
        dev_rect("ctx_centre");
        if (ImGui::MenuItem("Drop to stock floor", nullptr, false, !s.is_two())) { pending_label = "Drop to stock floor"; s.placement = 3; refresh_scene(); }
        dev_rect("ctx_drop");
        if (ImGui::MenuItem("Top flush", nullptr, false, !s.is_two())) { pending_label = "Top flush"; s.placement = 0; refresh_scene(); }
        dev_rect("ctx_top");
        if (ImGui::MenuItem("Lay flat")) {
            auto f = current_faces(1);
            if (!f.empty()) { pending_label = "Lay flat"; lay_flat(f[0]); }
        }
        dev_rect("ctx_layflat");
        if (ImGui::MenuItem("Place on face", "F")) set_gizmo(GzFace);
        dev_rect("ctx_face");
        ImGui::Separator();
        if (ImGui::MenuItem("Reset transform")) {
            z1::ModelTransform t;
            t.unit = s.xf.unit;
            pending_label = "Reset transform";
            xf_edit(t, 0);
        }
        dev_rect("ctx_reset");
        if (ImGui::MenuItem("Mirror", "Shift+M")) { z1::ModelTransform t = s.xf; t.mirror = !t.mirror; pending_label = "Mirror model"; xf_edit(t, 0); }
        dev_rect("ctx_mirror");
        if (ImGui::MenuItem("Scale to fit stock")) {
            z1::ModelTransform before = s.xf;
            s.scale_model_to_fit_stock();
            z1::ModelTransform after = s.xf;
            s.xf = before;
            pending_label = "Scale to fit stock";
            xf_edit(after, 0);
        }
        dev_rect("ctx_scale");
        ImGui::Separator();
        if (ImGui::BeginMenu("Stock on the bed")) {
            stock_snap_items();
            ImGui::EndMenu();
        }
        dev_rect("ctx_stock_menu");
        ImGui::EndPopup();
    }

    // ---- the small transform panel, docked by the model while a gizmo is active -----------------
    void gizmo_panel(float vx, float vy, float vw, float vh) {
        if (gz == GzNone || !model_ok() || !v.model_selected || !editable_step()) return;
        const float pw = 290 * scale;
        float px = vx + vw - pw - 8 * scale, py = vy + 60 * scale;
        {
            float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f;
            auto take = [&](Vec3 q) {
                float sx, sy;
                if (!v.project(q, sx, sy)) return;
                x0 = std::min(x0, sx); x1 = std::max(x1, sx); y0 = std::min(y0, sy);
            };
            const Vec3 a = shown(v.model_min()), b = shown(v.model_max());
            for (Vec3 q : {Vec3{a.x, a.y, b.z}, Vec3{b.x, a.y, b.z}, Vec3{b.x, b.y, b.z}, Vec3{a.x, b.y, b.z}}) take(q);
            for (auto& hd : handles()) {
                take(hd.a);
                take(hd.b);
                if (hd.shape == 2)
                    for (int k = 0; k < 8; ++k) take(hd.a + Vec3{hd.b.x * std::cos(k * 0.785398f), hd.b.x * std::sin(k * 0.785398f), 0});
            }
            if (x1 > x0) {
                const float gap = 40 * scale;
                if (x1 + gap + pw < vx + vw - 8 * scale) px = x1 + gap;          // right of the handles
                else if (x0 - gap - pw > vx + 8 * scale) px = x0 - gap - pw;     // left of them
                py = y0;
            }
        }
        px = std::clamp(px, vx + 8 * scale, vx + vw - pw - 8 * scale);
        py = std::clamp(py, vy + 40 * scale, vy + vh - 260 * scale);
        ImGui::SetNextWindowPos({px, py}, ImGuiCond_Always);
        ImGui::SetNextWindowSize({pw, 0});
        ImGui::SetNextWindowBgAlpha(0.92f);
        static const char* kTitle[] = {"", "Move (M)", "Rotate (R)", "Scale (S)", "Place on face (F)"};
        bool open = true;
        ImGui::Begin((std::string(kTitle[gz]) + "###gizmo").c_str(), &open,
                     ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse |
                         ImGuiWindowFlags_NoFocusOnAppearing);
        kerf_window();
        if (!open) gz = GzNone;
        z1::ModelTransform t = s.xf;
        bool edited = false;
        auto num = [&](const char* label, double& val, const char* fmt, const char* tt, float w = 90) {
            ImGui::SetNextItemWidth(w * scale);
            number_field(label, &val, fmt);
            edited |= ImGui::IsItemDeactivatedAfterEdit();
            tip(tt);
        };
        if (gz == GzMove) {
            num("X mm##gx", t.ox, "%.2f", "Offset from the centred position, along X.");
            ImGui::SameLine();
            num("Y mm##gy", t.oy, "%.2f", "Offset from the centred position, along Y.");
            if (ImGui::Button("Centre on stock")) { t.ox = t.oy = 0; edited = true; }
            tip("Put the model back in the middle of the stock.");
            hint("Drag the model or an arrow. Shift: one axis (model) / 1 mm (arrow). Arrows nudge 1 mm (Shift 10, Alt 0.1).");
        } else if (gz == GzRotate) {
            num("deg##gr", t.rotate, "%.2f", "Turn about Z (seen from above, counter-clockwise).");
            for (int a : {-90, -15, 15, 90}) {
                ImGui::SameLine();
                char b[16];
                std::snprintf(b, sizeof b, "%+d", a);
                if (ImGui::SmallButton(b)) { t.rotate = std::remainder(t.rotate + a, 360.0); edited = true; }
            }
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("Tilt");
            const char* ax[2] = {"X", "Y"};
            for (int k = 0; k < 2; ++k)
                for (int sg : {-1, 1}) {
                    ImGui::SameLine();
                    char b[16];
                    std::snprintf(b, sizeof b, "%s%s90##tl", ax[k], sg > 0 ? "+" : "-");
                    if (ImGui::SmallButton(b)) { pending_label = "Turn model"; turn(k, 90.0 * sg); }
                    tip("Turn the model 90 degrees about this axis; it is grounded again afterwards.");
                }
            hint("Drag the ring. Shift snaps to 15 deg. Arrows: 15 deg (Shift 90, Alt 1); Page Up/Down 45.");
        } else if (gz == GzScale) {
            double sp = t.scale * 100, yp = t.scale * t.stretch_y * 100, hp = t.scale_z * 100;
            ImGui::SetNextItemWidth(90 * scale);
            number_field("% size##gs", &sp, "%.2f", num_unit(nullptr, 0.01));
            if (ImGui::IsItemDeactivatedAfterEdit() && sp > 0) {
                const double k = sp / 100 / t.scale;
                t.scale *= k;
                if (s.link_height) t.scale_z *= k;
                edited = true;
            }
            tip("Uniform size (X and Y; the height too while 'height follows' is on).");
            ImGui::SameLine();
            ImGui::Checkbox("height follows", &s.link_height);
            tip("When on, scaling also scales the relief height.");
            ImGui::SetNextItemWidth(70 * scale);
            number_field("Y %##gsy", &yp, "%.1f", num_unit(nullptr, 0.1));
            if (ImGui::IsItemDeactivatedAfterEdit() && yp > 0) { t.stretch_y = yp / 100 / t.scale; edited = true; }
            tip("Y size on its own (per-axis scale).");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(70 * scale);
            number_field("height %##gsz", &hp, "%.1f", num_unit(nullptr, 0.1));
            if (ImGui::IsItemDeactivatedAfterEdit() && hp > 0) { t.scale_z = hp / 100; edited = true; }
            tip("Relief height on its own.");
            if (ImGui::Button("Scale to fit stock")) {
                z1::ModelTransform before = s.xf;
                s.scale_model_to_fit_stock();
                t = s.xf;
                s.xf = before;
                edited = true;
            }
            tip("Largest size that fits the stock's length and width (and height).");
            ImGui::SameLine();
            if (ImGui::Button("100 %")) { t.scale = t.scale_z = t.stretch_y = 1; edited = true; }
            tip("Back to the file's size.");
            hint("Corners: uniform. Red/green squares: X or Y only. Blue arrow: height. Shift snaps to 5 %.");
        } else if (gz == GzFace) {
            ensure_faces();
            int n = 0;
            for (auto& f : ff) n += f.n.z > -0.999;
            ImGui::TextWrapped("%d faces the model can rest on are highlighted. Click one to lay it on the stock.", n);
            if (ImGui::Button("Lay flat (largest face)")) {
                auto f = current_faces(1);
                if (!f.empty()) { pending_label = "Lay flat"; lay_flat(f[0]); }
            }
            tip("Put the model on its largest flat face (or on its feet).");
            hint("Faces of the model's convex hull count, so a model on separate feet can stand on them.");
        }
        if (s.scene) {
            const auto& m = s.scene->model;
            ImGui::TextDisabled("%.2f x %.2f x %.2f mm", m.bmax.x - m.bmin.x, m.bmax.y - m.bmin.y, m.bmax.z - m.bmin.z);
        }
        if (edited) xf_edit(t, 0);
        ImGui::End();
    }

    // ---- keyboard reference (?) -------------------------------------------------------------------------
    void keys_overlay(float W, float H) {
        if (!show_keys) return;
        ImGui::SetNextWindowPos({W / 2, H / 2}, ImGuiCond_Always, {0.5f, 0.5f});
        ImGui::SetNextWindowBgAlpha(0.96f);
        bool open = true;
        ImGui::Begin("Keyboard shortcuts###keys", &open, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse);
        kerf_window();
        if (!open) show_keys = false;
        struct K { const char* k; const char* what; };
        static const K groups[][12] = {
            {{"Click", "select a model / design (Ctrl+click adds)"}, {"Drag the model", "move it on the stock (Shift: one axis)"},
             {"M", "move gizmo (arrows)"}, {"R", "rotate gizmo (ring; Shift snaps 15 deg)"}, {"S", "scale gizmo (corners, X/Y, height)"},
             {"F", "place on face"}, {"Shift+M", "mirror"}, {"Del / Backspace", "delete the selection"}, {"Esc", "close the gizmo, then deselect"},
             {"Arrows", "nudge (Shift x10, Alt fine)"}, {"Page Up / Down", "rotate 45 deg"}, {"Right-click model", "model menu"}},
            {{"Left-drag empty space", "orbit"}, {"Right / middle drag", "pan"}, {"Wheel", "zoom to the cursor"}, {"0", "iso view"},
             {"1 / 2", "top / bottom"}, {"3 / 4", "front / rear"}, {"5 / 6", "left / right"}, {"Z", "zoom to selection (or all)"},
             {"B", "zoom to the bed"}, {"D", "measure (two clicks)"}, {"?  or F1", "this list"}, {"", ""}},
            {{"Ctrl+Z / Ctrl+Y", "undo / redo"}, {"Ctrl+S", "save"}, {"Ctrl+Shift+S", "save as"}, {"Ctrl+O", "open"}, {"Ctrl+N", "new project"},
             {"Ctrl+A", "select all"}, {"", ""}, {"", ""}, {"", ""}, {"", ""}, {"", ""}, {"", ""}}};
        static const char* titles[] = {"Model", "View", "Project"};
        if (ImGui::BeginTable("##keys", 3, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_PadOuterX)) {
            for (int g = 0; g < 3; ++g) ImGui::TableSetupColumn(titles[g]);
            ImGui::TableNextRow();
            for (int g = 0; g < 3; ++g) {
                ImGui::TableNextColumn();
                heading(titles[g]);
                for (auto& k : groups[g]) {
                    if (!*k.k) continue;
                    ImGui::TextColored(look_new() ? ImGui::ColorConvertU32ToFloat4(kerf().link) : kAccentHi, "%s", k.k);
                    ImGui::SameLine(150 * scale);
                    ImGui::TextUnformatted(k.what);
                }
            }
            ImGui::EndTable();
        }
        ImGui::End();
    }

    void menu_extra() {
        const bool proj = s.has_project && !show_start;
        const bool view_open = ImGui::BeginMenu("View");
        dev_rect("menu_view");
        if (view_open) {
            // theme and UI size, remembered, instant
            const bool th_open = ImGui::BeginMenu("Theme");
            dev_rect("menu_theme");
            if (th_open) {
                const ThemeMode tm = theme_mode();
                if (ImGui::MenuItem("Dark", nullptr, tm == ThemeMode::Dark)) set_theme_mode(ThemeMode::Dark);
                dev_rect("mtheme_dark");
                if (ImGui::MenuItem("Light", nullptr, tm == ThemeMode::Light)) set_theme_mode(ThemeMode::Light);
                dev_rect("mtheme_light");
                if (ImGui::MenuItem("Follow Windows", nullptr, tm == ThemeMode::System)) set_theme_mode(ThemeMode::System);
                dev_rect("mtheme_system");
                ImGui::EndMenu();
            }
            const bool lk_open = ImGui::BeginMenu("Look");
            dev_rect("menu_look");
            if (lk_open) {
                if (ImGui::MenuItem("New", nullptr, look_new())) set_look_new(true);
                dev_rect("mlook_new");
                if (ImGui::MenuItem("Classic", nullptr, !look_new())) set_look_new(false);
                dev_rect("mlook_classic");
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem("Reduce motion", nullptr, reduce_motion_pref())) set_reduce_motion(!reduce_motion_pref());
            dev_rect("m_reduce_motion");
            tip("Nothing slides or travels. Windows' own \"Show animations\" switch does the same.");
            if (ImGui::BeginMenu("UI size")) {
                const int cur = (int)std::lround(ui_size() * 100);
                for (int sz : {100, 125, 150, 175, 200}) {
                    char b[16];
                    std::snprintf(b, sizeof b, "%d %%", sz);
                    if (ImGui::MenuItem(b, nullptr, cur == sz)) set_ui_size(sz / 100.0f);
                }
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem("Appearance...")) show_appearance = true;
            ImGui::Separator();
            static const char* names[7] = {"Iso", "Top", "Bottom", "Front", "Rear", "Left", "Right"};
            for (int k = 0; k < 7; ++k) {
                char key[4] = {(char)('0' + k), 0};
                if (ImGui::MenuItem(names[k], key, false, proj)) v.cam.view(k);
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Zoom to selection", "Z", false, proj)) zoom_to_selection();
            if (ImGui::MenuItem("Zoom to the bed", "B", false, proj)) zoom_to_bed();
            if (ImGui::MenuItem("Measure", "D", measure_on, proj)) set_measure(!measure_on);
            ImGui::Separator();
            ImGui::MenuItem("Stock box", nullptr, &v.show_stock, proj);
            ImGui::MenuItem("Tool sensor and clamps", nullptr, &v.show_keepouts, proj);
            ImGui::MenuItem("Carved result (steps 3-4)", nullptr, &carved_pref, v.has_sim());
            ImGui::MenuItem("Toolpaths", nullptr, &paths_pref, v.has_paths());
            ImGui::MenuItem("Plunges", nullptr, &v.show_plunges, v.has_paths());
            ImGui::MenuItem("Rapids", nullptr, &v.show_rapids, v.has_paths());
            ImGui::EndMenu();
        }
        menu_tools();
        {  // 
            const bool mo = ImGui::BeginMenu("Machine");
            dev_rect("menu_machine");
            if (mo) {
                if (ImGui::MenuItem("Calibrate reach...")) { show_calib = true; calib_edit = s.reach_cal; calib_err.clear(); }
                dev_rect("calibrate_reach");
                tip("Measure where the machine's reach really is: anchor 1's machine position, or a finished test piece.");
                ImGui::EndMenu();
            }
        }
        const bool help_open = ImGui::BeginMenu("Help");
        dev_rect("menu_help");
        if (help_open) {
            if (ImGui::MenuItem("Guided first job")) tour_start();
            dev_rect("help_tour");
            tip("A short click-along tour with a sample model: load, stock, bits, simulate, export, Makera's app.");
            if (ImGui::MenuItem("Search...", "Ctrl+K")) open_search();
            if (ImGui::MenuItem("Keyboard shortcuts", "?")) show_keys = true;
            dev_rect("help_where");
            tip("Controls that moved, with where they are now.");
            ImGui::Separator();
            if (ImGui::MenuItem("About Burin")) show_about = true;
            dev_rect("menu_about");
            ImGui::EndMenu();
        }
    }
    void lib_setup() {
        if (lib.reach) return;
        lib.reach = [this](int op, int tool) { return op >= 0 && op < (int)s.ops.size() ? reach_problem(s.ops[op], tool) : std::string(); };
        lib.tool_in_use = [this](const std::string& id) {
            for (auto& o : s.ops)
                if (o.tool >= 0 && o.tool < (int)s.tools.size() && s.tools[o.tool].id == id) return true;
            return false;
        };
        lib.ops_using = [this](const std::string& id) {
            std::vector<std::string> r;
            for (auto& o : s.ops)
                if (o.tool >= 0 && o.tool < (int)s.tools.size() && s.tools[o.tool].id == id) r.push_back(o.name);
            return r;
        };
    }
    void open_tool_library(int op) {
        lib_setup();
        lib.open(op);
    }
    void menu_tools() {
        if (ImGui::BeginMenu("Tools")) {
            if (ImGui::MenuItem("Tool library...", "T")) open_tool_library(-1);
            tip("Browse and edit the bits: groups, feeds per material, drawings with dimensions.");
            ImGui::EndMenu();
        }
    }
    void tool_library_frame(float W, float H) {
        lib.draw(W, H, scale);
        lib.dev_dump();
        if (!lib.message.empty()) { message = lib.message; lib.message.clear(); }
        if (!lib.undo_label.empty()) { pending_label = lib.undo_label; lib.undo_label.clear(); }
        if (lib.picked_op >= 0) { refresh_highlight(); lib.picked_op = -1; }
    }

    // dev self-test (BURIN_DUMP_UI=1): where things are on screen, so the real-input tests can aim; and the state
    void dev_dump() {
        static const bool on = std::getenv("BURIN_DUMP_UI") != nullptr;
        if (!on || ImGui::GetFrameCount() % 10 != 0) return;
        auto clean = [](std::string t) {  // the test driver splits on quotes and reads one line: no quotes or line breaks inside values
            for (char& c : t) {
                if (c == '"' || c == 39) c = '`';
                if (c == '\n' || c == '\r') c = ' ';
            }
            return t;
        };
        std::string line = "[ui] frame=" + std::to_string(ImGui::GetFrameCount()) + " step=" + std::to_string(step + 1) + " gz=" + std::to_string(gz) +
                           " sel=" + std::to_string((int)v.model_selected) + std::to_string((int)sel_design) + " model=" + (s.model_path.empty() ? "-" : "1");
        char b[300];
        std::snprintf(b, sizeof b, " xf=%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%d,%d ops=%zu H=%.3f", s.xf.ox, s.xf.oy, s.xf.rotate, s.xf.scale, s.xf.stretch_y,
                      s.xf.scale_z, (int)s.xf.mirror, (int)s.xf.oriented(), s.ops.size(), s.H);
        line += b;
        line += std::string(" look=") + (look_new() ? "new" : "classic") + " mark=" + (mark.m.empty() ? "0" : "1");
        std::snprintf(b, sizeof b, " psx=%.1f font=%.40s", panel_scroll_x, ImGui::GetIO().FontDefault && ImGui::GetIO().FontDefault->Sources.Size
                                                                                 ? ImGui::GetIO().FontDefault->Sources[0]->Name : "-");
        line += b;
        if (model_ok()) {
            float x, y;
            if (v.project(shown(top_centre()), x, y)) { std::snprintf(b, sizeof b, " mc=%.0f,%.0f", x, y); line += b; }
            if (s.scene) {
                std::snprintf(b, sizeof b, " size=%.3f,%.3f,%.3f", s.scene->model.bmax.x - s.scene->model.bmin.x, s.scene->model.bmax.y - s.scene->model.bmin.y,
                              s.scene->model.bmax.z - s.scene->model.bmin.z);
                line += b;
            }
        }
        for (auto& h : handles()) {
            float x, y;
            const Vec3 q = h.shape == 0 ? h.a + (h.b - h.a) * 0.75f : h.shape == 2 ? h.a + Vec3{h.b.x, 0, 0} : h.a;
            if (v.project(q, x, y)) { std::snprintf(b, sizeof b, " h%d=%.0f,%.0f", h.id, x, y); line += b; }
            if (h.shape == 2)  // ring samples every 30 degrees
                for (int k = 0; k < 12; ++k) {
                    const float t = k * 6.2831853f / 12;
                    if (v.project(h.a + Vec3{h.b.x * std::cos(t), h.b.x * std::sin(t), 0}, x, y)) {
                        std::snprintf(b, sizeof b, " r%d=%.0f,%.0f", k, x, y);
                        line += b;
                    }
                }
        }
        if (gz == GzFace)
            for (int i = 0; i < (int)ff.size(); ++i) {
                Vec3 c{};
                for (auto& q : ff[i].outline) c = c + Vec3{(float)q.x, (float)q.y, (float)q.z};
                c = c * (1.0f / std::max<size_t>(1, ff[i].outline.size()));
                float x, y;
                if (v.project(shown(c), x, y)) {
                    std::snprintf(b, sizeof b, " f%d=%.0f,%.0f,%.3f,%.3f,%.3f,%d", i, x, y, ff[i].n.x, ff[i].n.y, ff[i].n.z, (int)ff[i].feet());
                    line += b;
                }
            }
        line += " tools=";
        for (auto& o : s.ops) line += (o.tool >= 0 && o.tool < (int)s.tools.size() ? s.tools[o.tool].id : std::string("-")) + "|";
        std::snprintf(b, sizeof b, " ntools=%zu origin=%d,%d lvl=%d scrollmax=%.0f", s.tools.size(), (int)s.origin.corner, (int)s.origin.z_bed,
                      (int)s.routines.level, panel_scroll_max);
        line += b;
        line += " file=\"" + fs::path(s.model_path).filename().string() + "\" dirty=" + std::to_string((int)s.dirty());
        line += dev_rects_text();
        std::snprintf(b, sizeof b, " ntools=%zu", s.tools.size());
        line += b;
        std::snprintf(b, sizeof b, " cam=%.3f,%.3f,%.1f undo=%zu", v.cam.yaw, v.cam.pitch, v.cam.distance, hist.undo_size());
        line += b;
        if (hist.can_undo()) line += " last=\"" + clean(hist.undo_label()) + "\"";
        for (auto& t : notes.active_texts()) line += " note=\"" + clean(t.substr(0, 60)) + "\"";
        std::snprintf(b, sizeof b, " stock=%.3f,%.3f bracket=%d snap=%d against=%d xyp=%d zpm=%d zpt=%.2f,%.2f zmoved=%d area=%d owned=%d recbusy=%d mat=%d",
                      s.stock_x, s.stock_y, (int)s.bracket_on, (int)s.stock_snap(), (int)s.against_bracket(), (int)s.routines.xy_probe,
                      s.routines.z_point_mode, plan_shown.z_point.x, plan_shown.z_point.y, (int)plan_shown.z_moved,
                      plan_shown.area_known ? (int)plan_shown.area_fits : -1, s.owned_count(), (int)s.rec_working(), s.material);
        line += b;
        line += " opf=";
        for (auto& o : s.ops) {
            std::snprintf(b, sizeof b, "%g/%g/%g/%g/%d/%d/%d|", o.rpm, o.feed, o.stepover, o.scallop, (int)o.auto_bit, o.quality, (int)o.enabled);
            line += b;
        }
        std::snprintf(b, sizeof b, " place=%d editing=%d bedmap=%.1f,%.1f,%.4f", s.placement, editing, bedmap_p.x, bedmap_p.y, bedmap_k);
        line += b;
        {
            std::snprintf(b, sizeof b, " L=%.3f W=%.3f mxy=%.2f,%.2f bxy=%d%d hxy=%d%d optypes=", s.L, s.W, s.margin_x_setting, s.margin_y_setting,
                          (int)s.border_x, (int)s.border_y, (int)s.handcut_x, (int)s.handcut_y);
            line += b;
            for (auto& o : s.ops) line += z1::op_type_key(o.type) + std::string("|");
            {
                double a = 0, b2 = 0, c = 0;
                if (part_size(a, b2, c)) line += " psize=" + z1::fmt2(a) + "," + z1::fmt2(b2) + "," + z1::fmt2(c);
                line += " mon=" + std::to_string((int)measure_on) + " mpts=" + std::to_string(measure_pts.size()) + " mtext=\"" + clean(measure_text()) + "\"";
            }
            if (s.is_rotary()) {
                std::snprintf(b, sizeof b, " rot=%d%d%d,%.2f,%.2f,%.2f carved=%zu", (int)s.rotary.square, (int)s.rotary.reversed, (int)s.rotary.direction_tested, s.rotary.neck_d, s.rotary.chuck_d,
                              s.rotary.tail_d, v.carved().f.size());
                line += b;
            }
            line += " side=" + std::to_string(s.side) + " other=" + std::to_string(s.side_ops.size()) + " finished=\"" + (s.result && s.result->two ? clean(s.result->two->finished.line) : std::string()) + "\"";
            line += " ctabs=" + std::to_string(tabs_drawn) + " hold=\"" + (s.result ? clean(s.result->pipe.guard.hold.line) : std::string()) + "\"";
            line += " xt=";
            for (char c : export_tick) line += c ? "1" : "0";
            line += " xbusy=" + std::to_string((int)export_busy.load());
            std::lock_guard<std::mutex> lk(export_mx);
            if (resume_part)
                line += " rs=" + resume_part->verdict + " rmatch=" + std::to_string((int)resume_part->matches_full) + " rline=\"" +
                        clean(resume_part->restart_comment) + "\" rprobe=" + std::to_string((int)resume_part->probe.found);
            line += " xlines=" + std::to_string(export_lines.size());
            if (!export_lines.empty()) line += " xlast=\"" + clean(export_lines.back().substr(0, 80)) + "\"";
            if (!export_summary.empty()) line += " xfirst=\"" + clean(export_summary.front().substr(0, 80)) + "\"";
            if (s.result && !s.result->pipe.paths.empty()) {
                std::snprintf(b, sizeof b, " npaths=%zu missed=%.4f", s.result->pipe.paths.size(),
                              s.result->pipe.missed_after.empty() ? -1.0 : s.result->pipe.missed_after.back());
                line += b;
            }
        }
        {  // a point on the stock top 4 mm in from its back-right corner (right-click tests: on the stock, off the model)
            float x, y;
            if (v.project({0, 0, 0}, x, y)) { std::snprintf(b, sizeof b, " org_px=%.1f,%.1f", x, y); line += b; }
            if (v.project({(float)s.L, (float)s.W, 0}, x, y)) { std::snprintf(b, sizeof b, " far_px=%.1f,%.1f", x, y); line += b; }
            if (v.project({(float)s.L - 4, (float)s.W - 4, 0}, x, y)) { std::snprintf(b, sizeof b, " sc=%.0f,%.0f", x, y); line += b; }
        }
        if (s.result && s.result->pipe.guard_ran) {
            std::string u;
            for (auto& t : s.result->pipe.guard.unchecked) u += t.substr(0, 48) + ";";
            line += " unc=\"" + clean(u) + "\"";
        }
        line += " steps=";
        for (auto& st : plan_shown.steps) line += st.kind + ",";
        {  // toolpath lines, simulation, markers, tool: in the buffers (held) and drawn in the last frame (drawn)
            std::string os;
            for (int i = 0; i < (int)s.ops.size(); ++i) os += "NCXR"[(int)op_state(i)];
            std::snprintf(b, sizeof b, " held=%d,%d,%d drawn=%d,%d,%d,%d res=%d running=%d player=%d old=%d opstate=%s W=%.3f", (int)v.has_paths(),
                          (int)v.has_sim(), v.marker_count(), v.drawn_paths, (int)v.drawn_sim, (int)v.drawn_markers, (int)v.drawn_tool, (int)(bool)s.result,
                          (int)s.running(), (int)(bool)player, (int)old_result(), os.c_str(), s.W);
            line += b;
        }
        std::snprintf(b, sizeof b, " tabs=%d%d%d%d sheetpage=\"%s\"", done[0], done[1], done[2], done[3], fs::path(sheet_page_path).filename().string().substr(0, 60).c_str());
        line += b;
        std::snprintf(b, sizeof b, " theme=%d light=%d uisize=%.2f tour=%d search=%d margin=%.2f speed=%d exported=%d appear=%d where=%d editing=%d",
                      (int)theme_mode(), (int)pal().light, ui_size(), tour, (int)search_open, s.margin_now(), s.speed,
                      (int)(exported_for && s.result && exported_for == s.result.get()), (int)show_appearance, editing);
        line += b;
        if (!flash_key().empty()) line += " flash=" + flash_key();
        if (search_open) line += " srch0=\"" + clean(search_first) + "\"";
        if (!last_tip().empty()) line += " tip=\"" + clean(last_tip().substr(0, 120)) + "\"";
        {
            const NextStep n = next_step();
            line += " next=\"" + clean(n.text.substr(0, 70)) + "\" nextbtn=\"" + clean(n.button) + "\"";
        }
        {
            std::string ck;
            for (auto& it : checklist_items()) ck += it.done ? (it.warn.empty() ? "1" : "w") : (it.warn.empty() ? "0" : "!");
            line += " checklist=" + ck;
        }
        {  // the reach (plate), its tolerance, calibrated or not; the air switch; CR LF; the Makera-app checks of the result
            const z1::ReachRect rr = z1::machine_reach(s.machine);
            char rb[200];
            std::snprintf(rb, sizeof rb, " reach=%.2f,%.2f,%.2f,%.2f rtol=%.2f rcal=%d air=%d crlf=%d", rr.x0, rr.y0, rr.x1, rr.y1,
                          z1::reach_tol(s.machine, s.against_bracket()), (int)s.reach_cal_on, (int)s.air_in_file, (int)s.gcode.crlf);
            line += rb;
            if (s.result && s.result->pipe.guard.app.ran) {
                const auto& A = s.result->pipe.guard.app;
                std::snprintf(rb, sizeof rb, " app=%d%d%d spare=%.2f,%.2f,%.2f,%.2f", (int)A.scan_ok, (int)A.probe_ok, (int)A.stock_ok, A.left, A.front,
                              A.right, A.back);
                line += rb;
            }
            {  // placement certainty, the reach warning card, Fit it in, the front-edge note, the origin from the machine
                const auto pc = s.place_cert();
                std::snprintf(rb, sizeof rb, " cert=%s rwarn=%d front=%.2f fsnap=%d mo=%d", z1::place_cert_key(pc), (int)s.reach_warn,
                              z1::front_rule(s.machine), (int)!front_note.empty(), (int)(s.use_machine_origin && s.machine_origin.ok));
                line += rb;
                if (s.result && s.result->pipe.guard.reach.ran) {
                    const auto& V = s.result->pipe.guard.reach;
                    std::snprintf(rb, sizeof rb, " rshort=%d rcard=%d need=%.2f,%.2f,%.2f,%.2f fit=%d,%d,%.2f,%.2f", (int)V.short_any(),
                                  (int)(V.is_warning() && s.reach_warn), V.need[0], V.need[1], V.need[2], V.need[3], (int)s.result->pipe.fit.possible,
                                  s.result->pipe.fit.how, s.result->pipe.fit.dx, s.result->pipe.fit.dy);
                    line += rb;
                    line += " rhead=\"" + clean(V.headline.substr(0, 90)) + "\"";
                }
                if (!s.fit_note.empty()) line += " fitnote=\"" + clean(s.fit_note) + "\"";
                std::snprintf(rb, sizeof rb, " xf_oy=%.3f", s.xf.oy);
                line += rb;
                if (rescue_part) line += " rescue=" + rescue_part->part.verdict + "," + std::to_string(rescue_part->filter.dropped);
            }
        }
        if (s.result) {
            line += " verdict=" + s.result->pipe.verdict;
            std::string tl;
            for (auto& m : marks)
                if (m.kind == 1 || m.kind == 2) tl += m.tip.substr(0, 40) + ";";
            line += " tl=\"" + clean(tl) + "\"";
        }
        std::fprintf(stderr, "%s\n", line.c_str());
        std::fflush(stderr);
    }
    void global_keys() {
        const ImGuiIO& io = ImGui::GetIO();
        if (io.KeyCtrl) {
            if (ImGui::IsKeyPressed(ImGuiKey_Z)) { if (io.KeyShift) do_redo(); else do_undo(); }
            if (ImGui::IsKeyPressed(ImGuiKey_Y)) do_redo();
            if (ImGui::IsKeyPressed(ImGuiKey_S, false)) { if (io.KeyShift) save_job_as(); else save_job(); }
            if (ImGui::IsKeyPressed(ImGuiKey_O, false)) request(Pending::OpenJob);
            if (ImGui::IsKeyPressed(ImGuiKey_N, false)) request(Pending::StartScreen);
            if (ImGui::IsKeyPressed(ImGuiKey_A, false)) select_all();
            return;
        }
        if (lib.is_open()) return;
        if (ImGui::IsKeyPressed(ImGuiKey_T, false)) { open_tool_library(-1); return; }
        if (ImGui::IsKeyPressed(ImGuiKey_Delete, false) || ImGui::IsKeyPressed(ImGuiKey_Backspace, false)) delete_selected();
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) && sel_design && !v.model_selected) sel_design = false;
    }

    // ---- files
    void after_load() {
        detail_auto = false;  // only a new job adds the suggested detail pass by itself
        leave_job();
        refresh_scene();
        v.frame_all();
        step = StepSetup;
        editing = -1;
        v.model_selected = sel_design = false;
        hist_reset();
    }
    void open_model() {
        std::string p = file_dialog(false, L"STL model (*.stl)\0*.stl\0All files\0*.*\0", s.model_path, L"stl");
        if (p.empty()) return;
        load_model_file(p);
    }
    void load_model_file(const std::string& p) {
        if (!s.model_path.empty() && s.model_path != p) {  // one model per job: loading another replaces it
            replace_model_file(p);
            return;
        }
        pending_label = "Add model " + fs::path(p).filename().string();
        s.model_path = p;
        s.ensure_relief_ops();
        s.job_name = fs::path(p).stem().string();
        s.xf = {};
        const double known = s.remembered_unit(p);
        if (known > 0) s.xf.unit = known;
        s.fit_stock_to_model();
        s.auto_place_stock();
        refresh_scene();
        if (!s.routine_preview().warnings.empty()) {  // a fresh stock left where the probe cannot reach round it: move it
            s.auto_place_stock(true);
            refresh_scene();
        }
        v.frame_all();
        message = "Model " + fs::path(p).filename().string() + ": stock fitted (" + std::to_string((int)s.L) + " x " +
                  std::to_string((int)s.W) + " x " + std::to_string((int)s.H) + " mm).";
        if (known <= 0) check_units(false);
    }
    void open_design() {
        std::string p = file_dialog(false, L"Designs (*.svg, *.dxf)\0*.svg;*.dxf\0SVG\0*.svg\0DXF\0*.dxf\0All files\0*.*\0", s.design_path, L"svg");
        if (p.empty()) return;
        load_design_file(p);
    }
    void load_design_file(const std::string& p) {
        pending_label = (s.design_path.empty() ? "Add design " : "Replace design with ") + fs::path(p).filename().string();
        s.design_path = p;
        if (!s.is_2d()) {  // a design on a relief job: keep the stock, just show it
            refresh_scene();
            message = "Design " + fs::path(p).filename().string() + " added: 2D toolpaths (engrave, cut-out, drill) can use it.";
            return;
        }
        s.job_name = fs::path(p).stem().string();
        s.fit_stock_to_design();
        refresh_scene();
        v.frame_all();
        if (s.design)
            message = "Design " + fs::path(p).filename().string() + ": " + std::to_string(s.design->shapes.size()) + " shapes, stock fitted (" +
                      std::to_string((int)s.L) + " x " + std::to_string((int)s.W) + " mm, set the thickness).";
    }
    bool open_job() {
        std::string p = file_dialog(false, L"Burin job (*.json)\0*.json\0", s.job_path, L"json");
        if (p.empty()) return false;
        std::string err;
        if (!s.load_job(p, err)) { message = "Could not open job: " + err; return false; }
        after_load();
        show_start = false;
        message = "Opened " + p;
        return true;
    }
    void save_job() {  // Save: to the job's file if it has one, else Save as
        if (s.job_path.empty()) { save_job_as(); return; }
        std::string err;
        if (s.save_job(s.job_path, err)) { message = "Saved " + s.job_path; recovery_clear(); }
        else message = "Could not save job: " + err;
    }
    void save_job_as() {
        std::string start = s.job_path.empty() ? (fs::path(s.model_path).parent_path() / (s.job_name + ".json")).string() : s.job_path;
        std::string p = file_dialog(true, L"Burin job (*.json)\0*.json\0", start, L"json");
        if (p.empty()) return;
        std::string err;
        if (s.save_job(p, err)) { message = "Saved job " + p; recovery_clear(); }
        else message = "Could not save job: " + err;
    }
    // check an outside G-code file with the guard and replay it in step 3 (Makera's crashed export)
    void check_file() {
        std::string nc = file_dialog(false, L"G-code (*.nc)\0*.nc\0All files\0*.*\0", s.model_path, L"nc");
        if (nc.empty()) return;
        std::string model = file_dialog(false, L"Model for the gouge check (optional; cancel = none)\0*.stl\0", s.model_path, L"stl");
        s.start_check_file(nc, model);
        message = "Checking " + fs::path(nc).filename().string() + (model.empty() ? " (no model)" : " against " + fs::path(model).filename().string());
    }
    struct SheetPage { bool on = false; z1::JobMark mark; };
    void save_gcode() {
        std::string start = (fs::path(s.model_path).parent_path() / (s.job_name + ".nc")).string();
        std::string p = file_dialog(true, L"Z1 G-code (*.nc)\0*.nc\0", start, L"nc");
        if (p.empty()) return;
        {
            std::lock_guard<std::mutex> lk(export_mx);
            export_summary.clear();
        }
        // only some passes ticked: the file holds those, checked on the stock the earlier ones leave
        std::vector<int> sel = ticked_paths();
        const bool all = s.result && sel.size() == s.result->pipe.paths.size();
        fs::path fp = p;
        if (fp.extension() != ".nc") fp += ".nc";
        if (s.is_two()) {
            std::string why;
            if (export_ok(&why)) save_two(fp);
            else message = "Nothing was written: " + why + ".";
            return;
        }
        sheet_page_path.clear();
        const std::string base = fp.stem().string();
        const std::string dir = fp.parent_path().string();
        if (all || !s.result || s.result->pipe.paths.empty() || !s.override_reason.empty()) {
            std::string err;
            const bool ok = s.save_gcode(fp.string(), err);
            if (ok) {
                const SheetPage page = page_now();
                const std::string md = (fp.parent_path() / (fp.stem().string() + ".setup.md")).string();
                if (!write_sheet_page(md, page)) notes.info("The setup sheet's page could not be written; the .setup.md is there.", NoteLevel::Warn);
                else if (page.on) sheet_page_path = fs::path(md).replace_extension(".html").string();
            }
            message = ok ? "Saved " + fp.string() + " and its setup sheet" : "Could not save: " + err;
            if (ok && s.result) {  // the export summary starts with the reach warning (exported anyway) and the front-edge rule
                std::lock_guard<std::mutex> lk(export_mx);
                export_summary = z1::export_summary_lines(s.result->job, s.result->pipe.guard);
                export_summary.push_back("Saved " + fp.string() + " and its setup sheet");
                if (export_summary.front().rfind("REACH WARNING", 0) == 0) message = export_summary.front();
            }
            if (ok) exported_for = s.result.get();
            if (ok && export_per_bit_on && s.result && s.result->pipe.paths.size() > 1) start_export(dir, base, {}, true);
            return;
        }
        if (sel.empty()) { message = "No pass is ticked: tick the passes to export."; return; }
        if (export_busy.load()) { message = "Nothing was written: the file before this one is still being checked. Export again when it is done."; return; }
        exported_for = s.result.get();
        start_export(dir, base, sel, export_per_bit_on);
    }
    static std::string part_name(const std::string& base, const std::vector<int>& sel) { return base + "_ops" + std::to_string(sel.front() + 1) + "-" + std::to_string(sel.back() + 1); }

    // ---- passes to export, one file per bit, resume a pass ------------------------------------------
    std::vector<char> export_tick;
    const Result* export_tick_for = nullptr;
    bool export_per_bit_on = true;
    std::thread export_thread;
    std::atomic<bool> export_busy{false};
    std::mutex export_mx;
    std::vector<std::string> export_lines;            // what the last export wrote
    std::vector<std::string> export_summary;          // its first lines (the reach warning, the front-edge rule), kept apart
    std::shared_ptr<z1::ExportPart> resume_part;      // the last resume file made (not yet saved)
    std::vector<Marker> extra_markers;                // the re-probe spot in the view
    bool resume_open_req = false;
    int resume_path = 0, resume_by = 1, resume_file = 0, resume_back = -1;
    double resume_value = 0;
    bool resume_later = true;
    std::string resume_note;
    int resume_mode = 0;                               // 0 from a line, 1 from the machine's origin (rescue)
    std::string rescue_text;                           // the pasted $# answer
    std::shared_ptr<z1::RescuePart> rescue_part;
    const Result* reach_ack_for = nullptr;             // the result whose reach warning was answered with Export anyway
    bool drag_front_note = false;
    std::string front_note;                            // "Snapped 4 mm back from the plate's front edge ..."
    void reach_card(const Result& R) {
        const auto& V = R.pipe.guard.reach;
        const auto& F = R.pipe.fit;
        anchor("reach_card");
        const ImVec4 bg = pal().light ? ImVec4{1.0f, 0.95f, 0.82f, 1} : ImVec4{0.30f, 0.24f, 0.08f, 1};
        ImGui::PushStyleColor(ImGuiCol_ChildBg, bg);
        ImGui::BeginChild("##reachcard", {-1, 0}, ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
        icon_inline(Icon::Warn, ImGui::GetColorU32(kWarn));
        ImGui::TextWrapped("%s", V.headline.c_str());
        dev_rect("reach_headline");
        hint("The board is placed by eye, so this is an estimate: where the board really is decides. If it is out of reach, the machine stops "
             "with a soft limit there (safe, but the job is unfinished).");
        const float bw = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
        if (F.possible) {
            if (accent_button("Fit it in", {bw, 0})) {
                s.fit_note = F.sentence;
                pending_label = "Fit it in";
                if (F.how == 1) {
                    z1::ModelTransform t = s.xf;
                    t.ox += F.dx;
                    t.oy += F.dy;
                    xf_edit(t, 0);
                    xf_rebuild();
                } else {
                    s.stock_x += F.dx;
                    s.stock_y += F.dy;
                    refresh_bed();
                    refresh_overlay();
                }
                message = F.sentence + " Recalculating...";
                start_calc(-1, true);
            }
            dev_rect("fit_it_in");
            tip((F.sentence + " Then recalculate and check again. The toolpaths keep their shape.").c_str());
        } else {
            ImGui::BeginDisabled();
            ImGui::Button("Fit it in", {bw, 0});
            ImGui::EndDisabled();
            dev_rect("fit_it_in");
            tip(F.why_not.c_str());
        }
        ImGui::SameLine();
        if (ImGui::Button("Export anyway", {bw, 0})) {
            reach_ack_for = &R;
            save_gcode();
        }
        dev_rect("export_anyway");
        tip("Export with the warning on the setup sheet, in the file's header and first in the export summary.");
        if (F.possible) {
            ImGui::TextWrapped("Fit it in: %s", F.sentence.c_str());
            dev_rect("fit_sentence");
        } else {
            ImGui::TextWrapped("%s", F.why_not.c_str());
        }
        if (F.alt_possible) {  // the other way (e.g. the carving moved although that eats into the hand-cut tolerance)
            if (ImGui::SmallButton("Fit it in the other way")) {
                s.fit_note = F.alt_sentence;
                pending_label = "Fit it in";
                if (F.alt_how == 1) {
                    z1::ModelTransform t = s.xf;
                    t.ox += F.alt_dx;
                    t.oy += F.alt_dy;
                    xf_edit(t, 0);
                    xf_rebuild();
                } else {
                    s.stock_x += F.alt_dx;
                    s.stock_y += F.alt_dy;
                    refresh_bed();
                    refresh_overlay();
                }
                message = F.alt_sentence + " Recalculating...";
                start_calc(-1, true);
            }
            dev_rect("fit_alt");
            ImGui::SameLine();
            ImGui::TextWrapped("%s", F.alt_sentence.c_str());
        }
        if (V.lines.size() > 1 && ImGui::TreeNode("Everything out of reach##reachall")) {
            for (auto& l : V.lines) { ImGui::Bullet(); ImGui::TextWrapped("%s", l.c_str()); }
            ImGui::TreePop();
        }
        ImGui::EndChild();
        ImGui::PopStyleColor();
    }
    void rescue_section() {
        const auto& R = s.result;
        ImGui::TextWrapped("The job started with a hand-set origin and the next pass halts on a soft limit. In Makera's MDI type $# and paste the "
                           "whole answer here: Burin reads G54 and writes the pass with only the moves the machine can reach (it lifts, moves "
                           "over and feeds down after each gap). Sand the strip it leaves by hand.");
        ImGui::InputTextMultiline("##dh", &rescue_text, {-1, 110 * scale});
        dev_rect("rescue_text");
        const z1::MachineOrigin o = z1::parse_dollar_hash(rescue_text);
        if (rescue_text.find_first_not_of(" \r\n\t") == std::string::npos) hint("Paste the $# answer (the lines like [G54:-208.7631,-212.3094,-50.0000]).");
        else if (!o.ok) ImGui::TextColored(kBad, "%s", o.error.c_str());
        else {
            ImGui::TextColored(kOk, "G54 X %.4f  Y %.4f  (work origin = G54 + G92)", o.g54[0], o.g54[1]);
            dev_rect("rescue_g54");
            for (auto& w : o.warnings) ImGui::TextColored(o.g92_zero() ? kWarn : kBad, "%s", w.c_str());
        }
        heading("Pass");
        resume_path = std::clamp(resume_path, 0, (int)R->pipe.paths.size() - 1);
        for (int k = 0; k < (int)R->pipe.paths.size(); ++k) {
            ImGui::RadioButton((path_label(k) + "##rq" + std::to_string(k)).c_str(), &resume_path, k);
            dev_rect("rescue_pass_" + std::to_string(k));
        }
        ImGui::Checkbox("Then the passes after it##rq", &resume_later);
        if (o.ok && ImGui::Checkbox("Use this origin for the job's checks (exact placement)", &s.use_machine_origin)) {
            s.machine_origin = o;
            pending_label = "Origin from the machine";
        }
        if (o.ok && s.use_machine_origin) s.machine_origin = o;
        dev_rect("rescue_use_origin");
        tip("The stock card then says 'origin from the machine: exact', and out of reach is refused instead of a warning. Recalculate after.");
        ImGui::BeginDisabled(export_busy.load() || !o.ok);
        if (accent_button("Make the rescue file", {-1, 0})) start_rescue(o);
        dev_rect("rescue_make");
        ImGui::EndDisabled();
        std::shared_ptr<z1::RescuePart> P;
        std::string note;
        {
            std::lock_guard<std::mutex> lk(export_mx);
            P = rescue_part;
            note = resume_note;
        }
        if (!note.empty()) hint("%s", note.c_str());
        if (P) {
            const auto& E = P->part;
            const ImVec4 c = E.verdict == "PASS" ? kOk : E.verdict == "UNCHECKED" ? kWarn : kBad;
            ImGui::TextColored(c, "%s", E.verdict.c_str());
            dev_rect("rescue_verdict");
            if (E.verdict == "REFUSED" || E.verdict == "FAIL") ImGui::TextWrapped("%s", E.refusal.c_str());
            for (auto& l : P->filter.summary) { ImGui::Bullet(); ImGui::TextWrapped("%s", l.c_str()); }
            ImGui::TextWrapped("Reach lint: %s. In Makera's app: Auto Z OFF, margin scan OFF, Set Origin: just Next.",
                               P->lint.empty() ? "every move in reach" : (std::to_string(P->lint.size()) + " move(s) out of reach").c_str());
            dev_rect("rescue_summary");
            const bool can = E.verdict == "PASS" || E.verdict == "UNCHECKED";
            ImGui::BeginDisabled(!can);
            if (ImGui::Button("Save rescue file...", {-1, 0})) {
                const std::string start = (fs::path(s.model_path).parent_path() / (E.name + ".nc")).string();
                const std::string p = file_dialog(true, L"Z1 G-code (*.nc)\0*.nc\0", start, L"nc");
                if (!p.empty()) {
                    fs::path fp = p;
                    if (fp.extension() != ".nc") fp += ".nc";
                    z1::ExportPart copy = E;
                    copy.name = fp.stem().string();
                    write_part(fp.parent_path().string(), copy, s.result, page_now());
                    message = "Saved " + fp.string() + " and its setup sheet";
                }
            }
            dev_rect("rescue_save");
            ImGui::EndDisabled();
        }
        if (ImGui::Button("Close##rq", {-1, 0})) ImGui::CloseCurrentPopup();
        dev_rect("rescue_close");
    }
    void start_rescue(const z1::MachineOrigin& o) {
        if (export_busy.load() || !s.result) return;
        if (export_thread.joinable()) export_thread.join();
        auto res = s.result;
        std::vector<int> sel;
        for (int k = resume_path; k < (int)res->pipe.paths.size() && (k == resume_path || resume_later); ++k) sel.push_back(k);
        {
            std::lock_guard<std::mutex> lk(export_mx);
            rescue_part.reset();
            resume_note = "making the rescue file and checking it on the stock the earlier passes leave...";
        }
        export_busy = true;
        export_thread = std::thread([this, res, sel, o, ep = result_epoch.load()]() {
            try {
                const std::string nm = res->job.name + "_rescue_ops" + std::to_string(sel.front() + 1) + "-" + std::to_string(sel.back() + 1);
                auto P = std::make_shared<z1::RescuePart>(z1::export_rescue(res->job, res->pipe, sel, o, nm, 0));
                std::lock_guard<std::mutex> lk(export_mx);
                if (ep == result_epoch.load()) { rescue_part = P; resume_note.clear(); }  // else: made from a result that is gone
            } catch (const std::exception& e) {
                std::lock_guard<std::mutex> lk(export_mx);
                if (ep == result_epoch.load()) resume_note = std::string("error: ") + e.what();
            }
            export_busy = false;
        });
    }
    ~Ui() {
        marks_stop = true;  // unmade marks are not worth waiting for
        if (export_thread.joinable()) export_thread.join();
    }
    std::vector<int> ticked_paths() {
        std::vector<int> v;
        if (!s.result) return v;
        const size_t n = s.result->pipe.paths.size();
        if (export_tick_for != s.result.get() || export_tick.size() != n) { export_tick.assign(n, 1); export_tick_for = s.result.get(); }
        for (size_t k = 0; k < n; ++k)
            if (export_tick[k]) v.push_back((int)k);
        return v;
    }
    std::string path_label(int k) const {
        const auto& R = s.result;
        const auto& P = *R->pipe.paths[k];
        std::string t = "--:--";
        for (auto& o : R->pipe.guard.ops)
            if (o.toolpath == k + 1) t = mmss(o.cut_s + o.rapid_s + o.fw_s);
        return "T" + std::to_string(P.op.tool_number) + "  " + P.op.name + "  (" + P.tool.name + ", " + z1::op_type_key(P.op.type) + ", " + t + ")";
    }
    void show_probe(const z1::ProbeSpot& ps) {
        extra_markers.clear();
        if (ps.found) extra_markers.push_back({{(float)ps.x, (float)ps.y, 0.0f}, {0.15f, 0.85f, 0.35f}, 3.0f});
        if (s.result) set_markers(*s.result);
    }
    // returns the setup sheet's page it wrote, if any
    std::string write_part(const std::string& dir, const z1::ExportPart& E, const std::shared_ptr<Result>& res, const SheetPage& page) {
        const fs::path pre = fs::path(dir) / E.name;
        std::string line, made;
        if (E.verdict == "REFUSED") { line = E.name + ": REFUSED: " + E.refusal; }
        else {
            const bool fail = E.verdict == "FAIL";
            std::ofstream f(pre.string() + (fail ? ".refused.nc" : ".nc"), std::ios::binary);
            f << (res ? z1::gcode_file_text(E.gcode, res->job.gcode) : E.gcode);
            std::ofstream g(pre.string() + ".setup.md", std::ios::binary);
            g << E.setup_sheet;
            g.close();
            const bool paged = write_sheet_page(pre.string() + ".setup.md", page);
            if (paged && page.on) made = pre.string() + ".setup.html";
            line = E.name + (fail ? ".refused.nc: FAIL (not cleared to run)" : ".nc: " + E.verdict) + ", " + z1::hms(E.seconds) +
                   (E.after_first ? (E.probe.found ? ", Auto Z off (re-probe spot on the sheet)" : ", Auto Z off, don't re-probe") : "") + (paged ? "" : "; the setup sheet's page could not be written, the .setup.md is there");
        }
        std::lock_guard<std::mutex> lk(export_mx);
        export_lines.push_back(line);
        return made;
    }
    // the setup sheet's own text as a page to print or to keep open on a tablet, next to the .setup.md (which stays what it
    // was, byte for byte). Read back from the file, so both always say the same.
    // The switch and the job's mark as they are when the export starts: its files are written seconds later, on a thread of their own.
    SheetPage page_now() const { return {sheet_page_on(), result_fits_job() ? mark.m : z1::JobMark{}}; }
    static bool sheet_page_on() { return pref_bool("sheet_page", true); }
    std::string sheet_page_path;  // the page of the last export of the open job's result, for "Open the setup sheet's page"
    std::string sheet_page_made;  // one written on the export thread (export_mx), taken over by the export step
    static bool write_sheet_page(const std::string& md_path, const SheetPage& page) {
        const fs::path to = fs::path(md_path).replace_extension(".html");
        {   // a page of an earlier export under this name would contradict the new sheet: it goes first (only a page this app wrote)
            std::ifstream old(to, std::ios::binary);
            std::string head(400, '\0');
            old.read(head.data(), (std::streamsize)head.size());
            const bool ours = head.find(z1::kSheetPageSign) != std::string::npos;
            old.close();
            std::error_code ec;
            if (ours) fs::remove(to, ec);
            else if (!page.on) return true;
            if (ec) return false;
        }
        if (!page.on) return true;
        std::ifstream f(md_path, std::ios::binary);
        std::stringstream ss;
        ss << f.rdbuf();
        std::ofstream o(to, std::ios::binary);
        o << z1::sheet_html(ss.str(), page.mark);
        o.close();
        return !f.fail() && !o.fail();
    }
    void start_export(const std::string& dir, const std::string& base, std::vector<int> sel, bool per_bit, std::vector<std::pair<std::shared_ptr<Result>, std::string>> all = {}) {
        if (!s.result) return;
        if (export_busy.load()) {
            notes.info("The files per bit were not written: the export before this one is still being checked. Export again when it is done.", NoteLevel::Warn);
            return;
        }
        if (export_thread.joinable()) export_thread.join();
        auto res = s.result;
        if (all.empty()) all.push_back({res, base});
        {
            std::lock_guard<std::mutex> lk(export_mx);
            export_lines.clear();
            export_lines.push_back("checking the files on the stock each one starts on...");
        }
        export_busy = true;
        export_thread = std::thread([this, res, dir, base, sel, per_bit, all, page = page_now(), ep = result_epoch.load()]() {
            try {
                if (!sel.empty()) {
                    const std::string made = write_part(dir, z1::export_selection(res->job, res->pipe, sel, part_name(base, sel), 0), res, page);
                    std::lock_guard<std::mutex> lk(export_mx);
                    if (ep == result_epoch.load()) sheet_page_made = made;
                }
                if (per_bit)
                    for (auto& [res, base] : all)
                    for (auto& g : z1::per_bit_groups(res->pipe, base)) {
                        bool in = sel.empty();
                        for (int k : g.second) in |= std::find(sel.begin(), sel.end(), k) != sel.end();
                        if (in) write_part(dir, z1::export_selection(res->job, res->pipe, g.second, g.first, 0), res, page);
                    }
                std::lock_guard<std::mutex> lk(export_mx);
                if (!export_lines.empty()) export_lines.erase(export_lines.begin());
                export_lines.push_back("done: saved in " + dir);
            } catch (const std::exception& e) {
                std::lock_guard<std::mutex> lk(export_mx);
                export_lines.push_back(std::string("error: ") + e.what());
            }
            export_busy = false;
        });
    }
    int timeline_line() const {
        int best = 0;
        double bt = -1;
        for (auto& kv : line_time)
            if (kv.second <= play_t + 1e-9 && kv.second >= bt) { bt = kv.second; best = std::max(best, kv.first); }
        return best;
    }
    void start_resume() {
        if (export_busy.load() || !s.result) return;
        if (export_thread.joinable()) export_thread.join();
        auto res = s.result;
        z1::ResumeRequest rq;
        rq.back = resume_back;
        rq.later = resume_later;
        if (resume_by == 0) { rq.by = z1::ResumeRequest::By::Line; rq.value = timeline_line(); }
        else { rq.by = resume_by == 1 ? z1::ResumeRequest::By::Line : z1::ResumeRequest::By::Percent; rq.value = resume_value; }
        const bool own = resume_file == 1 && resume_by != 0;
        const int rp = resume_path;
        {
            std::lock_guard<std::mutex> lk(export_mx);
            resume_part.reset();
            resume_note = "making the resume file and checking it on the stock at the restart point...";
        }
        export_busy = true;
        export_thread = std::thread([this, res, rq, own, rp, ep = result_epoch.load()]() mutable {
            try {
                if (own) {  // the pass's own file (one file per bit): its exact text, for the line number / percent
                    for (auto& g : z1::per_bit_groups(res->pipe, res->job.name))
                        if (std::find(g.second.begin(), g.second.end(), rp) != g.second.end()) {
                            rq.file_text = z1::export_text(res->job, res->pipe, g.second);
                            rq.file_paths = g.second;
                        }
                }
                auto E = std::make_shared<z1::ExportPart>(z1::export_resume(res->job, res->pipe, rq, res->job.name, 0));
                std::lock_guard<std::mutex> lk(export_mx);
                if (ep == result_epoch.load()) { resume_part = E; resume_note.clear(); }
            } catch (const std::exception& e) {
                std::lock_guard<std::mutex> lk(export_mx);
                if (ep == result_epoch.load()) resume_note = std::string("error: ") + e.what();
            }
            export_busy = false;
        });
    }
    void export_options() {
        auto& R = s.result;
        if (!R || !R->external.empty() || R->pipe.paths.empty()) return;
        ticked_paths();
        heading("Passes to export");
        anchor("export_passes");
        help_marker("Untick passes to leave them out. Passes before the first ticked one are treated as already done: the file starts on the "
                    "stock they leave and is checked on it. Every file after the first says: keep Z0 (Auto Z off).");
        for (size_t k = 0; k < export_tick.size(); ++k) {
            bool on = export_tick[k] != 0;
            const std::string label = path_label((int)k);
            const size_t cut = look_new() ? label.find("  (") : std::string::npos;  // new look: the bit and its time on a line of their own (one line did not fit the panel)
            if (ImGui::Checkbox((label.substr(0, cut) + "##ex" + std::to_string(k)).c_str(), &on)) export_tick[k] = on;
            dev_rect("export_pass_" + std::to_string(k));
            if (cut != std::string::npos) {
                const float in = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x;
                ImGui::Indent(in);
                ImGui::SetCursorPosY(ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextDisabled("%s", label.substr(cut + 3, label.size() - cut - 4).c_str());
                ImGui::PopTextWrapPos();
                ImGui::Unindent(in);
            }
        }
        auto sel = ticked_paths();
        bool gap = false;
        for (size_t k = 1; k < sel.size(); ++k) gap |= sel[k] != sel[k - 1] + 1;
        if (gap) ImGui::TextColored(kBad, "Tick the passes in between too: a later pass was planned on the stock the earlier ones leave.");
        else if (!sel.empty() && sel.front() > 0)
            ImGui::TextColored(kWarn, "Ops 1-%d are treated as already done. The file says: keep Z0 (Auto Z off).", sel.front());
        ImGui::Checkbox("Also save one file per bit", &export_per_bit_on);
        dev_rect("export_per_bit");
        anchor("export_per_bit");
        tip("Next to the job file: JOB_T1_roughing.nc, JOB_T2_finishing.nc, ... each complete on its own (tool change, spindle, safe moves, "
            "header) and checked on the stock it starts on. If a bit fails, run just that bit's file again.");
        {
            bool pg = sheet_page_on();
            if (ImGui::Checkbox("Also save the setup sheet as a page", &pg)) set_pref_bool("sheet_page", pg);
            dev_rect("sheet_page");
            anchor("sheet_page");
            tip("JOB.setup.html next to JOB.setup.md: the same text, made to print on one or two sheets or to keep open on a tablet at the machine. "
                "It opens in any browser and needs no network.");
            {
                std::lock_guard<std::mutex> lk(export_mx);
                if (!sheet_page_made.empty()) { sheet_page_path = std::move(sheet_page_made); sheet_page_made.clear(); }
            }
            std::error_code ec;
            if (!sheet_page_path.empty() && fs::exists(sheet_page_path, ec)) {
                if (ImGui::Button("Open the setup sheet's page", {-1, 0})) ShellExecuteW(nullptr, L"open", fs::path(sheet_page_path).c_str(), nullptr, nullptr, SW_SHOWNORMAL);
                dev_rect("sheet_page_open");
                tip(sheet_page_path.c_str());
            }
        }
        {
            std::lock_guard<std::mutex> lk(export_mx);
            for (size_t i = 0; i < export_summary.size(); ++i) {  // the summary's first lines, the warning in its colour
                ImGui::Bullet();
                ImGui::PushStyleColor(ImGuiCol_Text, export_summary[i].rfind("REACH WARNING", 0) == 0 ? kWarn : ImGui::GetStyleColorVec4(ImGuiCol_Text));
                ImGui::TextWrapped("%s", export_summary[i].c_str());
                ImGui::PopStyleColor();
                if (i == 0) dev_rect("export_summary");
            }
            for (auto& l : export_lines) { ImGui::Bullet(); ImGui::TextWrapped("%s", l.c_str()); }
        }
        if (ImGui::Button("Resume a pass...", {-1, 0})) resume_open_req = true;
        dev_rect("resume_open");
        anchor("resume");
        tip("A bit failed mid-pass: make a file that backs up to the start of that row (or level) and carries on from there.");
        resume_modal();
    }
    void resume_modal() {
        if (resume_open_req) { ImGui::OpenPopup("Resume a pass"); resume_open_req = false; }
        ImGui::SetNextWindowSize({620 * scale, 0});
        if (!ImGui::BeginPopupModal("Resume a pass", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
        kerf_window();
        const auto& R = s.result;
        if (!R || R->pipe.paths.empty()) { ImGui::TextUnformatted("Calculate the job first."); if (ImGui::Button("Close")) ImGui::CloseCurrentPopup(); ImGui::EndPopup(); return; }
        ImGui::RadioButton("From a line (a bit failed)", &resume_mode, 0);
        dev_rect("resume_mode_line");
        ImGui::SameLine();
        ImGui::RadioButton("From the machine's origin (a soft limit halted it)", &resume_mode, 1);
        dev_rect("resume_mode_rescue");
        if (resume_mode == 1) { rescue_section(); ImGui::EndPopup(); return; }
        ImGui::TextWrapped("A bit failed mid-pass. Pick the pass and the point it failed at: the file backs up to the start of that row (or roughing "
                           "level), re-cuts a little air, then carries on to the end.");
        heading("Pass");
        resume_path = std::clamp(resume_path, 0, (int)R->pipe.paths.size() - 1);
        for (int k = 0; k < (int)R->pipe.paths.size(); ++k) {
            ImGui::RadioButton((path_label(k) + "##rp" + std::to_string(k)).c_str(), &resume_path, k);
            dev_rect("resume_pass_" + std::to_string(k));
        }
        heading("Where it failed");
        ImGui::RadioButton("Timeline (step 3)", &resume_by, 0);
        dev_rect("resume_by_timeline");
        ImGui::SameLine();
        ImGui::RadioButton("Line number", &resume_by, 1);
        dev_rect("resume_by_line");
        ImGui::SameLine();
        ImGui::RadioButton("Percent done", &resume_by, 2);
        dev_rect("resume_by_percent");
        if (resume_by == 0) {
            hint("The step-3 timeline is at line %d of the full job file. Scrub it to where the bit failed first.", timeline_line());
        } else {
            ImGui::SetNextItemWidth(160 * scale);
            number_field("##rv", &resume_value, resume_by == 1 ? "%.0f" : "%.1f");
            dev_rect("resume_value");
            ImGui::SameLine();
            ImGui::TextUnformatted(resume_by == 1 ? "line Makera's app showed" : "% done Makera's app showed");
            ImGui::RadioButton("in the full job file", &resume_file, 0);
            dev_rect("resume_file_full");
            ImGui::SameLine();
            ImGui::RadioButton("in this pass's own file", &resume_file, 1);
            dev_rect("resume_file_own");
            tip("Which file was running when it failed: line numbers and percent are counted in that file.");
        }
        row_label("Back up by");
        ImGui::SetNextItemWidth(120 * scale);
        NumOpt bo = num_unit(nullptr, -1, 100000);
        bo.step = 1;
        number_field_int("##rb", &resume_back, bo);
        resume_back = std::max(-1, resume_back);
        ImGui::SameLine();
        ImGui::TextDisabled("%s", resume_back < 0 ? "restart points (-1 = 2 rows / 1 level)" : "restart points");
        ImGui::Checkbox("Then the passes after it", &resume_later);
        ImGui::BeginDisabled(export_busy.load());
        if (accent_button("Make the resume file", {-1, 0})) start_resume();
        dev_rect("resume_make");
        ImGui::EndDisabled();
        std::shared_ptr<z1::ExportPart> E;
        std::string note;
        {
            std::lock_guard<std::mutex> lk(export_mx);
            E = resume_part;
            note = resume_note;
        }
        if (!note.empty()) hint("%s", note.c_str());
        if (E) {
            const ImVec4 c = E->verdict == "PASS" ? kOk : E->verdict == "UNCHECKED" ? kWarn : kBad;
            ImGui::TextColored(c, "%s", E->verdict.c_str());
            dev_rect("resume_verdict");
            if (E->verdict == "REFUSED") ImGui::TextWrapped("%s", E->refusal.c_str());
            else {
                ImGui::TextWrapped("%s", E->how.c_str());
                ImGui::TextWrapped("Restart line: ; %s  (%s the full file after it, %d lines). About %s.", E->restart_comment.c_str(),
                                   E->matches_full ? "the same as" : "NOT the same as", E->matched_lines, z1::hms(E->seconds).c_str());
                ImGui::PushStyleColor(ImGuiCol_Text, kWarn);
                for (auto& l : z1::zref_lines(E->probe, false)) ImGui::TextWrapped("%s", l.c_str());
                ImGui::PopStyleColor();
                if (extra_markers.empty() && E->probe.found) show_probe(E->probe);
                const bool can = E->verdict == "PASS" || E->verdict == "UNCHECKED";
                ImGui::BeginDisabled(!can);
                if (ImGui::Button("Save resume file...", {-1, 0})) {
                    const std::string start = (fs::path(s.model_path).parent_path() / (E->name + ".nc")).string();
                    const std::string p = file_dialog(true, L"Z1 G-code (*.nc)\0*.nc\0", start, L"nc");
                    if (!p.empty()) {
                        fs::path fp = p;
                        if (fp.extension() != ".nc") fp += ".nc";
                        z1::ExportPart copy = *E;
                        copy.name = fp.stem().string();
                        write_part(fp.parent_path().string(), copy, s.result, page_now());
                        message = "Saved " + fp.string() + " and its setup sheet";
                    }
                }
                dev_rect("resume_save");
                ImGui::EndDisabled();
            }
        }
        const bool close_it = ImGui::Button("Close", {-1, 0});
        dev_rect("resume_close");
        if (close_it) { extra_markers.clear(); if (s.result) set_markers(*s.result); ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }

    void menu() {
        if (ImGui::BeginMainMenuBar()) {
            const bool proj = s.has_project && !show_start;
            const bool file_open = ImGui::BeginMenu("File");
            dev_rect("menu_file");
            if (file_open) {
                if (ImGui::MenuItem("New project...", "Ctrl+N")) request(Pending::StartScreen);
                tip("Choose a job type for a new project (asks to save first).");
                if (ImGui::MenuItem("Open...", "Ctrl+O")) request(Pending::OpenJob);
                tip("Open a saved job file.");
                if (ImGui::BeginMenu("Open recent", !s.recent_jobs.empty())) {
                    for (size_t i = 0; i < s.recent_jobs.size(); ++i) {
                        ImGui::PushID((int)i);
                        if (ImGui::MenuItem(fs::path(s.recent_jobs[i]).filename().string().c_str())) {
                            pending_path = s.recent_jobs[i];
                            request(Pending::OpenRecent);
                        }
                        tip(s.recent_jobs[i].c_str());
                        ImGui::PopID();
                    }
                    ImGui::EndMenu();
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Save", "Ctrl+S", false, proj)) save_job();
                tip("Save the job to its file (asks for a name the first time).");
                if (ImGui::MenuItem("Save as...", "Ctrl+Shift+S", false, proj)) save_job_as();
                tip("Save the job under a new name.");
                const bool close_it = ImGui::MenuItem("Close project", nullptr, false, proj);
                dev_rect("file_close");
                if (close_it) request(Pending::Close);
                tip("Close this project and go back to the start screen (asks to save first).");
                ImGui::Separator();
                if (ImGui::MenuItem(s.model_path.empty() ? "Add model STL..." : "Replace model STL...", nullptr, false, proj && !s.is_2d())) {
                    if (s.model_path.empty()) open_model();
                    else replace_model();
                }
                tip("Load the relief model; Replace keeps its placement and the toolpaths.");
                if (ImGui::MenuItem(s.design_path.empty() ? "Add design (SVG / DXF)..." : "Replace design (SVG / DXF)...", nullptr, false, proj))
                    open_design();
                tip("A drawing for 2D toolpaths (engrave, cut-out, drill).");
                if (ImGui::MenuItem("Check a G-code file (Makera's or ours)...", nullptr, false, proj && !s.running())) check_file();
                tip("Run the safety check on any Z1 file and replay it in step 3.");
                ImGui::Separator();
                if (ImGui::MenuItem("Quit", "Alt+F4")) request(Pending::Quit);
                ImGui::EndMenu();
            }
            if (ImGui::BeginMenu("Edit", proj)) {
                const std::string u = hist.can_undo() ? "Undo: " + hist.undo_label() : std::string("Undo");
                const std::string r = hist.can_redo() ? "Redo: " + hist.redo_label() : std::string("Redo");
                if (ImGui::MenuItem(u.c_str(), "Ctrl+Z", false, hist.can_undo())) do_undo();
                if (ImGui::MenuItem(r.c_str(), "Ctrl+Y", false, hist.can_redo())) do_redo();
                ImGui::Separator();
                if (ImGui::MenuItem("Select all", "Ctrl+A", false, !s.model_path.empty() || !s.design_path.empty())) select_all();
                if (ImGui::MenuItem("Deselect", "Esc", false, v.model_selected || sel_design)) deselect();
                if (ImGui::MenuItem("Delete selected", "Del", false, v.model_selected || sel_design)) delete_selected();
                ImGui::EndMenu();
            }
            menu_extra();
            {  // the magnifier, at the right of the menu bar (also Ctrl+K)
                const char* lbl = "      Search   Ctrl+K";
                const float w = ImGui::CalcTextSize(lbl).x + 24 * scale;
                ImGui::SetCursorPosX(ImGui::GetWindowWidth() - w);
                const ImVec2 p = ImGui::GetCursorScreenPos();
                if (ImGui::MenuItem(lbl)) open_search();
                dev_rect("search_btn");
                tip("Find any setting, action or help topic and jump to it.");
                const float h = ImGui::GetFrameHeight();
                draw_icon(ImGui::GetWindowDrawList(), Icon::Search, {p.x + 12 * scale, p.y + h / 2}, h * 0.62f, ImGui::GetColorU32(ImGuiCol_Text));
            }
            ImGui::EndMainMenuBar();
        }
    }

    // ======================================================================================================
    // the app shows the way: search (Ctrl+K), what's next, the job checklist, the guided tour, Help
    // ======================================================================================================
    bool search_open = false, search_focus = false;
    std::string search_q;
    int search_sel = 0;
    bool show_appearance = false, show_about = false;
    bool show_calib = false;            // Machine > Calibrate reach
    z1::ReachCalibration calib_edit;
    std::string calib_err;
    const Result* exported_for = nullptr;  // the result last exported (the checklist's "Exported")
    int theme_seen = -1;
    double theme_poll_t = 0;
    float footer_h = 0;                    // the pinned bottom of the step panel (checklist + Next), measured last frame
    float left_w_last = 0;
    int tour = -1;                         // guided tour stop (0..5), -1 = off

    struct SearchItem { std::string title, words, where; std::function<void()> go; };
    bool proj_open() const { return s.has_project && !show_start; }
    void open_rescue() {  // "Resume a pass" opened at its rescue half ($#); without a calculated job: the export button says what is missing
        step = StepExport;
        if (!s.result || !s.result->external.empty() || s.result->pipe.paths.empty()) {
            request_jump("export");
            message = "The rescue file and the origin from the machine ($#) need a calculated job: calculate it first.";
            return;
        }
        resume_mode = 1;
        resume_open_req = true;
        request_jump("resume");
    }
    std::vector<SearchItem> search_items() {
        std::vector<SearchItem> v;
        auto at = [&](const char* title, const char* words, const char* where, int st, const char* key) {
            const std::string k = key;
            v.push_back({title, words, where, [this, st, k] { step = st; if (k == "routines_embed") routines_popup_req = true; else request_jump(k); }});
        };
        if (proj_open()) {
            at("L-bracket on the bed", "bracket l-bracket anchor fence corner square stop", "Step 1 > Stock", StepSetup, "bracket_on");
            at("Border around the model (stock margin)", "margin border clamp room hand-cut handcut tolerance extra stock frame", "Step 1 > Stock", StepSetup, "stock_margin");
            at("Stock size (length, width, thickness)", "stock size length width height thickness dimensions blank board cut", "Step 1 > Stock", StepSetup, "stock_size");
            at("Fit stock to model", "fit stock resize auto size", "Step 1 > Stock", StepSetup, "fit_stock");
            at("Material", "material wood hardwood aluminium plastic preset", "Step 1 > Stock", StepSetup, "material");
            at("Placement in the stock", "placement top flush centred drop floor height z depth", "Step 1", StepSetup, "placement");
            at("Lay flat", "lay flat face rotate orient", "Step 1", StepSetup, "lay_flat");
            at("Work origin (X0 Y0 Z0)", "origin zero datum x0 y0 z0 corner reference home wcs", "Step 1", StepSetup, "origin_change");
            at("Bed map (stock position on the bed)", "bed map position place stock on the bed sensor gap", "Step 1 > Bed", StepSetup, "bedmap|more_bed");
            at("Clamps", "clamp clamps keep-out hold down", "Step 1 > Bed", StepSetup, "clamps|more_bed");
            at("Machine measurements (bed, bracket, sensor, clamp)", "measured assumed unverified machine geometry facts sensor bracket height",
               "Step 1 > Bed > Advanced", StepSetup, "machine_facts|more_bed|more_facts");
            at("Tool-length sensor", "sensor tool length setter keep-out", "Step 1 > Bed > Advanced", StepSetup, "sensor_adv|more_bed|more_sensor");
            at("Leave the border uncut / cut to floor", "outside the model border frame cut to floor keep stock top", "Step 1 > More placement", StepSetup,
               "outside_rule|more_place");
            at("Add toolpath", "add toolpath operation roughing finishing engrave contour pocket drill", "Step 2", StepToolpaths, "add_op");
            at("Speed Mode (Off / Fast / Turbo)", "speed mode fast turbo quick faster quicker time accuracy budget", "Step 2", StepToolpaths, "speed_mode");
            at("Use recommended bits", "recommended bits tools pick choose bit tool owned", "Step 2", StepToolpaths, "next_line");
            at("Calculate all + safety check", "calculate simulate check guard compute generate", "Step 2", StepToolpaths, "calc_all");
            if (!s.ops.empty()) {
                auto op_at = [&](const char* title, const char* words, const char* key) {
                    const std::string k = key;
                    v.push_back({title, words, "Step 2 > toolpath settings", [this, k] { step = StepToolpaths; editing = 0; refresh_highlight(); request_jump(k); }});
                };
                op_at("Feed rate", "feed feedrate speed mm/min cutting feed f", "op_feed");
                op_at("Spindle speed (rpm)", "spindle rpm s speed revolutions", "op_rpm");
                op_at("Plunge feed", "plunge feed down z feed", "op_plunge");
                op_at("Stepover (how far apart the passes are)", "stepover step over passes distance raster", "op_stepover");
                op_at("Quality (Draft / Normal / Fine)", "quality draft fine detail", "op_quality");
                op_at("Bit for this toolpath", "bit tool cutter end mill ball nose v-bit", "op_tool");
                op_at("Speed Mode for one toolpath", "speed override fast turbo per toolpath", "op_speed");
            }
            at("Simulation and safety check", "simulate simulation play check guard verdict", "Step 3", StepSimulate, "verdict");
            at("Hand-cut stock check (+-2 mm)", "hand-cut handcut tolerance stock size check", "Step 3", StepSimulate, "handcut");
            at("Accuracy map (Speed vs Normal)", "accuracy map scallop budget speed difference", "Step 3", StepSimulate, "accuracy");
            at("Collisions and problems", "collision problems list errors fail", "Step 3", StepSimulate, "collisions");
            at("Export G-code + setup sheet", "export save gcode g-code nc file setup sheet write output", "Step 4", StepExport, "export");
            at("In Makera's app (checklist)", "makera app checklist auto z margin scan auto blow origin send phone run", "Step 4", StepExport, "makera_checklist");
            at("Write the routines into the file", "routines probe auto z leveling trace in file embed", "Step 4 > Machine setup", StepExport, "routines_embed");
            at("Setup sheet preview", "setup sheet preview instructions", "Step 4", StepExport, "sheet|more_sheet");
            // the reach controls. The reach card exists only when a job is short of reach; else its button says so
            const bool card = s.result && s.result->external.empty() && s.result->pipe.guard_ran && s.reach_warn && s.result->pipe.guard.reach.is_warning();
            at("Fit it in (move the job into reach)", "fit it in reach out of reach soft limit move carving board stock warning", "Step 4 > the reach warning",
               StepExport, card ? "reach_card" : "export");
            at("Export anyway (the reach warning)", "export anyway reach warning ignore out of reach soft limit", "Step 4 > the reach warning", StepExport,
               card ? "reach_card" : "export");
            v.push_back({"Take the origin from the machine ($#)", "$# dollar hash origin from the machine g54 g92 exact placement mdi rescue", "Step 4 > Resume a pass...",
                         [this] { open_rescue(); }});
            v.push_back({"Rescue file: carry on from the machine's origin", "rescue resume soft limit halted stopped g54 $# dollar hash halt recover",
                         "Step 4 > Resume a pass...", [this] { open_rescue(); }});
            at("Resume a pass (a bit failed)", "resume pass bit broke failed restart line percent", "Step 4", StepExport, "resume");
            at("Send to phone (QR code)", "send wifi phone qr download transfer", "Step 4", StepExport, "sender");
            v.push_back({"Tool library", "tool library bits tools owned feeds presets", "Tools menu (T)", [this] { open_tool_library(-1); }});
            v.push_back({"Measure this bit... (optional)", "measure stick-out caliper collar bit", "Tool library", [this] { open_tool_library(-1); }});
            v.push_back({"Save job", "save job file ctrl+s", "File menu", [this] { save_job(); }});
        }
        v.push_back({"Theme (Dark / Light / Follow Windows)", "theme dark light mode colour colors appearance night day windows", "View > Theme",
                     [this] { show_appearance = true; request_jump("theme"); }});
        v.push_back({"Look: New or Classic", "look new classic style skin appearance design kerf old look", "View > Look",
                     [this] { show_appearance = true; request_jump("look"); }});
        v.push_back({"Reduce motion", "motion animation slide reduce accessibility", "View > Reduce motion",
                     [this] { show_appearance = true; request_jump("look"); }});
        if (proj_open()) at("Setup sheet as a page (print, tablet)", "setup sheet page html print paper tablet browser", "Step 4", StepExport, "sheet_page");
        v.push_back({"Dark theme", "dark theme night", "View > Theme", [] { set_theme_mode(ThemeMode::Dark); }});
        v.push_back({"Light theme (light mode)", "light theme mode day bright white", "View > Theme", [] { set_theme_mode(ThemeMode::Light); }});
        v.push_back({"Follow the Windows theme", "system windows follow theme auto dark light", "View > Theme", [] { set_theme_mode(ThemeMode::System); }});
        v.push_back({"UI size (100 - 200 %)", "ui size zoom scale bigger smaller font text large", "View > UI size",
                     [this] { show_appearance = true; request_jump("ui_size"); }});
        v.push_back({"Guided first job (tour)", "tour guide help tutorial first job start learn", "Help", [this] { tour_start(); }});
        v.push_back({"Measure (distance between two points)", "measure ruler distance size width height thickness dimension mm", "View > Measure (D)", [this] { set_measure(true); }});
        v.push_back({"Keyboard shortcuts", "keys keyboard shortcuts hotkeys", "Help (?)", [this] { show_keys = true; }});
        return v;
    }
    static std::string lower(std::string t) {
        for (char& c : t) c = (char)std::tolower((unsigned char)c);
        return t;
    }
    // every word must appear (title, synonyms or where); title hits rank first
    static std::vector<int> search_match(const std::vector<SearchItem>& items, const std::string& q) {
        std::vector<std::string> tok;
        std::string cur;
        for (char ch : lower(q)) {
            if (ch == ' ' || ch == '/' || ch == ',' || ch == '+') { if (!cur.empty()) tok.push_back(cur); cur.clear(); }
            else cur += ch;
        }
        if (!cur.empty()) tok.push_back(cur);
        std::vector<std::pair<int, int>> scored;
        for (int i = 0; i < (int)items.size(); ++i) {
            const std::string hay = lower(items[i].title + " " + items[i].words + " " + items[i].where), ti = lower(items[i].title);
            int score = 0;
            bool all = true;
            for (auto& t : tok) {
                if (hay.find(t) == std::string::npos) { all = false; break; }
                score += ti.find(t) != std::string::npos ? 3 : 1;
                if (ti.rfind(t, 0) == 0) score += 2;
            }
            if (all && !tok.empty() && ti.rfind(lower(q), 0) == 0) score += 5;  // the whole phrase starts the title
            if (all) scored.push_back({-score, i});
        }
        std::stable_sort(scored.begin(), scored.end(), [](const std::pair<int, int>& a, const std::pair<int, int>& b) { return a.first < b.first; });
        std::vector<int> r;
        for (auto& p : scored) r.push_back(p.second);
        return r;
    }
    std::string search_first;  // the first hit (dev dump)
    void open_search() {
        search_open = true;
        search_focus = true;
        search_q.clear();
        search_sel = 0;
    }
    void search_window(float W) {
        if (!search_open) return;
        auto items = search_items();
        const auto hits = search_match(items, search_q);
        ImGui::SetNextWindowPos({W / 2, ImGui::GetFrameHeight() + 56 * scale}, ImGuiCond_Always, {0.5f, 0});
        ImGui::SetNextWindowSize({std::min(680 * scale, W - 40 * scale), 0});
        if (search_focus) ImGui::SetNextWindowFocus();
        bool open = true;
        ImGui::Begin("Search  (Ctrl+K)###search", &open, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove);
        kerf_window();
        if (search_focus) { ImGui::SetKeyboardFocusHere(); search_focus = false; }
        ImGui::SetNextItemWidth(-1);
        const bool enter = ImGui::InputTextWithHint("##q", "Type a word: bracket, margin, speed, origin, feed, export, light mode...", &search_q,
                                                    ImGuiInputTextFlags_EnterReturnsTrue);
        dev_rect("search_input");
        if (ImGui::IsItemEdited()) search_sel = 0;
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) search_sel = std::min(search_sel + 1, std::max(0, (int)hits.size() - 1));
        if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) search_sel = std::max(search_sel - 1, 0);
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) open = false;
        int pick = -1;
        if (enter && !hits.empty()) pick = hits[std::clamp(search_sel, 0, (int)hits.size() - 1)];
        const int shown = std::min((int)hits.size(), 12);
        search_first = hits.empty() ? std::string() : items[hits[0]].title;
        for (int r = 0; r < shown; ++r) {
            const auto& it = items[hits[r]];
            ImGui::PushID(r);
            if (ImGui::Selectable(it.title.c_str(), r == search_sel)) pick = hits[r];
            dev_rect("search_res_" + std::to_string(r));
            ImGui::SameLine(ImGui::GetWindowWidth() * 0.56f);
            ImGui::TextDisabled("%s", it.where.c_str());
            ImGui::PopID();
        }
        if (hits.empty()) hint("Nothing matches \"%s\". Try another word.", search_q.c_str());
        else if ((int)hits.size() > shown) hint("%d more: add a word to narrow it down.", (int)hits.size() - shown);
        else hint("Enter or click to go there: folded sections open and the control flashes.");
        ImGui::End();
        if (pick >= 0) {
            open = false;
            const std::string t = items[pick].title;
            items[pick].go();
            std::fprintf(stderr, "[burin] search: %s\n", t.c_str());
        }
        search_open = open;
    }

    // ---- View > Appearance: theme and UI size
    void appearance_window(float W, float H) {
        if (!show_appearance) return;
        place_window("appearance", W / 2, H * 0.45f);
        ImGui::Begin("Appearance###appearance", &show_appearance, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);
        keep_title_on_screen();
        kerf_window();
        heading("Look");
        help_marker("New: navy bench, maple boards, pockets for what you type, the stock in its own material. Classic: the look Burin had before. "
                    "Only the look differs: every control, number and file is the same.");
        ImGui::BeginGroup();
        if (ImGui::RadioButton("New", look_new())) set_look_new(true);
        dev_rect("look_new");
        ImGui::SameLine();
        if (ImGui::RadioButton("Classic", !look_new())) set_look_new(false);
        dev_rect("look_classic");
        ImGui::SameLine(0, 24 * scale);
        bool rm = reduce_motion_pref();
        if (ImGui::Checkbox("Reduce motion", &rm)) set_reduce_motion(rm);
        dev_rect("reduce_motion");
        ImGui::EndGroup();
        anchor("look");
        tip("Nothing slides or travels. Windows' own \"Show animations\" switch does the same.");
        ImGui::Dummy({0, 6 * scale});
        heading("Theme");
        help_marker("Dark is the default. Light suits a bright room. Follow Windows switches with Windows' own app theme "
                    "(Settings > Personalisation > Colours). Remembered between runs.");
        int tm = (int)theme_mode();
        bool ch = false;
        ImGui::BeginGroup();
        ch |= ImGui::RadioButton("Dark", &tm, 0);
        dev_rect("theme_dark");
        ImGui::SameLine();
        ch |= ImGui::RadioButton("Light", &tm, 1);
        dev_rect("theme_light");
        ImGui::SameLine();
        ch |= ImGui::RadioButton("Follow Windows", &tm, 2);
        dev_rect("theme_system");
        ImGui::EndGroup();
        anchor("theme");
        if (ch) set_theme_mode((ThemeMode)tm);
        if (theme_mode() == ThemeMode::System) hint("Windows is set to %s apps now.", windows_prefers_light() ? "light" : "dark");
        ImGui::Dummy({0, 6 * scale});
        heading("UI size");
        help_marker("Text, buttons and panels together. 100 % fits the most; 150-200 % for a big or far-away screen.");
        const int cur = (int)std::lround(ui_size() * 100);
        static const int sizes[] = {100, 125, 150, 175, 200};
        ImGui::BeginGroup();
        for (int i = 0; i < 5; ++i) {
            if (i) ImGui::SameLine();
            char b[16];
            std::snprintf(b, sizeof b, "%d %%", sizes[i]);
            if (ImGui::RadioButton(b, cur == sizes[i])) set_ui_size(sizes[i] / 100.0f);
            dev_rect("uisize_" + std::to_string(sizes[i]));
        }
        ImGui::EndGroup();
        anchor("ui_size");
        hint("All of this is remembered between runs and switches at once.");
        ImGui::End();
    }
    // Machine > Calibrate reach
    void calib_window(float W, float H) {
        if (!show_calib) return;
        ImGui::SetNextWindowPos({W / 2, H / 2}, ImGuiCond_Appearing, {0.5f, 0.5f});
        ImGui::SetNextWindowSizeConstraints({560 * scale, 0}, {560 * scale, H * 0.9f});  // fixed width, the height follows the content
        ImGui::Begin("Calibrate reach###calib", &show_calib, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);  // grows when (a) / (b) open
        kerf_window();
        const auto& M = s.machine;
        const z1::ReachRect RR = z1::machine_reach(M);
        ImGui::TextWrapped("Reach now (tool centre, bed plate): X %.2f to %.2f, Y %.2f to %.2f.", RR.x0, RR.x1, RR.y0, RR.y1);
        ImGui::PushStyleColor(ImGuiCol_Text, s.reach_cal_on ? kOk : kWarn);
        ImGui::TextWrapped("Source: %s", z1::reach_source_label(M).c_str());
        ImGui::PopStyleColor();
        dev_rect("calib_source");
        hint("Anchor 1 = the L-bracket's inside corner, machine X %.2f Y %.2f (config.txt: %.2f, %.2f). Soft limits: X from %.1f, Y from %.1f, "
             "up to %.0f (machine).", M.bracket.anchor_mx, M.bracket.anchor_my, M.reach.cfg_anchor_mx, M.reach.cfg_anchor_my, M.reach.x_min,
             M.reach.y_min, M.reach.x_max);
        ImGui::Separator();
        auto num = [&](const char* label, double& v, const char* key, const char* help) {
            row_label(label);
            number_field((std::string("##") + key).c_str(), &v, "%.2f");
            dev_rect(key);
            tip(help);
        };
        ImGui::Checkbox("(a) Anchor 1 as Makera's app shows it", &calib_edit.use_jog);
        dev_rect("calib_use_jog");
        if (calib_edit.use_jog) {
            calib_edit.use_piece = false;
            if (!std::isfinite(calib_edit.jog_mx)) { calib_edit.jog_mx = M.reach.cfg_anchor_mx; calib_edit.jog_my = M.reach.cfg_anchor_my; }
            hint("In Makera's app, jog the spindle until the bit (or the probe tip) is exactly over the bracket's inside corner, and read the "
                 "machine X / Y the app shows.");
            num("Machine X at anchor 1", calib_edit.jog_mx, "calib_jx", "The machine X the app shows over the bracket's inside corner.");
            num("Machine Y at anchor 1", calib_edit.jog_my, "calib_jy", "The machine Y the app shows over the bracket's inside corner.");
        }
        bool piece = calib_edit.use_piece;
        if (ImGui::Checkbox("(b) A finished test piece", &piece)) calib_edit.use_piece = piece;
        dev_rect("calib_use_piece");
        if (calib_edit.use_piece) {
            calib_edit.use_jog = false;
            auto nz = [](double& v) { if (!std::isfinite(v)) v = 0; };
            nz(calib_edit.origin_mx); nz(calib_edit.origin_my); nz(calib_edit.carve_x); nz(calib_edit.carve_y);
            nz(calib_edit.dist_left); nz(calib_edit.dist_front);
            hint("Measure with calipers from the board's left edge and front edge to the carving. Give the work origin's machine X / Y you "
                 "used (Makera's app shows it), where the carving's left / front edge is in the file, and where the board's front-left "
                 "corner sat on the plate (0 / 0 = flush with the plate's corner).");
            num("Work origin, machine X", calib_edit.origin_mx, "calib_ox", "The machine X of the work origin used for the test piece.");
            num("Work origin, machine Y", calib_edit.origin_my, "calib_oy", "The machine Y of the work origin used for the test piece.");
            num("Carving's left edge, file X", calib_edit.carve_x, "calib_cx", "Where the carving's left edge is in the file's coordinates.");
            num("Carving's front edge, file Y", calib_edit.carve_y, "calib_cy", "Where the carving's front edge is in the file's coordinates.");
            num("Measured: left edge to carving", calib_edit.dist_left, "calib_dl", "Board's left edge to the carving (calipers), mm.");
            num("Measured: front edge to carving", calib_edit.dist_front, "calib_df", "Board's front edge to the carving (calipers), mm.");
            num("Board corner on the plate, X", calib_edit.board_x, "calib_bx", "Where the board's front-left corner sat (plate coordinates).");
            num("Board corner on the plate, Y", calib_edit.board_y, "calib_by", "Where the board's front-left corner sat (plate coordinates).");
        }
        row_label("Date");
        ImGui::InputText("##calib_date", &calib_edit.date);
        dev_rect("calib_date");
        if (!calib_err.empty()) ImGui::TextColored(kBad, "%s", calib_err.c_str());
        const float bw = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
        if (accent_button("Apply and save", {bw, 0})) {
            if (calib_edit.date.empty()) calib_edit.date = today_iso();
            if (s.set_reach_calibration(calib_edit, calib_err)) {
                calib_err.clear();
                message = "Reach calibrated: " + s.machine.reach.calibrated;
                pending_label = "Calibrate reach";
                refresh_bed();
                refresh_overlay();
            }
        }
        dev_rect("calib_apply");
        tip("Applies to every job (saved in %APPDATA%\\Burin\\reach_calibration.json). Recalculate to re-check a job.");
        ImGui::SameLine();
        if (ImGui::Button("Back to config.txt", {bw, 0})) {
            s.clear_reach_calibration();
            calib_edit = z1::ReachCalibration{};
            message = "Reach from config.txt again (not measured)";
            pending_label = "Clear the reach calibration";
            refresh_bed();
            refresh_overlay();
        }
        dev_rect("calib_clear");
        ImGui::End();
    }
    static std::string today_iso() {
        SYSTEMTIME t;
        GetLocalTime(&t);
        char b[16];
        std::snprintf(b, sizeof b, "%04d-%02d-%02d", t.wYear, t.wMonth, t.wDay);
        return b;
    }

    void about_terms() {
        ImGui::TextUnformatted("Free software: GNU General Public License, version 3. No warranty.");
        ImGui::TextUnformatted("Copyright (C) 2026 DeepFriedDepp.");
        ImGui::TextUnformatted("Unofficial: not affiliated with, endorsed by or supported by Makera.");
        ImGui::TextUnformatted("Makera's app sends the file and runs the machine.");
        hint("Dear ImGui (MIT). Fonts: Zilla Slab and IBM Plex Sans (SIL Open Font License 1.1). See THIRD_PARTY_NOTICES.md.");
    }
    void about_window(float W, float H) {
        if (!show_about) return;
        place_window("about", W / 2, H / 2);
        ImGui::Begin("About Burin###about", &show_about, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);
        keep_title_on_screen();
        if (look_new()) { about_kerf(); ImGui::End(); return; }
        if (const unsigned int tex = app_icon_texture(128)) {  // the 128 px icon
            ImGui::Image((ImTextureID)(intptr_t)tex, {128 * scale, 128 * scale});
            dev_rect("about_icon");
        }
        font_text(g_big, "Burin");
        ImGui::TextUnformatted("CAM for the Makera Z1 with an exact drop-cutter and a safety check on every file.");
        about_terms();
        ImGui::End();
    }
    void about_kerf() {
        kerf_window();
        const Kerf& k = kerf();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float w = 640 * scale, h = 176 * scale;
        ground(dl, p, {p.x + w, p.y + h}, k.ground0, k.ground1);
        if (const unsigned int tex = app_icon_texture(128)) {
            ImGui::SetCursorScreenPos({p.x + 24 * scale, p.y + 24 * scale});
            ImGui::Image((ImTextureID)(intptr_t)tex, {128 * scale, 128 * scale});
            dev_rect("about_icon");
        }
        ImFont* big = g_big ? g_big : ImGui::GetFont();
        dl->AddText(big, 46 * scale, {p.x + 176 * scale, p.y + 34 * scale}, k.band_text, "Burin");
        dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), {p.x + 178 * scale, p.y + 90 * scale}, k.band_text,
                    "CAM for the Makera Z1 with an exact drop-cutter and a safety check on every file.", nullptr, w - 200 * scale);
        ImGui::SetCursorScreenPos({p.x, p.y + h + 12 * scale});
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + w);
        about_terms();
        ImGui::PopTextWrapPos();  // the width is known from the first frame on, so the window opens in the middle
    }

    // ---- what is needed to move on, one line at the top of each step, with a button that does it
    struct NextStep {
        std::string text, button;
        std::function<void()> act;
        int level = 0;  // 0 fine, 1 to do, 2 problem
        std::string button2 = {};  // a second way out; both are then drawn under the text
        std::function<void()> act2 = nullptr;
    };
    bool result_current() {
        auto& R = s.result;
        if (!R || !R->external.empty() || R->ops_included < (int)s.ops.size()) return false;
        for (int i = 0; i < (int)s.ops.size(); ++i)
            if (op_state(i) == OpState::Changed) return false;
        return true;
    }
    bool export_ok(std::string* why = nullptr) {
        auto& R = s.result;
        auto no = [&](const std::string& w) { if (why) *why = w; return false; };
        if (!R) return no("nothing is calculated yet");
        if (!R->external.empty()) return no("step 3 shows an outside file");
        if (R->ops_included < (int)s.ops.size()) return no("not every toolpath is calculated");
        for (int i = 0; i < (int)s.ops.size(); ++i)
            if (op_state(i) == OpState::Changed) return no("settings changed after calculating");
        const std::string& vd = R->pipe.verdict;
        if (vd == "NOT CHECKED") return no("the safety check has not run");
        if (vd == "FAIL") return no(std::to_string(R->pipe.guard.violations.size()) + " problem" + (R->pipe.guard.violations.size() == 1 ? "" : "s"));
        if (vd != "PASS" && vd != "UNCHECKED") return no(R->pipe.refusal.empty() ? vd : vd + ": " + R->pipe.refusal.substr(0, 80));
        if (const std::string o = s.other_side_problem(); !o.empty()) return no(o);
        return true;
    }
    std::string cut_size() const { if (s.is_rotary()) return z1::fmt2(s.L) + " mm between chuck and tailstock, " + z1::fmt2(s.W) + (s.rotary.square ? " mm square" : " mm across"); return z1::fmt2(s.L) + " x " + z1::fmt2(s.W) + " mm, " + z1::fmt2(s.H) + " mm thick"; }
    void fit_stock_now() {
        pending_label = "Fit stock to model";
        s.fit_stock_to_model();
        s.auto_place_stock(true);
        refresh_scene();
        refresh_bed();
        refresh_overlay();
    }
    void use_recommended_all() {
        int n = 0;
        for (auto& op : s.ops)
            if (op.enabled && op.tool < 0 && s.use_recommended(op)) { op.auto_bit = true; ++n; }
        pending_label = "Use the recommended bits";
        message = n ? "Recommended bits on " + std::to_string(n) + " toolpath(s)." : "No owned bit fits: open the tool library to choose one.";
    }
    const NextStep& next_now() {  // asked in several places of one frame, worked out once
        if (next_frame != ImGui::GetFrameCount()) { next_seen = next_step(); next_frame = ImGui::GetFrameCount(); }
        return next_seen;
    }
    NextStep next_seen;
    int next_frame = -1;
    NextStep next_step() {
        std::string why;
        switch (step) {
            case StepSetup: {
                if (s.is_2d() ? s.design_path.empty() : s.model_path.empty())
                    return {s.is_2d() ? "Load a design to start" : "Load a model to start", s.is_2d() ? "Add design..." : "Add model STL...",
                            [this] { if (s.is_2d()) open_design(); else open_model(); }, 1};
                if (s.scene && (s.scene->too_tall || s.model_exceeds_stock()))
                    return {"The model does not fit the stock: " + overhang_text(true), "Scale the model to this stock", [this] { scale_model_into_stock(); }, 2,
                            "Fit stock to model", [this] { fit_stock_now(); }};
                if (!s.bed_problems().empty())
                    return {"The stock does not fit where it is on the bed", "Move it", [this] {
                                pending_label = "Move stock on the bed";
                                s.auto_place_stock(true);
                                refresh_bed();
                                refresh_overlay();
                            }, 2};
                const std::string sz = cut_size();
                return {"Cut your stock to " + sz, "Copy size", [this, sz] {
                            ImGui::SetClipboardText(sz.c_str());
                            message = "Copied: " + sz;
                        }, 0};
            }
            case StepToolpaths: {
                if (s.ops.empty()) return {"Add a toolpath", "+ Add toolpath", [this] { request_jump("add_op"); add_op_popup_req = true; }, 1};
                int nobit = 0;
                for (auto& o : s.ops) nobit += o.enabled && !s.ready(o);
                if (nobit) return {"Pick bits for " + std::to_string(nobit) + " toolpath" + (nobit > 1 ? "s" : ""), "Use recommended bits",
                                   [this] { use_recommended_all(); }, 1};
                if (s.running()) return {"Calculating...", "", nullptr, 0};
                if (!result_current() || !s.result->pipe.guard_ran) return {"Check the job", "Simulate", [this] { start_calc(-1, true); }, 1};
                return {"Job checked: see it in step 3", "Go to step 3", [this] { step = StepSimulate; }, 0};
            }
            case StepSimulate: {
                if (s.running()) return {"Checking the job...", "", nullptr, 0};
                if (export_ok(&why)) return {"Ready to export", "Export", [this] { step = StepExport; request_jump("export"); }, 0};
                if (s.result && s.result->external.empty() && s.result->pipe.verdict == "FAIL")
                    return {"Fix the problems first (" + why + ")", "Show them", [this] { request_jump("collisions"); }, 2};
                return {"Check the job (" + why + ")", "Simulate", [this] { start_calc(-1, true); }, 1};
            }
            default: {
                if (s.running()) return {"Checking the job...", "", nullptr, 0};
                if (export_ok(&why)) {
                    if (exported_for == s.result.get())
                        return {"Exported. Next: Makera's app", "Show the checklist", [this] { request_jump("makera_checklist"); }, 0};
                    // a board placed by eye short of reach: the card decides (Fit it in / Export anyway)
                    if (s.reach_warn && s.result->pipe.guard.reach.is_warning() && reach_ack_for != s.result.get())
                        return {"Out of reach where the board probably sits: Fit it in, or Export anyway", "Show", [this] { request_jump("reach_card"); },
                                2};
                    return {"Ready to export", "Export", [this] { save_gcode(); }, 1};
                }
                return {"Not ready to export: " + why, "Go to step 3", [this] { step = StepSimulate; }, 2};
            }
        }
    }
    void next_line() {
        next_frame = -1;
        const NextStep n = next_now();
        const bool K = look_new(), busy = K && s.running();  // new look: the coating while it works, not the green tick
        const ImVec4 col = n.level == 2 ? kWarn : n.level == 1 || busy ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : kOk;
        if (K) ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {20 * scale, ImGui::GetStyle().WindowPadding.y});
        ImGui::BeginChild("##nextline", {-1, 0}, ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
        if (K) {
            ImGui::PopStyleVar();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const ImVec2 a = ImGui::GetWindowPos(), b{a.x + 9 * scale, a.y + ImGui::GetWindowHeight()};
            dl->PushClipRect(a, b, false);
            if (busy) {
                const int k = 10;
                for (int q = 0; q < k; ++q)
                    dl->AddRectFilledMultiColor({a.x, a.y + (b.y - a.y) * q / k}, {a.x + 6 * scale, a.y + (b.y - a.y) * (q + 1) / k}, coat_at(q / (float)k), coat_at(q / (float)k), coat_at((q + 1) / (float)k),
                                                coat_at((q + 1) / (float)k));
            } else if (n.level == 2) hazard(dl, a, b, ImGui::GetColorU32(kWarn));
            else if (n.level == 1) dl->AddRectFilled(a, {a.x + 6 * scale, b.y}, kerf().maple);
            else dl->AddRectFilled(a, {a.x + 4 * scale, b.y}, ImGui::GetColorU32(kOk));
            dl->PopClipRect();
        }
        const bool two = !n.button2.empty();
        const float bw = n.button.empty() ? 0.0f : ImGui::CalcTextSize(n.button.c_str()).x + 2 * ImGui::GetStyle().FramePadding.x + 4 * scale;
        if (busy) busy_ring(motion_on() ? (float)std::fmod(ImGui::GetTime() * 0.7, 1.0) : 0.0f);
        else icon_inline(n.level == 2 ? Icon::Warn : n.level == 1 ? Icon::Info : Icon::Check, ImGui::GetColorU32(col));
        const float wrap = ImGui::GetContentRegionAvail().x - (two ? 0.0f : bw + ImGui::GetStyle().ItemSpacing.x);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + std::max(60 * scale, wrap));
        ImGui::PushStyleColor(ImGuiCol_Text, col);
        font_text(g_bold, n.text.c_str());
        ImGui::PopStyleColor();
        ImGui::PopTextWrapPos();
        dev_rect("next_text");
        if (two) {  // side by side, or under each other when the panel is too narrow for both
            const float bw2 = ImGui::CalcTextSize(n.button2.c_str()).x + 2 * ImGui::GetStyle().FramePadding.x + 4 * scale;
            const bool row = bw + bw2 + ImGui::GetStyle().ItemSpacing.x <= ImGui::GetContentRegionAvail().x;
            const bool go = accent_button((n.button + "##nextact").c_str(), {row ? bw : -1, 0});
            dev_rect("next_action");
            anchor("next_line");
            if (row) ImGui::SameLine();
            const bool go2 = ImGui::Button((n.button2 + "##nextact2").c_str(), {row ? bw2 : -1, 0});
            dev_rect("next_action2");
            if (go && n.act) n.act();
            if (go2 && n.act2) n.act2();
        } else if (!n.button.empty()) {
            ImGui::SameLine(ImGui::GetWindowWidth() - bw - ImGui::GetStyle().WindowPadding.x);
            // new look: one maple board per place. In steps 2 and 3 the same action has its own big board below
            const bool plain = n.level == 0 || (K && ((n.button == "Simulate" && (step == StepToolpaths || (step == StepSimulate && !s.result))) ||
                                                      (step == StepSetup && n.button.rfind("Add ", 0) == 0) || (step == StepExport && n.button == "Export")));
            const bool go = plain ? ImGui::Button((n.button + "##nextact").c_str(), {bw, 0}) : accent_button((n.button + "##nextact").c_str(), {bw, 0});
            dev_rect("next_action");
            anchor("next_line");
            tip(n.text.c_str());
            if (go && n.act) n.act();
        } else anchor("next_line");
        ImGui::EndChild();
    }
    // ---- the Next button, always at the same place at the bottom of the step panel
    void next_button() {
        static const char* kNext[] = {"Next: Toolpaths  >", "Next: Simulate & Check  >", "Next: Export  >", "Next: In Makera's app  >"};
        static const char* kTip[] = {"Go to step 2: the toolpaths and their bits.", "Go to step 3: calculate, simulate and check the job.",
                                     "Go to step 4: export the G-code and its setup sheet.", "Scroll to the checklist for Makera's app."};
        // new look: one maple board per place. While something is still to do here, that is the thing to press (its button is at the top)
        bool calm = false;
        if (look_new()) calm = next_now().level > 0 && !next_now().button.empty();
        if (calm && g_slab) ImGui::PushFont(g_slab, g_slab->LegacySize);
        const bool pressed = calm ? ImGui::Button(kNext[step], {-1, 36 * scale}) : accent_button(kNext[step], {-1, 36 * scale});
        if (calm && g_slab) ImGui::PopFont();
        if (pressed) {
            if (step < StepExport) {
                ++step;
                refresh_highlight();
                if (step == StepSimulate && v.has_sim()) v.show_paths = false;
            } else request_jump("makera_checklist");
        }
        dev_rect("next_step");
        tip(kTip[step]);
    }
    // ---- the job checklist: always visible (folds), ticks live, each item jumps to its place
    struct CheckItem { bool done; std::string text, warn; int step; std::string key; };
    std::vector<CheckItem> list_seen;
    int done[StepCount] = {};  // new look, the step tabs' signs: 2 in order, 1 done with a warning, 0 still to do
    std::vector<CheckItem> checklist_items() {
        std::vector<CheckItem> v;
        const bool model = s.is_2d() ? !s.design_path.empty() : !s.model_path.empty();
        v.push_back({model, model ? (s.is_2d() ? "Design loaded" : "Model loaded") : (s.is_2d() ? "Design: not loaded yet" : "Model: not loaded yet"), "",
                     StepSetup, "objects"});
        std::string sw;
        if (s.scene && (s.scene->too_tall || s.model_exceeds_stock())) sw = "the model does not fit";
        else if (!s.bed_problems().empty()) sw = "not on the bed";
        else if (s.result && s.result->external.empty() && s.result->pipe.handcut.ran && !s.result->pipe.handcut.safe) sw = "not safe for hand-cut +-2 mm";
        v.push_back({model && sw.empty(), "Stock " + z1::fmt2(s.L) + " x " + z1::fmt2(s.W) + " x " + z1::fmt2(s.H) + " mm (cut size)", sw, StepSetup, "stock_size"});
        int nobit = 0, n = 0;
        for (auto& o : s.ops) { n += o.enabled; nobit += o.enabled && !s.ready(o); }
        if (s.is_two()) for (auto& o : s.side_ops) { n += o.enabled; nobit += o.enabled && !s.ready(o); }
        std::string bw;
        if (nobit) bw = std::to_string(nobit) + " without a bit";
        else if (s.result && s.result->external.empty() && !s.result->pipe.collar_warnings.empty()) bw = "check the collar";
        else v.push_back({n > 0 && nobit == 0, n ? "Bits chosen (" + std::to_string(n) + " toolpath" + (n > 1 ? "s" : "") + ")" : "Bits: no toolpath yet", bw,
                     StepToolpaths, nobit ? "next_line" : "add_op"});
        std::string why;
        const bool ok = export_ok(&why);
        std::string jw;
        if (!ok && s.result && s.result->external.empty() && s.result->pipe.verdict == "FAIL") jw = why;
        else if (!ok && s.result && why == "settings changed after calculating") jw = why;
        v.push_back({ok, ok ? "Job checked: no problems" : "Job not checked yet", jw, StepSimulate, "verdict"});
        const bool ex = ok && exported_for && exported_for == s.result.get();
        v.push_back({ex, ex ? "Exported" : "Not exported yet", "", StepExport, "export"});
        return v;
    }
    void job_checklist() {
        auto items = checklist_items();
        list_seen = items;
        int nd = 0;
        for (auto& it : items) nd += it.done;
        const bool was = pref_bool("checklist_open", true);
        ImGui::SetNextItemOpen(was, ImGuiCond_Always);
        const std::string hdr = "Job checklist   " + std::to_string(nd) + " / " + std::to_string(items.size()) + "###checklist";
        const bool open = ImGui::CollapsingHeader(hdr.c_str());
        dev_rect("checklist");
        tip("What the job needs, ticked as you go. Click an item to go there.");
        if (open != was) set_pref_bool("checklist_open", open);
        if (!open) return;
        for (size_t i = 0; i < items.size(); ++i) {
            const auto& it = items[i];
            ImGui::PushID((int)i);
            const bool w = !it.warn.empty();
            icon_inline(w ? Icon::Warn : it.done ? Icon::Check : Icon::Unchecked,
                        ImGui::GetColorU32(w ? kWarn : it.done ? kOk : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled)));
            const std::string label = it.text + (w ? "  -  " + it.warn : "");
            if (ImGui::Selectable(label.c_str(), false)) {
                step = it.step;
                refresh_highlight();
                if (!it.key.empty()) request_jump(it.key);
            }
            dev_rect("chk_" + std::to_string(i));
            tip("Click to go there.");
            ImGui::PopID();
        }
    }

    // ---- the guided first job: six stops with a sample model
    struct TourStop { int step; const char* key; const char* text; };
    static const TourStop* tour_stops() {
        static const TourStop t[6] = {
            {StepSetup, "objects", "Load a model. For this tour a sample relief is loaded for you; your own model goes in with "
                                   "Add model STL... (Replace STL... once one is loaded)."},
            {StepSetup, "stock_size", "The stock: the model + 2.5 mm on every side, so a hand-cut board works. The line at the top says "
                                      "what to cut; Copy size puts it on the clipboard."},
            {StepToolpaths, "next_line", "Bits: every toolpath needs one. Use recommended bits picks the best of the bits you own; click a "
                                         "toolpath's bit to choose another."},
            {StepToolpaths, "calc_all", "Simulate: this calculates every toolpath and runs the safety check. Step 3 then plays the cut and "
                                        "lists any problem."},
            {StepExport, "export", "Export: when nothing blocks it, this saves the G-code and its setup sheet (cut size, bits in order, checks)."},
            {StepExport, "makera_checklist", "In Makera's app: do what this list says for your placement (against the L-bracket: Set Stock "
                                             "Anchor1, Set Origin Anchor1 0 / 0, Auto Z Recommended, margin scan), then fit the bits in "
                                             "order. Done!"},
        };
        return t;
    }
    static std::string sample_model_path() {
        const char* ad = std::getenv("APPDATA");
        const fs::path dir = fs::path(ad ? ad : ".") / "Burin";
        const fs::path p = dir / "sample_relief.stl";
        if (fs::exists(p)) return p.string();
        std::error_code ec;
        fs::create_directories(dir, ec);
        // our own sample: a 60 x 40 mm plaque with two domes and a ripple, 1-5 mm of relief on a solid base (binary STL)
        const int nx = 121, ny = 81;
        const double dx = 0.5;
        auto zf = [](double x, double y) {
            double z = 1.0 + 3.2 * std::exp(-((x - 22) * (x - 22) + (y - 20) * (y - 20)) / 70.0) + 2.4 * std::exp(-((x - 43) * (x - 43) + (y - 23) * (y - 23)) / 32.0) +
                       0.35 * std::sin(x * 0.55) * std::cos(y * 0.45);
            return std::max(0.6, z);
        };
        struct T { float n[3], a[3], b[3], c[3]; };
        std::vector<T> tri;
        auto add = [&](const double* a, const double* b, const double* c) {
            const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
            double nx_ = uy * vz - uz * vy, ny_ = uz * vx - ux * vz, nz_ = ux * vy - uy * vx;
            const double l = std::sqrt(nx_ * nx_ + ny_ * ny_ + nz_ * nz_);
            if (l < 1e-12) return;
            T t{};
            const double nn[3] = {nx_ / l, ny_ / l, nz_ / l};
            for (int k = 0; k < 3; ++k) { t.n[k] = (float)nn[k]; t.a[k] = (float)a[k]; t.b[k] = (float)b[k]; t.c[k] = (float)c[k]; }
            tri.push_back(t);
        };
        auto P = [&](int i, int j, bool top, double* out) { out[0] = i * dx; out[1] = j * dx; out[2] = top ? zf(i * dx, j * dx) : 0.0; };
        double a[3], b[3], c[3], d[3];
        for (int j = 0; j + 1 < ny; ++j)
            for (int i = 0; i + 1 < nx; ++i) {
                P(i, j, true, a); P(i + 1, j, true, b); P(i + 1, j + 1, true, c); P(i, j + 1, true, d);
                add(a, b, c); add(a, c, d);
                P(i, j, false, a); P(i + 1, j, false, b); P(i + 1, j + 1, false, c); P(i, j + 1, false, d);
                add(a, c, b); add(a, d, c);
            }
        for (int i = 0; i + 1 < nx; ++i) {  // front (y = 0) and back walls
            P(i, 0, false, a); P(i + 1, 0, false, b); P(i + 1, 0, true, c); P(i, 0, true, d);
            add(a, b, c); add(a, c, d);
            P(i, ny - 1, false, a); P(i + 1, ny - 1, false, b); P(i + 1, ny - 1, true, c); P(i, ny - 1, true, d);
            add(a, c, b); add(a, d, c);
        }
        for (int j = 0; j + 1 < ny; ++j) {  // left (x = 0) and right walls
            P(0, j, false, a); P(0, j + 1, false, b); P(0, j + 1, true, c); P(0, j, true, d);
            add(a, c, b); add(a, d, c);
            P(nx - 1, j, false, a); P(nx - 1, j + 1, false, b); P(nx - 1, j + 1, true, c); P(nx - 1, j, true, d);
            add(a, b, c); add(a, c, d);
        }
        std::ofstream f(p, std::ios::binary);
        char hdr[80] = "Burin sample relief (our own, generated)";
        f.write(hdr, 80);
        const uint32_t n = (uint32_t)tri.size();
        f.write((const char*)&n, 4);
        for (auto& t : tri) {
            f.write((const char*)&t, 48);
            const uint16_t attr = 0;
            f.write((const char*)&attr, 2);
        }
        return f ? p.string() : std::string();
    }
    void tour_start() {
        if (s.has_project && s.dirty()) { request(Pending::Tour); return; }
        tour_begin();
    }
    void tour_begin() {
        const std::string m = sample_model_path();
        if (m.empty()) { message = "Could not write the sample model for the tour."; return; }
        if (s.remembered_unit(m) == 0) s.remember_unit(m, 1);  // the sample is in mm: no units question
        new_project(JobType::Relief3D);
        load_model_file(m);
        s.job_name = "sample (guided tour)";
        step = StepSetup;
        tour = 0;
        std::fprintf(stderr, "[burin] tour: started\n");
    }
    void tour_end(bool finished) {
        tour = -1;
        set_pref_bool("tour_done", true);
        message = finished ? "Tour finished. Help > Guided first job runs it again." : "Tour skipped. Help > Guided first job runs it any time.";
        std::fprintf(stderr, "[burin] tour: %s\n", finished ? "finished" : "skipped");
    }
    void tour_frame(float W, float H) {
        if (tour < 0) return;
        if (show_start) return;
        const TourStop& t = tour_stops()[tour];
        if (step != t.step) { step = t.step; refresh_highlight(); }
        if (t.step == StepToolpaths) editing = -1;
        ImVec2 a, b;
        const bool have = anchor_rect(t.key, a, b);
        const float ww = 430 * scale;
        float x = have ? b.x + 28 * scale : left_w_last + 30 * scale;
        x = std::min(std::max(x, left_w_last + 16 * scale), W - ww - 16 * scale);
        const float y = have ? std::clamp(a.y - 12 * scale, 90 * scale, H - 260 * scale) : H * 0.3f;
        ImGui::SetNextWindowPos({x, y}, ImGuiCond_Always);
        ImGui::SetNextWindowSize({ww, 0});
        if (!ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel)) ImGui::SetNextWindowFocus();  // taking the focus closed every menu and list
        ImGui::Begin("Guided first job###tour", nullptr, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove |
                                                             ImGuiWindowFlags_AlwaysAutoResize);
        const bool K = look_new();
        if (K) {
            kerf_window();
            ImGui::TextDisabled("Stop %d of 6", tour + 1);
            const ImVec2 q = ImGui::GetItemRectMax();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const float r = 5.5f * scale, cy = q.y - ImGui::GetTextLineHeight() / 2;
            for (int i = 0; i < 6; ++i) {  // six holes to drill: done ones are plugged with maple, this one is being cut
                const ImVec2 c{q.x + (22 + i * 19) * scale, cy};
                dl->AddCircleFilled(c, r, i < tour ? kerf().maple : kerf().pocket);
                dl->AddCircle(c, r, i < tour ? kerf().maple_edge : kerf().line, 0, 1.2f * scale);
                if (i == tour) coat_rect(dl, {c.x - r - 2 * scale, c.y - r - 2 * scale}, {c.x + r + 2 * scale, c.y + r + 2 * scale}, r + 2 * scale, 2.4f * scale);
            }
        } else
        ImGui::TextDisabled("Stop %d of 6", tour + 1);
        ImGui::TextWrapped("%s", t.text);
        ImGui::Dummy({0, 4 * scale});
        const bool last = tour == 5;
        if (accent_button(last ? "Finish" : "Next  >", {120 * scale, 0})) {
            if (last) tour_end(true);
            else ++tour;
        }
        dev_rect("tour_next");
        ImGui::SameLine();
        if (ImGui::Button("Skip tour", {120 * scale, 0})) tour_end(false);
        dev_rect("tour_skip");
        const ImVec2 wp = ImGui::GetWindowPos();
        ImGui::End();
        if (have) {
            ImDrawList* fg = ImGui::GetForegroundDrawList();
            if (K) {  // looked at right now: the coating; the leader is a maple strip
                const ImVec2 A{a.x - 5 * scale, a.y - 5 * scale}, B{b.x + 5 * scale, b.y + 5 * scale};
                fg->AddLine({wp.x, wp.y + 18 * scale}, {B.x, (a.y + b.y) / 2}, IM_COL32(8, 12, 20, 200), 5 * scale);
                fg->AddLine({wp.x, wp.y + 18 * scale}, {B.x, (a.y + b.y) / 2}, kerf().maple, 2.5f * scale);
                fg->AddRect(A, B, IM_COL32(8, 12, 20, 220), kMilled * scale, 0, 6 * scale);
                coat_rect(fg, A, B, kMilled * scale, 3 * scale);
                return;
            }
            const float pulse = 0.6f + 0.4f * std::sin((float)ImGui::GetTime() * 6);
            const ImU32 c = (pal().flash & 0x00FFFFFF) | ((ImU32)(255 * pulse) << 24);
            fg->AddRect({a.x - 5 * scale, a.y - 5 * scale}, {b.x + 5 * scale, b.y + 5 * scale}, c, 6 * scale, 0, 3 * scale);
            fg->AddLine({wp.x, wp.y + 18 * scale}, {b.x + 6 * scale, (a.y + b.y) / 2}, c, 2 * scale);
        }
    }

    // ---- the theme follows Windows; cached colours (bed grid, markers) rebuild when it changes
    void theme_tick() {
        if (theme_mode() == ThemeMode::System && ImGui::GetTime() - theme_poll_t > 2.0) {
            theme_poll_t = ImGui::GetTime();
            if (windows_prefers_light() != pal().light) request_style();
        }
        if (theme_seen != theme_version()) {
            theme_seen = theme_version();
            refresh_bed();
            refresh_overlay();
            if (s.result) set_markers(*s.result);
            if (look_seen != (int)look_new()) {  // the other look has its own toolpath, stock and tool colours
                if (look_seen >= 0 && s.result) {
                    const bool sp = v.show_paths, ss = v.show_sim;
                    v.set_toolpaths(s.result->gcode, s.result->op_names);
                    if (s.result->pipe.guard_ran) v.set_sim(&s.result->pipe.guard.sim);
                    v.show_paths = sp;
                    v.show_sim = ss;
                    version_shown = tool_shown = -1;
                    sim_final_shown = false;
                }
                look_seen = (int)look_new();
            }
        }
    }
    int look_seen = -1;
    void set_markers(const Result& r) {
        std::vector<Marker> mk;
        if (r.pipe.guard_ran)
            for (auto& vv : r.pipe.guard.violations) {
                if (mk.size() >= 4000) break;
                if (vv.line == 0 && vv.x == 0 && vv.y == 0 && vv.z == 0) continue;
                mk.push_back({{(float)vv.x, (float)vv.y, (float)vv.z}, kind_colour(vv.kind, vv.part), 2.0f});
            }
        for (auto& m : extra_markers) mk.push_back(m);  // the re-probe spot
        v.set_markers(mk);
    }
    // a disabled button that still says why on hover, and does something useful on a click
    // returns 1 when clicked and enabled, 2 when clicked while blocked (the caller shows why / goes to the problem)
    int blocked_button(const char* label, ImVec2 size, bool enabled, const std::string& why, bool accent = false) {
        if (!enabled) ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.5f);
        const bool clicked = accent ? accent_button(label, size) : ImGui::Button(label, size);
        if (!enabled) {
            ImGui::PopStyleVar();
            why_off(true, label, why);
            return clicked ? 2 : 0;
        }
        return clicked ? 1 : 0;
    }
    bool routines_popup_req = false;
    bool add_op_popup_req = false;  // the "Add a toolpath" line opens the list (a plain jump to the button does not)

    // a typed text that is no number: the field flashes with a line under it, and a card says the same
    void number_notes() {
        draw_number_flash();
        const std::string m = take_number_message();
        if (!m.empty()) notes.info(m, NoteLevel::Warn);
    }
    // steps 3 and 4 keep the last result when the job changed under it: this says so in the view
    bool old_result() const {
        if (!s.result || !s.result->external.empty() || (step != StepSimulate && step != StepExport)) return false;
        for (int i = 0; i < (int)s.ops.size(); ++i)
            if (op_state(i) == OpState::Changed) return true;
        return !result_fits_job();
    }
    void old_result_note(float vx, float vy, float vw) {
        if (!old_result()) return;
        const std::string t = "Old result: the job changed since. Calculate again.";
        const ImVec2 ts = ImGui::CalcTextSize(t.c_str());
        const float ic = ImGui::GetTextLineHeight();
        const ImVec2 p{vx + std::max(10 * scale, (vw - ts.x - ic) / 2), vy + 44 * scale};
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        dl->AddRectFilled({p.x - 10 * scale, p.y - 5 * scale}, {p.x + ts.x + ic + 16 * scale, p.y + ts.y + 5 * scale}, pal().pill_bg, 5 * scale);
        draw_icon(dl, Icon::Warn, {p.x + ic / 2, p.y + ts.y / 2}, ic * 0.95f, pal().warn);
        dl->AddText({p.x + ic + 6 * scale, p.y}, pal().warn, t.c_str());
    }

    // returns the 3D view rectangle (window coordinates)
    void frame(float W, float H, float& vx, float& vy, float& vw, float& vh) {
        menu();
        const float menu_h = ImGui::GetFrameHeight();
        const float status_h = 0;  // no status bar: messages are cards in the view
        // window title: job name, * when unsaved
        {
            std::string t = s.has_project ? "Burin - " + s.job_name + (s.dirty() ? " *" : "") : std::string("Burin");
            if (t != title) { title = t; glfwSetWindowTitle(win, t.c_str()); }
        }
        theme_tick();
        scale = g_scale;
        mark_tick();
        if (!s.materials.empty()) v.stock_material = stock_look(s.materials[std::clamp(s.material, 0, (int)s.materials.size() - 1)]);
        if (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_K)) open_search();
        if (!message.empty() && message != last_message) notes.info(message, look_new() ? message_level : NoteLevel::Info);
        message_level = NoteLevel::Info;
        last_message = message;
        if (show_start) {
            start_screen(W, H);
            search_window(W);
            appearance_window(W, H);
            about_window(W, H);
            calib_window(W, H);
            draw_jump_flash();
            number_notes();
            unsaved_modal();
            recovery_modal();
            notes.begin_frame();
            notes.draw({W - 14 * scale, H - 14 * scale}, 400 * scale, scale);
            dev_dump();
            vx = vy = vw = vh = 0;
            return;
        }
        const float steps_h = 48 * scale;
        step_bar(menu_h, W, steps_h);
        // the step panel: 460 px at 100 %; at large UI sizes it may take up to 45 % of the window so nothing is squeezed
        const float top = menu_h + steps_h, left_w = std::min(460.0f * scale, W * (scale > 1.3f * dpi_scale() ? 0.45f : 0.30f));
        left_w_last = left_w;
        ImGui::SetNextWindowPos({0, top});
        ImGui::SetNextWindowSize({left_w, H - top - status_h});
        g_label_w = std::min(160 * scale, left_w * 0.38f);
        // the step panel = the "what's next" line, the step's controls (scrolling), and a pinned bottom
        // with the job checklist and the Next button, always in the same place
        ImGui::Begin((std::string(step_name(step)) + "###steppanel").c_str(), nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar |
                         ImGuiWindowFlags_NoScrollWithMouse);
        next_line();
        // always reserve the scrollbar: otherwise content whose height depends on the width (bed map, wrapped text)
        // can toggle the scrollbar on and off every frame (jitter)
        const bool quiet = look_new() && panel_scroll_max <= 0;
        if (quiet) {
            ImGui::PushStyleColor(ImGuiCol_ScrollbarGrab, ImVec4{0, 0, 0, 0});
            ImGui::PushStyleColor(ImGuiCol_ScrollbarBg, ImVec4{0, 0, 0, 0});
        }
        ImGui::BeginChild("##stepbody", {0, -std::max(footer_h, 1.0f)}, ImGuiChildFlags_None, ImGuiWindowFlags_AlwaysVerticalScrollbar);
        if (quiet) ImGui::PopStyleColor(2);
        if (const char* scy = std::getenv("BURIN_SCROLL"); scy && ImGui::GetFrameCount() > 3) ImGui::SetScrollY((float)std::atof(scy) * scale);  // self-test
        if (look_new()) ImGui::PushTextWrapPos(0.0f);  // a long finding wraps; Classic cuts it off at the panel's edge
        switch (step) {
            case StepSetup: panel_setup(); break;
            case StepToolpaths: if (s.is_two()) side_switch(); panel_toolpaths(); break;
            case StepSimulate: if (s.is_two()) side_switch(); panel_simulate(); break;
            case StepExport: if (s.is_two()) side_switch(); panel_export(); break;
        }
        if (look_new()) ImGui::PopTextWrapPos();
        panel_scroll_x = ImGui::GetScrollMaxX();       // > 0: something is wider than the panel (self-test)
        panel_scroll_max = ImGui::GetScrollMaxY();  // 0 = the step fits without scrolling
        ImGui::EndChild();
        {
            const float y0 = ImGui::GetCursorPosY();
            ImGui::Separator();
            job_checklist();
            ImGui::Dummy({0, 2 * scale});
            next_button();
            footer_h = ImGui::GetCursorPosY() - y0 + ImGui::GetStyle().ItemSpacing.y;
        }
        ImGui::End();
        toolpath_editor(left_w + 10 * scale, top + 10 * scale, 470 * scale, H - top - status_h - 20 * scale);
        view_overlay(W - 10 * scale, top + 10 * scale);
        if (rebuild_at > 0 && !xf_drag && glfwGetTime() >= rebuild_at) xf_rebuild();
        sim_tick(ImGui::GetIO().DeltaTime);
        {  // the carved result belongs to steps 3 and 4; steps 1 and 2 always show the model
            const bool sim_step = step == StepSimulate || step == StepExport;
            // steps 1 and 2 show only what the job as it is now produced; steps 3 and 4 keep the last result and say
            // when it is an old one (old_result_note)
            const bool fits = result_fits_job();
            v.show_sim = sim_step && carved_pref && v.has_sim();
            v.show_model = s.model_visible;
            v.show_paths = paths_pref && v.has_paths() && (sim_step || fits) && (step == StepToolpaths || !v.show_sim);
            v.result_markers = sim_step || fits;
            for (size_t k = 0; k < v.op_stale.size(); ++k) {
                bool stale = false;
                if (!sim_step && fits && k < s.result->path_op.size()) {
                    const int i = s.result->path_op[k];
                    stale = i >= 0 && (i >= (int)s.ops.size() || i >= (int)s.result->op_signatures.size() ||
                                       s.result->op_signatures[i] != s.op_signature(s.ops[i]));
                }
                v.op_stale[k] = stale;
            }
            v.show_design = s.design_visible;
            if (!sim_step) v.show_tool = false;
        }
        if (phone.running() && glfwGetTime() - phone.started_at > 900) { phone.stop(); message = "Stopped sending to the phone (15 minutes)."; }
        unsaved_modal();
        units_modal();
        override_modal();
        delete_modal();
        recovery_modal();
        view_labels(left_w, top, W - left_w, H - top - status_h);
        old_result_note(left_w, top, W - left_w);
        notes_bottom_margin = player_bar(left_w, top, W - left_w, H - top - status_h);
        draw_gizmo();
        gizmo_panel(left_w, top, W - left_w, H - top - status_h);
        context_menu();
        keys_overlay(W, H);
        tool_library_frame(W, H);
        search_window(W);
        appearance_window(W, H);
        about_window(W, H);
        calib_window(W, H);
        tour_frame(W, H);
        draw_jump_flash();
        number_notes();
        dev_dump();
        vx = left_w; vy = top; vw = W - left_w; vh = H - top - status_h;
        s.new_frame();
        side_tick();
        auto_bits_tick();
        report_conditions();
        notes.draw({W - 14 * scale, H - status_h - 14 * scale - notes_bottom_margin}, 420 * scale, scale);
        hist_tick();
        autosave_tick();
    }
};

// ---- main ------------------------------------------------------------------------------------

int main(int, char**) {
    if (!glfwInit()) return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    int win_w = 1600, win_h = 1000;  // BURIN_WINDOW=1920x1080: this size instead of maximised (self-test)
    const char* win_env = std::getenv("BURIN_WINDOW");
    const bool win_fixed = win_env && std::sscanf(win_env, "%dx%d", &win_w, &win_h) == 2;
    glfwWindowHint(GLFW_MAXIMIZED, win_fixed ? GLFW_FALSE : GLFW_TRUE);
    GLFWwindow* win = glfwCreateWindow(win_w, win_h, "Burin", nullptr, nullptr);
    if (!win) return 1;
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) return 1;
    app_icon_apply(win);  // window / taskbar icon (16 / 32 / 48 px) when the build has the icon
    glEnable(GL_MULTISAMPLE);

    float xs = 1, ys = 1;
    glfwGetWindowContentScale(win, &xs, &ys);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    apply_theme(xs);
    if (const char* dp = std::getenv("BURIN_DUMP_PALETTE")) {  // dev: WCAG contrast of the palette and the collision colours, both themes
        std::ofstream f(dp);
        f << palette_dump();
        for (const char* t : {"dark", "light"}) {
            set_pref_str("theme", t);
            apply_style();
            for (auto& k : kind_colours())
                f << t << "\tcollision colour '" << k.key << "' on the view\t" << kind_contrast(k.c, pal().view_bg) << "\t3.0\t"
                  << (kind_contrast(k.c, pal().view_bg) + 1e-9 >= 3.0 ? "pass" : "FAIL") << "\n";
        }
        return 0;
    }
    ImGui_ImplGlfw_InitForOpenGL(win, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    Viewer viewer;
    viewer.init();
    AppState state;
    Ui ui{state, viewer, win};
    ui.scale = xs;
    ui.message.clear();
    ui.recovery_check_at_start();
    if (const char* as = std::getenv("BURIN_AUTOSAVE_S")) ui.autosave_interval = std::max(1.0, std::atof(as));  // self-test

    // developer self-test switches
    const char* auto_gen = std::getenv("BURIN_AUTOGENERATE");
    const char* shot = std::getenv("BURIN_SCREENSHOT");
    const char* exit_after = std::getenv("BURIN_EXIT");
    const char* step_env = std::getenv("BURIN_STEP");
    const char* edit_env = std::getenv("BURIN_EDIT");
    const char* new_env = std::getenv("BURIN_NEW");
    const char* stock_x_env = std::getenv("BURIN_STOCK_X");
    const bool demo = (auto_gen && *auto_gen == '1') || step_env || edit_env || new_env;
    const char* job_env = std::getenv("BURIN_JOB");  // self-test: open this job file
    if (job_env) {
        std::string err;
        if (state.load_job(job_env, err)) { ui.after_load(); ui.show_start = false; }
        else std::fprintf(stderr, "[burin] could not open %s: %s\n", job_env, err.c_str());
        if (step_env) ui.step = std::clamp(std::atoi(step_env) - 1, 0, (int)StepCount - 1);
        if (edit_env) { ui.editing = std::atoi(edit_env); ui.refresh_highlight(); }
    } else if (new_env) ui.new_project(JobType::Relief3D);  // same path as clicking the 3D Relief card
    else if (demo) {  // skip the start screen with an empty relief project
        state.new_project(JobType::Relief3D, std::string());
        if (stock_x_env) state.stock_x = std::atof(stock_x_env);
        ui.after_load();
        ui.show_start = false;
    }
    const char* check_nc = std::getenv("BURIN_CHECK_NC");  // self-test: check an outside G-code file at start
    if (check_nc) {
        if (!job_env) { ui.new_project(JobType::Relief3D); ui.show_start = false; }
        const char* cm = std::getenv("BURIN_CHECK_MODEL");
        const char* cl = std::getenv("BURIN_CHECK_LIB");
        state.start_check_file(check_nc, cm ? cm : "", cl ? cl : "");
    }
    if (const char* cmode = std::getenv("BURIN_COLOR_MODE")) viewer.sim_colour_mode = std::atoi(cmode);
    if (const char* oe = std::getenv("BURIN_ORIGIN")) {  // self-test: "back_right,bed"
        std::string o = oe;
        const auto c = o.find(',');
        z1::corner_from_key(o.substr(0, c), state.origin.corner);
        state.origin.z_bed = c != std::string::npos && o.substr(c + 1) == "bed";
        ui.refresh_overlay();
    }
    if (const char* me = std::getenv("BURIN_MODEL")) {  // self-test: load a model the way "Choose model STL..." does
        if (!job_env) { ui.new_project(JobType::Relief3D); ui.show_start = false; }
        ui.load_model_file(me);
    }
    if (demo && !job_env) {
        if (step_env) ui.step = std::clamp(std::atoi(step_env) - 1, 0, (int)StepCount - 1);
        if (edit_env) ui.editing = std::atoi(edit_env);
    }
    // the guided first job on the very first start (not when a self-test opens something itself)
    {
        const bool selftest = job_env || new_env || demo || check_nc || std::getenv("BURIN_MODEL");
        const char* te = std::getenv("BURIN_TOUR");
        // never over a crash-recovery offer: that comes first (the tour waits for a start without one)
        if (!ui.recovery_open && ((te && *te == '1') || (!selftest && !pref_bool("tour_done", false)))) ui.tour_start();
    }
    ui.hist_reset();
    bool auto_started = false;
    int frames_after_result = -1;

    const char* cache_test = std::getenv("BURIN_CACHE_TEST");  // 1: full run, edit finishing feed, rerun, rerun unchanged
    int results_seen = 0;
    if (exit_after && *exit_after == '1') ui.quit_ok = true;
    for (;;) {
        // a picture is only drawn 60 times a second while something moves. Without input for two seconds and with nothing running
        // or playing, 15 a second are enough for clocks and late results; the first mouse or key event ends the wait at once.
        static double last_input = glfwGetTime();
        static const bool always = std::getenv("BURIN_BENCH") || std::getenv("BURIN_SCREENSHOT");
        if (!always && glfwGetTime() - last_input > 2.0 && ui.resting()) glfwWaitEventsTimeout(1.0 / 15);
        else glfwPollEvents();
        if (input_waiting() || !ui.resting()) last_input = glfwGetTime();
        const double frame_t0 = glfwGetTime();
        if (glfwWindowShouldClose(win)) {
            if (ui.quit_ok || !state.dirty()) break;
            glfwSetWindowShouldClose(win, 0);
            ui.request(Ui::Pending::Quit);
        }
        std::shared_ptr<Result> r;
        if (state.take_result(r)) {
            const bool shown = ui.accept_result(r);  // only a result of the job as it is now
            if (shown) {
                char b[200];
                std::snprintf(b, sizeof b, "%s in %.0f s: %d toolpath(s) calculated, %d reused%s", r->pipe.verdict.c_str(), r->seconds,
                              r->ops_built, r->ops_reused, r->guard_reused ? ", safety check reused" : "");
                ui.message = b;
                const std::string& vd = r->pipe.verdict;
                if (state.is_two() && (vd == "REFUSED" || vd == "ERROR")) ui.message = r->pipe.refusal;  // the reason may belong to the other side
                ui.message_level = vd == "PASS" ? NoteLevel::Info : (vd == "UNCHECKED" || vd == "NOT CHECKED" || vd == "CANCELLED") ? NoteLevel::Warn : NoteLevel::Error;  // new look: a refusal's card looks like one
            }
            if (shown && r->pipe.guard_ran) ui.step = StepSimulate;
            if (const char* sa = std::getenv("BURIN_STEP_AFTER"); shown && sa) ui.step = std::clamp(std::atoi(sa) - 1, 0, 3);  // self-test: which step to photograph
            ++results_seen;
            std::fprintf(stderr, "[burin] result %d: %s\n", results_seen, ui.message.c_str());
            std::fflush(stderr);
            if (cache_test && *cache_test == '1' && results_seen < 3) {
                if (results_seen == 1 && state.ops.size() > 1) state.ops[1].feed -= 50;  // edit the finishing op only
                state.start_generate();
            } else frames_after_result = 0;
        }
        if (auto_gen && *auto_gen == '1' && !auto_started) {
            auto_started = true;
            state.start_generate();
        }
        if (state.running() && !ui.was_running) ui.calc_t0 = glfwGetTime();
        ui.was_running = state.running();
        if (const char* ca = std::getenv("BURIN_CANCEL_AFTER"); ca && ImGui::GetFrameCount() == std::atoi(ca)) state.cancel();

        if (take_style_request()) apply_style();  // a theme / UI size change, applied between frames
        tip_frame_reset();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        ImGuiIO& io = ImGui::GetIO();
        const float W = io.DisplaySize.x, Hh = io.DisplaySize.y;
        float vx, vy, vw, vh;
        ui.frame(W, Hh, vx, vy, vw, vh);

        // 3D view: selection, dragging, gizmos and camera; then the keys
        if (!ui.show_start) ui.view_input(vx, vy, vw, vh);
        if (!io.WantCaptureKeyboard && !ui.show_start) {
            ui.global_keys();
            ui.view_keys();
        } else if (!ui.show_start && number_field_resting() && io.KeyCtrl && (ImGui::IsKeyPressed(ImGuiKey_Z) || ImGui::IsKeyPressed(ImGuiKey_Y))) {
            number_field_leave();  // a number typed, Tab, Ctrl+Z: undo the edit, not the (untouched) next field's text
            if (ImGui::IsKeyPressed(ImGuiKey_Y) || io.KeyShift) ui.do_redo(); else ui.do_undo();
        }
        // self-test: BURIN_XF="rotate,scale,ox,oy" transforms the model at frame 10 (as the panel would);
        // BURIN_SELECT=1 selects it; BURIN_SIM_T=minutes seeks the simulation after a result
        if (const char* xe = std::getenv("BURIN_XF"); xe && ImGui::GetFrameCount() == 10 && ui.model_ok()) {
            z1::ModelTransform t = state.xf;
            std::sscanf(xe, "%lf,%lf,%lf,%lf", &t.rotate, &t.scale, &t.ox, &t.oy);
            t.scale_z = t.scale;
            ui.xf_edit(t, 0);
            std::fprintf(stderr, "[burin] transform %s: model %.2f..%.2f x %.2f..%.2f, exceeds stock: %d\n", xe, state.scene->fx0, state.scene->fx1,
                         state.scene->fy0, state.scene->fy1, (int)state.model_exceeds_stock());
        }
        if (std::getenv("BURIN_SELECT") && ImGui::GetFrameCount() == 12 && ui.model_ok()) viewer.model_selected = true;
        // self-test: BURIN_LAYFLAT=1 presses "Lay flat (largest face down)" at frame 15 and logs the model size
        if (std::getenv("BURIN_LAYFLAT") && ImGui::GetFrameCount() == 15 && state.scene) {
            const auto& m0 = state.scene->model;
            std::fprintf(stderr, "[burin] before lay flat: %.2f x %.2f x %.2f mm\n", m0.bmax.x - m0.bmin.x, m0.bmax.y - m0.bmin.y, m0.bmax.z - m0.bmin.z);
            auto f = ui.current_faces(1);
            if (!f.empty()) ui.lay_flat(f[0]);
            const auto& m = state.scene->model;
            std::fprintf(stderr, "[burin] after lay flat: %.2f x %.2f x %.2f mm, bottom at Z %.3f (stock floor %.3f), top at Z %.3f\n",
                         m.bmax.x - m.bmin.x, m.bmax.y - m.bmin.y, m.bmax.z - m.bmin.z, m.bmin.z, -state.H, m.bmax.z);
            std::fflush(stderr);
        }
        if (std::getenv("BURIN_SERVE") && state.result && frames_after_result == 1) {
            ui.step = StepExport;
            ui.phone_start();
            if (ui.phone.running()) {
                std::ofstream(std::string(std::getenv("TEMP")) + "\\burin_served.nc", std::ios::binary)
                    << z1::gcode_file_text(state.result->pipe.gcode, state.result->job.gcode);
                std::fprintf(stderr, "[burin] serving %s (QR version %d)\n", ui.phone_url.c_str(), ui.phone_qr.version);
            } else std::fprintf(stderr, "[burin] serve failed: %s\n", ui.phone_err.c_str());
            std::fflush(stderr);
        }
        if (const char* st = std::getenv("BURIN_SIM_T"); st && state.result && frames_after_result == 1) {
            ui.ensure_player();
            if (ui.player) {
                ui.play_t = std::atof(st) * 60;
                ui.sim_live = true;
                ui.player->seek_time(ui.play_t, 0);
                std::fprintf(stderr, "[burin] simulation at %.1f of %.1f min, move %zu of %zu\n", ui.player->time() / 60,
                             ui.player->total_time() / 60, ui.player->current(), ui.player->moves());
            }
        }
        // self-test: click (via the renderer's own projection) on a vertex of shape BURIN_PICK_SHAPE
        if (const char* ps = std::getenv("BURIN_PICK_SHAPE"); ps && ImGui::GetFrameCount() == 20 && state.design && vw > 0) {
            if (const z1::Shape2* sh = z1::find_shape(*state.design, std::atoi(ps))) {
                const z1::Path2& p = !sh->rings.empty() ? sh->rings[0] : sh->lines[0];
                const z1::P2 q = p[p.size() / 3];
                Mat4 m = viewer.cam.view_proj(vw / vh);
                float X = (float)q.x(), Y = (float)q.y();
                float cxp = m.m[0] * X + m.m[4] * Y + m.m[12], cyp = m.m[1] * X + m.m[5] * Y + m.m[13], cw = m.m[3] * X + m.m[7] * Y + m.m[15];
                float sxp = vx + (cxp / cw + 1) / 2 * vw, syp = vy + (1 - cyp / cw) / 2 * vh;
                bool hit = ui.pick_shape(sxp, syp, vx, vy, vw, vh);
                std::string ids;
                if (ui.editing >= 0)
                    for (int id : state.ops[ui.editing].shapes) ids += std::to_string(id) + " ";
                std::fprintf(stderr, "[burin] pick shape %s at (%.1f, %.1f): %s; toolpath shapes now: %s(%s)\n", ps, sxp, syp, hit ? "hit" : "miss",
                             ids.c_str(), ui.message.c_str());
            }
        }

        ImGui::Render();
        static const bool parts = std::getenv("BURIN_BENCH_PARTS") != nullptr;  // dev: where a frame's time goes (each part waits for the GPU)
        static double part[4] = {0, 0, 0, 0}, part_n = 0;
        const double tp0 = parts ? glfwGetTime() : 0;
        int fbw, fbh;
        glfwGetFramebufferSize(win, &fbw, &fbh);
        const float sx = fbw / std::max(1.0f, W), sy = fbh / std::max(1.0f, Hh);
        glViewport(0, 0, fbw, fbh);
        glClearColor(pal().view_bg[0], pal().view_bg[1], pal().view_bg[2], 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
        if (vw > 0) viewer.render((int)(vx * sx), (int)((Hh - vy - vh) * sy), (int)(vw * sx), (int)(vh * sy));
        if (parts) glFinish();
        const double tp1 = parts ? glfwGetTime() : 0;
        glViewport(0, 0, fbw, fbh);
        glDisable(GL_DEPTH_TEST);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        if (parts) {
            glFinish();
            const double tp2 = glfwGetTime();
            part[0] += tp0 - frame_t0; part[1] += tp1 - tp0; part[2] += tp2 - tp1; part[3] += ImGui::GetDrawData()->TotalVtxCount;
            if (++part_n == 300) {
                std::fprintf(stderr, "[burin] parts step=%d: words and controls %.3f ms, 3D %.3f ms, drawing the controls %.3f ms, %.0f vertices\n", ui.step + 1, part[0] / part_n * 1000,
                             part[1] / part_n * 1000, part[2] / part_n * 1000, part[3] / part_n);
                part[0] = part[1] = part[2] = part[3] = part_n = 0;
            }
        }

        // self-test screenshot: a few frames after the first result, or at frame 30
        const bool wait_result = (auto_gen && *auto_gen == '1') || check_nc;
        if (shot && *shot && ((wait_result && frames_after_result == 5) || (!wait_result && ImGui::GetFrameCount() == 30))) {
            std::vector<unsigned char> px((size_t)fbw * fbh * 3);
            glPixelStorei(GL_PACK_ALIGNMENT, 1);
            glReadPixels(0, 0, fbw, fbh, GL_BGR, GL_UNSIGNED_BYTE, px.data());
            write_bmp(shot, fbw, fbh, px);
            std::fprintf(stderr, "[burin] screenshot %s (%dx%d) verdict=%s\n", shot, fbw, fbh,
                         state.result ? state.result->pipe.verdict.c_str() : "-");
            std::fflush(stderr);
            if (exit_after && *exit_after == '1') glfwSetWindowShouldClose(win, 1);
        }
        // self-test: a second screenshot one frame later (layout must not change between frames)
        if (const char* shot2 = std::getenv("BURIN_SCREENSHOT2"); shot2 && *shot2 && !auto_gen && ImGui::GetFrameCount() == 29) {
            std::vector<unsigned char> px((size_t)fbw * fbh * 3);
            glPixelStorei(GL_PACK_ALIGNMENT, 1);
            glReadPixels(0, 0, fbw, fbh, GL_BGR, GL_UNSIGNED_BYTE, px.data());
            write_bmp(shot2, fbw, fbh, px);
        }
        if (frames_after_result >= 0) ++frames_after_result;
        // dev: BURIN_BENCH=frames: once the job is ready, turn the view through a full circle without vsync and print the frame times
        // (the same job, steps 1 and 3, before and after a change of the look)
        if (static const char* bn = std::getenv("BURIN_BENCH"); bn && (wait_result ? frames_after_result > 30 : ImGui::GetFrameCount() > 90) &&
            (!std::getenv("BURIN_BENCH_GO") || std::filesystem::exists(std::getenv("BURIN_BENCH_GO")))) {
            static std::vector<double> ms;
            static double t0 = 0;
            static const char* steps = std::getenv("BURIN_BENCH_STEPS");  // "1313": these steps, one after the other
            if (steps && *steps && ms.empty()) ui.step = std::clamp(*steps - '1', 0, (int)StepCount - 1);
            const int want = std::max(60, std::atoi(bn));
            if (ms.empty() && t0 == 0) {
                glfwSwapInterval(0);
                if (step_env) ui.step = std::clamp(std::atoi(step_env) - 1, 0, (int)StepCount - 1);
            }
            glFinish();
            const double t1 = glfwGetTime();
            if (t0 > 0) ms.push_back((t1 - t0) * 1000);
            t0 = t1;
            viewer.cam.yaw += 6.2831853f / want;
            if ((int)ms.size() >= want + 30) {
                ms.erase(ms.begin(), ms.begin() + 30);  // the first ones still wait for the old swap interval
                double sum = 0;
                for (double q : ms) sum += q;
                std::sort(ms.begin(), ms.end());
                std::fprintf(stderr, "[burin] bench step=%d %dx%d frames=%zu mean=%.3f median=%.3f p95=%.3f ms\n", ui.step + 1, fbw, fbh, ms.size(), sum / ms.size(),
                             ms[ms.size() / 2], ms[ms.size() * 95 / 100]);
                // the median alone can mislead: some drivers let most frames go early and settle up in every fourth or fifth one
                const double slow = 1.5 * ms[ms.size() / 2];
                std::fprintf(stderr, "[burin] bench slow step=%d: %.1f %% of the frames took more than 1.5 times the median\n", ui.step + 1,
                             100.0 * (double)(ms.end() - std::upper_bound(ms.begin(), ms.end(), slow)) / (double)ms.size());
                std::fflush(stderr);
                if (steps && *steps && *++steps) {
                    ms.clear();
                } else {
                    ui.quit_ok = true;
                    glfwSetWindowShouldClose(win, 1);
                }
            }
        }
        glfwSwapBuffers(win);
    }
    if (state.running()) state.cancel();
    ui.recovery_clear();  // a clean exit leaves no recovery file
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
