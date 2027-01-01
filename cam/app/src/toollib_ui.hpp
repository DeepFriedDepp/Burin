// Tool library window / bit picker: group tree, tool table with a toolbar, feeds per
// material, and the tool information panel with a drawing generated from the tool's own numbers.
// Function and layout follow Makera Studio's Tool Library; code and art are our own (no Makera images,
// icons or text). Makera's bits come from the runtime import; every edit goes to our git-ignored user
// library (AppState::user_lib), never to Makera's files.
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "app_state.hpp"
#include "imgui.h"

namespace z1app {

// a tool's geometry for the drawing (mm; NaN = not known)
struct ToolGeom {
    std::string type, shape;  // shape: "corn" for corn / burr bits (cut like a flat end mill)
    double ds = NAN, ls = NAN, lc = NAN, dc = NAN, tip = NAN, angle = NAN, corner = NAN, taper = NAN, pitch = NAN, point = NAN;
    double so = NAN, collar_d = NAN, collar_h = NAN, nut_d = NAN, nut_h = NAN;
};
ToolGeom tool_geom(const z1::Json& entry, const std::vector<std::string>& group);
// the side profile with dimension callouts (DS, LS, LC, DC, SO, angle, tip, corner R, collar, nut) inside [p0, p0 + size];
// `highlight` ("dc", "lc", "ds", "so", "collar_d", "collar_h", "nut_d", "nut_h") draws that one dimension large (the measuring form)
void draw_tool_profile(ImDrawList* dl, ImVec2 p0, ImVec2 size, const ToolGeom& g, float scale, bool callouts = true,
                       const std::string& highlight = std::string());

class ToolLibraryUi {
public:
    explicit ToolLibraryUi(AppState& s);
    ~ToolLibraryUi();
    void open(int op_index);  // -1 = browse the library; otherwise pick the bit for that toolpath
    bool is_open() const { return m_open; }
    void draw(float W, float H, float scale);

    // results for the main UI (consumed there)
    std::string message;     // a notification
    std::string undo_label;  // the name of the edit just made (undo history)
    int picked_op = -1;      // a bit was chosen for this op (already assigned, feeds applied)
    // the main UI tells whether a bit can reach the toolpath's depth ("" = fine)
    std::function<std::string(int op, int tool)> reach;
    std::function<bool(const std::string& tool_id)> tool_in_use;  // any op uses it
    std::function<std::vector<std::string>(const std::string& tool_id)> ops_using;
    void dev_dump();  // BURIN_DUMP_UI

private:
    AppState& s;
    bool m_open = false, m_focus = false;
    int m_op = -1;
    std::vector<std::string> m_group;  // selected group path; special: {"*recent"}, {"*fav"}, {"*all"}
    std::string m_sel_id, m_search, m_clip;
    bool m_only_fitting = true, m_spin = false, m_scroll_to_sel = false;
    int m_sort_col = -1;
    bool m_sort_asc = true;
    // edit form
    bool m_edit_open = false, m_edit_new = false;
    z1::Json m_edit;
    std::string m_edit_src_id;
    // confirmations / prompts
    bool m_del_open = false, m_group_name_open = false, m_group_del_open = false;
    int m_group_mode = 0;  // 1 add, 2 duplicate
    std::string m_group_name;
    struct Spin;
    std::unique_ptr<Spin> m_spin3d;

    std::vector<int> visible_tools();
    std::vector<std::string> group_of(int i) const;
    bool is_user_group(const std::vector<std::string>& g) const;
    void tree(float scale);
    void table(float scale, float h);
    void feeds(float scale, float h);
    void info(float scale);
    void toolbar(float scale);
    void edit_form(float scale);
    void prompts(float scale);
    int selected() const;
    // user library edits
    z1::Json& user_tools();
    z1::Json* user_entry(const std::string& id);
    z1::Json editable_copy(int i);  // the effective entry, as a user copy
    void put_user_entry(const z1::Json& e);
    void commit(const std::string& label);
    std::string new_id() const;
    void touch_recent(const std::string& id);
    bool is_favorite(const std::string& id) const;
    void toggle_favorite(const std::string& id);
    void select_for_op(int i);
    bool m_only_owned = false;
    void recommended(float scale);           // the Recommended section of the picker
    void use_pick(const std::string& id, const z1::RecPick& p);
    bool is_owned(int i) const;
    void toggle_owned(int i);
    // Measure this bit...: one caliper number per step, with a drawing of what to measure
    bool m_meas_open = false;
    int m_meas_step = 0, m_meas_focus = -1;
    std::string m_meas_id;
    z1::Json m_meas;
    double m_meas_val[8] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN};
    void open_measure(int i);
    void measure_form(float scale);
public:
    void measure(const std::string& tool_id) { const int i = s.find_tool(tool_id); if (i >= 0) open_measure(i); }  // self-tests / menus
    bool measuring() const { return m_meas_open; }
};

}  // namespace z1app
