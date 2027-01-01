// Shared UI helpers for the Burin app: theme and fonts, small widgets, tooltips, vector icons drawn
// with ImGui's draw list (our own art), remembered More / Advanced sections, file
// dialogs.
#pragma once
#include <cmath>
#include <string>

#include "imgui.h"

namespace z1app {

extern ImFont* g_bold;
extern ImFont* g_big;
extern float g_label_w;  // row_label: where the widget starts
extern float g_scale;    // content scale (DPI)
extern ImVec4 kAccent, kAccentHi, kAccentLo, kOk, kWarn, kBad;  // per theme: set by apply_style()

// ---- theme and UI size --------------------------------------------------------------
enum class ThemeMode { Dark = 0, Light = 1, System = 2 };  // System = follow Windows' app theme
// Colours that are not ImGui style colours: the 3D view, the bed map, overlays on the view, the timeline, the bit drawings.
struct Palette {
    bool light = false;
    float view_bg[3] = {0, 0, 0};
    float grid_minor[3] = {0, 0, 0}, grid_major[3] = {0, 0, 0};
    ImU32 map_bg = 0, map_grid = 0, map_grid_major = 0, map_text = 0;
    ImU32 timeline_bg = 0;
    ImU32 pill_bg = 0, pill_text = 0;  // labels drawn on the 3D view (their own background)
    ImU32 view_text = 0;               // text drawn straight on the 3D view background
    ImU32 handle_active = 0, handle_outline = 0;
    ImU32 on_accent = 0;               // text on the orange accent
    float lib_view_bg[3] = {0, 0, 0};  // tool library 3D preview
    ImU32 draw_line = 0, draw_fill = 0, draw_dim = 0, draw_text = 0, draw_unknown = 0;  // bit drawings
    ImU32 flash = 0;                   // the "here it is" highlight after a search jump
    ImU32 ok = 0, warn = 0, bad = 0;   // kOk / kWarn / kBad as ImU32
};
const Palette& pal();
ThemeMode theme_mode();
void set_theme_mode(ThemeMode m);  // remembered; applies at once
bool windows_prefers_light();      // HKCU ...\Themes\Personalize\AppsUseLightTheme
float ui_size();                   // 1.0 .. 2.0 (View -> UI size)
void set_ui_size(float s);         // remembered; applies at once
float dpi_scale();                 // the monitor's content scale (set at start)
// rebuild the ImGui style for the current theme and size (fonts stay loaded); Follow Windows re-checks the registry
void apply_style();
void request_style();       // apply_style() between frames (a theme or size change from inside a frame)
bool take_style_request();  // true once after request_style()
int theme_version();               // changes whenever the theme or the size changes (cached geometry rebuilds)
// one-line contrast numbers of the palette's text / background pairs for both themes (BURIN_DUMP_PALETTE, dev check)
std::string palette_dump();

// remembered text prefs (theme, UI size, the tour); the bool prefs share the file
std::string pref_str(const std::string& key, const std::string& def);
void set_pref_str(const std::string& key, const std::string& v);

// ---- jump targets for the search -----------------------------------------------------
// anchor(key) marks the last item as where `key` lives. After request_jump(key) the panel scrolls to it and it flashes for
// ~1.6 s. jump_wants(key) tells a folded section or a popup that a jump into it is pending (so it opens).
void anchor(const char* key);
void request_jump(const std::string& key);
bool jump_wants(const std::string& key);
const std::string& jump_target();
const std::string& flash_key();  // the control flashing after a jump (empty: none)
void draw_jump_flash();  // once per frame, last
// where an anchor was drawn last (screen rectangle); false when it was not drawn in the last two frames (the tour points at it)
bool anchor_rect(const std::string& key, ImVec2& a, ImVec2& b);
// the text of the tooltip shown this frame (empty: none), for the dev dump (the disabled-button sweep reads it)
const std::string& last_tip();
void tip_frame_reset();
// a small (?) after a section header: a two-to-three-sentence explanation on hover / click
void help_marker(const char* text);
// after a control that is disabled, say why on hover (also marks it "dis:<name>" for the dev sweep)
void why_off(bool off, const std::string& name, const std::string& why);

void apply_theme(float scale);
void font_text(ImFont* f, const char* t);
// before Begin() of a window that sizes itself: its middle at (x, y). Its size is not known in the first frame, so it is placed again until it is
void place_window(const char* key, float x, float y);
void keep_title_on_screen();  // right after Begin(): a window taller than expected must not have its title bar above the top edge
void heading(const char* t);
void hint(const char* fmt, ...);
bool accent_button(const char* label, ImVec2 size);
void row_label(const char* label);
// ---- the one number field of the app ------------------------------------------------------------
// The edit box holds the number and nothing else; a letter in front and the unit after it are drawn in the frame, outside the
// editable text. What is typed goes through z1::parse_number (comma decimals, "140 mm", "L 140", "155-15"). A text that is not a
// number never disappears silently: the old value stays, the field flashes, a line under it says so and a card repeats it.
struct NumOpt {
    const char* prefix = nullptr;  // drawn in front, e.g. "L"
    const char* unit = nullptr;    // drawn after it, e.g. "mm"; also accepted when typed
    double lo = -INFINITY, hi = INFINITY;  // a value outside is moved to the limit, and said
    bool live = true;              // *v follows the typing while the text is a number (as ImGui's own field); false = on Enter / Tab / click away
    double step = 0;               // > 0: - and + buttons
    bool select_all = true;
};
inline NumOpt num_unit(const char* unit, double lo = -INFINITY, double hi = INFINITY) {
    NumOpt o;
    o.unit = unit;
    o.lo = lo;
    o.hi = hi;
    return o;
}
// `label` as ImGui's ("##id" or "text##id": the text follows the field). True when *v changed; the last item is the whole field
// (IsItemDeactivatedAfterEdit(), dev_rect(), anchor() and tip() work on it).
bool number_field(const char* label, double* v, const char* fmt, const NumOpt& o = NumOpt());
bool number_field_int(const char* label, int* v, const NumOpt& o = NumOpt());
// a slider whose number can be typed (Ctrl+click or double-click) in the same field; `done` = a drag or a typed value was finished
bool slider_number(const char* label, double* v, double lo, double hi, const char* fmt, const NumOpt& o, bool* done);
bool number_field_resting();  // the keyboard is in a number field nothing was typed into (Tab went there): no edit is going on
void number_field_leave();    // ... and out of it again
void dev_number(const char* label, double v, ImVec2 a, ImVec2 b);  // dev dump (BURIN_DUMP_UI): the field just drawn, its place and value
void draw_number_flash();           // once per frame, last: the flash and the line under a field whose text was refused
std::string take_number_message();  // the same line for a card (empty: none)

// one plain sentence when the last item is hovered
void tip(const char* text);
bool icontains(const std::string& hay, const std::string& needle);

std::wstring widen(const std::string& s);
std::string narrow(const std::wstring& w);
std::string file_dialog(bool save, const wchar_t* filter, const std::string& start, const wchar_t* def_ext);

enum class Icon {
    Eye, EyeOff, Trash, Pencil, Plus, Warn, Error, Info, Check, Close, Model, Design, Play, Pause, Restart, End, Star, StarOn,
    Copy, Paste, Duplicate, Import, Export, Folder, Box, Sensor, Origin, Paths, Plunge, Rapid, Frame, Carved, Routes, Keyboard,
    Rough, Finish, Contour, Pocket, Drill, Engrave, Chamfer, VCarve, Group, Tool, Ok, Unchecked, Search, Ruler
};
void draw_icon(ImDrawList* dl, Icon ic, ImVec2 centre, float size, ImU32 col);
// square button with an icon; `active` draws it in the accent colour
bool icon_button(const char* id, Icon ic, const char* tooltip, bool active = false, float size = 0);
// the icon inline at the cursor (text height), followed by SameLine
void icon_inline(Icon ic, ImU32 col);

// remembered per-user UI state (%APPDATA%\Burin\ui_prefs.txt)
bool pref_bool(const std::string& key, bool def);
void set_pref_bool(const std::string& key, bool v);
// a collapsing "More…" / "Advanced" section whose open state is remembered
bool more_section(const char* label, const char* key, bool def_open = false);

// dev self-test (BURIN_DUMP_UI): remember where the last item is on screen, under `name`, for the real-input tests
void dev_rect(const std::string& name);
std::string dev_rects_text();  // " w:name=cx,cy ..." for this frame's items

}  // namespace z1app
