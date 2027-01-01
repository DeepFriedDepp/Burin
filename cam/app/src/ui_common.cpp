#include "ui_common.hpp"

#include <windows.h>
#include <commdlg.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <vector>

#include "imgui_internal.h"  // InputTextState (select all), ClearActiveID
#include "look.hpp"
#include "app_root.hpp"
#include "z1cam/numtext.hpp"

namespace fs = std::filesystem;

namespace z1app {

ImFont* g_bold = nullptr;
ImFont* g_big = nullptr;
float g_label_w = 160;
float g_scale = 1;
ImVec4 kAccent{0.93f, 0.42f, 0.13f, 1}, kAccentHi{1.0f, 0.55f, 0.25f, 1}, kAccentLo{0.80f, 0.35f, 0.10f, 1};
ImVec4 kOk{0.40f, 0.85f, 0.50f, 1}, kWarn{0.95f, 0.75f, 0.20f, 1}, kBad{0.95f, 0.35f, 0.30f, 1};

namespace {
float g_dpi = 1;
Palette g_pal;
int g_theme_version = 0;
bool g_light_now = false;
ImU32 u32(float r, float g, float b, float a = 1) { return ImGui::ColorConvertFloat4ToU32({r, g, b, a}); }
}  // namespace

const Palette& pal() { return g_pal; }
float dpi_scale() { return g_dpi; }
int theme_version() { return g_theme_version; }
static bool light_now() { return g_light_now; }

ThemeMode theme_mode() {
    const std::string t = pref_str("theme", "dark");
    return t == "light" ? ThemeMode::Light : t == "system" ? ThemeMode::System : ThemeMode::Dark;
}
static bool g_style_req = false;
void request_style() { g_style_req = true; }
bool take_style_request() {
    const bool r = g_style_req;
    g_style_req = false;
    return r;
}
void set_theme_mode(ThemeMode m) {
    set_pref_str("theme", m == ThemeMode::Light ? "light" : m == ThemeMode::System ? "system" : "dark");
    request_style();
}
bool windows_prefers_light() {
    DWORD v = 0, n = sizeof v;
    if (RegGetValueW(HKEY_CURRENT_USER, L"Software\\Microsoft\\Windows\\CurrentVersion\\Themes\\Personalize", L"AppsUseLightTheme",
                     RRF_RT_REG_DWORD, nullptr, &v, &n) != ERROR_SUCCESS)
        return false;
    return v != 0;
}
float ui_size() {
    const int v = std::atoi(pref_str("ui_size", "100").c_str());
    return std::clamp(v, 100, 200) / 100.0f;
}
void set_ui_size(float s) {
    set_pref_str("ui_size", std::to_string((int)std::lround(std::clamp(s, 1.0f, 2.0f) * 100)));
    request_style();
}

// both looks' fonts are loaded once; apply_style() picks. The bundled ones come from assets/fonts (next to the exe or in the
// repository); a missing file means Segoe UI there too.
static struct { ImFont *text = nullptr, *bold = nullptr, *big = nullptr, *slab = nullptr; } g_f_classic, g_f_new;
static std::string font_file(const char* name) {
    if (std::getenv("BURIN_NO_FONTS")) return {};  // self-test: the fallback
    wchar_t exe[MAX_PATH] = {};
    GetModuleFileNameW(nullptr, exe, MAX_PATH);
    for (const fs::path& d : {fs::path(exe).parent_path() / "assets" / "fonts", fs::path(app_root()) / "assets" / "fonts"}) {
        std::error_code ec;
        if (fs::exists(d / name, ec)) return (d / name).string();
    }
    return {};
}
void apply_theme(float scale) {
    g_dpi = scale;
    ImGuiIO& io = ImGui::GetIO();
    const char* reg = "C:/Windows/Fonts/segoeui.ttf";
    const char* bold = "C:/Windows/Fonts/segoeuib.ttf";
    g_f_classic.text = fs::exists(reg) ? io.Fonts->AddFontFromFileTTF(reg, 17.0f * scale) : io.Fonts->AddFontDefault();
    if (fs::exists(bold)) {
        g_f_classic.bold = io.Fonts->AddFontFromFileTTF(bold, 17.0f * scale);
        g_f_classic.big = io.Fonts->AddFontFromFileTTF(bold, 26.0f * scale);
    }
    g_f_classic.slab = g_f_classic.bold;
    g_f_new = g_f_classic;
    const std::string digits = font_file("IBMPlexSans-SemiBold.ttf");
    auto add = [&](const char* name, float px, ImFont*& f) {
        const std::string p = font_file(name);
        if (p.empty()) return;
        const bool own = std::string(name).rfind("Zilla", 0) == 0 && !digits.empty();
        static const ImWchar num[] = {'0', '9', 0};
        ImFontConfig c;
        if (own) c.GlyphExcludeRanges = num;  // Zilla's figures are old-style (the 1 as low as an x): numbers are always Plex, everywhere
        ImFont* g = io.Fonts->AddFontFromFileTTF(p.c_str(), px * scale, &c);
        if (!g) return;
        f = g;
        if (own) {
            ImFontConfig d;
            d.MergeMode = true;
            io.Fonts->AddFontFromFileTTF(digits.c_str(), px * scale, &d);
        }
    };
    // Plex at 16 is as wide and as tall (x-height) as Segoe UI at 17: nothing wraps differently
    add("IBMPlexSans-Regular.ttf", 16.0f, g_f_new.text);
    add("IBMPlexSans-SemiBold.ttf", 16.0f, g_f_new.bold);
    add("ZillaSlab-SemiBold.ttf", 18.0f, g_f_new.slab);
    add("ZillaSlab-Bold.ttf", 28.0f, g_f_new.big);
    apply_style();
}

// the "Kerf" look; replaces the Classic values set just before
static void kerf_style(bool light, float size) {
    const Kerf& k = kerf();
    ImGuiStyle& s = ImGui::GetStyle();
    s = ImGuiStyle();
    if (light) ImGui::StyleColorsLight(&s);
    else ImGui::StyleColorsDark(&s);
    s.WindowRounding = s.ChildRounding = s.PopupRounding = s.GrabRounding = s.TabRounding = kSawn;
    s.FrameRounding = s.ScrollbarRounding = kMilled;
    s.WindowBorderSize = 0; s.ChildBorderSize = 1; s.FrameBorderSize = 1; s.PopupBorderSize = 1;
    s.WindowPadding = {14, 12}; s.FramePadding = {9, 6.5f}; s.ItemSpacing = {8, 7.5f};
    s.ScrollbarSize = 13;
    ImVec4* c = s.Colors;
    auto hex = [](unsigned h, float a = 1) { return ImVec4{((h >> 16) & 255) / 255.0f, ((h >> 8) & 255) / 255.0f, (h & 255) / 255.0f, a}; };
    auto F4 = [](ImU32 u) { return ImGui::ColorConvertU32ToFloat4(u); };
    kAccent = F4(k.maple); kAccentHi = F4(k.maple_hi); kAccentLo = F4(k.maple_lo);
    if (!light) {
        kOk = hex(0x74dba0); kWarn = hex(0xffd042); kBad = hex(0xff8576);
        c[ImGuiCol_Text] = hex(0xece8df); c[ImGuiCol_TextDisabled] = hex(0xa3b3bf);
        c[ImGuiCol_WindowBg] = hex(0x1a2538); c[ImGuiCol_ChildBg] = hex(0x1f2b40); c[ImGuiCol_PopupBg] = hex(0x141d2d);
        c[ImGuiCol_MenuBarBg] = hex(0x141b30); c[ImGuiCol_TitleBg] = hex(0x1a2537); c[ImGuiCol_TitleBgActive] = hex(0x1a2539); c[ImGuiCol_TitleBgCollapsed] = hex(0x1a2538);
        c[ImGuiCol_FrameBg] = hex(0x0f1726); c[ImGuiCol_FrameBgHovered] = hex(0x142036); c[ImGuiCol_FrameBgActive] = hex(0x0b111d);
        c[ImGuiCol_ButtonActive] = hex(0x22304a);
        c[ImGuiCol_Header] = hex(0x2f415d); c[ImGuiCol_HeaderHovered] = hex(0x293a55); c[ImGuiCol_HeaderActive] = hex(0x3a4e6f);
        c[ImGuiCol_TableHeaderBg] = hex(0x23314b); c[ImGuiCol_TableBorderStrong] = hex(0x33445f); c[ImGuiCol_TableBorderLight] = hex(0x283750);
        c[ImGuiCol_TableRowBgAlt] = {1, 1, 1, 0.028f};
        c[ImGuiCol_ScrollbarBg] = hex(0x141d2d, 0.6f); c[ImGuiCol_ScrollbarGrab] = hex(0x42557a); c[ImGuiCol_ScrollbarGrabHovered] = hex(0x5a719c);
        c[ImGuiCol_ModalWindowDimBg] = {0.03f, 0.05f, 0.09f, 0.62f};
        c[ImGuiCol_CheckMark] = F4(k.maple);
    } else {
        kOk = hex(0x0f6238); kWarn = hex(0x6f4700); kBad = hex(0xa8201a);
        c[ImGuiCol_Text] = hex(0x14223a); c[ImGuiCol_TextDisabled] = hex(0x48586a);
        c[ImGuiCol_WindowBg] = hex(0xeef2f2); c[ImGuiCol_ChildBg] = hex(0xe4ebec); c[ImGuiCol_PopupBg] = hex(0xf8fafa);
        c[ImGuiCol_MenuBarBg] = hex(0xdfe7e8); c[ImGuiCol_TitleBg] = hex(0xeef2f1); c[ImGuiCol_TitleBgActive] = hex(0xeef2f3); c[ImGuiCol_TitleBgCollapsed] = hex(0xeef2f2);
        c[ImGuiCol_FrameBg] = hex(0xd9e2e4); c[ImGuiCol_FrameBgHovered] = hex(0xd0dbde); c[ImGuiCol_FrameBgActive] = hex(0xe3eaeb);
        c[ImGuiCol_ButtonActive] = hex(0xe2e8ea);
        c[ImGuiCol_Header] = hex(0xcbd9dd); c[ImGuiCol_HeaderHovered] = hex(0xd5e0e3); c[ImGuiCol_HeaderActive] = hex(0xbccdd2);
        c[ImGuiCol_TableHeaderBg] = hex(0xd3dfe2); c[ImGuiCol_TableBorderStrong] = hex(0xb2c1c6); c[ImGuiCol_TableBorderLight] = hex(0xccd8db);
        c[ImGuiCol_TableRowBgAlt] = {0, 0.1f, 0.2f, 0.035f};
        c[ImGuiCol_ScrollbarBg] = hex(0xdbe4e6, 0.7f); c[ImGuiCol_ScrollbarGrab] = hex(0x9db0b6); c[ImGuiCol_ScrollbarGrabHovered] = hex(0x7d939b);
        c[ImGuiCol_ModalWindowDimBg] = {0.08f, 0.14f, 0.22f, 0.42f};
        c[ImGuiCol_CheckMark] = F4(k.link);
    }
    c[ImGuiCol_Button] = F4(k.face); c[ImGuiCol_ButtonHovered] = F4(k.face_hi);
    if (light) c[ImGuiCol_ButtonHovered] = hex(0xf1f7f8);
    c[ImGuiCol_Border] = F4(k.line); c[ImGuiCol_BorderShadow] = {0, 0, 0, 0}; c[ImGuiCol_Separator] = F4(k.line);
    c[ImGuiCol_ScrollbarGrabActive] = F4(k.maple);
    c[ImGuiCol_SliderGrab] = light ? F4(k.maple) : hex(0x80562c); c[ImGuiCol_SliderGrabActive] = light ? F4(k.maple_hi) : hex(0x875b30);  // the value is written over it
    c[ImGuiCol_NavCursor] = F4(k.coat[2]);
    c[ImGuiCol_TextSelectedBg] = light ? hex(0x9cc3e6) : hex(0x35609c);
    c[ImGuiCol_Tab] = c[ImGuiCol_Button]; c[ImGuiCol_TabHovered] = c[ImGuiCol_ButtonHovered]; c[ImGuiCol_TabSelected] = c[ImGuiCol_Header];
    c[ImGuiCol_PlotHistogram] = F4(k.maple);
    c[ImGuiCol_SeparatorHovered] = c[ImGuiCol_SeparatorActive] = c[ImGuiCol_ResizeGripHovered] = c[ImGuiCol_ResizeGripActive] = F4(k.maple);
    s.ScaleAllSizes(g_scale);
    s.FontScaleMain = size;

    Palette& p = g_pal;
    auto set3 = [&](float* d, unsigned h) { const ImVec4 q = hex(h); d[0] = q.x; d[1] = q.y; d[2] = q.z; };
    auto set3u = [&](float* d, ImU32 u) { const ImVec4 q = F4(u); d[0] = q.x; d[1] = q.y; d[2] = q.z; };
    set3u(p.view_bg, k.view1);  // the end of the ground where every colour has the harder time
    p.view_text = ImGui::GetColorU32(ImGuiCol_Text);
    if (!light) {
        set3(p.grid_minor, 0x3a4a5e); set3(p.grid_major, 0x54677f);
        p.map_bg = IM_COL32(22, 34, 52, 255); p.map_grid = IM_COL32(38, 53, 78, 255); p.map_grid_major = IM_COL32(58, 78, 110, 255);
        p.map_text = IM_COL32(178, 193, 206, 255);
        p.timeline_bg = k.pocket;
        p.pill_bg = IM_COL32(15, 23, 38, 225); p.pill_text = IM_COL32(240, 208, 160, 255);
        p.handle_active = IM_COL32(255, 252, 244, 255); p.handle_outline = IM_COL32(12, 18, 30, 255);
        set3(p.lib_view_bg, 0x1a2a42);
        p.draw_line = IM_COL32(226, 233, 240, 255); p.draw_fill = IM_COL32(120, 134, 152, 255); p.draw_dim = IM_COL32(240, 208, 160, 255);
        p.draw_text = IM_COL32(236, 232, 223, 255); p.draw_unknown = IM_COL32(255, 208, 66, 255);
        p.flash = k.maple_hi;
    } else {
        set3(p.grid_minor, 0xb9c9cd); set3(p.grid_major, 0x93a8ae);
        p.map_bg = IM_COL32(236, 242, 243, 255); p.map_grid = IM_COL32(209, 220, 223, 255); p.map_grid_major = IM_COL32(168, 185, 191, 255);
        p.map_text = IM_COL32(66, 82, 98, 255);
        p.timeline_bg = k.pocket;
        p.pill_bg = IM_COL32(250, 252, 252, 235); p.pill_text = k.link;
        p.handle_active = IM_COL32(20, 34, 58, 255); p.handle_outline = IM_COL32(255, 255, 255, 255);
        set3(p.lib_view_bg, 0xdbe5e7);
        p.draw_line = IM_COL32(30, 42, 62, 255); p.draw_fill = IM_COL32(158, 174, 186, 255); p.draw_dim = k.link;
        p.draw_text = IM_COL32(20, 34, 58, 255); p.draw_unknown = IM_COL32(120, 76, 0, 255);
        p.flash = k.link;
    }
    p.on_accent = k.ink;
}

void apply_style() {
    const ThemeMode m = theme_mode();
    const bool light = m == ThemeMode::Light || (m == ThemeMode::System && windows_prefers_light());
    const float size = ui_size();
    g_scale = g_dpi * size;
    g_light_now = light;
    const bool kerf_on = look_new();
    const auto& F = kerf_on ? g_f_new : g_f_classic;
    ImGui::GetIO().FontDefault = F.text;
    g_bold = F.bold;
    g_big = F.big;
    g_slab = F.slab;
    kerf_apply(light);
    ImGuiStyle& s = ImGui::GetStyle();
    s = ImGuiStyle();  // from scratch: ScaleAllSizes is not cumulative this way
    if (light) ImGui::StyleColorsLight(&s);
    else ImGui::StyleColorsDark(&s);
    s.WindowRounding = 8; s.ChildRounding = 6; s.FrameRounding = 5; s.GrabRounding = 5; s.PopupRounding = 6;
    s.WindowBorderSize = 0; s.ChildBorderSize = 1; s.FrameBorderSize = light ? 1.0f : 0.0f; s.PopupBorderSize = 1;
    s.WindowPadding = {14, 12}; s.FramePadding = {9, 6}; s.ItemSpacing = {8, 7};
    ImVec4* c = s.Colors;
    kAccent = {0.93f, 0.42f, 0.13f, 1};
    kAccentHi = {1.0f, 0.55f, 0.25f, 1};
    kAccentLo = {0.80f, 0.35f, 0.10f, 1};
    if (!light) {
        kOk = {0.40f, 0.85f, 0.50f, 1}; kWarn = {0.95f, 0.75f, 0.20f, 1}; kBad = {0.98f, 0.45f, 0.40f, 1};
        const ImVec4 bg{0.115f, 0.12f, 0.13f, 1}, panel{0.16f, 0.165f, 0.18f, 1}, frame{0.22f, 0.225f, 0.25f, 1};
        c[ImGuiCol_WindowBg] = panel; c[ImGuiCol_ChildBg] = {0.19f, 0.195f, 0.215f, 1}; c[ImGuiCol_PopupBg] = bg;
        c[ImGuiCol_MenuBarBg] = bg; c[ImGuiCol_Border] = {0.27f, 0.27f, 0.30f, 1};
        c[ImGuiCol_FrameBg] = frame; c[ImGuiCol_FrameBgHovered] = {0.28f, 0.29f, 0.32f, 1}; c[ImGuiCol_FrameBgActive] = {0.31f, 0.32f, 0.36f, 1};
        c[ImGuiCol_TitleBg] = bg; c[ImGuiCol_TitleBgActive] = {0.20f, 0.21f, 0.23f, 1};
        c[ImGuiCol_Header] = {0.25f, 0.26f, 0.29f, 1}; c[ImGuiCol_HeaderHovered] = {0.32f, 0.33f, 0.37f, 1}; c[ImGuiCol_HeaderActive] = kAccent;
        c[ImGuiCol_Button] = frame; c[ImGuiCol_ButtonHovered] = {0.32f, 0.33f, 0.37f, 1}; c[ImGuiCol_ButtonActive] = kAccent;
        c[ImGuiCol_Separator] = {0.27f, 0.27f, 0.30f, 1};
        c[ImGuiCol_Text] = {0.92f, 0.92f, 0.94f, 1}; c[ImGuiCol_TextDisabled] = {0.62f, 0.63f, 0.67f, 1};
        c[ImGuiCol_TableHeaderBg] = {0.21f, 0.215f, 0.24f, 1};
    } else {
        kOk = {0.08f, 0.45f, 0.18f, 1}; kWarn = {0.55f, 0.36f, 0.0f, 1}; kBad = {0.72f, 0.11f, 0.09f, 1};
        const ImVec4 bg{0.97f, 0.97f, 0.975f, 1}, panel{0.945f, 0.947f, 0.955f, 1}, frame{0.995f, 0.995f, 1.0f, 1};
        c[ImGuiCol_WindowBg] = panel; c[ImGuiCol_ChildBg] = {0.915f, 0.92f, 0.93f, 1}; c[ImGuiCol_PopupBg] = bg;
        c[ImGuiCol_MenuBarBg] = {0.90f, 0.905f, 0.915f, 1}; c[ImGuiCol_Border] = {0.72f, 0.73f, 0.76f, 1};
        c[ImGuiCol_FrameBg] = frame; c[ImGuiCol_FrameBgHovered] = {0.93f, 0.94f, 0.96f, 1}; c[ImGuiCol_FrameBgActive] = {0.88f, 0.89f, 0.92f, 1};
        c[ImGuiCol_TitleBg] = {0.90f, 0.905f, 0.915f, 1}; c[ImGuiCol_TitleBgActive] = {0.86f, 0.865f, 0.88f, 1};
        c[ImGuiCol_Header] = {0.86f, 0.865f, 0.885f, 1}; c[ImGuiCol_HeaderHovered] = {0.80f, 0.81f, 0.84f, 1}; c[ImGuiCol_HeaderActive] = kAccent;
        c[ImGuiCol_Button] = {0.88f, 0.885f, 0.90f, 1}; c[ImGuiCol_ButtonHovered] = {0.82f, 0.83f, 0.86f, 1}; c[ImGuiCol_ButtonActive] = kAccent;
        c[ImGuiCol_Separator] = {0.75f, 0.76f, 0.79f, 1};
        c[ImGuiCol_Text] = {0.10f, 0.105f, 0.12f, 1}; c[ImGuiCol_TextDisabled] = {0.36f, 0.37f, 0.40f, 1};
        c[ImGuiCol_TableHeaderBg] = {0.88f, 0.885f, 0.90f, 1};
        c[ImGuiCol_ScrollbarBg] = {0.92f, 0.925f, 0.935f, 1};
        c[ImGuiCol_ModalWindowDimBg] = {0.2f, 0.2f, 0.2f, 0.35f};
    }
    c[ImGuiCol_CheckMark] = light ? ImVec4{0.80f, 0.33f, 0.05f, 1} : kAccent;
    c[ImGuiCol_SliderGrab] = kAccent; c[ImGuiCol_SliderGrabActive] = kAccentHi;
    s.ScaleAllSizes(g_scale);
    s.FontScaleMain = size;
    // the palette for everything ImGui's style does not cover
    Palette& p = g_pal;
    p.light = light;
    auto set3 = [](float* d, float r, float g, float b) { d[0] = r; d[1] = g; d[2] = b; };
    if (!light) {
        set3(p.view_bg, 0.105f, 0.11f, 0.12f);
        set3(p.grid_minor, 0.26f, 0.26f, 0.29f);
        set3(p.grid_major, 0.36f, 0.36f, 0.40f);
        p.map_bg = IM_COL32(32, 34, 38, 255); p.map_grid = IM_COL32(48, 50, 56, 255); p.map_grid_major = IM_COL32(66, 68, 76, 255);
        p.map_text = IM_COL32(160, 162, 170, 255);
        p.timeline_bg = IM_COL32(30, 31, 36, 255);
        p.pill_bg = IM_COL32(20, 20, 24, 215); p.pill_text = IM_COL32(255, 215, 60, 255);
        p.view_text = IM_COL32(230, 232, 238, 255);
        p.handle_active = IM_COL32(255, 255, 255, 255); p.handle_outline = IM_COL32(20, 20, 24, 255);
        set3(p.lib_view_bg, 0.13f, 0.135f, 0.15f);
        p.draw_line = IM_COL32(225, 228, 235, 255); p.draw_fill = IM_COL32(120, 126, 140, 255); p.draw_dim = IM_COL32(120, 190, 255, 255);
        p.draw_text = IM_COL32(230, 232, 238, 255); p.draw_unknown = IM_COL32(240, 190, 80, 255);
        p.flash = IM_COL32(255, 200, 60, 255);
    } else {
        set3(p.view_bg, 0.93f, 0.935f, 0.945f);
        set3(p.grid_minor, 0.80f, 0.805f, 0.82f);
        set3(p.grid_major, 0.66f, 0.67f, 0.70f);
        p.map_bg = IM_COL32(236, 238, 242, 255); p.map_grid = IM_COL32(214, 217, 224, 255); p.map_grid_major = IM_COL32(180, 184, 194, 255);
        p.map_text = IM_COL32(80, 84, 94, 255);
        p.timeline_bg = IM_COL32(222, 224, 230, 255);
        p.pill_bg = IM_COL32(255, 255, 255, 230); p.pill_text = IM_COL32(120, 70, 0, 255);
        p.view_text = IM_COL32(30, 32, 38, 255);
        p.handle_active = IM_COL32(20, 20, 24, 255); p.handle_outline = IM_COL32(255, 255, 255, 255);
        set3(p.lib_view_bg, 0.90f, 0.905f, 0.92f);
        p.draw_line = IM_COL32(40, 42, 50, 255); p.draw_fill = IM_COL32(170, 176, 190, 255); p.draw_dim = IM_COL32(20, 90, 180, 255);
        p.draw_text = IM_COL32(30, 32, 38, 255); p.draw_unknown = IM_COL32(150, 90, 0, 255);
        p.flash = IM_COL32(220, 90, 0, 255);
    }
    p.on_accent = IM_COL32(20, 20, 22, 255);  // dark text on the orange: 6.5:1 (white would be 3.2:1)
    if (kerf_on) kerf_style(light, size);
    p.ok = ImGui::ColorConvertFloat4ToU32(kOk);
    p.warn = ImGui::ColorConvertFloat4ToU32(kWarn);
    p.bad = ImGui::ColorConvertFloat4ToU32(kBad);
    (void)u32;
    ++g_theme_version;
}

void place_window(const char* key, float x, float y) {
    static std::map<std::string, std::pair<int, int>> seen;  // first and last frame it was open
    const int now = ImGui::GetFrameCount();
    auto& s = seen[key];
    if (s.second == 0 || now > s.second + 1) s.first = now;
    s.second = now;
    ImGui::SetNextWindowPos({x, y}, now - s.first < 4 ? ImGuiCond_Always : ImGuiCond_Appearing, {0.5f, 0.5f});
}
void keep_title_on_screen() {
    const ImVec2 p = ImGui::GetWindowPos();
    const float top = ImGui::GetMainViewport()->Pos.y + ImGui::GetTextLineHeight() + 2 * ImGui::GetStyle().FramePadding.y + 4;
    if (p.y < top) ImGui::SetWindowPos({p.x, top});
}
void font_text(ImFont* f, const char* t) {
    if (f) ImGui::PushFont(f, f->LegacySize);
    ImGui::TextUnformatted(t);
    if (f) ImGui::PopFont();
}
void heading(const char* t) {
    if (!look_new()) { font_text(g_bold, t); return; }
    // the name of a section, and a V-groove to the panel's edge; room for the (?) that often follows
    const float x1 = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    font_text(g_slab, t);
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    groove(ImGui::GetWindowDrawList(), {b.x + 40 * g_scale, (a.y + b.y) / 2 + 1}, x1);
}

void hint(const char* fmt, ...) {
    char b[1024];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("%s", b);
    ImGui::PopStyleColor();
}

bool accent_button(const char* label, ImVec2 size) {
    if (look_new() && (ImGui::GetCurrentContext()->CurrentItemFlags & ImGuiItemFlags_Disabled)) return ImGui::Button(label, size);  // maple = can be pressed
    ImGui::PushStyleColor(ImGuiCol_Button, kAccent);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, kAccentHi);
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, kAccentLo);
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(g_pal.on_accent));
    const bool big = look_new() && size.y > 30 * g_scale && g_slab;  // the board to press next: its name in the slab
    if (big) ImGui::PushFont(g_slab, g_slab->LegacySize);
    bool r = ImGui::Button(label, size);
    if (big) ImGui::PopFont();
    ImGui::PopStyleColor(4);
    return r;
}

void row_label(const char* label) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine(g_label_w);
    ImGui::SetNextItemWidth(-1);
}

// ---- number fields ----------------------------------------------------------------------------------
namespace {
struct NumEdit {           // a field being typed into (two for one frame: Tab starts the next one before the last one ends)
    std::string first;     // its text when the typing started
    std::string text;      // the text now
    double start = 0;      // its value when the typing started
    bool edited = false;
    bool by_key = false;   // reached with Tab: the first click in it still selects the whole number
    int frame = 0;         // last frame it was drawn
};
std::map<ImGuiID, NumEdit> g_edits;
struct NumFlash {
    ImVec2 a, b;
    std::string text;
    double until = 0;
    bool bad = false;      // refused (red) or moved to a limit (yellow)
} g_nf;
std::string g_num_msg;
ImGuiID g_slider_edit = 0;
bool g_slider_focus = false;

std::string num_text(double v, const char* fmt) {
    char b[64];
    std::snprintf(b, sizeof b, fmt, v);
    return b;
}
void num_say(const std::string& t, bool bad, ImVec2 a, ImVec2 b) {
    g_nf = {a, b, t, ImGui::GetTime() + 4.0, bad};
    g_num_msg = t;
}
std::string num_quoted(const std::string& t) { return "'" + (t.size() > 24 ? t.substr(0, 24) + "..." : t) + "'"; }
}  // namespace

bool number_field_resting() {
    const ImGuiID a = ImGui::GetActiveID();
    const auto it = a ? g_edits.find(a) : g_edits.end();
    return it != g_edits.end() && !it->second.edited;
}
void number_field_leave() {
    if (number_field_resting()) ImGui::ClearActiveID();
}

std::string take_number_message() {
    // the field vanished while it was being typed into (its popup closed): say it when the text was not a number
    for (auto it = g_edits.begin(); it != g_edits.end();) {
        const NumEdit& e = it->second;
        if (e.frame >= ImGui::GetFrameCount() - 1) { ++it; continue; }
        if (e.edited && !z1::parse_number(e.text).ok) g_num_msg = num_quoted(e.text) + " is not a number: check the field it was typed in.";
        it = g_edits.erase(it);
    }
    std::string m;
    m.swap(g_num_msg);
    return m;
}

void draw_number_flash() {
    const double left = g_nf.until - ImGui::GetTime();
    if (left <= 0 || g_nf.text.empty()) return;
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const ImVec4 c4 = g_nf.bad ? kBad : kWarn;
    const float fade = (float)std::min(1.0, left / 0.4), pulse = left > 2.8 ? 0.6f + 0.4f * std::cos((float)(4.0 - left) * 16.0f) : 1.0f;
    const float pad = 2 * g_scale, th = ImGui::GetTextLineHeight();
    dl->AddRect({g_nf.a.x - pad, g_nf.a.y - pad}, {g_nf.b.x + pad, g_nf.b.y + pad}, ImGui::ColorConvertFloat4ToU32({c4.x, c4.y, c4.z, fade * pulse}),
                6 * g_scale, 0, 2 * g_scale);
    // the line under the field, over whatever is there: nothing moves
    const ImVec2 ts = ImGui::CalcTextSize(g_nf.text.c_str());
    const ImVec2 p{std::max(4 * g_scale, std::min(g_nf.a.x, ImGui::GetIO().DisplaySize.x - ts.x - th - 24 * g_scale)), g_nf.b.y + 5 * g_scale};
    const ImVec4 bg = ImGui::GetStyleColorVec4(ImGuiCol_PopupBg), tx = ImGui::GetStyleColorVec4(ImGuiCol_Text);
    const ImVec2 q{p.x + ts.x + th + 18 * g_scale, p.y + th + 10 * g_scale};
    dl->AddRectFilled(p, q, ImGui::ColorConvertFloat4ToU32({bg.x, bg.y, bg.z, 0.98f * fade}), 5 * g_scale);
    dl->AddRect(p, q, ImGui::ColorConvertFloat4ToU32({c4.x, c4.y, c4.z, fade}), 5 * g_scale, 0, 1.5f * g_scale);
    draw_icon(dl, g_nf.bad ? Icon::Error : Icon::Warn, {p.x + 6 * g_scale + th / 2, p.y + 5 * g_scale + th / 2}, th * 0.9f,
              ImGui::ColorConvertFloat4ToU32({c4.x, c4.y, c4.z, fade}));
    dl->AddText({p.x + th + 11 * g_scale, p.y + 5 * g_scale}, ImGui::ColorConvertFloat4ToU32({tx.x, tx.y, tx.z, fade}), g_nf.text.c_str());
}

bool number_field(const char* label, double* v, const char* fmt, const NumOpt& o) {
    const ImGuiStyle& st = ImGui::GetStyle();
    const float full = ImGui::CalcItemWidth(), fh = ImGui::GetFrameHeight();
    const float buttons = o.step > 0 ? 2 * (fh + st.ItemInnerSpacing.x) : 0;
    const float w = std::max(1.0f, full - buttons);
    float pw = o.prefix ? ImGui::CalcTextSize(o.prefix).x + st.FramePadding.x : 0, uw = o.unit ? ImGui::CalcTextSize(o.unit).x + st.FramePadding.x : 0;
    const float need = ImGui::CalcTextSize("0000.0").x + 2 * st.FramePadding.x;
    const bool show_unit = o.unit && w - pw - uw >= need, show_prefix = o.prefix && w - pw >= need;
    if (!show_unit) uw = 0;
    if (!show_prefix) pw = 0;
    const bool framed = show_unit || show_prefix;

    bool changed = false;
    ImGui::BeginGroup();
    ImGui::PushID(label);
    const ImVec2 p = ImGui::GetCursorScreenPos(), q{p.x + w, p.y + fh};
    const ImGuiID id = ImGui::GetID("##v");
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (framed) {
        const bool act = g_edits.count(id) != 0;
        const bool hov = ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows) && ImGui::IsMouseHoveringRect(p, q);
        const ImU32 fc = ImGui::GetColorU32(act ? ImGuiCol_FrameBgActive : hov ? ImGuiCol_FrameBgHovered : ImGuiCol_FrameBg);
        if (!look_new()) dl->AddRectFilled(p, q, fc, st.FrameRounding);
        else {
            pocket(dl, p, q, fc);
            if (act) coat_rect(dl, p, q, kMilled * g_scale, 2 * g_scale);
        }
        const ImU32 dim = ImGui::GetColorU32(ImGuiCol_TextDisabled);
        if (show_prefix) dl->AddText({p.x + st.FramePadding.x, p.y + st.FramePadding.y}, dim, o.prefix);
        if (show_unit) dl->AddText({q.x - uw, p.y + st.FramePadding.y}, dim, o.unit);
        ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4{0, 0, 0, 0});
        ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, ImVec4{0, 0, 0, 0});
        ImGui::PushStyleColor(ImGuiCol_FrameBgActive, ImVec4{0, 0, 0, 0});
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
        ImGui::SetCursorScreenPos({p.x + pw, p.y});
        // a click on the letter or the unit starts the typing too
        if (hov && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            const float mx = ImGui::GetIO().MousePos.x;
            if (mx < p.x + pw || mx > q.x - uw) ImGui::SetKeyboardFocusHere();
        }
    }
    const std::string shown = std::isfinite(*v) ? num_text(*v, fmt) : std::string();
    char buf[128];
    std::snprintf(buf, sizeof buf, "%s", shown.c_str());
    if (const auto it = g_edits.find(id); it != g_edits.end() && !it->second.edited && it->second.first != shown) {
        // Tab brought the keyboard here while the last field's edit was still being applied and it changed this value too (size %
        // -> Y %): nothing was typed here yet, so the field follows its value instead of writing the old one back
        it->second.first = it->second.text = shown;
        it->second.start = *v;
        if (ImGuiInputTextState* ts = ImGui::GetInputTextState(id)) ts->ReloadUserBufAndSelectAll();
    }
    ImGui::SetNextItemWidth(w - pw - uw);
    const bool typed = ImGui::InputText("##v", buf, sizeof buf, o.select_all ? ImGuiInputTextFlags_AutoSelectAll : 0);
    const bool active = ImGui::IsItemActive(), done = ImGui::IsItemDeactivated();
    if (ImGui::IsItemActivated()) {
        NumEdit e;
        e.first = e.text = shown;
        e.start = *v;
        e.by_key = !ImGui::IsMouseClicked(ImGuiMouseButton_Left);
        g_edits[id] = e;
    } else if (active && o.select_all && ImGui::IsMouseReleased(ImGuiMouseButton_Left) && ImGui::IsItemHovered()) {
        // a click into a field that Tab had already reached: as any other first click, it selects the number (a second one sets the caret)
        const auto it = g_edits.find(id);
        if (it != g_edits.end() && it->second.by_key) {
            it->second.by_key = false;
            if (ImGuiInputTextState* ts = it->second.edited ? nullptr : ImGui::GetInputTextState(id))
                if (!ts->HasSelection()) ts->SelectAll();
        }
    }
    if (framed) {
        ImGui::PopStyleVar();
        ImGui::PopStyleColor(3);
        if (st.FrameBorderSize > 0) dl->AddRect(p, q, ImGui::GetColorU32(ImGuiCol_Border), st.FrameRounding, 0, st.FrameBorderSize);
        ImGui::SetCursorScreenPos({p.x, p.y});
        ImGui::Dummy({w, fh});  // the whole frame belongs to the field
    }
    if (const auto it = g_edits.find(id); it != g_edits.end()) {
        NumEdit& e = it->second;
        e.frame = ImGui::GetFrameCount();
        auto set = [&](double x) {
            const bool same = x == *v || (std::isnan(x) && std::isnan(*v));
            *v = x;
            changed |= !same;
        };
        if (typed) {
            e.text = buf;
            e.edited = true;
            if (o.live && active) {
                const z1::NumberText r = z1::parse_number(e.text, o.unit ? o.unit : "");
                if (r.ok && r.value >= o.lo && r.value <= o.hi) set(r.value);
            }
        }
        if (done) {
            if (e.edited) {
                const std::string keep = std::isfinite(e.start) ? num_text(e.start, fmt) : std::string("empty");
                if (e.text == e.first) set(e.start);  // Escape, or typed back: exactly the old value (not its rounded text)
                else {
                    const z1::NumberText r = z1::parse_number(e.text, o.unit ? o.unit : "");
                    if (!r.ok) {
                        set(e.start);
                        const bool blank = e.text.find_first_not_of(" \t") == std::string::npos;
                        num_say(blank ? "Nothing typed: kept " + keep : num_quoted(e.text) + " is not a number: kept " + keep, true, p, q);
                    } else if (r.value < o.lo || r.value > o.hi) {
                        const double lim = r.value < o.lo ? o.lo : o.hi;
                        set(lim);
                        num_say(num_text(r.value, "%g") + (r.value < o.lo ? " is less than the smallest allowed: set to " : " is more than the largest allowed: set to ") +
                                    num_text(lim, fmt), false, p, q);
                    } else {
                        set(r.value);
                    }
                }
            }
            g_edits.erase(it);
        }
    }
    if (o.step > 0) {
        ImGui::PushItemFlag(ImGuiItemFlags_ButtonRepeat, true);
        ImGui::SameLine(0, st.ItemInnerSpacing.x);
        if (ImGui::Button("-", {fh, fh})) { const double x = std::max(o.lo, *v - o.step); changed |= x != *v; *v = x; }
        ImGui::SameLine(0, st.ItemInnerSpacing.x);
        if (ImGui::Button("+", {fh, fh})) { const double x = std::min(o.hi, *v + o.step); changed |= x != *v; *v = x; }
        ImGui::PopItemFlag();
    }
    ImGui::PopID();
    std::string text = label;
    const size_t hash = text.find("##");
    if (hash != std::string::npos) text.resize(hash);
    if (!text.empty()) {
        ImGui::SameLine(0, st.ItemInnerSpacing.x);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text.c_str());
    }
    ImGui::EndGroup();
    dev_number(label, *v, p, q);
    return changed;
}

bool number_field_int(const char* label, int* v, const NumOpt& o) {
    double d = *v;
    if (!number_field(label, &d, "%.0f", o)) return false;
    const int n = (int)std::lround(std::clamp(d, -2e9, 2e9));
    if (std::fabs(d - n) > 1e-9 && !ImGui::IsItemActive())
        num_say(num_text(d, "%g") + " is not a whole number: used " + std::to_string(n), false, ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    const bool ch = n != *v;
    *v = n;
    return ch;
}

bool slider_number(const char* label, double* v, double lo, double hi, const char* fmt, const NumOpt& o, bool* done) {
    const ImGuiID id = ImGui::GetID(label);
    if (done) *done = false;
    if (g_slider_edit == id) {  // typing: the same number field in the slider's place
        NumOpt n = o;
        n.lo = lo;
        n.hi = hi;
        n.live = false;
        if (g_slider_focus) ImGui::SetKeyboardFocusHere();
        const bool ch = number_field(label, v, fmt, n);
        if (g_slider_focus) g_slider_focus = false;
        else if (!ImGui::IsItemActive()) g_slider_edit = 0;
        if (done) *done = ch;
        return ch;
    }
    float f = (float)*v;
    const std::string show = (o.prefix ? std::string(o.prefix) + " " : std::string()) + fmt + (o.unit ? std::string(" ") + o.unit : std::string());
    const bool ch = ImGui::SliderFloat(label, &f, (float)lo, (float)hi, show.c_str(), ImGuiSliderFlags_NoInput);
    if (ch) *v = std::atof(num_text(f, fmt).c_str());  // what the slider shows, not a longer number behind it
    if (done) *done = ImGui::IsItemDeactivatedAfterEdit();
    if (ImGui::IsItemHovered() && ((ImGui::GetIO().KeyCtrl && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) || ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))) {
        g_slider_edit = id;
        g_slider_focus = true;
    }
    return ch;
}

static std::string g_last_tip, g_last_tip_prev;
const std::string& last_tip() { return g_last_tip_prev; }
void tip_frame_reset() { g_last_tip_prev = g_last_tip; g_last_tip.clear(); }
void tip(const char* text) {
    if (text && *text && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort | ImGuiHoveredFlags_AllowWhenDisabled)) {
        g_last_tip = text;
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28);
        ImGui::TextUnformatted(text);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

bool icontains(const std::string& hay, const std::string& needle) {
    if (needle.empty()) return true;
    auto it = std::search(hay.begin(), hay.end(), needle.begin(), needle.end(),
                          [](char a, char b) { return std::tolower((unsigned char)a) == std::tolower((unsigned char)b); });
    return it != hay.end();
}

std::wstring widen(const std::string& s) {
    if (s.empty()) return {};
    int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
    std::wstring w(n, 0);
    MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), w.data(), n);
    return w;
}
std::string narrow(const std::wstring& w) {
    if (w.empty()) return {};
    int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), nullptr, 0, nullptr, nullptr);
    std::string s(n, 0);
    WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), s.data(), n, nullptr, nullptr);
    return s;
}
std::string file_dialog(bool save, const wchar_t* filter, const std::string& start, const wchar_t* def_ext) {
    wchar_t buf[MAX_PATH * 4] = {0};
    std::wstring init_dir;
    if (!start.empty()) {
        fs::path p = fs::path(widen(start));
        if (fs::is_directory(p)) init_dir = p.wstring();
        else {
            init_dir = p.parent_path().wstring();
            if (save) wcsncpy_s(buf, p.filename().wstring().c_str(), _TRUNCATE);
        }
    }
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof ofn;
    ofn.lpstrFilter = filter;
    ofn.lpstrFile = buf;
    ofn.nMaxFile = (DWORD)(sizeof buf / sizeof buf[0]);
    ofn.lpstrInitialDir = init_dir.empty() ? nullptr : init_dir.c_str();
    ofn.lpstrDefExt = def_ext;
    ofn.Flags = OFN_NOCHANGEDIR | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
    BOOL ok = save ? GetSaveFileNameW(&ofn) : GetOpenFileNameW(&ofn);
    return ok ? narrow(buf) : std::string();
}

// ---- icons: simple vector drawings in a unit box centred on c ---------------------------------------
void draw_icon(ImDrawList* dl, Icon ic, ImVec2 c, float s, ImU32 col) {
    const bool K = look_new();
    const float h = s * 0.5f, t = std::max(1.0f, s * (K ? 0.105f : 0.09f));
    const ImU32 body = (col & 0x00FFFFFF) | (((col >> 24) * 56 / 255) << 24);  // Kerf: the ones that mean something are filled
    auto P = [&](float x, float y) { return ImVec2{c.x + x * s, c.y + y * s}; };
    auto L = [&](float x0, float y0, float x1, float y1) { dl->AddLine(P(x0, y0), P(x1, y1), col, t); };
    switch (ic) {
        case Icon::Eye:
        case Icon::EyeOff: {
            const int n = 14;
            ImVec2 up[n + 1], dn[n + 1];
            for (int i = 0; i <= n; ++i) {
                const float u = -0.42f + 0.84f * i / n, y = 0.26f * std::cos(u / 0.42f * 1.5708f);
                up[i] = P(u, -y);
                dn[i] = P(u, y);
            }
            dl->AddPolyline(up, n + 1, col, 0, t);
            dl->AddPolyline(dn, n + 1, col, 0, t);
            dl->AddCircleFilled(c, s * 0.11f, col);
            if (ic == Icon::EyeOff) L(-0.4f, 0.38f, 0.4f, -0.38f);
            break;
        }
        case Icon::Trash:
            L(-0.34f, -0.26f, 0.34f, -0.26f);
            L(-0.1f, -0.34f, 0.1f, -0.34f);
            dl->AddRect(P(-0.26f, -0.2f), P(0.26f, 0.38f), col, s * 0.05f, 0, t);
            L(-0.09f, -0.08f, -0.09f, 0.26f);
            L(0.09f, -0.08f, 0.09f, 0.26f);
            break;
        case Icon::Pencil:
            if (K) {  // a solid one: end, body, point (two thin parallel lines at larger sizes read as "//")
                auto bar = [&](float a0, float a1) {  // along the diagonal, from a0 to a1
                    const float w = 0.078f;
                    dl->AddQuadFilled(P(a0 - w, -a0 - w), P(a0 + w, -a0 + w), P(a1 + w, -a1 + w), P(a1 - w, -a1 - w), col);
                };
                bar(0.33f, 0.24f);
                bar(0.18f, -0.18f);
                dl->AddTriangleFilled(P(-0.22f - 0.078f, 0.22f - 0.078f), P(-0.22f + 0.078f, 0.22f + 0.078f), P(-0.39f, 0.39f), col);
                break;
            }
            L(-0.3f, 0.3f, 0.25f, -0.25f);
            L(-0.2f, 0.36f, 0.33f, -0.17f);
            L(-0.3f, 0.3f, -0.36f, 0.38f);
            L(0.25f, -0.25f, 0.33f, -0.17f);
            break;
        case Icon::Plus: L(-0.34f, 0, 0.34f, 0); L(0, -0.34f, 0, 0.34f); break;
        case Icon::Close: L(-0.28f, -0.28f, 0.28f, 0.28f); L(-0.28f, 0.28f, 0.28f, -0.28f); break;
        case Icon::Check:
        case Icon::Ok: L(-0.32f, 0.02f, -0.1f, 0.26f); L(-0.1f, 0.26f, 0.34f, -0.28f); break;
        case Icon::Warn:
            if (K) dl->AddTriangleFilled(P(0, -0.4f), P(0.42f, 0.34f), P(-0.42f, 0.34f), body);
            dl->AddTriangle(P(0, -0.4f), P(0.42f, 0.34f), P(-0.42f, 0.34f), col, t);
            L(0, -0.12f, 0, 0.12f);
            dl->AddCircleFilled(P(0, 0.23f), s * 0.045f, col);
            break;
        case Icon::Error:
            if (K) dl->AddCircleFilled(c, h * 0.82f, body);
            dl->AddCircle(c, h * 0.82f, col, 0, t);
            L(-0.17f, -0.17f, 0.17f, 0.17f);
            L(-0.17f, 0.17f, 0.17f, -0.17f);
            break;
        case Icon::Info:
            dl->AddCircle(c, h * 0.82f, col, 0, t);
            L(0, -0.04f, 0, 0.22f);
            dl->AddCircleFilled(P(0, -0.17f), s * 0.045f, col);
            break;
        case Icon::Ruler:  // a ruler on its slant with three marks
            L(-0.40f, 0.20f, 0.20f, -0.40f);
            L(0.20f, -0.40f, 0.40f, -0.20f);
            L(0.40f, -0.20f, -0.20f, 0.40f);
            L(-0.20f, 0.40f, -0.40f, 0.20f);
            for (float k : {-0.22f, -0.06f, 0.10f}) L(k, -k - 0.20f, k + 0.10f, -k - 0.10f);
            break;
        case Icon::Search:
            dl->AddCircle(P(-0.08f, -0.08f), s * 0.26f, col, 0, t);
            L(0.12f, 0.12f, 0.36f, 0.36f);
            break;
        case Icon::Unchecked:
            dl->AddCircle(c, h * 0.82f, col, 0, t);
            L(-0.17f, 0, 0.17f, 0);
            break;
        case Icon::Model: {  // a relief: wavy top on a block
            ImVec2 w[9];
            for (int i = 0; i < 9; ++i) w[i] = P(-0.4f + 0.1f * i, -0.05f - 0.14f * std::sin(i * 0.9f));
            dl->AddPolyline(w, 9, col, 0, t);
            dl->AddRect(P(-0.4f, 0.05f), P(0.4f, 0.32f), col, 0, 0, t);
            break;
        }
        case Icon::Design:
            dl->AddCircle(P(-0.12f, -0.06f), s * 0.22f, col, 0, t);
            dl->AddRect(P(0.0f, 0.0f), P(0.38f, 0.36f), col, 0, 0, t);
            break;
        case Icon::Play: dl->AddTriangleFilled(P(-0.25f, -0.33f), P(0.33f, 0), P(-0.25f, 0.33f), col); break;
        case Icon::Pause:
            dl->AddRectFilled(P(-0.26f, -0.32f), P(-0.07f, 0.32f), col);
            dl->AddRectFilled(P(0.07f, -0.32f), P(0.26f, 0.32f), col);
            break;
        case Icon::Restart:
            dl->AddRectFilled(P(-0.34f, -0.3f), P(-0.24f, 0.3f), col);
            dl->AddTriangleFilled(P(0.3f, -0.3f), P(-0.18f, 0), P(0.3f, 0.3f), col);
            break;
        case Icon::End:
            dl->AddTriangleFilled(P(-0.3f, -0.3f), P(0.18f, 0), P(-0.3f, 0.3f), col);
            dl->AddRectFilled(P(0.24f, -0.3f), P(0.34f, 0.3f), col);
            break;
        case Icon::Star:
        case Icon::StarOn: {
            ImVec2 pts[10];
            for (int i = 0; i < 10; ++i) {
                const float a = -1.5708f + i * 0.6283f, r = (i % 2 ? 0.17f : 0.42f);
                pts[i] = P(r * std::cos(a), r * std::sin(a) + 0.03f);
            }
            if (ic == Icon::StarOn) dl->AddConcavePolyFilled(pts, 10, col);
            dl->AddPolyline(pts, 10, col, ImDrawFlags_Closed, t);
            break;
        }
        case Icon::Copy:
        case Icon::Duplicate:
            dl->AddRect(P(-0.34f, -0.34f), P(0.12f, 0.16f), col, s * 0.04f, 0, t);
            dl->AddRect(P(-0.12f, -0.12f), P(0.34f, 0.36f), col, s * 0.04f, 0, t);
            if (ic == Icon::Duplicate) { L(0.11f, 0.0f, 0.11f, 0.24f); L(-0.01f, 0.12f, 0.23f, 0.12f); }
            break;
        case Icon::Paste:
            dl->AddRect(P(-0.3f, -0.26f), P(0.3f, 0.38f), col, s * 0.04f, 0, t);
            dl->AddRectFilled(P(-0.12f, -0.36f), P(0.12f, -0.2f), col);
            break;
        case Icon::Import:
        case Icon::Export: {
            dl->AddRect(P(-0.36f, 0.0f), P(0.36f, 0.36f), col, 0, ImDrawFlags_RoundCornersNone, t);
            const float a = ic == Icon::Import ? 0.18f : -0.38f, b = ic == Icon::Import ? -0.38f : 0.18f;
            L(0, b, 0, a);
            L(-0.14f, a + (ic == Icon::Import ? -0.14f : 0.14f), 0, a);
            L(0.14f, a + (ic == Icon::Import ? -0.14f : 0.14f), 0, a);
            break;
        }
        case Icon::Folder:
            dl->AddRect(P(-0.38f, -0.2f), P(0.38f, 0.32f), col, s * 0.04f, 0, t);
            L(-0.38f, -0.2f, -0.3f, -0.32f);
            L(-0.3f, -0.32f, -0.05f, -0.32f);
            L(-0.05f, -0.32f, 0.02f, -0.2f);
            break;
        case Icon::Group:
            dl->AddRect(P(-0.38f, -0.2f), P(0.38f, 0.32f), col, s * 0.04f, 0, t);
            L(-0.38f, -0.2f, -0.3f, -0.32f);
            L(-0.3f, -0.32f, -0.05f, -0.32f);
            L(-0.05f, -0.32f, 0.02f, -0.2f);
            L(-0.14f, 0.06f, 0.14f, 0.06f);
            L(0, -0.08f, 0, 0.2f);
            break;
        case Icon::Box:
            dl->AddRect(P(-0.32f, -0.12f), P(0.2f, 0.36f), col, 0, 0, t);
            L(-0.32f, -0.12f, -0.14f, -0.34f);
            L(0.2f, -0.12f, 0.38f, -0.34f);
            L(-0.14f, -0.34f, 0.38f, -0.34f);
            L(0.38f, -0.34f, 0.38f, 0.14f);
            L(0.2f, 0.36f, 0.38f, 0.14f);
            break;
        case Icon::Sensor:
            dl->AddRect(P(-0.3f, -0.05f), P(0.3f, 0.36f), col, 0, 0, t);
            L(0, -0.05f, 0, -0.38f);
            L(-0.12f, -0.22f, 0, -0.38f);
            L(0.12f, -0.22f, 0, -0.38f);
            break;
        case Icon::Origin:
            L(-0.3f, 0.3f, 0.36f, 0.3f);
            L(-0.3f, 0.3f, -0.3f, -0.36f);
            L(-0.3f, 0.3f, 0.06f, -0.06f);
            dl->AddCircleFilled(P(-0.3f, 0.3f), s * 0.08f, col);
            break;
        case Icon::Paths: {
            ImVec2 z[6] = {P(-0.36f, -0.3f), P(0.36f, -0.3f), P(0.36f, 0), P(-0.36f, 0), P(-0.36f, 0.3f), P(0.36f, 0.3f)};
            dl->AddPolyline(z, 6, col, 0, t);
            break;
        }
        case Icon::Plunge:
            L(0, -0.38f, 0, 0.3f);
            L(-0.16f, 0.12f, 0, 0.3f);
            L(0.16f, 0.12f, 0, 0.3f);
            L(-0.3f, 0.36f, 0.3f, 0.36f);
            break;
        case Icon::Rapid:
            for (float x : {-0.34f, -0.08f, 0.18f}) L(x, 0, x + 0.14f, 0);
            L(0.2f, -0.16f, 0.38f, 0);
            L(0.2f, 0.16f, 0.38f, 0);
            break;
        case Icon::Frame:
            for (int sx : {-1, 1})
                for (int sy : {-1, 1}) {
                    L(sx * 0.36f, sy * 0.36f, sx * 0.16f, sy * 0.36f);
                    L(sx * 0.36f, sy * 0.36f, sx * 0.36f, sy * 0.16f);
                }
            dl->AddCircle(c, s * 0.1f, col, 0, t);
            break;
        case Icon::Carved: {
            ImVec2 w[7];
            for (int i = 0; i < 7; ++i) w[i] = P(-0.38f + 0.127f * i, (i == 0 || i == 6) ? -0.22f : 0.12f + 0.06f * std::sin(i * 1.3f));
            dl->AddPolyline(w, 7, col, 0, t);
            dl->AddRect(P(-0.38f, -0.22f), P(0.38f, 0.36f), col, 0, 0, t);
            break;
        }
        case Icon::Routes:
            dl->AddCircle(P(-0.24f, 0.22f), s * 0.1f, col, 0, t);
            dl->AddCircle(P(0.24f, -0.22f), s * 0.1f, col, 0, t);
            L(-0.16f, 0.14f, 0.16f, -0.14f);
            break;
        case Icon::Keyboard:
            dl->AddRect(P(-0.42f, -0.24f), P(0.42f, 0.26f), col, s * 0.05f, 0, t);
            for (int i = 0; i < 4; ++i) dl->AddRectFilled(P(-0.3f + 0.17f * i, -0.12f), P(-0.22f + 0.17f * i, -0.04f), col);
            L(-0.22f, 0.12f, 0.22f, 0.12f);
            break;
        case Icon::Tool:
        case Icon::Rough:
        case Icon::Finish:
        case Icon::Contour:
        case Icon::Pocket:
        case Icon::Drill:
        case Icon::Engrave:
        case Icon::Chamfer:
        case Icon::VCarve: {
            // a bit seen from the side + what it does
            if (ic == Icon::Tool || ic == Icon::Drill) {
                dl->AddRect(P(-0.08f, -0.42f), P(0.08f, -0.05f), col, 0, 0, t);
                dl->AddTriangleFilled(P(-0.1f, -0.05f), P(0.1f, -0.05f), P(0, 0.4f * (ic == Icon::Drill ? 1.0f : 0.6f)), col);
                if (ic == Icon::Drill) L(-0.32f, 0.16f, 0.32f, 0.16f);
            } else if (ic == Icon::Rough) {
                for (int k = 0; k < 3; ++k) L(-0.38f + k * 0.08f, -0.24f + k * 0.2f, 0.38f - k * 0.08f, -0.24f + k * 0.2f);
            } else if (ic == Icon::Finish) {
                ImVec2 w[9];
                for (int i = 0; i < 9; ++i) w[i] = P(-0.4f + 0.1f * i, 0.05f - 0.22f * std::sin(i * 0.39f));
                dl->AddPolyline(w, 9, col, 0, t);
                for (int i = 0; i < 4; ++i) L(-0.3f + 0.2f * i, 0.18f, -0.3f + 0.2f * i, 0.34f);
            } else if (ic == Icon::Contour) {
                dl->AddRect(P(-0.26f, -0.26f), P(0.26f, 0.26f), col, s * 0.08f, 0, t);
                dl->AddRect(P(-0.38f, -0.38f), P(0.38f, 0.38f), col, s * 0.12f, 0, t * 0.7f);
            } else if (ic == Icon::Pocket) {
                dl->AddRect(P(-0.34f, -0.3f), P(0.34f, 0.3f), col, 0, 0, t);
                for (int k = 0; k < 3; ++k) L(-0.24f, -0.16f + k * 0.16f, 0.24f, -0.16f + k * 0.16f);
            } else if (ic == Icon::Engrave) {
                ImVec2 w[6] = {P(-0.36f, 0.2f), P(-0.2f, -0.24f), P(-0.04f, 0.2f), P(0.12f, -0.24f), P(0.28f, 0.2f), P(0.38f, -0.1f)};
                dl->AddPolyline(w, 6, col, 0, t);
            } else {  // chamfer / v-carve: a V groove
                L(-0.38f, -0.2f, -0.12f, -0.2f);
                L(-0.12f, -0.2f, 0, 0.26f);
                L(0, 0.26f, 0.12f, -0.2f);
                L(0.12f, -0.2f, 0.38f, -0.2f);
                if (ic == Icon::VCarve) L(-0.06f, -0.36f, 0.06f, -0.36f);
            }
            break;
        }
    }
}

bool icon_button(const char* id, Icon ic, const char* tooltip, bool active, float size) {
    const float sz = size > 0 ? size : ImGui::GetFrameHeight();
    if (active) {
        ImGui::PushStyleColor(ImGuiCol_Button, kAccent);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, kAccentHi);
    }
    const bool r = ImGui::Button(id, {sz, sz});
    if (active) ImGui::PopStyleColor(2);
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    const bool dis = ImGui::GetItemFlags() & ImGuiItemFlags_Disabled;
    draw_icon(ImGui::GetWindowDrawList(), ic, {(a.x + b.x) / 2, (a.y + b.y) / 2}, sz * 0.62f,
              active && !dis && look_new() ? kerf().ink : ImGui::GetColorU32(dis ? ImGuiCol_TextDisabled : ImGuiCol_Text));
    tip(tooltip);
    return r;
}

void icon_inline(Icon ic, ImU32 col) {
    const float s = ImGui::GetTextLineHeight();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::Dummy({s, s});
    // new look: level with the words that follow it in a row of buttons and fields (Classic draws it at the top of the row)
    const float dy = look_new() ? ImGui::GetCurrentWindow()->DC.PrevLineTextBaseOffset : 0.0f;
    draw_icon(ImGui::GetWindowDrawList(), ic, {p.x + s / 2, p.y + dy + s / 2}, s * 0.9f, col);
    ImGui::SameLine();
}

// ---- remembered prefs -----------------------------------------------------------------------------
static std::map<std::string, std::string>& prefs() {
    static std::map<std::string, std::string> m;
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        const char* ad = std::getenv("APPDATA");
        std::ifstream f(std::string(ad ? ad : ".") + "/Burin/ui_prefs.txt");
        std::string line;
        while (std::getline(f, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            const auto eq = line.find('=');
            if (eq != std::string::npos) m[line.substr(0, eq)] = line.substr(eq + 1);
        }
    }
    return m;
}
static void save_prefs() {
    const char* ad = std::getenv("APPDATA");
    const fs::path dir = fs::path(ad ? ad : ".") / "Burin";
    std::error_code ec;
    fs::create_directories(dir, ec);
    std::ofstream f(dir / "ui_prefs.txt");
    for (auto& kv : prefs()) f << kv.first << "=" << kv.second << "\n";
}
bool pref_bool(const std::string& key, bool def) {
    auto& m = prefs();
    auto it = m.find(key);
    return it == m.end() ? def : it->second == "1";
}
void set_pref_bool(const std::string& key, bool v) {
    prefs()[key] = v ? "1" : "0";
    save_prefs();
}
std::string pref_str(const std::string& key, const std::string& def) {
    auto& m = prefs();
    auto it = m.find(key);
    return it == m.end() ? def : it->second;
}
void set_pref_str(const std::string& key, const std::string& v) {
    prefs()[key] = v;
    save_prefs();
}

static std::map<std::string, std::pair<ImVec2, int>>& dev_rects() {
    static std::map<std::string, std::pair<ImVec2, int>> m;
    return m;
}
void dev_rect(const std::string& name) {
    static const bool on = std::getenv("BURIN_DUMP_UI") != nullptr;
    if (!on) return;
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    std::string key = name;
    for (char& c : key) if (c == ' ') c = '_';  // the dump is split on spaces
    dev_rects()[key] = {{(a.x + b.x) / 2, (a.y + b.y) / 2}, ImGui::GetFrameCount()};
}
// dev: every number field on screen reports where it is and what it holds ("w:nf_ID=x,y nv_ID=value"): the sweep of the number-field check
static std::map<std::string, std::pair<double, int>> g_dev_numbers;
void dev_number(const char* label, double v, ImVec2 a, ImVec2 b) {
    static const bool on = std::getenv("BURIN_DUMP_UI") != nullptr;
    if (!on) return;
    std::string id;
    for (const char* c = label; *c; ++c)
        if (std::isalnum((unsigned char)*c)) id += *c;
    const std::string base = id;
    for (int k = 2; g_dev_numbers.count(id) && g_dev_numbers[id].second == ImGui::GetFrameCount(); ++k) id = base + "." + std::to_string(k);
    g_dev_numbers[id] = {v, ImGui::GetFrameCount()};
    if (ImGui::IsItemVisible() && !(ImGui::GetItemFlags() & ImGuiItemFlags_Disabled))
        dev_rects()["nf_" + id] = {{(a.x + b.x) / 2, (a.y + b.y) / 2}, ImGui::GetFrameCount()};
}

std::string dev_rects_text() {
    std::string s;
    char b[200];
    for (auto& kv : dev_rects()) {
        if (kv.second.second < ImGui::GetFrameCount() - 1) continue;  // only items drawn in the last frame
        std::snprintf(b, sizeof b, " w:%s=%.0f,%.0f", kv.first.c_str(), kv.second.first.x, kv.second.first.y);
        s += b;
    }
    for (auto& kv : g_dev_numbers) {
        if (kv.second.second < ImGui::GetFrameCount() - 1) continue;
        std::snprintf(b, sizeof b, " nv_%s=%.6g", kv.first.c_str(), kv.second.first);
        s += b;
    }
    return s;
}

bool more_section(const char* label, const char* key, bool def_open) {
    if (jump_wants(key) && !pref_bool(key, def_open)) set_pref_bool(key, true);  // a search jump into this section opens it
    const bool was = pref_bool(key, def_open);
    ImGui::SetNextItemOpen(was, ImGuiCond_Always);
    ImGui::PushStyleColor(ImGuiCol_Header, ImVec4{0, 0, 0, 0});
    const bool now = ImGui::CollapsingHeader(label);
    ImGui::PopStyleColor();
    if (now != was) set_pref_bool(key, now);
    return now;
}

// ---- jump targets ------------------------------------------------------------------------
namespace {
std::string g_jump;          // pending jump target (anchor key, or a section key it lives in)
std::vector<std::string> g_jump_sections;
int g_jump_frames = 0;       // frames left to find the anchor
std::string g_flash_key;
ImVec2 g_flash_a, g_flash_b;
double g_flash_until = 0;
}  // namespace

void request_jump(const std::string& key) {
    // "anchor|section1|section2": the anchor and the folded sections it sits in
    g_jump_sections.clear();
    size_t p = 0;
    std::vector<std::string> parts;
    while (true) {
        const size_t q = key.find('|', p);
        parts.push_back(key.substr(p, q == std::string::npos ? std::string::npos : q - p));
        if (q == std::string::npos) break;
        p = q + 1;
    }
    g_jump = parts[0];
    for (size_t i = 1; i < parts.size(); ++i) g_jump_sections.push_back(parts[i]);
    g_jump_frames = 90;
    g_flash_key.clear();
}
bool jump_wants(const std::string& key) {
    if (g_jump_frames <= 0) return false;
    if (key == g_jump) return true;
    for (auto& s : g_jump_sections)
        if (s == key) return true;
    return false;
}
const std::string& jump_target() { return g_jump; }
const std::string& flash_key() { return g_flash_key; }

static std::map<std::string, std::pair<ImVec4, int>>& anchor_rects() {
    static std::map<std::string, std::pair<ImVec4, int>> m;
    return m;
}
bool anchor_rect(const std::string& key, ImVec2& a, ImVec2& b) {
    auto it = anchor_rects().find(key);
    if (it == anchor_rects().end() || it->second.second < ImGui::GetFrameCount() - 2) return false;
    a = {it->second.first.x, it->second.first.y};
    b = {it->second.first.z, it->second.first.w};
    return true;
}
void anchor(const char* key) {
    {
        const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        anchor_rects()[key] = {ImVec4{a.x, a.y, b.x, b.y}, ImGui::GetFrameCount()};
        dev_rect(std::string("a:") + key);
    }
    if (g_jump_frames > 0 && g_jump == key) {
        ImGui::SetScrollHereY(0.35f);
        g_flash_key = key;
        g_flash_until = ImGui::GetTime() + 1.8;
        g_jump_frames = std::min(g_jump_frames, 3);  // a few more frames for the scroll to land, then done
    }
    if (!g_flash_key.empty() && g_flash_key == key) {
        g_flash_a = ImGui::GetItemRectMin();
        g_flash_b = ImGui::GetItemRectMax();
    }
}

void draw_jump_flash() {
    if (g_jump_frames > 0 && --g_jump_frames == 0) { g_jump.clear(); g_jump_sections.clear(); }
    if (g_flash_key.empty()) return;
    const double now = ImGui::GetTime();
    if (now > g_flash_until) { g_flash_key.clear(); return; }
    const float t = (float)(g_flash_until - now) / 1.8f;
    const float pulse = 0.55f + 0.45f * std::sin((float)now * 9.0f);
    ImU32 col = g_pal.flash;
    const int a = (int)(255 * std::min(1.0f, t * 2) * pulse);
    col = (col & 0x00FFFFFF) | ((ImU32)a << 24);
    const float pad = 4 * g_scale;
    if (look_new()) {
        const ImVec2 A{g_flash_a.x - pad, g_flash_a.y - pad}, B{g_flash_b.x + pad, g_flash_b.y + pad};
        const float grow = motion_on() ? 10 * g_scale * std::max(0.0f, (t - 0.88f) / 0.12f) : 0.0f;  // closes in on the control in the first 0.2 s
        ImGui::GetForegroundDrawList()->AddRect(A, B, pal().light ? IM_COL32(20, 34, 58, 255) : IM_COL32(12, 18, 30, 255), kMilled * g_scale, 0, 6 * g_scale);
        coat_rect(ImGui::GetForegroundDrawList(), {A.x - grow, A.y - grow}, {B.x + grow, B.y + grow}, kMilled * g_scale, 3 * g_scale, motion_on() ? (float)now * 0.5f : 0.0f);
        return;
    }
    ImGui::GetForegroundDrawList()->AddRect({g_flash_a.x - pad, g_flash_a.y - pad}, {g_flash_b.x + pad, g_flash_b.y + pad}, col, 6 * g_scale, 0,
                                            3 * g_scale);
}

void why_off(bool off, const std::string& name, const std::string& why) {
    if (!off) return;
    dev_rect("dis:" + name);
    tip(why.c_str());
}

void help_marker(const char* text) {
    ImGui::SameLine();
    ImGui::TextDisabled("(?)");
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 26);
        ImGui::TextUnformatted(text);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

// ---- WCAG contrast of the palette (dev check, tools/dev/check_contrast.py reads this) ----------------------
static double lin(double c) { return c <= 0.03928 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4); }
static double lum(ImVec4 c) { return 0.2126 * lin(c.x) + 0.7152 * lin(c.y) + 0.0722 * lin(c.z); }
static double contrast(ImVec4 a, ImVec4 b) {
    double la = lum(a), lb = lum(b);
    if (la < lb) std::swap(la, lb);
    return (la + 0.05) / (lb + 0.05);
}
std::string palette_dump() {
    std::string out;
    const std::string keep = pref_str("theme", "dark");
    for (const char* t : {"dark", "light"}) {
        prefs()["theme"] = t;
        apply_style();
        const ImVec4* c = ImGui::GetStyle().Colors;
        const Palette& p = g_pal;
        auto f4 = [](ImU32 u) { return ImGui::ColorConvertU32ToFloat4(u); };
        auto v3 = [](const float* f) { return ImVec4{f[0], f[1], f[2], 1}; };
        struct Pair { const char* what; ImVec4 fg, bg; double need; };
        const Pair pairs[] = {
            {"text on panel", c[ImGuiCol_Text], c[ImGuiCol_WindowBg], 4.5},
            {"text on popup", c[ImGuiCol_Text], c[ImGuiCol_PopupBg], 4.5},
            {"text on button", c[ImGuiCol_Text], c[ImGuiCol_Button], 4.5},
            {"text on field", c[ImGuiCol_Text], c[ImGuiCol_FrameBg], 4.5},
            {"text on section (child)", c[ImGuiCol_Text], c[ImGuiCol_ChildBg], 4.5},
            {"hint text on panel", c[ImGuiCol_TextDisabled], c[ImGuiCol_WindowBg], 4.5},
            {"hint text on section", c[ImGuiCol_TextDisabled], c[ImGuiCol_ChildBg], 4.5},
            {"ok text on panel", kOk, c[ImGuiCol_WindowBg], 4.5},
            {"warning text on panel", kWarn, c[ImGuiCol_WindowBg], 4.5},
            {"problem text on panel", kBad, c[ImGuiCol_WindowBg], 4.5},
            {"text on accent button", f4(p.on_accent), kAccent, 4.5},
            {"text on the 3D view", f4(p.view_text), v3(p.view_bg), 4.5},
            {"label on a view pill", f4(p.pill_text), f4(p.pill_bg), 4.5},
            {"bed map text", f4(p.map_text), f4(p.map_bg), 4.5},
            {"bit drawing lines", f4(p.draw_line), v3(p.lib_view_bg), 3.0},
            {"bit drawing dimensions", f4(p.draw_dim), c[ImGuiCol_ChildBg], 3.0},
            {"bit drawing text", f4(p.draw_text), c[ImGuiCol_ChildBg], 4.5},
            {"search highlight on panel", f4(p.flash), c[ImGuiCol_WindowBg], 3.0},
        };
        std::vector<Pair> all(std::begin(pairs), std::end(pairs));
        if (look_new()) {
            const Kerf& k = kerf();
            const Pair more[] = {
                {"hint text on button", c[ImGuiCol_TextDisabled], c[ImGuiCol_Button], 4.5},
                {"hint text in a pocket", c[ImGuiCol_TextDisabled], c[ImGuiCol_FrameBg], 4.5},
                {"ok text on section", kOk, c[ImGuiCol_ChildBg], 4.5},
                {"warning text on section", kWarn, c[ImGuiCol_ChildBg], 4.5},
                {"problem text on section", kBad, c[ImGuiCol_ChildBg], 4.5},
                {"ink on lit maple", f4(k.ink), kAccentHi, 4.5},
                {"ink on pressed maple", f4(k.ink), kAccentLo, 4.5},
                {"maple as text on panel", f4(k.link), c[ImGuiCol_WindowBg], 4.5},
                {"step band text, navy end", f4(k.band_text), f4(k.ground0), 4.5},
                {"step band text, teal end", f4(k.band_text), f4(k.ground1), 4.5},
                {"step band second text, teal end", f4(k.band_dim), f4(k.ground1), 4.5},
                {"text on the view's other end", f4(p.view_text), f4(k.view0), 4.5},
                {"maple board against the panel (its edge in light)", light_now() ? f4(k.maple_edge) : kAccent, c[ImGuiCol_WindowBg], 3.0},
                {"coating, violet, on a pocket", f4(k.coat[1]), c[ImGuiCol_FrameBg], 3.0},
                {"coating, blue, on a pocket", f4(k.coat[2]), c[ImGuiCol_FrameBg], 3.0},
            };
            all.insert(all.end(), std::begin(more), std::end(more));
        }
        for (auto& q : all) {
            char b[200];
            const double r = contrast(q.fg, q.bg);
            std::snprintf(b, sizeof b, "%s\t%s\t%.2f\t%.1f\t%s\n", t, q.what, r, q.need, r + 1e-9 >= q.need ? "pass" : "FAIL");
            out += b;
        }
    }
    prefs()["theme"] = keep;
    apply_style();
    return out;
}

}  // namespace z1app
