#include "look.hpp"

#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>

#include "imgui_internal.h"  // the vertices just added (coating), GImGuiFrameHook
#include "ui_common.hpp"

extern bool (*GImGuiFrameHook)(ImDrawList*, const ImVec2&, const ImVec2&, ImU32, bool, float);  // third_party/imgui/imgui.cpp
extern bool (*GImGuiFrameBorderHook)(ImDrawList*, const ImVec2&, const ImVec2&, float);

namespace z1app {

ImFont* g_slab = nullptr;
namespace {
Kerf g_k;
constexpr ImU32 rgb(unsigned hex, unsigned a = 255) { return IM_COL32((hex >> 16) & 255, (hex >> 8) & 255, hex & 255, a); }
ImU32 fade(ImU32 c, float a) { return (c & 0x00FFFFFF) | ((ImU32)std::lround(std::clamp(a, 0.0f, 1.0f) * ((c >> 24) & 255)) << 24); }
ImU32 mix(ImU32 a, ImU32 b, float t) {
    auto ch = [&](int s) { return (ImU32)std::lround(((a >> s) & 255) + (((float)((b >> s) & 255)) - ((a >> s) & 255)) * t) << s; };
    return ch(0) | ch(8) | ch(16) | ch(24);
}
bool same_rgb(ImU32 a, const ImVec4& c) { return (a & 0x00FFFFFF) == (ImGui::ColorConvertFloat4ToU32(c) & 0x00FFFFFF); }
}  // namespace

bool look_new() {
    static const char* env = std::getenv("BURIN_LOOK");  // the suites run under both looks without touching the saved choice
    if (env && *env) return std::string(env) != "classic";
    return pref_str("look", "new") != "classic";
}
void set_look_new(bool on) {
    set_pref_str("look", on ? "new" : "classic");
    request_style();
}
bool reduce_motion_pref() { return pref_bool("reduce_motion", false); }
void set_reduce_motion(bool on) { set_pref_bool("reduce_motion", on); }
bool motion_on() {
    static const bool still = std::getenv("BURIN_SCREENSHOT") != nullptr;  // self-test shots: nothing half-way
    if (still) return false;
    static double checked = -10;
    static BOOL anim = TRUE;
    if (const double now = ImGui::GetTime(); now - checked > 2) {
        checked = now;
        SystemParametersInfoW(SPI_GETCLIENTAREAANIMATION, 0, &anim, 0);
    }
    return anim && !reduce_motion_pref();
}

const Kerf& kerf() { return g_k; }

void kerf_apply(bool light) {
    GImGuiFrameHook = look_new() ? kerf_frame : nullptr;
    GImGuiFrameBorderHook = look_new() ? kerf_frame_border : nullptr;
    Kerf& k = g_k;
    k.ground0 = rgb(0x1a2440);
    k.ground1 = rgb(0x1c4650);
    k.band_text = rgb(0xece8df);
    k.band_dim = rgb(0xa9bac4);
    k.ink = rgb(0x25170b);
    if (!light) {
        k.view0 = rgb(0x1b2740); k.view1 = rgb(0x1d4650);
        k.face = rgb(0x2a3950); k.face_hi = rgb(0x384a65); k.edge = rgb(0x0e1522);
        k.maple = rgb(0xe2bc85); k.maple_hi = rgb(0xf0d0a0); k.maple_lo = rgb(0xc79a60); k.maple_edge = rgb(0x966a3a);
        k.pocket = rgb(0x0f1726); k.shade = rgb(0x050910, 190); k.lit = rgb(0x4a5f7d, 150);
        k.line = rgb(0x33445e); k.link = rgb(0xe2bc85);
        k.coat = {rgb(0xd8b45c), rgb(0xa56cc8), rgb(0x4f86d8), rgb(0x48b8a8)};
    } else {
        k.view0 = rgb(0xe8eef0); k.view1 = rgb(0xc3d6d9);
        k.face = rgb(0xfbfcfc); k.face_hi = rgb(0xffffff); k.edge = rgb(0xa9babf);
        k.maple = rgb(0xdcae72); k.maple_hi = rgb(0xe9c48f); k.maple_lo = rgb(0xc08e50); k.maple_edge = rgb(0x7d5228);
        k.pocket = rgb(0xd9e2e4); k.shade = rgb(0x5c7480, 120); k.lit = rgb(0xffffff, 230);
        k.line = rgb(0xb3c2c7); k.link = rgb(0x7d4b19);
        k.coat = {rgb(0xb98d2c), rgb(0x8a4fb0), rgb(0x2f66b8), rgb(0x24897b)};
    }
}

void board(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 face, ImU32 edge, bool pressed, float thick) {
    const float t = thick * g_scale, r = kSawn * g_scale;
    if (!pressed) dl->AddRectFilled({a.x, a.y + r}, {b.x, b.y + t}, edge, r);
    dl->AddRectFilled(a, b, face, r);
    if (!pressed && b.y - a.y > 8 * g_scale) dl->AddLine({a.x + r, a.y + 0.5f}, {b.x - r, a.y + 0.5f}, fade(IM_COL32_WHITE, ((face >> 24) / 255.0f) * (pal().light ? 0.55f : 0.13f)), 1);
}

void maple_board(ImDrawList* dl, ImVec2 a, ImVec2 b, bool hovered, bool pressed, float thick) {
    const Kerf& k = g_k;
    board(dl, a, b, pressed ? k.maple_lo : hovered ? k.maple_hi : k.maple, k.maple_edge, pressed, thick);
    const float h = b.y - a.y, w = b.x - a.x;
    if (h < 26 * g_scale || w < 90 * g_scale) return;
    // the grain of this board: long, nearly parallel lines, the same every time for the same place
    dl->PushClipRect(a, b, true);
    const float seed = a.x * 0.013f + w * 0.007f;
    const int n = std::max(3, (int)(h / (7 * g_scale)));
    const ImU32 c = fade(k.maple_edge, pressed ? 0.20f : 0.16f);
    for (int i = 0; i < n; ++i) {
        const int steps = 14;
        ImVec2 p[steps + 1];
        const float y = a.y + h * (i + 0.65f) / n;
        for (int s = 0; s <= steps; ++s) {
            const float t = (float)s / steps;
            p[s] = {a.x + t * w, y + g_scale * (1.6f * std::sin(seed + t * 5.1f + i * 0.45f) + 0.8f * std::sin(seed * 2.3f + t * 11.0f - i * 0.3f))};
        }
        dl->AddPolyline(p, steps + 1, c, 0, 1.0f * g_scale);
    }
    dl->PopClipRect();
}

void pocket(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 floor, float radius) {
    const float h = b.y - a.y, w = b.x - a.x, r = std::min({radius * g_scale, h * 0.5f, w * 0.5f});
    const float alpha = ((floor >> 24) & 255) / 255.0f;
    dl->AddRectFilled({a.x, a.y + 1}, {b.x, b.y + 1}, fade(g_k.lit, alpha), r);  // the lower rim catches the light
    dl->AddRectFilled(a, b, floor, r);
    if (h < 6 * g_scale) return;
    // the wall at the top is in shadow, and throws it on the floor
    const ImU32 s0 = fade(g_k.shade, alpha), s1 = fade(g_k.shade, 0);
    dl->AddRectFilledMultiColor({a.x + r * 0.45f, a.y + 1}, {b.x - r * 0.45f, a.y + std::min(5 * g_scale, h * 0.3f)}, s0, s0, s1, s1);
    dl->AddRect(a, b, fade(g_k.shade, alpha * 0.8f), r, 0, 1);
}

void groove(ImDrawList* dl, ImVec2 a, float x1) {
    if (x1 - a.x < 6 * g_scale) return;
    const float y = std::floor(a.y) + 0.5f;
    dl->AddLine({a.x, y}, {x1, y}, g_k.shade, 1);
    dl->AddLine({a.x, y + 1}, {x1, y + 1}, g_k.lit, 1);
}

void hazard(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 col) {
    dl->PushClipRect(a, b, true);
    dl->AddRectFilled(a, b, fade(col, pal().light ? 0.25f : 0.22f));
    const float h = b.y - a.y, w = b.x - a.x, step = 11 * g_scale;
    for (float y = a.y - w; y < a.y + h + step; y += step) {
        const ImVec2 q[4] = {{a.x, y + w}, {b.x, y}, {b.x, y + step * 0.5f}, {a.x, y + w + step * 0.5f}};
        dl->AddConvexPolyFilled(q, 4, col);
    }
    dl->PopClipRect();
}

ImU32 coat_at(float t, float alpha) {
    t = (t - std::floor(t)) * 4;
    const int i = (int)t % 4;
    return fade(mix(g_k.coat[i], g_k.coat[(i + 1) % 4], t - std::floor(t)), alpha);
}

namespace {
// paint the vertices added since `from` with the coating along x; the anti-aliasing's alpha stays
void coat_vertices(ImDrawList* dl, int from, float x0, float x1, float phase) {
    const float w = std::max(1.0f, x1 - x0);
    for (int i = from; i < dl->VtxBuffer.Size; ++i) {
        ImDrawVert& v = dl->VtxBuffer[i];
        const ImU32 al = v.col & IM_COL32_A_MASK;
        v.col = (coat_at((v.pos.x - x0) / w * 0.85f + phase) & ~IM_COL32_A_MASK) | al;
    }
}
}  // namespace

void coat_fill(ImDrawList* dl, ImVec2 a, ImVec2 b, float radius, float phase) {
    // several pieces, so the four colours have vertices to sit on
    const int n = std::max(1, (int)((b.x - a.x) / (14 * g_scale)));
    const int from = dl->VtxBuffer.Size;
    for (int i = 0; i < n; ++i) {
        const float x0 = a.x + (b.x - a.x) * i / n, x1 = a.x + (b.x - a.x) * (i + 1) / n;
        const ImDrawFlags f = n == 1 ? ImDrawFlags_RoundCornersAll : i == 0 ? ImDrawFlags_RoundCornersLeft : i == n - 1 ? ImDrawFlags_RoundCornersRight : ImDrawFlags_RoundCornersNone;
        dl->AddRectFilled({x0, a.y}, {x1, b.y}, IM_COL32_WHITE, radius, f);
    }
    coat_vertices(dl, from, a.x, b.x, phase);
}

void coat_rect(ImDrawList* dl, ImVec2 a, ImVec2 b, float radius, float thick, float phase) {
    const int from = dl->VtxBuffer.Size;
    dl->PathClear();
    // corners, with points along the long sides
    const float r = std::min({radius, (b.x - a.x) / 2, (b.y - a.y) / 2});
    const int n = std::max(2, (int)((b.x - a.x) / (16 * g_scale)));
    dl->PathArcTo({a.x + r, a.y + r}, r, IM_PI, IM_PI * 1.5f);
    for (int i = 1; i < n; ++i) dl->PathLineTo({a.x + r + (b.x - a.x - 2 * r) * i / n, a.y});
    dl->PathArcTo({b.x - r, a.y + r}, r, IM_PI * 1.5f, IM_PI * 2);
    dl->PathArcTo({b.x - r, b.y - r}, r, 0, IM_PI * 0.5f);
    for (int i = 1; i < n; ++i) dl->PathLineTo({b.x - r - (b.x - a.x - 2 * r) * i / n, b.y});
    dl->PathArcTo({a.x + r, b.y - r}, r, IM_PI * 0.5f, IM_PI);
    dl->PathStroke(IM_COL32_WHITE, ImDrawFlags_Closed, thick);
    coat_vertices(dl, from, a.x, b.x, phase);
}

void busy_ring(float phase) {
    const float s = ImGui::GetTextLineHeight();
    const ImVec2 p = ImGui::GetCursorScreenPos(), c{p.x + s / 2, p.y + s / 2};
    ImGui::Dummy({s, s});
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const int n = 24;
    const float r = s * 0.36f, turn = 6.2831853f;
    for (int i = 0; i < n - 5; ++i) {  // open at one place, like a cutter's path that is still being made
        const float a0 = turn * (phase + i / (float)n), a1 = turn * (phase + (i + 1.15f) / n);
        dl->AddLine({c.x + r * std::cos(a0), c.y + r * std::sin(a0)}, {c.x + r * std::cos(a1), c.y + r * std::sin(a1)}, coat_at(i / (float)n), 2.2f * g_scale);
    }
    ImGui::SameLine();
}

void ground(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 c0, ImU32 c1) {
    const ImU32 m = mix(c0, c1, 0.5f);
    dl->AddRectFilledMultiColor(a, b, c0, m, c1, m);
}

void drop_shadow(ImDrawList* dl, ImVec2 a, ImVec2 b, float size, float alpha) {
    dl->PushClipRectFullScreen();
    const int n = 6;
    for (int i = 0; i < n; ++i) {  // rings only: nothing is drawn under the card
        const float d = size * g_scale * (i + 0.5f) / n, t = size * g_scale / n + 0.5f;
        dl->AddRect({a.x - d, a.y - d + 2 * g_scale}, {b.x + d, b.y + d + 2 * g_scale}, fade(IM_COL32(4, 8, 16, 255), alpha * (1 - (i + 0.5f) / n) * (pal().light ? 0.45f : 0.8f)),
                    kSawn * g_scale + d, 0, t);
    }
    dl->PopClipRect();
}

void slab(ImDrawList* dl, ImVec2 p, float size, ImU32 col, const char* text) {
    dl->AddText(g_slab ? g_slab : ImGui::GetFont(), size * g_scale, p, col, text);
}

ImU32 mix_col(ImU32 a, ImU32 b, float t) { return mix(a, b, t); }

void kerf_window() {
    if (!look_new()) return;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 a = ImGui::GetWindowPos(), b{a.x + ImGui::GetWindowWidth(), a.y + ImGui::GetWindowHeight()};
    drop_shadow(dl, a, b, 16, 0.55f);
    dl->PushClipRectFullScreen();
    const float r = kSawn * g_scale;
    dl->AddRectFilled({a.x + r * 0.5f, b.y}, {b.x - r * 0.5f, b.y + 3 * g_scale}, g_k.edge, r, ImDrawFlags_RoundCornersBottom);
    dl->AddRect(a, b, g_k.line, r);
    dl->PopClipRect();
}

void v_bit(ImDrawList* dl, ImVec2 tip, float h) {
    const float cone = h * 0.42f, r = h * 0.26f, x = tip.x, y0 = tip.y - h, y1 = tip.y - cone;
    dl->AddRectFilledMultiColor({x - r, y0}, {x, y1}, IM_COL32(112, 124, 140, 255), IM_COL32(236, 241, 246, 255), IM_COL32(236, 241, 246, 255), IM_COL32(112, 124, 140, 255));
    dl->AddRectFilledMultiColor({x, y0}, {x + r, y1}, IM_COL32(236, 241, 246, 255), IM_COL32(112, 124, 140, 255), IM_COL32(112, 124, 140, 255), IM_COL32(236, 241, 246, 255));
    const int n = 6;
    for (int i = 0; i < n; ++i) {  // the coating, in bands up the cone
        const float t0 = (float)i / n, t1 = (float)(i + 1) / n;
        const ImVec2 q[4] = {{x - r * t0, tip.y - cone * t0}, {x + r * t0, tip.y - cone * t0}, {x + r * t1, tip.y - cone * t1}, {x - r * t1, tip.y - cone * t1}};
        dl->AddConvexPolyFilled(q, 4, coat_at(0.98f - t0 * 0.9f));
    }
    const ImVec2 o[5] = {{x - r, y0}, {x + r, y0}, {x + r, y1}, tip, {x - r, y1}};
    dl->AddPolyline(o, 5, IM_COL32(10, 16, 28, 255), ImDrawFlags_Closed, 1.0f * g_scale);
}

bool input_waiting() { return GImGui && GImGui->InputEventsQueue.Size > 0; }

float glide(const char* key, float target, float seconds) {
    struct G { float from, to, now; double t0; };
    static std::map<std::string, G> m;
    const double t = ImGui::GetTime();
    auto it = m.find(key);
    if (it == m.end() || !motion_on()) {
        m[key] = {target, target, target, t};
        return target;
    }
    G& g = it->second;
    if (g.to != target) { g.from = g.now; g.to = target; g.t0 = t; }
    const float u = std::clamp((float)((t - g.t0) / std::max(0.01f, seconds)), 0.0f, 1.0f), e = 1 - (1 - u) * (1 - u) * (1 - u);
    g.now = u >= 1 ? g.to : g.from + (g.to - g.from) * e;
    return g.now;
}

bool kerf_frame(ImDrawList* dl, const ImVec2& a, const ImVec2& b, ImU32 fill, bool borders, float) {
    if (!look_new()) return false;
    const ImVec4* c = ImGui::GetStyle().Colors;
    if (((fill >> 24) & 255) == 0) return true;
    const ImGuiContext& g = *GImGui;
    const bool nav = g.NavCursorVisible && g.NavId && g.NavId == g.LastItemData.ID;
    const float alpha = ((fill >> 24) & 255) / 255.0f;
    if (same_rgb(fill, kAccent) || same_rgb(fill, kAccentHi) || same_rgb(fill, kAccentLo)) {
        if (alpha > 0.99f) maple_board(dl, a, b, same_rgb(fill, kAccentHi), same_rgb(fill, kAccentLo), b.y - a.y > 32 * g_scale ? 4.0f : 3.0f);
        else board(dl, a, b, fill, fade(g_k.maple_edge, alpha), false, 2);  // switched off: still a board, no grain
    } else if (same_rgb(fill, c[ImGuiCol_Button]) || same_rgb(fill, c[ImGuiCol_ButtonHovered])) board(dl, a, b, fill, fade(g_k.edge, alpha));
    else if (same_rgb(fill, c[ImGuiCol_ButtonActive])) board(dl, a, b, fill, g_k.edge, true);
    else if (same_rgb(fill, c[ImGuiCol_FrameBg]) || same_rgb(fill, c[ImGuiCol_FrameBgHovered])) {
        pocket(dl, a, b, fill);
        if (g.ActiveId && g.ActiveId == g.LastItemData.ID && g.InputTextState.ID == g.ActiveId) coat_rect(dl, a, b, kMilled * g_scale, 2 * g_scale);
    }
    else if (same_rgb(fill, c[ImGuiCol_FrameBgActive])) {
        pocket(dl, a, b, fill);
        coat_rect(dl, a, b, kMilled * g_scale, 2 * g_scale);  // being typed in: this is where "now" is
    } else if (same_rgb(fill, c[ImGuiCol_Header]) || same_rgb(fill, c[ImGuiCol_HeaderHovered]) || same_rgb(fill, c[ImGuiCol_HeaderActive])) {
        dl->AddRectFilled(a, b, fill, kSawn * g_scale);
        if (!borders && same_rgb(fill, c[ImGuiCol_Header]) && b.y - a.y < 60 * g_scale) dl->AddRectFilled(a, {a.x + 3 * g_scale, b.y}, fade(g_k.maple, alpha), 1);  // chosen
    } else if (same_rgb(fill, c[ImGuiCol_TitleBg]) || same_rgb(fill, c[ImGuiCol_TitleBgActive]) || same_rgb(fill, c[ImGuiCol_TitleBgCollapsed]) || !borders) return false;
    else board(dl, a, b, fill, mix(fill, fade(g_k.edge, alpha), 0.6f), false);  // a button with a colour of its own
    if (nav) coat_rect(dl, {a.x - 2, a.y - 2}, {b.x + 2, b.y + 2}, kSawn * g_scale + 2, 2 * g_scale);
    return true;
}

bool kerf_frame_border(ImDrawList* dl, const ImVec2& a, const ImVec2& b, float) {
    if (!look_new()) return false;
    const float r = std::min(kMilled * g_scale, (b.y - a.y) * 0.5f);
    dl->AddLine({a.x + r, a.y + 0.5f}, {b.x - r, a.y + 0.5f}, g_k.shade, 1);
    dl->AddLine({a.x + r, b.y + 0.5f}, {b.x - r, b.y + 0.5f}, g_k.lit, 1);
    return true;
}

}  // namespace z1app
