// Part B: the "Kerf" look. Three materials: ground (what is there), maple (what you can do next),
// coating (what is happening now). Raised things are pressed, cut-in things are filled in. Classic (View > Look) never calls any of this.
#pragma once
#include <array>
#include <functional>
#include <string>

#include "imgui.h"

namespace z1app {

bool look_new();            // View > Look: New (default) / Classic
void set_look_new(bool on); // remembered; applies at once
bool reduce_motion_pref();  // View > Reduce motion
void set_reduce_motion(bool on);
bool motion_on();           // false with Reduce motion or when Windows' "Show animations" is off

extern ImFont* g_slab;      // names of things (Zilla Slab); the bold UI font in Classic

struct Kerf {               // the colours of the current theme that ImGui's style does not have
    ImU32 ground0 = 0, ground1 = 0;     // the step band, navy -> teal (dark in both themes)
    ImU32 band_text = 0, band_dim = 0;  // text on the band
    ImU32 view0 = 0, view1 = 0;         // the 3D view's ground, top left -> bottom right
    ImU32 face = 0, face_hi = 0, edge = 0;               // ground-coloured board
    ImU32 maple = 0, maple_hi = 0, maple_lo = 0, maple_edge = 0, ink = 0;
    ImU32 pocket = 0, shade = 0, lit = 0;                // a pocket, the shadow at its top, the light at its bottom rim
    ImU32 line = 0;
    ImU32 link = 0;                                      // maple as text on a panel
    std::array<ImU32, 4> coat{};                         // gold, violet, blue, teal
};
const Kerf& kerf();
void kerf_apply(bool light);  // from apply_style()

constexpr float kSawn = 2, kMilled = 7;  // corner radii: a board's outside corner, a pocket's inside corner

// a board lying on the panel: its face and, below the rectangle, its edge; pressed = pushed down, no edge
void board(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 face, ImU32 edge, bool pressed = false, float thick = 2);
void maple_board(ImDrawList* dl, ImVec2 a, ImVec2 b, bool hovered, bool pressed, float thick = 3);  // with grain when it is big enough
void pocket(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 floor, float radius = kMilled);
void groove(ImDrawList* dl, ImVec2 a, float x1);                // a V-groove from a to x1
void hazard(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 col);     // diagonal stripes: warnings only
ImU32 coat_at(float t, float alpha = 1);                        // the coating's colour, t repeats every 1
void coat_fill(ImDrawList* dl, ImVec2 a, ImVec2 b, float radius, float phase);
void coat_rect(ImDrawList* dl, ImVec2 a, ImVec2 b, float radius, float thick, float phase = 0);
void ground(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 c0, ImU32 c1);  // navy -> teal, corner to corner
void busy_ring(float phase);     // an inline ring in the coating's colours: working (a turning ring; it stands still without motion)
void drop_shadow(ImDrawList* dl, ImVec2 a, ImVec2 b, float size, float alpha);  // around a card (drawn outside its rectangle)
void slab(ImDrawList* dl, ImVec2 p, float size, ImU32 col, const char* text);   // text in the slab, `size` = px at 100 %

void kerf_window();         // right after Begin() of a floating window: a board lying on the bench (shadow and edge); nothing in Classic
void v_bit(ImDrawList* dl, ImVec2 tip, float h);  // the playhead: a small steel V-bit, coated, its tip at `tip`
ImU32 mix_col(ImU32 a, ImU32 b, float t);

bool input_waiting();                          // a mouse or key event came in since the last frame
float glide(const char* key, float target, float seconds = 0.16f);  // an eased value that follows its target (at once without motion)

// The hook in ImGui's RenderFrame / RenderFrameBorder (third_party/imgui/imgui.cpp): buttons become boards and
// fields become pockets everywhere, also in windows this file never hears of. Returns false to let ImGui draw.
bool kerf_frame(ImDrawList* dl, const ImVec2& a, const ImVec2& b, ImU32 fill, bool borders, float rounding);
bool kerf_frame_border(ImDrawList* dl, const ImVec2& a, const ImVec2& b, float rounding);

}  // namespace z1app
