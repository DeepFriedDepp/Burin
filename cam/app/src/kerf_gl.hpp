// the 3D view of the "Kerf" look: ground, the bed as a plate, the stock as its material, the model as plaster with a contour
// line per millimetre. Shaders only; the geometry is the viewer's own and the same as in Classic.
#pragma once
#include <string>

#include "gfx.hpp"

namespace z1app {

enum class Surface { Data = 0, Plaster = 1, Wood = 2, Metal = 3, Plain = 4, Steel = 6 };
struct StockLook {       // what the chosen stock material looks like
    Surface surface = Surface::Wood;
    Vec3 base{0.88f, 0.70f, 0.47f}, dark{0.62f, 0.42f, 0.23f};
};
StockLook stock_look(const std::string& material);  // by the material's name; an unknown one is plain grey

class KerfGL {
public:
    bool init();  // false: a shader did not compile (the viewer then draws the Classic way)
    bool ok() const { return m_solid && m_back; }
    void backdrop(const float* c0, const float* c1);  // the ground, corner to corner; drawn last of the solid things: only where nothing else is
    struct Solid {
        Mat4 vp, model;      // model: placed model -> stock frame
        const OrbitCamera* cam = nullptr;
        Surface surface = Surface::Data;
        Vec3 base{1, 1, 1}, dark{0, 0, 0};
        float alpha = 1;
        Vec3 tint{};
        float tint_amount = 0;
        float stock[4] = {0, 0, 0, 0};  // plate: the stock's rectangle, for its shadow
        float shadow = 0;
        bool light = false;
        bool ghost_top = false;         // the stock's top face much thinner than its sides (the model is looked at through it)
    };
    void begin(const Solid& s);
    void begin_plate(const Solid& s);               // the bed: base, light, the stock's rectangle and its shadow
    void begin_lines(const Mat4& mvp, float gain);  // lines with their colour times `gain` (darker on the light theme)

private:
    GLuint m_solid = 0, m_model = 0, m_plate = 0, m_back = 0, m_line = 0, m_empty = 0, m_noise = 0;
    // asked for once
    struct { GLint mvp, model, eye, right, up, surf, base, dark, alpha, tint, light, ghost; } m_u[2]{};
    struct { GLint mvp, key, fwd, base, light, stock, shadow; } m_p{};
    GLint m_c0 = -1, m_c1 = -1, m_mvp = -1, m_gain = -1;
};

}  // namespace z1app
