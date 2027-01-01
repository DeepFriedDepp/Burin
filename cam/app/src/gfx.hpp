// Minimal OpenGL 3.3 helpers for the Burin app: math, shaders, GPU buffers, orbit camera.
#pragma once
#include <GL/glew.h>

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace z1app {

struct Vec3 {
    float x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(Vec3 u, Vec3 v) { return u.x * v.x + u.y * v.y + u.z * v.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline Vec3 normalize(Vec3 a) {
    float l = std::sqrt(dot(a, a));
    return l > 0 ? a * (1.0f / l) : a;
}

struct Mat4 {  // column-major, like OpenGL
    float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    static Mat4 perspective(float fovy_rad, float aspect, float znear, float zfar);
    static Mat4 look_at(Vec3 eye, Vec3 target, Vec3 up);
    static Mat4 translate(Vec3 t);
    static Mat4 rotate_z(float rad);
    static Mat4 scale(Vec3 s);
    Mat4 operator*(const Mat4& b) const;
    Mat4 inverse() const;                 // general 4x4 inverse (identity if singular)
    Vec3 apply(Vec3 p) const;             // affine point transform
    Vec3 apply_dir(Vec3 d) const;         // direction (no translation)
    bool is_identity() const;
};

GLuint compile_program(const char* vs, const char* fs);
GLint uniform_at(GLuint program, const char* name);

// Lit triangle mesh: position, normal, colour (indexed).
struct MeshBuffer {
    GLuint vao = 0, vbo = 0, ebo = 0;
    GLsizei index_count = 0;
    void upload(const std::vector<float>& interleaved_pos_nrm_col, const std::vector<uint32_t>& indices);
    void draw() const;
    void release();
    bool empty() const { return index_count == 0; }
};

// Coloured line segments: position, colour (2 vertices per segment).
struct LineBuffer {
    GLuint vao = 0, vbo = 0;
    GLsizei vertex_count = 0;
    void upload(const std::vector<float>& interleaved_pos_col);
    void draw(GLsizei first, GLsizei count) const;
    void release();
};

class Renderer {
public:
    bool init();
    // lit pass
    void begin_lit(const Mat4& mvp, Vec3 light_dir, float alpha, Vec3 tint = {0, 0, 0}, float tint_amount = 0);
    // line pass
    void begin_lines(const Mat4& mvp);

private:
    GLuint m_lit = 0, m_line = 0;
    GLint m_lit_mvp = -1, m_lit_light = -1, m_lit_alpha = -1, m_lit_tint = -1, m_line_mvp = -1;
};

struct OrbitCamera {
    Vec3 target{80, 100, -8};
    float yaw = -0.6f, pitch = 0.75f, distance = 330;
    float fov = 0.6f;
    Vec3 eye() const;
    Mat4 view_proj(float aspect) const;
    void orbit(float dx, float dy);
    void pan(float dx, float dy, float viewport_h);
    void zoom(float steps);
    void frame(Vec3 bmin, Vec3 bmax);
    void view(int k);  // PrusaSlicer keys: 0 iso, 1 top, 2 bottom, 3 front, 4 rear, 5 left, 6 right
};

}  // namespace z1app
