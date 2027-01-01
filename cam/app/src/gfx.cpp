#include "gfx.hpp"

#include <algorithm>
#include <cstdio>

namespace z1app {

Mat4 Mat4::perspective(float fovy, float aspect, float n, float f) {
    Mat4 r;
    float t = 1.0f / std::tan(fovy / 2);
    for (float& v : r.m) v = 0;
    r.m[0] = t / aspect;
    r.m[5] = t;
    r.m[10] = (f + n) / (n - f);
    r.m[11] = -1;
    r.m[14] = 2 * f * n / (n - f);
    return r;
}

Mat4 Mat4::translate(Vec3 t) {
    Mat4 r;
    r.m[12] = t.x; r.m[13] = t.y; r.m[14] = t.z;
    return r;
}
Mat4 Mat4::rotate_z(float a) {
    Mat4 r;
    r.m[0] = std::cos(a); r.m[1] = std::sin(a);
    r.m[4] = -std::sin(a); r.m[5] = std::cos(a);
    return r;
}
Mat4 Mat4::scale(Vec3 s) {
    Mat4 r;
    r.m[0] = s.x; r.m[5] = s.y; r.m[10] = s.z;
    return r;
}

Mat4 Mat4::look_at(Vec3 eye, Vec3 target, Vec3 up) {
    Vec3 f = normalize(target - eye);
    Vec3 s = normalize(cross(f, up));
    Vec3 u = cross(s, f);
    Mat4 r;
    r.m[0] = s.x; r.m[4] = s.y; r.m[8] = s.z;
    r.m[1] = u.x; r.m[5] = u.y; r.m[9] = u.z;
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
    r.m[12] = -dot(s, eye);
    r.m[13] = -dot(u, eye);
    r.m[14] = dot(f, eye);
    r.m[3] = r.m[7] = r.m[11] = 0;
    r.m[15] = 1;
    return r;
}

Mat4 Mat4::operator*(const Mat4& b) const {
    Mat4 r;
    for (int c = 0; c < 4; ++c)
        for (int rr = 0; rr < 4; ++rr) {
            float s = 0;
            for (int k = 0; k < 4; ++k) s += m[k * 4 + rr] * b.m[c * 4 + k];
            r.m[c * 4 + rr] = s;
        }
    return r;
}

Mat4 Mat4::inverse() const {
    const float* a = m;
    float inv[16];
    inv[0] = a[5] * a[10] * a[15] - a[5] * a[11] * a[14] - a[9] * a[6] * a[15] + a[9] * a[7] * a[14] + a[13] * a[6] * a[11] - a[13] * a[7] * a[10];
    inv[4] = -a[4] * a[10] * a[15] + a[4] * a[11] * a[14] + a[8] * a[6] * a[15] - a[8] * a[7] * a[14] - a[12] * a[6] * a[11] + a[12] * a[7] * a[10];
    inv[8] = a[4] * a[9] * a[15] - a[4] * a[11] * a[13] - a[8] * a[5] * a[15] + a[8] * a[7] * a[13] + a[12] * a[5] * a[11] - a[12] * a[7] * a[9];
    inv[12] = -a[4] * a[9] * a[14] + a[4] * a[10] * a[13] + a[8] * a[5] * a[14] - a[8] * a[6] * a[13] - a[12] * a[5] * a[10] + a[12] * a[6] * a[9];
    inv[1] = -a[1] * a[10] * a[15] + a[1] * a[11] * a[14] + a[9] * a[2] * a[15] - a[9] * a[3] * a[14] - a[13] * a[2] * a[11] + a[13] * a[3] * a[10];
    inv[5] = a[0] * a[10] * a[15] - a[0] * a[11] * a[14] - a[8] * a[2] * a[15] + a[8] * a[3] * a[14] + a[12] * a[2] * a[11] - a[12] * a[3] * a[10];
    inv[9] = -a[0] * a[9] * a[15] + a[0] * a[11] * a[13] + a[8] * a[1] * a[15] - a[8] * a[3] * a[13] - a[12] * a[1] * a[11] + a[12] * a[3] * a[9];
    inv[13] = a[0] * a[9] * a[14] - a[0] * a[10] * a[13] - a[8] * a[1] * a[14] + a[8] * a[2] * a[13] + a[12] * a[1] * a[10] - a[12] * a[2] * a[9];
    inv[2] = a[1] * a[6] * a[15] - a[1] * a[7] * a[14] - a[5] * a[2] * a[15] + a[5] * a[3] * a[14] + a[13] * a[2] * a[7] - a[13] * a[3] * a[6];
    inv[6] = -a[0] * a[6] * a[15] + a[0] * a[7] * a[14] + a[4] * a[2] * a[15] - a[4] * a[3] * a[14] - a[12] * a[2] * a[7] + a[12] * a[3] * a[6];
    inv[10] = a[0] * a[5] * a[15] - a[0] * a[7] * a[13] - a[4] * a[1] * a[15] + a[4] * a[3] * a[13] + a[12] * a[1] * a[7] - a[12] * a[3] * a[5];
    inv[14] = -a[0] * a[5] * a[14] + a[0] * a[6] * a[13] + a[4] * a[1] * a[14] - a[4] * a[2] * a[13] - a[12] * a[1] * a[6] + a[12] * a[2] * a[5];
    inv[3] = -a[1] * a[6] * a[11] + a[1] * a[7] * a[10] + a[5] * a[2] * a[11] - a[5] * a[3] * a[10] - a[9] * a[2] * a[7] + a[9] * a[3] * a[6];
    inv[7] = a[0] * a[6] * a[11] - a[0] * a[7] * a[10] - a[4] * a[2] * a[11] + a[4] * a[3] * a[10] + a[8] * a[2] * a[7] - a[8] * a[3] * a[6];
    inv[11] = -a[0] * a[5] * a[11] + a[0] * a[7] * a[9] + a[4] * a[1] * a[11] - a[4] * a[3] * a[9] - a[8] * a[1] * a[7] + a[8] * a[3] * a[5];
    inv[15] = a[0] * a[5] * a[10] - a[0] * a[6] * a[9] - a[4] * a[1] * a[10] + a[4] * a[2] * a[9] + a[8] * a[1] * a[6] - a[8] * a[2] * a[5];
    const float det = a[0] * inv[0] + a[1] * inv[4] + a[2] * inv[8] + a[3] * inv[12];
    Mat4 r;
    if (std::fabs(det) < 1e-20f) return r;
    for (int i = 0; i < 16; ++i) r.m[i] = inv[i] / det;
    return r;
}
Vec3 Mat4::apply(Vec3 p) const {
    return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12], m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13], m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
}
Vec3 Mat4::apply_dir(Vec3 d) const {
    return {m[0] * d.x + m[4] * d.y + m[8] * d.z, m[1] * d.x + m[5] * d.y + m[9] * d.z, m[2] * d.x + m[6] * d.y + m[10] * d.z};
}
bool Mat4::is_identity() const {
    static const float I[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    for (int i = 0; i < 16; ++i)
        if (std::fabs(m[i] - I[i]) > 1e-7f) return false;
    return true;
}

static GLuint compile(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        std::fprintf(stderr, "shader compile error: %s\n", log);
    }
    return s;
}

GLint uniform_at(GLuint program, const char* name) { return glGetUniformLocation(program, name); }

GLuint compile_program(const char* vs, const char* fs) {
    GLuint p = glCreateProgram();
    GLuint a = compile(GL_VERTEX_SHADER, vs), b = compile(GL_FRAGMENT_SHADER, fs);
    glAttachShader(p, a);
    glAttachShader(p, b);
    glLinkProgram(p);
    glDeleteShader(a);
    glDeleteShader(b);
    return p;
}

void MeshBuffer::upload(const std::vector<float>& v, const std::vector<uint32_t>& idx) {
    if (!vao) { glGenVertexArrays(1, &vao); glGenBuffers(1, &vbo); glGenBuffers(1, &ebo); }
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(v.size() * sizeof(float)), v.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(idx.size() * sizeof(uint32_t)), idx.data(), GL_STATIC_DRAW);
    const GLsizei stride = 9 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride, (void*)(6 * sizeof(float)));
    glBindVertexArray(0);
    index_count = (GLsizei)idx.size();
}

void MeshBuffer::draw() const {
    if (!index_count) return;
    glBindVertexArray(vao);
    glDrawElements(GL_TRIANGLES, index_count, GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);
}

void MeshBuffer::release() {
    if (vao) { glDeleteVertexArrays(1, &vao); glDeleteBuffers(1, &vbo); glDeleteBuffers(1, &ebo); }
    vao = vbo = ebo = 0;
    index_count = 0;
}

void LineBuffer::upload(const std::vector<float>& v) {
    if (!vao) { glGenVertexArrays(1, &vao); glGenBuffers(1, &vbo); }
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(v.size() * sizeof(float)), v.data(), GL_STATIC_DRAW);
    const GLsizei stride = 6 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glBindVertexArray(0);
    vertex_count = (GLsizei)(v.size() / 6);
}

void LineBuffer::draw(GLsizei first, GLsizei count) const {
    if (!vertex_count || count <= 0) return;
    glBindVertexArray(vao);
    glDrawArrays(GL_LINES, first, std::min(count, vertex_count - first));
    glBindVertexArray(0);
}

void LineBuffer::release() {
    if (vao) { glDeleteVertexArrays(1, &vao); glDeleteBuffers(1, &vbo); }
    vao = vbo = 0;
    vertex_count = 0;
}

static const char* kLitVS = R"(#version 330 core
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm; layout(location=2) in vec3 aCol;
uniform mat4 uMVP; out vec3 vNrm; out vec3 vCol;
void main(){ gl_Position = uMVP * vec4(aPos,1.0); vNrm = aNrm / max(1.0, floor(length(aNrm) + 0.5)); vCol = aCol; })";
static const char* kLitFS = R"(#version 330 core
in vec3 vNrm; in vec3 vCol; uniform vec3 uLight; uniform float uAlpha; uniform vec4 uTint; out vec4 FragColor;
void main(){ vec3 n = normalize(vNrm); float d = abs(dot(n, normalize(uLight)));
  float fill = 0.25 * abs(n.z); vec3 c = mix(vCol, uTint.rgb, uTint.a) * (0.30 + 0.60*d + fill);
  FragColor = vec4(pow(c, vec3(1.0/1.1)), uAlpha); })";
static const char* kLineVS = R"(#version 330 core
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aCol; uniform mat4 uMVP; out vec3 vCol;
void main(){ gl_Position = uMVP * vec4(aPos,1.0); vCol = aCol; })";
static const char* kLineFS = R"(#version 330 core
in vec3 vCol; out vec4 FragColor; void main(){ FragColor = vec4(vCol,1.0); })";

bool Renderer::init() {
    m_lit = compile_program(kLitVS, kLitFS);
    m_line = compile_program(kLineVS, kLineFS);
    m_lit_mvp = glGetUniformLocation(m_lit, "uMVP");
    m_lit_light = glGetUniformLocation(m_lit, "uLight");
    m_lit_alpha = glGetUniformLocation(m_lit, "uAlpha");
    m_lit_tint = glGetUniformLocation(m_lit, "uTint");
    m_line_mvp = glGetUniformLocation(m_line, "uMVP");
    return m_lit && m_line;
}

void Renderer::begin_lit(const Mat4& mvp, Vec3 light, float alpha, Vec3 tint, float tint_amount) {
    glUseProgram(m_lit);
    glUniformMatrix4fv(m_lit_mvp, 1, GL_FALSE, mvp.m);
    glUniform3f(m_lit_light, light.x, light.y, light.z);
    glUniform1f(m_lit_alpha, alpha);
    glUniform4f(m_lit_tint, tint.x, tint.y, tint.z, tint_amount);
}

void Renderer::begin_lines(const Mat4& mvp) {
    glUseProgram(m_line);
    glUniformMatrix4fv(m_line_mvp, 1, GL_FALSE, mvp.m);
}

Vec3 OrbitCamera::eye() const {
    return target + Vec3{std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)} * distance;
}

Mat4 OrbitCamera::view_proj(float aspect) const {
    float n = std::max(0.5f, distance * 0.01f), f = distance * 20 + 1000;
    return Mat4::perspective(fov, aspect, n, f) * Mat4::look_at(eye(), target, {0, 0, 1});
}

void OrbitCamera::orbit(float dx, float dy) {
    yaw -= dx * 0.006f;
    pitch = std::clamp(pitch + dy * 0.006f, -1.5697f, 1.5697f);
}

void OrbitCamera::pan(float dx, float dy, float vh) {
    Vec3 f = normalize(target - eye());
    Vec3 s = normalize(cross(f, {0, 0, 1}));
    Vec3 u = cross(s, f);
    float k = 2 * distance * std::tan(fov / 2) / std::max(1.0f, vh);
    target = target - s * (dx * k) + u * (dy * k);
}

void OrbitCamera::zoom(float steps) { distance = std::clamp(distance * std::pow(0.88f, steps), 5.0f, 5000.0f); }

void OrbitCamera::view(int k) {
    const float pi = 3.14159265f, top = 1.5697f;  // just short of straight down: look_at keeps a defined up direction
    switch (k) {
        case 0: yaw = -0.6f; pitch = 0.75f; break;    // iso (front-right, from above)
        case 1: yaw = -pi / 2; pitch = top; break;    // top: X right, Y up
        case 2: yaw = -pi / 2; pitch = -top; break;   // bottom
        case 3: yaw = -pi / 2; pitch = 0.0f; break;   // front (the operator's side, -Y)
        case 4: yaw = pi / 2; pitch = 0.0f; break;    // rear
        case 5: yaw = pi; pitch = 0.0f; break;        // left (-X)
        case 6: yaw = 0.0f; pitch = 0.0f; break;      // right (+X)
        default: break;
    }
}

void OrbitCamera::frame(Vec3 bmin, Vec3 bmax) {
    target = (bmin + bmax) * 0.5f;
    Vec3 d = bmax - bmin;
    distance = std::max(50.0f, std::sqrt(dot(d, d)) * 1.9f);  // whole box in view with room for the gizmos
}

}  // namespace z1app
