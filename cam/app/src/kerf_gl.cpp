#include "kerf_gl.hpp"

#include <algorithm>
#include <cctype>
#include <random>
#include <vector>

namespace z1app {

namespace {
// Two programs from one text: MOVED for the model (it has a transform, and no colours of its own), without it for everything else. The carved
// board is a million small triangles, so what a vertex and a pixel cost is the frame time.
const char* kSolidVS = R"(
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm; layout(location=2) in vec3 aCol;
uniform mat4 uMVP; uniform mat4 uM; out vec3 vPos; out vec3 vNrm;
#ifdef MOVED
void main(){ gl_Position = uMVP * vec4(aPos,1.0); vPos = (uM * vec4(aPos,1.0)).xyz; vNrm = mat3(uM) * aNrm; }
#else
out vec3 vCol; out float vPlain;
void main(){ gl_Position = uMVP * vec4(aPos,1.0); vPos = aPos; vPlain = step(1.5, length(aNrm)); vNrm = aNrm / (1.0 + vPlain); vCol = aCol; }
#endif
)";

// A normal of length 2 marks a vertex of plain stock ("wood" in Classic): it gets the material. Length 1 is data (a collision, a map, a bit's
// colour): drawn flat in its own colour, so no grain can be taken for a finding.
const char* kSolidFS = R"(
in vec3 vPos; in vec3 vNrm; out vec4 FragColor;
#ifdef MOVED
const vec3 vCol = vec3(1.0);
#else
in vec3 vCol; in float vPlain;
#endif
uniform sampler2D uNoise;
uniform vec3 uEye, uRight, uUp; uniform int uSurf; uniform vec3 uBase, uDark; uniform float uAlpha; uniform vec4 uTint;
uniform float uLight; uniform float uGhost;
float noise(vec2 p){ vec2 i = floor(p), f = p - i; return texture(uNoise, (i + f*f*(3.0-2.0*f) + 0.5) / 256.0).r; }  // random corners, eased between
// solid wood: a trunk lying along X under the board; what is carved into it shows the rings it cuts through
vec3 wood(vec3 p, out float gloss){
  float bend = 5.0*noise(vec2(p.x*0.012, 3.0)) + 1.4*noise(vec2(p.x*0.045, p.y*0.05));
  vec2 c = vec2(p.y - 38.0 + bend, (p.z + 74.0) * 1.15);
  float r = length(c) * 0.34 + 0.35*noise(vec2(p.x*0.03, p.y*0.25));
  float ring = fract(r); ring = smoothstep(0.0, 0.72, ring) * (1.0 - smoothstep(0.86, 1.0, ring));
  float w = clamp(1.0 - 0.9*fwidth(r), 0.0, 1.0);                        // far away the rings melt into their mean
  ring = mix(0.42, ring, w);
  float pore = noise(vec2(p.x*0.35, p.y*5.0 + p.z*3.0)); pore = mix(0.5, pore, clamp(1.0 - 2.2*fwidth(p.y), 0.0, 1.0));
  gloss = 0.10;
  return mix(uBase, uDark, clamp(0.10 + 0.40*ring + 0.16*(pore-0.5), 0.0, 1.0));
}
vec3 metal(vec3 p, out float gloss){
  float b = noise(vec2(p.x*0.10, p.y*9.0 + p.z*9.0)); b = mix(0.5, b, clamp(1.0 - 3.0*fwidth(p.y), 0.0, 1.0));
  gloss = 0.55; return mix(uBase, uDark, 0.25 + 0.35*(b-0.5));
}
void main(){
  vec3 n = normalize(vNrm);
  vec3 V = normalize(uEye - vPos); if (dot(n, V) < 0.0) n = -n;
#ifdef MOVED
  {                                                                          // a wall that shares its corners with a big floor: the smooth normal lies there
    vec3 g = cross(dFdx(vPos), dFdy(vPos)); float gl = length(g);
    if (gl > 1e-12) { g /= gl; if (dot(g, V) < 0.0) g = -g; n = normalize(mix(g, n, smoothstep(0.35, 0.75, dot(g, n)))); }
  }
  const int s = 1;
#else
  int s = uSurf;
#endif
  vec3 key = normalize(-0.62*uRight + 0.50*uUp + 0.48*V + vec3(0,0,0.55));   // raking, from the upper left
  float gloss = 0.06; vec3 c = vCol; float mat = 0.0;
#ifndef MOVED
  if (s == 2 || s == 3 || s == 4) mat = smoothstep(0.5, 1.0, vPlain);       // half way to the next plain point still shows the finding's colour, as in Classic
#endif
  if (mat > 0.0) { float g; vec3 m = s == 2 ? wood(vPos, g) : s == 3 ? metal(vPos, g) : uBase; if (s == 4) g = 0.25;
    if (s == 2 && abs(n.x) > 0.75) m = mix(m, uDark, 0.22);                  // end grain is darker
    c = mix(c, m, mat); gloss = mix(gloss, g, mat); }
  if (s == 1) c = uBase;
  if (s == 6) gloss = 0.7;
  c = mix(c, uTint.rgb, uTint.a);
  float d = max(dot(n, key), 0.0); if (s == 1) d = max(0.72*dot(n, key) + 0.28, 0.0);   // plaster: soft, its walls stay readable
  float sky = 0.5 + 0.5*n.z, face = abs(dot(n, V));
  float lum = mix(0.24 + 0.80*d + 0.16*sky + 0.06*face, 0.40 + 0.56*d + 0.16*sky + 0.04*face, uLight);
  vec3 col = c * lum;
  vec3 h = normalize(key + V); col += gloss * pow(max(dot(n, h), 0.0), s == 6 ? 60.0 : 28.0) * vec3(1.0, 0.98, 0.94);
  if (s == 1) {                                                              // a contour line per millimetre, stronger every five
    float z = -vPos.z, fw = fwidth(z);
    if (fw > 1e-5) {
      float d1 = abs(fract(z + 0.5) - 0.5) / fw, d5 = abs(fract(z/5.0 + 0.5) - 0.5) * 5.0 / fw;
      float l1 = (1.0 - smoothstep(0.2, 1.1, d1)) * (1.0 - smoothstep(0.14, 0.40, fw)), l5 = (1.0 - smoothstep(0.4, 1.5, d5)) * (1.0 - smoothstep(0.5, 1.5, fw));
      col = mix(col, col * mix(0.62, 0.70, uLight), max(0.55*l1, 0.9*l5) * smoothstep(0.10, 0.35, abs(n.z)));  // not on upright walls
    }
  }
  FragColor = vec4(pow(clamp(col, 0.0, 1.0), vec3(1.0/1.06)), uAlpha * (uGhost > 0.5 && abs(n.z) > 0.5 ? 0.25 : 1.0));
})";

// The bed plate covers half the view and is flat: its light is one number per face (worked out per vertex), a pixel only asks for the shadow.
const char* kPlateVS = R"(#version 330 core
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm;
uniform mat4 uMVP; uniform vec3 uKey, uFwd, uBase; uniform float uLight;
out vec2 vXY; flat out vec3 vCol; flat out vec2 vAway; flat out float vTop;
void main(){ gl_Position = uMVP * vec4(aPos,1.0); vXY = aPos.xy; vec3 n = normalize(aNrm); if (dot(n, uFwd) > 0.0) n = -n;
  float d = max(dot(n, uKey), 0.0), sky = 0.5 + 0.5*n.z, face = abs(dot(n, uFwd));
  vCol = pow(clamp(uBase * mix(0.24 + 0.80*d + 0.16*sky + 0.06*face, 0.40 + 0.56*d + 0.16*sky + 0.04*face, uLight), 0.0, 1.0), vec3(1.0/1.06));
  vTop = step(0.5, n.z);
  vAway = -uKey.xy / max(uKey.z, 0.35) * clamp(-aPos.z, 4.0, 40.0) * 0.75; })";   // the shadow is thrown away from the light, further by a thicker board
const char* kPlateFS = R"(#version 330 core
in vec2 vXY; flat in vec3 vCol; flat in vec2 vAway; flat in float vTop; out vec4 FragColor; uniform vec4 uStock; uniform float uShadow;
void main(){
  vec2 q = max(max(uStock.xy - vXY, vXY - uStock.zw), 0.0);                 // close to the board's edge: where the light cannot reach
  vec2 r = vXY - vAway, t = max(max(uStock.xy - r, r - uStock.zw), 0.0);
  float dark = max(0.55 * exp(-dot(q, q) / 26.0), 0.85 * exp(-dot(t, t) / 70.0));
  FragColor = vec4(vCol * (1.0 - uShadow * dark * vTop), 1.0); })";

const char* kBackVS = R"(#version 330 core
out vec2 uv; void main(){ vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2); uv = p; gl_Position = vec4(p * 2.0 - 1.0, 1.0, 1.0); })";
const char* kBackFS = R"(#version 330 core
in vec2 uv; out vec4 FragColor; uniform vec3 c0, c1;
void main(){ float t = clamp((uv.x + (1.0 - uv.y)) * 0.5, 0.0, 1.0); vec3 c = mix(c0, c1, t);
  float n = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453); FragColor = vec4(c + (n - 0.5) / 255.0, 1.0); })";

const char* kLineVS = R"(#version 330 core
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aCol; uniform mat4 uMVP; uniform float uGain; out vec3 vCol;
void main(){ gl_Position = uMVP * vec4(aPos,1.0); vCol = aCol * uGain; })";
const char* kLineFS = R"(#version 330 core
in vec3 vCol; out vec4 FragColor; void main(){ FragColor = vec4(vCol, 1.0); })";

bool linked(GLuint p) {
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    return ok != 0;
}
}  // namespace

StockLook stock_look(const std::string& name) {
    std::string s;
    for (char c : name) s += (char)std::tolower((unsigned char)c);
    auto has = [&](const char* t) { return s.find(t) != std::string::npos; };
    if (has("alumin")) return {Surface::Metal, {0.80f, 0.82f, 0.85f}, {0.56f, 0.59f, 0.64f}};
    if (has("brass")) return {Surface::Metal, {0.86f, 0.72f, 0.40f}, {0.62f, 0.48f, 0.20f}};
    if (has("copper")) return {Surface::Metal, {0.85f, 0.55f, 0.40f}, {0.60f, 0.33f, 0.22f}};
    if (has("steel") || has("titan")) return {Surface::Metal, {0.66f, 0.68f, 0.72f}, {0.42f, 0.44f, 0.48f}};
    if (has("walnut")) return {Surface::Wood, {0.50f, 0.35f, 0.24f}, {0.28f, 0.18f, 0.11f}};
    if (has("hardwood")) return {Surface::Wood, {0.83f, 0.68f, 0.48f}, {0.55f, 0.38f, 0.22f}};
    if (has("softwood") || has("pine")) return {Surface::Wood, {0.94f, 0.80f, 0.56f}, {0.74f, 0.52f, 0.28f}};
    if (has("plywood") || has("wood")) return {Surface::Wood, {0.88f, 0.74f, 0.54f}, {0.68f, 0.50f, 0.31f}};
    if (has("mdf") || has("hdf")) return {Surface::Plain, {0.70f, 0.57f, 0.43f}, {0.52f, 0.41f, 0.30f}};
    if (has("bamboo")) return {Surface::Wood, {0.88f, 0.77f, 0.50f}, {0.70f, 0.56f, 0.30f}};
    if (has("carbon")) return {Surface::Plain, {0.30f, 0.31f, 0.34f}, {0.18f, 0.19f, 0.21f}};
    if (has("bakelite")) return {Surface::Plain, {0.52f, 0.34f, 0.22f}, {0.34f, 0.21f, 0.13f}};
    if (has("stone")) return {Surface::Plain, {0.70f, 0.70f, 0.68f}, {0.48f, 0.48f, 0.47f}};
    if (has("epoxy")) return {Surface::Plain, {0.80f, 0.72f, 0.56f}, {0.58f, 0.51f, 0.38f}};
    if (has("abs") || has("delrin")) return {Surface::Plain, {0.88f, 0.89f, 0.88f}, {0.64f, 0.66f, 0.67f}};
    if (has("pcb") || has("fr4")) return {Surface::Plain, {0.42f, 0.62f, 0.46f}, {0.26f, 0.42f, 0.30f}};
    if (has("acryl") || has("polycarb") || has("pc")) return {Surface::Plain, {0.72f, 0.84f, 0.90f}, {0.50f, 0.64f, 0.72f}};
    return {Surface::Plain, {0.76f, 0.78f, 0.80f}, {0.54f, 0.56f, 0.60f}};
}

bool KerfGL::init() {
    auto make = [](const char* def) {
        const std::string head = std::string("#version 330 core\n") + def;
        return compile_program((head + kSolidVS).c_str(), (head + kSolidFS).c_str());
    };
    m_solid = make("");
    m_model = make("#define MOVED\n");
    m_plate = compile_program(kPlateVS, kPlateFS);
    m_back = compile_program(kBackVS, kBackFS);
    m_line = compile_program(kLineVS, kLineFS);
    if (!linked(m_solid) || !linked(m_model) || !linked(m_plate) || !linked(m_back) || !linked(m_line)) m_solid = m_model = m_plate = m_back = m_line = 0;
    glGenVertexArrays(1, &m_empty);
    if (ok()) {
        for (int k = 0; k < 2; ++k) {
            const GLuint p = k ? m_model : m_solid;
            auto U = [&](const char* n) { return uniform_at(p, n); };
            m_u[k] = {U("uMVP"), U("uM"), U("uEye"), U("uRight"), U("uUp"), U("uSurf"), U("uBase"), U("uDark"), U("uAlpha"), U("uTint"), U("uLight"), U("uGhost")};
        }
        auto P = [&](const char* n) { return uniform_at(m_plate, n); };
        m_p = {P("uMVP"), P("uKey"), P("uFwd"), P("uBase"), P("uLight"), P("uStock"), P("uShadow")};
        std::vector<unsigned char> px(256 * 256);
        std::mt19937 rng(20261222);  // the same wood on every start
        for (auto& q : px) q = (unsigned char)(rng() & 255);
        GLint old = 0;
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &old);
        glGenTextures(1, &m_noise);
        glBindTexture(GL_TEXTURE_2D, m_noise);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, 256, 256, 0, GL_RED, GL_UNSIGNED_BYTE, px.data());
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glBindTexture(GL_TEXTURE_2D, (GLuint)old);
        m_c0 = uniform_at(m_back, "c0"); m_c1 = uniform_at(m_back, "c1");
        m_mvp = uniform_at(m_line, "uMVP"); m_gain = uniform_at(m_line, "uGain");
    }
    return ok();
}

void KerfGL::backdrop(const float* a, const float* b) {
    glUseProgram(m_back);
    glUniform3f(m_c0, a[0], a[1], a[2]);
    glUniform3f(m_c1, b[0], b[1], b[2]);
    glDepthMask(GL_FALSE);
    glDepthFunc(GL_LEQUAL);  // it lies exactly on the far plane
    glBindVertexArray(m_empty);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
}

void KerfGL::begin(const Solid& s) {
    const int k = s.surface == Surface::Plaster ? 1 : 0;
    const auto& u = m_u[k];
    glUseProgram(k ? m_model : m_solid);
    glBindTexture(GL_TEXTURE_2D, m_noise);
    const Mat4 mvp = s.vp * s.model;
    glUniformMatrix4fv(u.mvp, 1, GL_FALSE, mvp.m);
    if (k) glUniformMatrix4fv(u.model, 1, GL_FALSE, s.model.m);
    const Vec3 e = s.cam->eye(), f = normalize(s.cam->target - e), r = normalize(cross(f, {0, 0, 1})), up = cross(r, f);
    if (k) glUniform3f(u.eye, e.x, e.y, e.z);
    else glUniform3f(u.eye, e.x - s.model.m[12], e.y - s.model.m[13], e.z - s.model.m[14]);  // these are moved at most (the bit): in their own frame
    glUniform3f(u.right, r.x, r.y, r.z);
    glUniform3f(u.up, up.x, up.y, up.z);
    glUniform1i(u.surf, (int)s.surface);
    glUniform3f(u.base, s.base.x, s.base.y, s.base.z);
    glUniform3f(u.dark, s.dark.x, s.dark.y, s.dark.z);
    glUniform1f(u.alpha, s.alpha);
    glUniform4f(u.tint, s.tint.x, s.tint.y, s.tint.z, s.tint_amount);
    glUniform1f(u.light, s.light ? 1.0f : 0.0f);
    glUniform1f(u.ghost, s.ghost_top ? 1.0f : 0.0f);
}

void KerfGL::begin_plate(const Solid& s) {
    const Vec3 e = s.cam->eye(), f = normalize(s.cam->target - e), r = normalize(cross(f, {0, 0, 1})), up = cross(r, f);
    const Vec3 key = normalize(r * -0.62f + up * 0.50f + f * -0.48f + Vec3{0, 0, 0.55f});  // the same light as in the shaders above
    glUseProgram(m_plate);
    glUniformMatrix4fv(m_p.mvp, 1, GL_FALSE, s.vp.m);
    glUniform3f(m_p.key, key.x, key.y, key.z);
    glUniform3f(m_p.fwd, f.x, f.y, f.z);
    glUniform3f(m_p.base, s.base.x, s.base.y, s.base.z);
    glUniform1f(m_p.light, s.light ? 1.0f : 0.0f);
    glUniform4f(m_p.stock, s.stock[0], s.stock[1], s.stock[2], s.stock[3]);
    glUniform1f(m_p.shadow, s.shadow);
}

void KerfGL::begin_lines(const Mat4& mvp, float gain) {
    glUseProgram(m_line);
    glUniformMatrix4fv(m_mvp, 1, GL_FALSE, mvp.m);
    glUniform1f(m_gain, gain);
}

}  // namespace z1app
