#include "z1cam/stl.hpp"

#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace z1 {

void Mesh::compute_bounds() {
    bmin = {kInf, kInf, kInf};
    bmax = {-kInf, -kInf, -kInf};
    for (auto& p : v) {
        bmin.x = std::fmin(bmin.x, p.x); bmin.y = std::fmin(bmin.y, p.y); bmin.z = std::fmin(bmin.z, p.z);
        bmax.x = std::fmax(bmax.x, p.x); bmax.y = std::fmax(bmax.y, p.y); bmax.z = std::fmax(bmax.z, p.z);
    }
}

void Mesh::translate(V3 d) {
    for (auto& p : v) p = p + d;
    compute_bounds();
}

namespace {
struct Key {
    float x, y, z;
    bool operator==(const Key& o) const { return std::memcmp(this, &o, sizeof(Key)) == 0; }
};
struct KeyHash {
    size_t operator()(const Key& k) const {
        uint32_t a, b, c;
        std::memcpy(&a, &k.x, 4); std::memcpy(&b, &k.y, 4); std::memcpy(&c, &k.z, 4);
        uint64_t h = a * 0x9E3779B97F4A7C15ull;
        h ^= b + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
        h ^= c + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
        return (size_t)h;
    }
};

struct Welder {
    Mesh& m;
    std::unordered_map<Key, int, KeyHash> map;
    int add(float x, float y, float z) {
        Key k{x == 0.0f ? 0.0f : x, y == 0.0f ? 0.0f : y, z == 0.0f ? 0.0f : z};  // fold -0
        auto it = map.find(k);
        if (it != map.end()) return it->second;
        int id = (int)m.v.size();
        m.v.push_back({x, y, z});
        map.emplace(k, id);
        return id;
    }
    void tri(const float* p) {
        int a = add(p[0], p[1], p[2]), b = add(p[3], p[4], p[5]), c = add(p[6], p[7], p[8]);
        if (a == b || b == c || a == c) return;  // degenerate
        m.f.push_back({a, b, c});
    }
};
}  // namespace

Mesh load_stl(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open STL " + path);
    std::vector<char> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    Mesh m;
    Welder w{m, {}};
    if (data.size() >= 84) {
        uint32_t n;
        std::memcpy(&n, data.data() + 80, 4);
        if (84ull + 50ull * n == data.size()) {
            m.header.assign(data.data(), data.data() + 80);
            w.map.reserve(n);
            m.f.reserve(n);
            const char* p = data.data() + 84;
            float buf[9];
            for (uint32_t i = 0; i < n; ++i, p += 50) {
                std::memcpy(buf, p + 12, 36);
                w.tri(buf);
            }
            m.compute_bounds();
            return m;
        }
    }
    // ASCII
    std::string text(data.begin(), data.end());
    std::istringstream ss(text);
    std::string tok;
    float buf[9];
    int k = 0;
    while (ss >> tok) {
        if (tok == "vertex") {
            ss >> buf[k] >> buf[k + 1] >> buf[k + 2];
            k += 3;
            if (k == 9) { w.tri(buf); k = 0; }
        }
    }
    if (m.f.empty()) throw std::runtime_error("no triangles in STL " + path);
    m.compute_bounds();
    return m;
}

}  // namespace z1
