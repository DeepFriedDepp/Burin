#include "z1cam/qr.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace z1 {

namespace {

// level M, versions 1..10: {total codewords, ecc per block, blocks in group 1, data per block g1, blocks g2, data per block g2}
struct VerInfo { int total, ecc, b1, d1, b2, d2; };
const VerInfo kM[11] = {
    {0, 0, 0, 0, 0, 0},
    {26, 10, 1, 16, 0, 0},   {44, 16, 1, 28, 0, 0},   {70, 26, 1, 44, 0, 0},   {100, 18, 2, 32, 0, 0},
    {134, 24, 2, 43, 0, 0},  {172, 16, 4, 27, 0, 0},  {196, 18, 4, 31, 0, 0},  {242, 22, 2, 38, 2, 39},
    {292, 22, 3, 36, 2, 37}, {346, 26, 4, 43, 1, 44},
};
const std::vector<int> kAlign[11] = {{}, {}, {6, 18}, {6, 22}, {6, 26}, {6, 30}, {6, 34}, {6, 22, 38}, {6, 24, 42}, {6, 26, 46}, {6, 28, 50}};

uint8_t gf_mul(uint8_t a, uint8_t b) {
    int z = 0;
    for (int i = 7; i >= 0; --i) {
        z = (z << 1) ^ ((z >> 7) * 0x11D);
        if ((b >> i) & 1) z ^= a;
    }
    return (uint8_t)z;
}

std::vector<uint8_t> rs_divisor(int degree) {
    std::vector<uint8_t> r(degree, 0);
    r[degree - 1] = 1;
    uint8_t root = 1;
    for (int i = 0; i < degree; ++i) {
        for (int j = 0; j < degree; ++j) {
            r[j] = gf_mul(r[j], root);
            if (j + 1 < degree) r[j] ^= r[j + 1];
        }
        root = gf_mul(root, 0x02);
    }
    return r;
}

struct Grid {
    int n;
    std::vector<std::vector<bool>> m, fn;  // modules, function-pattern flags
    explicit Grid(int size) : n(size), m(size, std::vector<bool>(size)), fn(size, std::vector<bool>(size)) {}
    void set_fn(int x, int y, bool dark) { m[y][x] = dark; fn[y][x] = true; }
};

void draw_function_patterns(Grid& g, int ver) {
    const int n = g.n;
    for (int i = 0; i < n; ++i) { g.set_fn(6, i, i % 2 == 0); g.set_fn(i, 6, i % 2 == 0); }
    auto finder = [&](int cx, int cy) {
        for (int dy = -4; dy <= 4; ++dy)
            for (int dx = -4; dx <= 4; ++dx) {
                int d = std::max(std::abs(dx), std::abs(dy)), x = cx + dx, y = cy + dy;
                if (x >= 0 && x < n && y >= 0 && y < n) g.set_fn(x, y, d != 2 && d != 4);
            }
    };
    finder(3, 3); finder(n - 4, 3); finder(3, n - 4);
    const auto& al = kAlign[ver];
    const int na = (int)al.size();
    for (int i = 0; i < na; ++i)
        for (int j = 0; j < na; ++j) {
            if ((i == 0 && j == 0) || (i == 0 && j == na - 1) || (i == na - 1 && j == 0)) continue;
            for (int dy = -2; dy <= 2; ++dy)
                for (int dx = -2; dx <= 2; ++dx) g.set_fn(al[i] + dx, al[j] + dy, std::max(std::abs(dx), std::abs(dy)) != 1);
        }
    // reserve the format areas (filled later) and the version blocks
    for (int i = 0; i < 9; ++i) {
        if (i == 6) continue;  // timing pattern
        g.set_fn(8, i, false);
        g.set_fn(i, 8, false);
    }
    for (int i = 0; i < 8; ++i) { g.set_fn(n - 1 - i, 8, false); g.set_fn(8, n - 1 - i, false); }
    if (ver >= 7) {
        int bits = qr_version_bits(ver);
        for (int i = 0; i < 18; ++i) {
            bool b = (bits >> i) & 1;
            int a = n - 11 + i % 3, c = i / 3;
            g.set_fn(a, c, b);
            g.set_fn(c, a, b);
        }
    }
}

void draw_format(Grid& g, int mask) {
    const int n = g.n, bits = qr_format_bits(0, mask);  // level M
    auto bit = [&](int i) { return ((bits >> i) & 1) != 0; };
    for (int i = 0; i <= 5; ++i) g.set_fn(8, i, bit(i));
    g.set_fn(8, 7, bit(6));
    g.set_fn(8, 8, bit(7));
    g.set_fn(7, 8, bit(8));
    for (int i = 9; i < 15; ++i) g.set_fn(14 - i, 8, bit(i));
    for (int i = 0; i < 8; ++i) g.set_fn(n - 1 - i, 8, bit(i));
    for (int i = 8; i < 15; ++i) g.set_fn(8, n - 15 + i, bit(i));
    g.set_fn(8, n - 8, true);  // always dark
}

bool mask_bit(int mask, int x, int y) {
    switch (mask) {
        case 0: return (x + y) % 2 == 0;
        case 1: return y % 2 == 0;
        case 2: return x % 3 == 0;
        case 3: return (x + y) % 3 == 0;
        case 4: return (x / 3 + y / 2) % 2 == 0;
        case 5: return x * y % 2 + x * y % 3 == 0;
        case 6: return (x * y % 2 + x * y % 3) % 2 == 0;
        default: return ((x + y) % 2 + x * y % 3) % 2 == 0;
    }
}

long penalty(const Grid& g) {
    const int n = g.n;
    long p = 0;
    auto runs = [&](bool rows) {
        for (int a = 0; a < n; ++a) {
            int run = 1;
            for (int b = 1; b <= n; ++b) {
                bool same = b < n && (rows ? g.m[a][b] == g.m[a][b - 1] : g.m[b][a] == g.m[b - 1][a]);
                if (same) ++run;
                else { if (run >= 5) p += 3 + (run - 5); run = 1; }
            }
        }
    };
    runs(true);
    runs(false);
    for (int y = 0; y + 1 < n; ++y)
        for (int x = 0; x + 1 < n; ++x) {
            bool c = g.m[y][x];
            if (c == g.m[y][x + 1] && c == g.m[y + 1][x] && c == g.m[y + 1][x + 1]) p += 3;
        }
    long dark = 0;
    for (auto& r : g.m) for (bool b : r) dark += b;
    long total = (long)n * n;
    long k = (std::labs(dark * 20 - total * 10) + total - 1) / total - 1;
    p += std::max(0L, k) * 10;
    return p;
}

}  // namespace

std::vector<uint8_t> qr_rs_remainder(const std::vector<uint8_t>& data, int degree) {
    auto div = rs_divisor(degree);
    std::vector<uint8_t> r(degree, 0);
    for (uint8_t b : data) {
        uint8_t f = b ^ r[0];
        r.erase(r.begin());
        r.push_back(0);
        for (int i = 0; i < degree; ++i) r[i] ^= gf_mul(div[i], f);
    }
    return r;
}

int qr_format_bits(int ecl_bits, int mask) {
    int data = ecl_bits << 3 | mask, rem = data;
    for (int i = 0; i < 10; ++i) rem = (rem << 1) ^ ((rem >> 9) * 0x537);
    return ((data << 10) | (rem & 0x3FF)) ^ 0x5412;
}

int qr_version_bits(int version) {
    int rem = version;
    for (int i = 0; i < 12; ++i) rem = (rem << 1) ^ ((rem >> 11) * 0x1F25);
    return version << 12 | (rem & 0xFFF);
}

QrCode qr_encode(const std::string& text) {
    const int len = (int)text.size();
    int ver = 0;
    for (int v = 1; v <= 10; ++v) {
        const VerInfo& vi = kM[v];
        int cap = (vi.b1 * vi.d1 + vi.b2 * vi.d2) * 8;
        int need = 4 + (v < 10 ? 8 : 16) + 8 * len;
        if (need <= cap) { ver = v; break; }
    }
    if (!ver) throw std::runtime_error("text too long for a QR code (version 10-M)");
    const VerInfo& vi = kM[ver];
    const int data_cw = vi.b1 * vi.d1 + vi.b2 * vi.d2;
    // bit stream: byte mode, count, data, terminator, padding
    std::vector<bool> bits;
    auto put = [&](int v, int n) { for (int i = n - 1; i >= 0; --i) bits.push_back((v >> i) & 1); };
    put(0x4, 4);
    put(len, ver < 10 ? 8 : 16);
    for (unsigned char c : text) put(c, 8);
    put(0, std::min(4, data_cw * 8 - (int)bits.size()));
    while (bits.size() % 8) bits.push_back(false);
    std::vector<uint8_t> data;
    for (size_t i = 0; i < bits.size(); i += 8) {
        int b = 0;
        for (int k = 0; k < 8; ++k) b = b << 1 | (bits[i + k] ? 1 : 0);
        data.push_back((uint8_t)b);
    }
    for (int pad = 0xEC; (int)data.size() < data_cw; pad ^= 0xEC ^ 0x11) data.push_back((uint8_t)pad);
    // blocks + ECC, interleaved
    std::vector<std::vector<uint8_t>> blocks, eccs;
    size_t pos = 0;
    for (int b = 0; b < vi.b1 + vi.b2; ++b) {
        int n = b < vi.b1 ? vi.d1 : vi.d2;
        blocks.emplace_back(data.begin() + pos, data.begin() + pos + n);
        pos += n;
        eccs.push_back(qr_rs_remainder(blocks.back(), vi.ecc));
    }
    std::vector<uint8_t> cw;
    size_t maxd = (size_t)std::max(vi.d1, vi.d2);
    for (size_t i = 0; i < maxd; ++i)
        for (auto& bl : blocks) if (i < bl.size()) cw.push_back(bl[i]);
    for (int i = 0; i < vi.ecc; ++i)
        for (auto& e : eccs) cw.push_back(e[i]);
    // place
    const int n = 21 + 4 * (ver - 1);
    Grid base(n);
    draw_function_patterns(base, ver);
    {
        size_t i = 0;
        for (int right = n - 1; right >= 1; right -= 2) {
            if (right == 6) right = 5;
            for (int vert = 0; vert < n; ++vert)
                for (int j = 0; j < 2; ++j) {
                    int x = right - j;
                    bool upward = ((right + 1) & 2) == 0;
                    int y = upward ? n - 1 - vert : vert;
                    if (!base.fn[y][x] && i < cw.size() * 8) {
                        base.m[y][x] = ((cw[i >> 3] >> (7 - (i & 7))) & 1) != 0;
                        ++i;
                    }
                }
        }
    }
    // best mask
    QrCode best;
    long best_p = -1;
    for (int mask = 0; mask < 8; ++mask) {
        Grid g = base;
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x)
                if (!g.fn[y][x] && mask_bit(mask, x, y)) g.m[y][x] = !g.m[y][x];
        draw_format(g, mask);
        long p = penalty(g);
        if (best_p < 0 || p < best_p) {
            best_p = p;
            best.version = ver;
            best.size = n;
            best.mask = mask;
            best.dark = g.m;
        }
    }
    return best;
}

}  // namespace z1
