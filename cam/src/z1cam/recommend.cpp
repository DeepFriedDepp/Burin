#include "z1cam/recommend.hpp"
#include "z1cam/thread.hpp"

#include <algorithm>
#include <cstring>
#include <atomic>
#include <cstdio>
#include <set>
#include <thread>

#include "z1cam/mesh_index.hpp"
#include "z1cam/ridge.hpp"

namespace z1 {

const char* quality_key(Quality q) { return q == Quality::Draft ? "draft" : q == Quality::Fine ? "fine" : "normal"; }
const char* quality_name(Quality q) { return q == Quality::Draft ? "Draft" : q == Quality::Fine ? "Fine" : "Normal"; }
Quality quality_from_key(const std::string& k, Quality def) {
    if (k == "draft") return Quality::Draft;
    if (k == "normal") return Quality::Normal;
    if (k == "fine") return Quality::Fine;
    return def;
}
// scallop heights and detail tolerances per quality (calibrated on two large reliefs)
double quality_scallop(Quality q) { return q == Quality::Draft ? 0.03 : q == Quality::Fine ? 0.004 : 0.01; }
double quality_detail_tol(Quality q) { return q == Quality::Draft ? 0.3 : q == Quality::Fine ? 0.05 : 0.15; }
double quality_detail_frac(Quality q) { return q == Quality::Draft ? 0.04 : q == Quality::Fine ? 0.015 : 0.03; }

double scallop_stepover(const Tool& t, double h) {
    if (t.kind == ToolKind::Ball) {
        const double R = t.R;
        if (h >= R) return 2 * R;
        return 2 * std::sqrt(std::max(0.0, 2 * R * h - h * h));
    }
    if (t.kind == ToolKind::VBit) return 2 * t.rt + 2 * h * std::tan(t.half_angle * M_PI / 180);
    return 2 * t.R * 0.9;  // flat: the flat bottom leaves no scallop on flat areas
}

double preset_cap_for(const Tool& t, double ps, int mode) {
    if (mode == 2 || !(ps > 0)) return NAN;
    double c = ps;
    if (mode == 0 && t.kind == ToolKind::VBit && t.rt > 0) c = std::max(c, 2 * t.rt);
    return c;
}

RidgeEstimate ridge_estimate(const Heightfield& hf, const Tool& t, double target, double s_flat, double cap, bool slope_aware) {
    RidgeEstimate E;
    if (!hf.ok() || !(s_flat > 0) || !(target > 0)) return E;
    const double s_hi = std::max(0.01, std::isfinite(cap) ? std::min(s_flat, cap) : s_flat);
    // base rows and fill-in levels exactly as make_finishing chooses them
    auto T0 = ridge_table(t, target, s_hi);
    long long bi = slope_aware ? (long long)std::floor(T0->allowed_at(0, 0) * 100 + 1e-6) : (long long)std::floor(s_flat * 100 + 1e-6);
    bi = std::max(1LL, bi);
    int levels = 0;
    if (slope_aware) {
        const double fine = T0->allowed[(size_t)((RidgeTable::kTheta - 1) * RidgeTable::kPhi + RidgeTable::kPhi - 1)];
        while (levels < 4 && bi / 100.0 / (1 << levels) > fine + 1e-9 && (bi >> (levels + 1)) >= 1) ++levels;
    }
    std::vector<double> sp;
    for (int m = 0; m <= levels; ++m) sp.push_back(bi / 100.0 / (1 << m));
    auto T = ridge_table(t, target, s_hi, sp);
    E.base = sp[0];
    E.finest = sp.back();
    std::vector<float> slope_r, flat_r;
    const int nx = hf.nx, ny = hf.ny;
    const double a = hf.g * hf.g;
    double sum = 0;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            const size_t q = (size_t)j * nx + i;
            if (!hf.on_model[q]) continue;
            const int i0 = std::max(0, i - 1), i1 = std::min(nx - 1, i + 1), j0 = std::max(0, j - 1), j1 = std::min(ny - 1, j + 1);
            const double gu = i1 > i0 ? (hf.z[(size_t)j * nx + i1] - hf.z[(size_t)j * nx + i0]) / ((i1 - i0) * hf.g) : 0;
            const double gv = j1 > j0 ? (hf.z[(size_t)j1 * nx + i] - hf.z[(size_t)j0 * nx + i]) / ((j1 - j0) * hf.g) : 0;
            double th, ph;
            RidgeTable::angles(gu, gv, th, ph);
            const int nd = RidgeTable::node(th, ph);
            int m = 0;
            while (m < levels && sp[(size_t)m] > T->allowed[(size_t)nd] + 1e-6) ++m;
            E.length += a / sp[(size_t)m];
            E.length_flat += a / sp[0];
            const double r = T->ridge_at[(size_t)m][(size_t)nd];
            (th >= 5 ? slope_r : flat_r).push_back((float)r);
            if (th >= 5) sum += r;
        }
    auto pct = [](std::vector<float>& v, double p) {
        if (v.empty()) return (double)NAN;
        const size_t k = (size_t)std::floor(p * (v.size() - 1));
        std::nth_element(v.begin(), v.begin() + (long)k, v.end());
        return (double)v[k];
    };
    if (!slope_r.empty()) {
        E.mean = sum / slope_r.size();
        E.med = pct(slope_r, 0.5);
        E.p95 = pct(slope_r, 0.95);
        E.p99 = pct(slope_r, 0.99);
    }
    E.flat_med = pct(flat_r, 0.5);
    return E;
}

std::string fmt_duration(double s) {
    if (!(s >= 0) || std::isinf(s)) return "?";
    char b[48];
    if (s < 60) std::snprintf(b, sizeof b, "%.0f s", s);
    else if (s < 3600) std::snprintf(b, sizeof b, "%.0f m", std::ceil(s / 60));
    else {
        const int m = (int)std::ceil(s / 60);
        std::snprintf(b, sizeof b, "%d h %d m", m / 60, m % 60);
    }
    return b;
}

namespace {
int nthreads(int t) { return t > 0 ? t : std::max(1u, std::thread::hardware_concurrency()); }

template <class F>
void par_rows(int ny, int threads, F f) {
    const int n = std::min(nthreads(threads), std::max(1, ny));
    std::atomic<int> next{0};
    std::vector<std::thread> th;
    for (int k = 0; k < n; ++k)
        th.emplace_back([&]() {
            for (int j; (j = next++) < ny;) f(j);
        });
    for (auto& t : th) t.join();
}
}  // namespace

Heightfield target_heightfield(const Scene& sc, double grid, int threads) {
    Heightfield hf;
    if (sc.target.f.empty() || !(sc.L > 0) || !(sc.W > 0)) return hf;
    hf.g = grid > 0 ? grid : std::max(0.2, std::max(sc.L, sc.W) / 400.0);
    hf.x0 = hf.g / 2;
    hf.y0 = hf.g / 2;
    hf.nx = std::max(1, (int)std::floor(sc.L / hf.g));
    hf.ny = std::max(1, (int)std::floor(sc.W / hf.g));
    hf.z.assign((size_t)hf.nx * hf.ny, 0.f);
    hf.on_model.assign((size_t)hf.nx * hf.ny, 0);
    hf.fx0 = sc.fx0; hf.fy0 = sc.fy0; hf.fx1 = sc.fx1; hf.fy1 = sc.fy1;
    MeshIndex idx(sc.target, std::max(1.0, hf.g * 4));
    MeshIndex midx(sc.model, std::max(1.0, hf.g * 4));
    Tool point;
    point.kind = ToolKind::Flat;
    point.R = 1e-4;
    point.flute = 1e6;
    point.finalize();
    par_rows(hf.ny, threads, [&](int j) {
        auto c = idx.make_ctx();
        auto mc = midx.make_ctx();
        for (int i = 0; i < hf.nx; ++i) {
            const double x = hf.x0 + i * hf.g, y = hf.y0 + j * hf.g;
            double z = idx.drop(x, y, point, c);
            // nothing there: "floor" mode outside the model = cut to the floor; with the stock-top frame these are tiny gaps
            // at the model's edge (a real bit bridges them), so uncut stock top
            if (!std::isfinite(z)) z = sc.frame ? 0.0 : -sc.H;
            z = std::min(z, 0.0);
            hf.z[(size_t)j * hf.nx + i] = (float)z;
            hf.on_model[(size_t)j * hf.nx + i] = midx.covered(x, y, mc) ? 1 : 0;
        }
    });
    double vol = 0, area = 0, zmin = 0;
    for (size_t k = 0; k < hf.z.size(); ++k) {
        vol -= hf.z[k];
        zmin = std::min(zmin, (double)hf.z[k]);
        if (hf.on_model[k]) area += 1;
    }
    hf.volume = vol * hf.g * hf.g;
    hf.model_area = area * hf.g * hf.g;
    hf.zmin = zmin;
    return hf;
}

Residual relief_residual(const Heightfield& hf, const Tool& t, double tol, int threads) {
    Residual R;
    if (!hf.ok()) return R;
    // cutting profile offsets on the grid
    struct Off { int di, dj; float h; };
    std::vector<Off> offs;
    const double rc = std::max(t.r_cut, 1e-6);
    const int k = (int)std::floor(rc / hf.g);
    for (int dj = -k; dj <= k; ++dj)
        for (int di = -k; di <= k; ++di) {
            const double r = std::hypot(di, dj) * hf.g;
            if (r > rc + 1e-9) continue;
            offs.push_back({di, dj, (float)t.cut_h(std::min(r, t.r_cut))});
        }
    const int nx = hf.nx, ny = hf.ny;
    const float NEG = -1e30f;
    // D = highest tip position with the bit centred on each cell (drop on the grid)
    std::vector<float> D((size_t)nx * ny, NEG);
    par_rows(ny, threads, [&](int j) {
        for (int i = 0; i < nx; ++i) {
            float best = NEG;
            for (auto& o : offs) {
                const int ii = i + o.di, jj = j + o.dj;
                if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                best = std::max(best, hf.z[(size_t)jj * nx + ii] - o.h);
            }
            D[(size_t)j * nx + i] = best;
        }
    });
    // C = lowest point the bit's surface reaches over each cell; residual = C - target
    std::vector<int> over(ny, 0);
    std::vector<float> mx(ny, 0.f);
    par_rows(ny, threads, [&](int j) {
        for (int i = 0; i < nx; ++i) {
            const size_t q = (size_t)j * nx + i;
            if (!hf.on_model[q]) continue;
            float best = 1e30f;
            for (auto& o : offs) {
                const int ii = i - o.di, jj = j - o.dj;
                if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                best = std::min(best, D[(size_t)jj * nx + ii] + o.h);
            }
            const float res = std::max(0.f, best - hf.z[q]);
            if (res > tol) ++over[j];
            mx[j] = std::max(mx[j], res);
        }
    });
    long long n = 0, cells = 0;
    for (int j = 0; j < ny; ++j) { n += over[j]; R.max = std::max(R.max, (double)mx[j]); }
    for (auto v : hf.on_model) cells += v;
    R.frac_over = cells ? (double)n / cells : 0;
    return R;
}

double quality_rest_tol(Quality q) { return q == Quality::Draft ? 0.1 : q == Quality::Fine ? 0.02 : 0.05; }

namespace {
struct POff { int di, dj; float h; };
std::vector<POff> profile_offs(const Heightfield& hf, const Tool& t) {
    std::vector<POff> offs;
    const double rc = std::max(t.r_cut, 1e-6);
    const int k = (int)std::floor(rc / hf.g);
    for (int dj = -k; dj <= k; ++dj)
        for (int di = -k; di <= k; ++di) {
            const double r = std::hypot(di, dj) * hf.g;
            if (r > rc + 1e-9) continue;
            offs.push_back({di, dj, (float)t.cut_h(std::min(r, t.r_cut))});
        }
    return offs;
}
// highest tip position with the bit centred on each cell (drop on the grid)
std::vector<float> tip_grid(const Heightfield& hf, const std::vector<POff>& offs, int threads) {
    const int nx = hf.nx, ny = hf.ny;
    std::vector<float> D((size_t)nx * ny, -1e30f);
    par_rows(ny, threads, [&](int j) {
        for (int i = 0; i < nx; ++i) {
            float best = -1e30f;
            for (auto& o : offs) {
                const int ii = i + o.di, jj = j + o.dj;
                if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                best = std::max(best, hf.z[(size_t)jj * nx + ii] - o.h);
            }
            D[(size_t)j * nx + i] = best;
        }
    });
    return D;
}
// lowest point the bit's surface reaches over each cell (the opening of the target)
std::vector<float> open_grid(const Heightfield& hf, const std::vector<float>& D, const std::vector<POff>& offs, int threads) {
    const int nx = hf.nx, ny = hf.ny;
    std::vector<float> C((size_t)nx * ny, 1e30f);
    par_rows(ny, threads, [&](int j) {
        for (int i = 0; i < nx; ++i) {
            float best = 1e30f;
            for (auto& o : offs) {
                const int ii = i - o.di, jj = j - o.dj;
                if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                best = std::min(best, D[(size_t)jj * nx + ii] + o.h);
            }
            C[(size_t)j * nx + i] = best;
        }
    });
    return C;
}
// max over a disc of radius r (cells)
std::vector<float> disc_max(const Heightfield& hf, const std::vector<float>& v, double r, int threads) {
    const int nx = hf.nx, ny = hf.ny;
    const int k = (int)std::floor(r / hf.g + 1e-9);
    std::vector<std::pair<int, int>> offs;
    for (int dj = -k; dj <= k; ++dj)
        for (int di = -k; di <= k; ++di)
            if (std::hypot(di, dj) * hf.g <= r + 0.5 * hf.g) offs.push_back({di, dj});
    std::vector<float> out((size_t)nx * ny, -1e30f);
    par_rows(ny, threads, [&](int j) {
        for (int i = 0; i < nx; ++i) {
            float m = -1e30f;
            for (auto& o : offs) {
                const int ii = i + o.first, jj = j + o.second;
                if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                m = std::max(m, v[(size_t)jj * nx + ii]);
            }
            out[(size_t)j * nx + i] = m;
        }
    });
    return out;
}
}  // namespace

std::vector<float> stock_top_grid(const Heightfield& hf) { return std::vector<float>((size_t)hf.nx * hf.ny, 0.f); }

std::vector<float> predict_after(const Heightfield& hf, const std::vector<float>& before, const ChainPass& p, int threads) {
    std::vector<float> out = before;
    if (!hf.ok() || before.size() != hf.z.size()) return out;
    const int nx = hf.nx, ny = hf.ny;
    if (p.type == OpType::Roughing) {
        Tool infl = p.tool;
        infl.R += p.leave;
        infl.shank_r += p.leave;
        infl.finalize();
        auto D = tip_grid(hf, profile_offs(hf, infl), threads);
        double amin = 0;
        for (auto& d : D) { d += (float)p.leave; amin = std::min(amin, (double)d); }
        std::vector<double> lv;
        const double sd = p.stepdown > 0 ? p.stepdown : 1.0;
        for (int k = 1;; ++k) {
            const double z = std::ceil(-sd * k * 100 - 1e-6) / 100;
            if (z < amin - 1e-9) break;
            lv.push_back(z);
        }
        if (amin < 0 && (lv.empty() || lv.back() - amin > 0.05)) lv.push_back(std::ceil(amin * 100 - 1e-6) / 100);
        // the deepest level each centre is cut at (0 = never)
        std::vector<float> L((size_t)nx * ny, 0.f);
        for (size_t q = 0; q < D.size(); ++q) {
            float best = 0.f;
            for (double z : lv)
                if (D[q] <= z + 1e-9) best = (float)z;
            L[q] = best;
        }
        const int k = (int)std::floor(p.tool.R / hf.g + 1e-9);
        par_rows(ny, threads, [&](int j) {
            for (int i = 0; i < nx; ++i) {
                float m = out[(size_t)j * nx + i];
                for (int dj = -k; dj <= k; ++dj)
                    for (int di = -k; di <= k; ++di) {
                        if (std::hypot(di, dj) * hf.g > p.tool.R + 1e-9) continue;
                        const int ii = i + di, jj = j + dj;
                        if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                        m = std::min(m, L[(size_t)jj * nx + ii]);
                    }
                out[(size_t)j * nx + i] = std::max(m, hf.z[(size_t)j * nx + i]);
            }
        });
        return out;
    }
    const auto offs = profile_offs(hf, p.tool);
    auto D = tip_grid(hf, offs, threads);
    auto C = open_grid(hf, D, offs, threads);
    for (size_t q = 0; q < out.size(); ++q) out[q] = std::min(out[q], std::max(C[q], hf.z[q]));
    return out;
}

LocalReach local_reach(const Heightfield& hf, const std::vector<float>& before, const Tool& t, double tol, int threads) {
    LocalReach R;
    if (!hf.ok() || before.size() != hf.z.size()) return R;
    const auto offs = profile_offs(hf, t);
    auto D = tip_grid(hf, offs, threads);
    auto C = open_grid(hf, D, offs, threads);
    // the highest material within the widest radius that sits at or above the flute (the shank)
    auto M = disc_max(hf, before, t.shank_lim, threads);
    std::vector<float> needs;
    long long over = 0;
    for (size_t q = 0; q < D.size(); ++q) {
        if (!hf.on_model[q]) continue;
        if (before[q] - std::max(C[q], hf.z[q]) <= tol) continue;  // this pass removes nothing worth a cut here
        const float tip = std::max(D[q], -1e9f);
        const double need = std::max(0.0, (double)M[q] - tip);
        needs.push_back((float)need);
        over += need > t.flute + 1e-9;
        R.from_top = std::max(R.from_top, -(double)tip);
    }
    R.cells = (long long)needs.size();
    if (needs.empty()) return R;
    std::sort(needs.begin(), needs.end());
    R.need = needs.back();
    R.p995 = needs[(size_t)std::floor(0.995 * (needs.size() - 1))];
    R.frac_over = (double)over / needs.size();
    return R;
}

double missed_frac(const Heightfield& hf, const std::vector<float>& stock, double tol) {
    long long n = 0, o = 0;
    for (size_t q = 0; q < hf.z.size() && q < stock.size(); ++q) {
        if (!hf.on_model[q]) continue;
        ++n;
        o += stock[q] - hf.z[q] > tol;
    }
    return n ? (double)o / n : 0;
}

double smallest_valley_radius(const Heightfield& hf, double tol, double frac, int threads) {
    static const double ladder[] = {0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0};
    double best = 0;
    for (double r : ladder) {
        Tool b;
        b.kind = ToolKind::Ball;
        b.R = r;
        b.flute = 1e6;
        b.finalize();
        if (relief_residual(hf, b, tol, threads).frac_over <= frac) best = r;
        else break;
    }
    return best;
}

namespace {

bool metal_name(const std::string& m) {
    std::string s;
    for (char c : m) s += (char)std::tolower((unsigned char)c);
    for (const char* k : {"alumin", "brass", "copper", "steel", "titanium", "bronze"})
        if (s.find(k) != std::string::npos) return true;
    return false;
}

std::string mm(double v) {
    char b[32];
    if (std::fabs(v - std::round(v)) < 0.05) std::snprintf(b, sizeof b, "%.0f", v);
    else std::snprintf(b, sizeof b, "%.1f", v);
    return b;
}

// one candidate's evaluation; `ok` false = rejected (`why` says why, for "what to buy")
struct Eval {
    int idx = -1;
    bool ok = false;
    std::string why;
    RecPick p;
};

}  // namespace

RecResult recommend_bits(const RecInput& in, int n) {
    RecResult out;
    if (!in.job || !in.tools) return out;
    const auto& tools = *in.tools;
    const bool metal = metal_name(in.material);
    const OpType ty = in.type;
    const double need = in.depth + kReachMargin;
    const bool relief = ty == OpType::Roughing || ty == OpType::Finishing || ty == OpType::Detail;
    const bool fin = ty == OpType::Finishing || ty == OpType::Detail;
    // reach is judged on the stock the earlier passes leave (the stock top for the first pass)
    std::vector<float> top_stock;
    const std::vector<float>* before = in.stock_before;
    if (relief && in.hf && in.hf->ok() && (!before || before->size() != in.hf->z.size())) {
        top_stock = stock_top_grid(*in.hf);
        before = &top_stock;
    }
    if (!(relief && in.hf && in.hf->ok())) before = nullptr;
    unsigned long long before_hash = 1469598103934665603ULL;  // FNV-1a over the stock heights (cache key)
    if (before)
        for (float v : *before) {
            unsigned int u;
            std::memcpy(&u, &v, 4);
            before_hash = (before_hash ^ u) * 1099511628211ULL;
        }
    // the relief's smallest valley (finishing): largest ball that reaches everywhere within the quality's tolerance
    double valley_r = in.valley_r;
    if (fin && in.hf && in.hf->ok() && std::isnan(valley_r))
        valley_r = smallest_valley_radius(*in.hf, quality_detail_tol(in.quality), quality_detail_frac(in.quality), in.threads);
    if (fin && !std::isnan(valley_r)) {
        if (valley_r <= 0) out.feature = "valleys narrower than 0.5 mm";
        else out.feature = "smallest valley about " + mm(2 * valley_r) + " mm wide";
    }
    // the smallest feature for "Fine detail first": the valley the Fine tolerance finds (0.5 mm when even a
    // 0.5 mm ball misses it)
    double fine_feature = NAN;
    if (fin && in.fine_first && in.hf && in.hf->ok()) {
        const double vr = smallest_valley_radius(*in.hf, quality_detail_tol(Quality::Fine), quality_detail_frac(Quality::Fine), in.threads);
        fine_feature = 2 * std::max(vr, 0.25);
    }
    auto tip_width = [](const Tool& t) { return t.kind == ToolKind::VBit ? 2 * t.rt : 2 * t.R; };
    bool any_owned = false;
    for (auto& c : tools) any_owned |= c.owned;
    out.none_marked = !any_owned;

    auto evaluate = [&](int i) {
        Eval e;
        e.idx = i;
        const ToolChoice& c = tools[i];
        const std::string& tt = c.type;
        // type filter per op
        bool type_ok = false;
        switch (ty) {
            case OpType::Roughing: type_ok = tt == "flat"; break;
            case OpType::Finishing: type_ok = tt == "ball" || tt == "vbit"; break;
            case OpType::Detail: type_ok = tt == "ball" || tt == "vbit"; break;
            case OpType::Contour: type_ok = tt == "flat"; break;
            case OpType::Cutout: type_ok = tt == "flat"; break;
            case OpType::Pocket: type_ok = tt == "flat"; break;
            case OpType::Drill: type_ok = tt == "drill" || tt == "flat"; break;
            case OpType::Thread: type_ok = tt == "thread_mill"; break;
            case OpType::Engrave: type_ok = tt == "vbit" || tt == "chamfer"; break;
            case OpType::Chamfer: type_ok = tt == "chamfer" || tt == "vbit"; break;
            case OpType::VCarve: type_ok = tt == "vbit" || tt == "chamfer"; break;
        }
        if (!type_ok) return e;
        if (metal && !c.metal) { e.why = c.name + ": not a metal bit"; return e; }
        Operation op;
        op.type = ty;
        op.tool_id = c.id;
        if (!fill_from_preset(*in.job, op, in.material)) { e.why = c.name + ": no feeds for " + in.material; return e; }
        Tool t;
        try { t = tool_from_library(*in.job, c.id, 1); } catch (...) { e.why = c.name + ": unusable tool data"; return e; }
        RecPick& p = e.p;
        p.tool = i;
        p.owned = c.owned;
        // ---- reach. Relief passes: how deep the bit must go below the material still standing around it on the
        // stock the earlier passes leave (99.5th percentile + kLocalReachMargin within the flute); otherwise the old rule: the flute
        // beyond the deepest cut from the stock top.
        std::string reach;
        double depth_for_collar = in.depth;
        if (before) {
            char key[200];
            std::snprintf(key, sizeof key, "lr|%d|%.5f|%.5f|%.5f|%.5f|%.5f|%016llx", (int)t.kind, t.R, t.rt, t.half_angle, t.flute, t.shank_lim, before_hash);
            LocalReach lr;
            if (in.reach_cache && in.reach_cache->count(key)) lr = (*in.reach_cache)[key];
            else {
                lr = local_reach(*in.hf, *before, t, 0.02, in.threads);
                if (in.reach_cache) (*in.reach_cache)[key] = lr;
            }
            p.reach = lr;
            p.might_rub = lr.need > t.flute + 1e-9;
            if (lr.p995 + kLocalReachMargin > t.flute + 1e-9) {
                e.why = c.name + ": flute " + mm(t.flute) + " mm, but it must reach " + mm(lr.p995) + " mm below the material around it";
                return e;
            }
            char rb[200];
            std::snprintf(rb, sizeof rb, "reaches %s mm below the material around it (flute %s mm)", mm(lr.need).c_str(), mm(t.flute).c_str());
            reach = rb;
            depth_for_collar = lr.need;
        } else {
            if (t.flute + 1e-9 < need) {
                e.why = c.name + ": flute " + mm(t.flute) + " mm does not reach " + mm(need) + " mm";
                return e;
            }
            reach = "reaches " + mm(in.depth) + " mm (flute " + mm(t.flute) + " mm)";
        }
        // an unmeasured stick-out is assumed = the shoulder length (LS); no "UNCHECKED" nag, only the collar
        // warning when the depth comes within 3 mm of it (shown with the job, not here). an assumed stick-out is the
        // shank's own shoulder, already judged by the reach above
        if (std::isnan(t.stickout) || t.stickout_assumed) {
            p.reach_unchecked = std::isnan(t.stickout);
        } else if (t.stickout + 1e-9 < depth_for_collar + kCollarClearance) {
            e.why = c.name + (t.stickout_assumed ? ": shoulder " : ": stick-out ") + mm(t.stickout) + " mm: the collar would hit the stock at " +
                    mm(depth_for_collar) + " mm";
            return e;
        }
        std::vector<std::string> parts = {reach};
        const double feed = op.feed > 0 ? op.feed : 300;
        const double W = std::max(in.area_w, 1.0), Dd = std::max(in.area_d, 1.0);
        double score = 0;
        switch (ty) {
            case OpType::Roughing: {
                const double d = 2 * t.R;
                if (d > std::min(W, Dd) / 3 + 1e-9) { e.why = c.name + ": " + mm(d) + " mm is too big for this job"; return e; }
                const double so = op.stepover > 0 ? std::min(op.stepover, d) : 0.4 * d;
                const double sd = op.stepdown > 0 ? op.stepdown : 1;
                const double vol = in.hf && in.hf->ok() ? in.hf->volume : W * Dd * in.depth * 0.5;
                const double mrr = so * sd * feed;  // mm3/min
                p.est_s = vol / std::max(mrr, 1.0) * 60 / 0.6;
                parts.push_back(mm(d) + " mm flat clears " + mm(mrr / 1000) + " cm\xC2\xB3/min");
                score = -std::log(std::max(p.est_s, 1.0));
                break;
            }
            case OpType::Finishing:
            case OpType::Detail: {
                p.scallop = quality_scallop(in.quality);
                p.stepover = std::max(0.01, std::floor(scallop_stepover(t, p.scallop) * 100) / 100);
                const double rows = Dd / p.stepover;
                p.est_s = rows * W / feed * 60 * 1.15;
                // every bit planned to the quality's target ridge on this relief's own slopes (slope-aware rows,
                // the preset cap): time from the row length that takes, and the ridge it leaves (plane model)
                if (in.hf && in.hf->ok()) {
                    p.ridge_target = quality_ridge((int)in.quality);
                    const RidgeEstimate E = ridge_estimate(*in.hf, t, p.ridge_target, scallop_stepover(t, p.scallop),
                                                           preset_cap_for(t, op.stepover, 0));
                    if (E.length > 0) {
                        p.stepover = E.base;
                        p.est_s = E.length / feed * 60 * 1.15;
                        p.ridge_med = E.med;
                        p.ridge_p95 = E.p95;
                        p.ridge_flat = E.flat_med;
                    }
                }
                double frac = 0;
                // a detail pass is judged at the finer detail tolerance, must be finer than the finishing bit before it (a V-bit
                // always is) and must have something left to cut
                if (ty == OpType::Detail && std::isfinite(in.finer_than) && t.kind == ToolKind::Ball && t.r_cut >= in.finer_than - 1e-6) {
                    e.why = c.name + ": not finer than the finishing bit";
                    return e;
                }
                if (ty == OpType::Detail && before && p.reach.cells == 0) {
                    e.why = c.name + ": the earlier passes leave nothing it can cut";
                    return e;
                }
                if (in.hf && in.hf->ok()) {
                    const double tol = ty == OpType::Detail ? quality_rest_tol(in.quality) : quality_detail_tol(in.quality);
                    char key[160];
                    std::snprintf(key, sizeof key, "%d|%.5f|%.5f|%.5f|%.5f|%.4f", (int)t.kind, t.R, t.rt, t.half_angle, t.flute, tol);
                    if (in.residual_cache && in.residual_cache->count(key)) frac = (*in.residual_cache)[key].frac_over;
                    else {
                        const Residual r = relief_residual(*in.hf, t, tol, in.threads);
                        if (in.residual_cache) (*in.residual_cache)[key] = r;
                        frac = r.frac_over;
                    }
                }
                const std::string bit = tt == "ball" ? mm(2 * t.R) + " mm ball" : mm(t.half_angle * 2) + "\xC2\xB0 V-bit";
                p.detail_frac = frac;
                const bool suits = frac <= quality_detail_frac(in.quality);
                if (suits) parts.push_back(bit + (std::isnan(valley_r) ? " reaches every valley" : " suits the " + mm(2 * std::max(valley_r, 0.25)) + " mm valleys"));
                else {
                    char b[120];
                    std::snprintf(b, sizeof b, " leaves detail in %.1f %% of the relief", frac * 100);
                    parts.push_back(bit + b);
                }
                // suiting bits first, then the fastest at the quality's target ridge (every bit is planned to the
                // same ridge, so no V-bit handicap); a smaller ridge breaks near ties (worth 3 % of the time)
                score = (suits ? 100 : -100 * frac) - std::log(std::max(p.est_s, 1.0));
                if (std::isfinite(p.ridge_p95) && p.ridge_target > 0) score -= 0.03 * std::min(1.0, p.ridge_p95 / p.ridge_target);
                // "Fine detail first": a bit finer than the smallest feature ranks before any other (Makera's way)
                if (in.fine_first && ty == OpType::Finishing && std::isfinite(fine_feature) && tip_width(t) < fine_feature - 1e-9) score += 200;
                // a detail pass: the ball that misses the least; a V-bit only after every fitting ball
                if (ty == OpType::Detail) score = -1000 * frac - 0.01 * std::log(std::max(p.est_s, 1.0)) - (tt == "vbit" ? 1000 : 0);
                break;
            }
            case OpType::Contour:
            case OpType::Cutout:
            case OpType::Pocket: {
                const double d = 2 * t.R;
                if (in.min_feature > 0 && d > in.min_feature + 1e-9) {
                    e.why = c.name + ": " + mm(d) + " mm does not fit the " + mm(in.min_feature) + " mm feature";
                    return e;
                }
                parts.push_back(mm(d) + " mm flat" + (in.min_feature > 0 ? " fits the " + mm(in.min_feature) + " mm feature" : ""));
                score = d - (d > 3.2 ? (d - 3.2) : 0) * 2;  // bigger is faster, up to the common 1/8"
                break;
            }
            case OpType::Drill: {
                const double d = 2 * t.R;
                if (in.hole_d > 0 && std::fabs(d - in.hole_d) > 0.05) {
                    e.why = c.name + ": " + mm(d) + " mm is not the " + mm(in.hole_d) + " mm hole";
                    return e;
                }
                parts.push_back(tt == "drill" ? mm(d) + " mm drill matches the holes" : mm(d) + " mm flat plunges the holes");
                score = tt == "drill" ? 2 : 1;
                break;
            }
            case OpType::Thread: {
                if (in.hole_d > 0 && std::fabs(in.hole_d - t.thread_drill) > kThreadHoleTol && std::fabs(in.hole_d - t.thread_d) > kThreadHoleTol) {
                    e.why = c.name + ": " + thread_name(t) + " needs a " + mm(t.thread_drill) + " mm hole, not " + mm(in.hole_d) + " mm";
                    return e;
                }
                parts.push_back("cuts " + thread_name(t) + " in a " + mm(t.thread_drill) + " mm hole");
                score = 1 - std::fabs(in.hole_d - t.thread_drill);
                break;
            }
            case OpType::Engrave: {
                const double target = in.quality == Quality::Draft ? 0.6 : in.quality == Quality::Fine ? 0.25 : 0.4;
                const double w = t.kind == ToolKind::VBit ? 2 * t.rt + 2 * in.depth * std::tan(t.half_angle * M_PI / 180) : 2 * t.R;
                char b[80];
                std::snprintf(b, sizeof b, "line about %.2f mm wide", w);
                parts.push_back(b);
                score = -std::fabs(w - target);
                break;
            }
            case OpType::VCarve: {
                const double ang = 2 * t.half_angle;
                const double target = in.quality == Quality::Draft ? 90 : in.quality == Quality::Fine ? 30 : 60;
                parts.push_back(mm(ang) + "\xC2\xB0 V" + (in.quality == Quality::Fine ? " (sharp detail)" : in.quality == Quality::Draft ? " (shallow, fast)" : ""));
                score = -std::fabs(ang - target) / 30;
                break;
            }
            case OpType::Chamfer: {
                const double reach_w = t.R - t.rt;
                if (in.chamfer_width > 0 && reach_w + 1e-9 < in.chamfer_width) {
                    e.why = c.name + ": cone too small for a " + mm(in.chamfer_width) + " mm chamfer";
                    return e;
                }
                parts.push_back(mm(2 * t.half_angle) + "\xC2\xB0 cone");
                score = -std::fabs(2 * t.half_angle - 90) / 45 + (tt == "chamfer" ? 0.5 : 0);
                break;
            }
        }
        if (!std::isnan(p.est_s) && relief) {
            std::string tline = "est. " + fmt_duration(p.est_s);
            if (fin && std::isfinite(p.ridge_med)) {  // 
                char rb[96];
                std::snprintf(rb, sizeof rb, " \xC2\xB7 ridges %.2f\xE2\x80\x93%.2f mm on slopes", p.ridge_med, p.ridge_p95);
                tline += rb;
            }
            parts.push_back(tline);
        }
        if (c.measured) score += 0.05;  // tie-break: your own measured entry
        if (!metal && c.metal) score -= 0.03;  // in wood / plastic a wood bit before an equal metal-duty one
        p.score = score;
        for (size_t k = 0; k < parts.size(); ++k) p.reason += (k ? " \xC2\xB7 " : "") + parts[k];
        e.ok = true;
        return e;
    };

    std::vector<Eval> evs;
    for (int i = 0; i < (int)tools.size(); ++i) {
        Eval e = evaluate(i);
        if (e.ok || !e.why.empty()) evs.push_back(std::move(e));
    }
    auto top = [&](bool owned_only) {
        std::vector<RecPick> v;
        for (auto& e : evs)
            if (e.ok && (!owned_only || e.p.owned)) v.push_back(e.p);
        std::stable_sort(v.begin(), v.end(), [](const RecPick& a, const RecPick& b) { return a.score > b.score; });
        std::vector<RecPick> r;
        std::set<std::string> seen;  // one entry per physical bit
        for (auto& p : v) {
            const auto& c = tools[p.tool];
            const std::string key = c.makera_id.empty() ? c.id : c.makera_id;
            if (!seen.insert(key).second) continue;
            r.push_back(p);
            if ((int)r.size() >= n) break;
        }
        return r;
    };
    out.picks = top(any_owned);
    // why the first pick
    if (fin && !out.picks.empty()) {
        RecPick& p0 = out.picks.front();
        const bool p0_suits = p0.detail_frac <= quality_detail_frac(in.quality);
        double w0 = NAN;
        try { w0 = tip_width(tool_from_library(*in.job, tools[p0.tool].id, 1)); } catch (...) {}
        bool bigger = false, bigger_suits = false;
        double fastest = 1e300;
        for (auto& e : evs) {
            if (!e.ok || (any_owned && !e.p.owned)) continue;
            const bool su = e.p.detail_frac <= quality_detail_frac(in.quality);
            if (su && std::isfinite(e.p.est_s)) fastest = std::min(fastest, e.p.est_s);
            double w = NAN;
            try { w = tip_width(tool_from_library(*in.job, tools[e.idx].id, 1)); } catch (...) {}
            if (std::isfinite(w0) && std::isfinite(w) && w > w0 + 1e-9) { bigger = true; bigger_suits |= su; }
        }
        if ((in.fine_first && std::isfinite(fine_feature) && std::isfinite(w0) && w0 < fine_feature - 1e-9) || (p0_suits && bigger && !bigger_suits))
            p0.pick_why = "smallest feature";
        else if (!std::isfinite(p0.est_s) || p0.est_s <= fastest * 1.0001)
            p0.pick_why = "speed";
        else
            p0.pick_why = "smoothness";
        p0.reason += " \xC2\xB7 picked for " + p0.pick_why;
    }
    // finishing: a pick that does not suit the valleys is no recommendation when nothing owned suits
    if (out.picks.empty() || (ty == OpType::Finishing && out.picks.front().score < 0)) {
        // why no owned bit fits, and what to buy
        std::string why;
        bool reach_fail = false, preset_fail = false, metal_fail = false;
        for (auto& e : evs)
            if ((!any_owned || tools[e.idx].owned) && !e.ok) {
                reach_fail |= e.why.find("does not reach") != std::string::npos || e.why.find("collar") != std::string::npos;
                preset_fail |= e.why.find("no feeds") != std::string::npos;
                metal_fail |= e.why.find("not a metal bit") != std::string::npos;
            }
        const char* kind = fin ? "ballnose" : ty == OpType::Roughing || ty == OpType::Contour || ty == OpType::Cutout || ty == OpType::Pocket ? "flat end mill"
                           : ty == OpType::Drill ? "drill" : ty == OpType::Thread ? "thread mill" : "V-bit";
        if (ty == OpType::Thread && in.hole_d > 0) why = "No owned thread mill suits the " + mm(in.hole_d) + " mm circles (M3 needs 2.5 mm, M5 needs 4.2 mm).";
        else if (ty == OpType::Drill && in.hole_d > 0) why = "No owned bit matches the " + mm(in.hole_d) + " mm holes: you need a " + mm(in.hole_d) + " mm drill.";
        else if (!out.picks.empty() && fin) {
            // the best owned bit stays the recommendation; a better bit is only a "consider buying" note
            char b[160];
            std::snprintf(b, sizeof b, "%.1f %%", out.picks.front().detail_frac * 100);
            why = "Your best owned bit leaves detail in " + std::string(b) + " of the relief. Consider buying a ballnose of " + mm(2 * std::max(valley_r, 0.25)) +
                  " mm or smaller for the " + (std::isnan(valley_r) ? std::string("finest valleys") : mm(2 * std::max(valley_r, 0.25)) + " mm valleys") + ".";
        }
        else if (out.picks.empty() && !reach_fail && (metal_fail || preset_fail))
            why = "No owned " + std::string(kind) + " is made for " + in.material + ": you need a " + (metal ? "metal-duty " : "") + kind +
                  " with feeds for " + in.material + " and ≥ " + mm(need) + " mm of flute.";
        else if (reach_fail || out.picks.empty())
            why = "No owned bit reaches " + mm(in.depth) + " mm: you need a " + (metal ? "metal-duty " : "") + kind + " with \xE2\x89\xA5 " + mm(need) +
                  " mm of flute" +
                  (fin && !std::isnan(valley_r) ? " (" + mm(2 * std::max(valley_r, 0.25)) + " mm or smaller for the valleys)" : "") + ".";
        if (metal_fail && reach_fail) why += " Your non-metal bits are left out for " + in.material + ".";
        if (preset_fail && reach_fail) why += " Some owned bits have no feeds for " + in.material + ".";
        out.none_reason = why;
        if (any_owned) {
            out.library = top(false);
            // keep only library bits that are not owned (they are what to buy)
            std::vector<RecPick> lib;
            for (auto& p : out.library)
                if (!p.owned) lib.push_back(p);
            out.library = lib;
        }
    }
    return out;
}

std::vector<std::vector<float>> predicted_chain(const Job& job, const Heightfield& hf, int threads) {
    std::vector<std::vector<float>> out;
    if (!hf.ok()) return out;
    std::vector<float> cur = stock_top_grid(hf);
    out.push_back(cur);
    for (auto& op : job.ops) {
        if (!is_2d(op.type) && op.chain) {
            try {
                ChainPass p;
                p.type = op.type;
                p.tool = tool_from_library(job, op.tool_id, op.tool_number);
                p.leave = op.type == OpType::Roughing ? std::max(0.0, op.stock_to_leave) : 0;
                p.stepdown = op.stepdown;
                if (op.type != OpType::Roughing || p.tool.kind == ToolKind::Flat) cur = predict_after(hf, cur, p, threads);
            } catch (...) {
            }
        }
        out.push_back(cur);
    }
    return out;
}

DetailSuggestion suggest_detail(const Job& job, const std::vector<ToolChoice>& tools, const Heightfield& hf, Quality q, int threads,
                                std::map<std::string, Residual>* rcache, std::map<std::string, LocalReach>* lcache) {
    DetailSuggestion S;
    S.tol = quality_rest_tol(q);
    if (!hf.ok()) return S;
    int f = -1;
    for (int i = 0; i < (int)job.ops.size(); ++i)
        if (job.ops[i].type == OpType::Finishing) f = i;
    if (f < 0) return S;
    for (int i = f + 1; i < (int)job.ops.size(); ++i)
        if (job.ops[i].type == OpType::Detail) S.have_detail = true;
    S.after_op = f;
    const auto chain = predicted_chain(job, hf, threads);
    const std::vector<float>& before = chain[(size_t)f + 1];
    S.missed_before = missed_frac(hf, before, S.tol);
    Tool ft;
    try { ft = tool_from_library(job, job.ops[f].tool_id, 1); } catch (...) { return S; }
    Operation op;
    op.type = OpType::Detail;
    RecInput in = rec_input_for(job, op, tools, &hf, nullptr, q);
    in.stock_before = &before;
    in.finer_than = ft.r_cut;
    in.threads = threads;
    in.residual_cache = rcache;
    in.reach_cache = lcache;
    RecResult r = recommend_bits(in, 12);
    double best = 1e9, best_t = 1e300;
    bool any_ball = false;
    for (auto& p : r.picks)
        if (p.owned && tools[p.tool].type == "ball") {
            Tool t;
            try { t = tool_from_library(job, tools[p.tool].id, 1); } catch (...) { continue; }
            if (t.r_cut < ft.r_cut - 1e-6) any_ball = true;
        }
    for (auto& p : r.picks) {
        if (!p.owned) continue;
        if (any_ball && tools[p.tool].type != "ball") continue;  // a V-bit only when no owned ball fits
        Tool t;
        try { t = tool_from_library(job, tools[p.tool].id, 1); } catch (...) { continue; }
        if (t.r_cut >= ft.r_cut - 1e-6 && !(t.kind == ToolKind::VBit && ft.kind == ToolKind::Ball)) continue;  // must be finer than the finishing bit
        ChainPass cp;
        cp.type = OpType::Detail;
        cp.tool = t;
        const double after = missed_frac(hf, predict_after(hf, before, cp, threads), S.tol);
        S.others.push_back({p.tool, after});
        const double tt = std::isnan(p.est_s) ? 1e300 : p.est_s;
        if (after < best - 0.001 || (after < best + 0.001 && tt < best_t)) {
            best = after;
            best_t = tt;
            S.tool = p.tool;
            S.missed_after = after;
            S.reach = p.reach;
            S.est_s = std::isnan(p.est_s) ? NAN : p.est_s * std::min(1.0, 3 * S.missed_before + 0.02);
        }
    }
    char b[400];
    if (S.missed_before <= 0.01) {
        std::snprintf(b, sizeof b, "The finishing bit leaves detail in %.1f %% of the relief (over %.2f mm): no detail pass needed.", 100 * S.missed_before, S.tol);
        S.line = b;
        return S;
    }
    if (S.tool < 0) {
        std::snprintf(b, sizeof b, "The finishing bit leaves detail in %.1f %% of the relief (over %.2f mm), and no owned smaller bit reaches it.",
                      100 * S.missed_before, S.tol);
        S.line = b;
        return S;
    }
    S.suggest = !S.have_detail;
    std::snprintf(b, sizeof b, "The finishing bit leaves detail in %.1f %% of the relief (over %.2f mm). A detail pass with the %s leaves %.1f %%.",
                  100 * S.missed_before, S.tol, tools[S.tool].name.c_str(), 100 * S.missed_after);
    S.line = b;
    return S;
}

double finishing_radius_before(const Job& job, int before) {
    double r = NAN;
    for (int i = 0; i < before && i < (int)job.ops.size(); ++i)
        if (job.ops[i].type == OpType::Finishing) {
            try { r = tool_from_library(job, job.ops[i].tool_id, 1).r_cut; } catch (...) {}
        }
    return r;
}

RecInput rec_input_for(const Job& job, const Operation& op, const std::vector<ToolChoice>& tools, const Heightfield* hf,
                       const Design* dsn, Quality q) {
    RecInput in;
    in.job = &job;
    in.tools = &tools;
    in.material = job.material_name2.empty() ? job.material_name1 : job.material_name2;
    in.type = op.type;
    in.quality = q;
    in.area_w = job.L;
    in.area_d = job.W;
    const double relief_depth = hf && hf->ok() ? -hf->zmin : 0;
    if (!is_2d(op.type)) {
        in.hf = hf;
        in.depth = relief_depth;
        if (hf && hf->ok()) { in.area_w = hf->fx1 - hf->fx0; in.area_d = hf->fy1 - hf->fy0; }
        return in;
    }
    in.depth = op.type == OpType::Chamfer ? 0 : op.depth;
    if (op.follow_surface) in.depth += relief_depth;
    in.chamfer_width = op.chamfer_width;
    if (dsn) {
        in.area_w = dsn->x1 - dsn->x0;
        in.area_d = dsn->y1 - dsn->y0;
        std::map<long, int> holes;
        double narrow = 0;
        for (auto& s : dsn->shapes) {
            if (!op.shapes.empty() && std::find(op.shapes.begin(), op.shapes.end(), s.id) == op.shapes.end()) continue;
            if (s.circle) ++holes[std::lround(s.r * 200)];
            if (!s.region.empty()) {
                const double w = std::min(s.x1 - s.x0, s.y1 - s.y0);
                if (w > 0 && (narrow == 0 || w < narrow)) narrow = w;
            }
        }
        int best = 0;
        for (auto& kv : holes)
            if (kv.second > best) { best = kv.second; in.hole_d = kv.first / 100.0; }
        // a pocket or an inside contour must fit the narrowest shape; an outside contour has no such limit
        if (op.type == OpType::Pocket || (op.type == OpType::Contour && op.side == Side::Inside)) in.min_feature = narrow;
    }
    return in;
}

}  // namespace z1
