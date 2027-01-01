#include "z1cam/ridge.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <thread>

namespace z1 {

namespace {

constexpr double kDw = 0.0005;  // offset resolution across the row (mm)

// The swept profile across the row, F(w) = min_a [p(hypot(a, w)) - gu a], on w = 0, kDw, ... R (p = the tool's geometric
// cutting profile, +inf beyond R). p o hypot is convex in a (p convex and non-decreasing, hypot convex), so a golden-section
// search over a in [0, sqrt(R^2 - w^2)] finds the minimum (gu >= 0, so the best a is >= 0).
std::vector<double> swept_profile(const Tool& t, double gu) {
    const double R = t.R;
    const int nw = (int)std::ceil(R / kDw);
    std::vector<double> F((size_t)nw + 1);
    auto p = [&](double r) { return t.cone_h(std::min(r, R)); };
    const double gr = 0.5 * (std::sqrt(5.0) - 1);
    for (int k = 0; k <= nw; ++k) {
        const double w = std::min(R, k * kDw);
        const double amax = std::sqrt(std::max(0.0, R * R - w * w));
        auto f = [&](double a) { return p(std::hypot(a, w)) - gu * a; };
        if (gu <= 0 || amax <= 0) { F[(size_t)k] = f(0); continue; }
        double lo = 0, hi = amax;
        double x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo);
        double f1 = f(x1), f2 = f(x2);
        for (int it = 0; it < 48; ++it) {
            if (f1 <= f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = f(x1); }
            else { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = f(x2); }
        }
        F[(size_t)k] = std::min({f(0), f(amax), f1, f2});
    }
    return F;
}

// ridge for rows s apart with cross slope gv >= 0, given the swept profile F
double ridge_from(const std::vector<double>& F, double R, double s, double gv) {
    if (!(s > 0)) return 0;
    const int nw = (int)F.size() - 1;
    auto e = [&](double off) {
        const double a = std::fabs(off);
        if (a > R + 1e-12) return (double)INFINITY;
        const double q = a / kDw;
        const int i = std::min(nw - 1, (int)q);
        const double fr = std::min(1.0, q - i);
        return F[(size_t)i] * (1 - fr) + F[(size_t)i + 1] * fr - gv * off;
    };
    const double dy = std::min(kDw, s / 100);
    const int ny = std::max(2, (int)std::ceil(s / dy));
    double lo = INFINITY, hi = -INFINITY;
    const int jr = (int)std::ceil(R / s) + 1;
    for (int k = 0; k < ny; ++k) {
        const double y = k * s / ny;
        double env = (double)INFINITY;
        for (int j = -jr; j <= jr; ++j) env = std::min(env, e(y - j * s));
        if (!std::isfinite(env)) continue;
        lo = std::min(lo, env);
        hi = std::max(hi, env);
    }
    return std::isfinite(lo) ? std::max(0.0, hi - lo) : INFINITY;
}

double widest(const std::vector<double>& F, double R, double gv, double target, double s_hi) {
    if (ridge_from(F, R, s_hi, gv) <= target) return s_hi;
    double lo = 0.001, hi = s_hi;
    if (ridge_from(F, R, lo, gv) > target) return lo;
    for (int it = 0; it < 30 && hi - lo > 1e-5; ++it) {
        const double m = 0.5 * (lo + hi);
        (ridge_from(F, R, m, gv) <= target ? lo : hi) = m;
    }
    return lo;
}

void split(double theta_deg, double phi_deg, double& gu, double& gv) {
    const double g = std::tan(std::min(theta_deg, 89.0) * M_PI / 180);
    gu = std::fabs(g * std::cos(phi_deg * M_PI / 180));
    gv = std::fabs(g * std::sin(phi_deg * M_PI / 180));
}

}  // namespace

double plane_ridge(const Tool& t, double s, double theta_deg, double phi_deg) {
    double gu, gv;
    split(theta_deg, phi_deg, gu, gv);
    return ridge_from(swept_profile(t, gu), t.R, s, gv);
}

int RidgeTable::node(double theta_deg, double phi_deg) {
    const int it = std::clamp((int)std::ceil(theta_deg / dTheta - 1e-9), 0, kTheta - 1);
    const int ip = std::clamp((int)std::ceil(phi_deg / dPhi - 1e-9), 0, kPhi - 1);
    return it * kPhi + ip;
}

void RidgeTable::angles(double gu, double gv, double& theta_deg, double& phi_deg) {
    const double g = std::hypot(gu, gv);
    theta_deg = std::atan(g) * 180 / M_PI;
    phi_deg = g > 1e-12 ? std::atan2(std::fabs(gv), std::fabs(gu)) * 180 / M_PI : 0;
}

std::shared_ptr<const RidgeTable> ridge_table(const Tool& t, double target, double s_hi, const std::vector<double>& spacings) {
    static std::mutex mx;
    static std::map<std::string, std::shared_ptr<const RidgeTable>> cache;
    char kb[200];
    std::snprintf(kb, sizeof kb, "%d|%.6f|%.6f|%.6f|%.6f|%.6f", (int)t.kind, t.R, t.rt, t.half_angle, target, s_hi);
    std::string key = kb;
    for (double s : spacings) {
        std::snprintf(kb, sizeof kb, "|%.6f", s);
        key += kb;
    }
    {
        std::lock_guard<std::mutex> lk(mx);
        auto it = cache.find(key);
        if (it != cache.end()) return it->second;
    }
    auto T = std::make_shared<RidgeTable>();
    T->target = target;
    T->s_hi = s_hi;
    T->spacings = spacings;
    const int n = RidgeTable::kTheta * RidgeTable::kPhi;
    T->allowed.assign((size_t)n, s_hi);
    T->ridge_at.assign(spacings.size(), std::vector<double>((size_t)n, 0.0));
    std::atomic<int> next{0};
    const int nth = std::max(1, std::min(16, (int)std::thread::hardware_concurrency()));
    std::vector<std::thread> th;
    for (int k = 0; k < nth; ++k)
        th.emplace_back([&]() {
            for (int i; (i = next++) < n;) {
                const int it = i / RidgeTable::kPhi, ip = i % RidgeTable::kPhi;
                double gu, gv;
                split(it * RidgeTable::dTheta, ip * RidgeTable::dPhi, gu, gv);
                const auto F = swept_profile(t, gu);
                T->allowed[(size_t)i] = widest(F, t.R, gv, target, s_hi);
                for (size_t q = 0; q < spacings.size(); ++q) T->ridge_at[q][(size_t)i] = ridge_from(F, t.R, spacings[q], gv);
            }
        });
    for (auto& x : th) x.join();
    // monotone in theta (a steeper plane never allows wider rows): guards the bisection against grid noise
    for (int ip = 0; ip < RidgeTable::kPhi; ++ip)
        for (int it = 1; it < RidgeTable::kTheta; ++it) {
            double& a = T->allowed[(size_t)(it * RidgeTable::kPhi + ip)];
            a = std::min(a, T->allowed[(size_t)((it - 1) * RidgeTable::kPhi + ip)]);
        }
    std::lock_guard<std::mutex> lk(mx);
    cache[key] = T;
    return T;
}

double quality_ridge(int q) { return q == 0 ? 0.15 : q == 2 ? 0.05 : 0.10; }
double ridge_for_scallop(double scallop) {
    if (!(scallop > 0)) return 0.10;
    if (scallop <= 0.005) return 0.05;
    if (scallop >= 0.02) return 0.15;
    return 0.10;
}

}  // namespace z1
