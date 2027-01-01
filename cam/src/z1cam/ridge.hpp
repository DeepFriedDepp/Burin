// the plane ridge model in the engine.
//
// Ridge = the peak-to-peak height, measured straight up, of the surface a raster of parallel rows `s` apart leaves on a plane,
// with the tool following the plane exactly (drop cutter) and the rows dense along their length. The plane's slope is `theta`
// (degrees from horizontal); `phi` is the angle between the slope direction and the rows (0 = the slope runs along the rows,
// 90 = across them, the worst case). A slope along the rows costs much less ridge because the moving tool sweeps its whole
// profile (F(w) = min_a [profile(hypot(a, w)) - g_u a]).
//
// Every finishing bit shape works (flat-tip V, sharp V, ball, flat, tapered ball): only the tool's geometric cutting profile
// (Tool::cone_h up to its radius R) is used.
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "z1cam/tool.hpp"

namespace z1 {

// Ridge (mm) for rows s mm apart on a plane with slope theta (deg) at angle phi (deg) to the rows. Exact model, slow-ish
// (~1 ms): use RidgeTable for many lookups.
double plane_ridge(const Tool& t, double s, double theta_deg, double phi_deg);

// The model tabulated for one tool and one target ridge: the widest row spacing that keeps the ridge <= target at each
// slope (0 .. 85 deg in 2.5 deg steps) and direction (0 .. 90 deg in 7.5 deg steps), never wider than s_hi; and the ridge
// each of `spacings` leaves there. Lookups round theta and phi UP to the next node (conservative: ridge grows with both).
struct RidgeTable {
    double target = 0, s_hi = 0;
    static constexpr int kTheta = 35;   // 0, 2.5, ... 85
    static constexpr int kPhi = 13;     // 0, 7.5, ... 90
    static constexpr double dTheta = 2.5, dPhi = 7.5;
    std::vector<double> allowed;                 // [it * kPhi + ip]
    std::vector<double> spacings;                // as asked
    std::vector<std::vector<double>> ridge_at;   // [k][it * kPhi + ip]
    static int node(double theta_deg, double phi_deg);  // conservative node index
    double allowed_at(double theta_deg, double phi_deg) const { return allowed[(size_t)node(theta_deg, phi_deg)]; }
    double ridge(int k, double theta_deg, double phi_deg) const { return ridge_at[(size_t)k][(size_t)node(theta_deg, phi_deg)]; }
    // slope angle (deg) and its angle to the rows (deg) from the gradient components along (gu) and across (gv) the rows
    static void angles(double gu, double gv, double& theta_deg, double& phi_deg);
};

// Built once per (tool geometry, target, s_hi, spacings) and cached for the process (thread-safe).
std::shared_ptr<const RidgeTable> ridge_table(const Tool& t, double target, double s_hi, const std::vector<double>& spacings = {});

// target ridge per quality (Draft 0.15, Normal 0.10, Fine 0.05 mm). Quality index 0 Draft, 1 Normal, 2 Fine.
double quality_ridge(int quality);
// A job that names only a flat-ground scallop: the target that goes with it (<= 0.005 Fine, >= 0.02 Draft, else Normal).
double ridge_for_scallop(double scallop);

}  // namespace z1
