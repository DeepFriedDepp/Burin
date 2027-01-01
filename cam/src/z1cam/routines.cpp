#include "z1cam/routines.hpp"

#include <algorithm>
#include <cstdio>
#include <stdexcept>

#include "z1cam/json.hpp"
#include "z1cam/post.hpp"

namespace z1 {

namespace {
std::string f2(double v) { return fmt2(v); }
}  // namespace

namespace {
// Is (x, y) (stock frame) a safe Z-probe point on the stock top? Empty = yes, else why not.
std::string z_point_problem(double x, double y, const RoutineInput& in, double rt) {
    const double edge = rt + 1;
    if (x < edge || x > in.L - edge || y < edge || y > in.W - edge) return "too close to the stock edge";
    if (in.have_bed) {
        const double bx = x + in.stock_x, by = y + in.stock_y;
        for (auto& k : in.clamps) {
            // a clamp lower than the stock top cannot be over it
            if (!std::isnan(k.z_top) && k.z_top < in.H - 1e-9) continue;
            if (footprint_dist(k, bx, by) < rt + in.machine.clearance + 1) return "clamp '" + k.name + "' covers it";
        }
    }
    return std::string();
}
}  // namespace

RoutinePlan plan_routines(const RoutineSettings& r, const RoutineInput& in) {
    RoutinePlan p;
    const double L = in.L, W = in.W, H = in.H;
    const V3 sh = origin_in_stock(in.origin, L, W, H);
    auto ox = [&](double x) { return x - sh.x; };
    auto oy = [&](double y) { return y - sh.y; };
    auto oz = [&](double z) { return z - sh.z; };
    p.sentence = origin_sentence(in.origin);
    p.first_tool = in.first_tool;
    p.ex0 = in.ex0; p.ey0 = in.ey0; p.ex1 = in.ex1; p.ey1 = in.ey1;
    if (!(p.ex1 > p.ex0) || !(p.ey1 > p.ey0)) { p.ex0 = 0; p.ey0 = 0; p.ex1 = L; p.ey1 = W; }
    const double rt = r.probe_tip / 2;
    const bool corner = in.origin.corner != OriginCorner::Centre;

    // ---- working area (= the trace rectangle) on the bed: must stay inside the machine's travel
    if (in.have_bed) {
        p.area_known = true;
        p.area_bx0 = p.ex0 + in.stock_x; p.area_by0 = p.ey0 + in.stock_y;
        p.area_bx1 = p.ex1 + in.stock_x; p.area_by1 = p.ey1 + in.stock_y;
        // the machine's reach (soft limits relative to anchor 1) replaces the plate's edges. The tool centre is what
        // the firmware checks: the path area (tool centre), and the trace rectangle when a boundary trace is written.
        const bool cen = std::isfinite(in.cx0) && std::isfinite(in.cy0) && std::isfinite(in.cx1) && std::isfinite(in.cy1) && in.cx1 >= in.cx0;
        p.area_cx0 = (cen ? in.cx0 : p.ex0) + in.stock_x; p.area_cy0 = (cen ? in.cy0 : p.ey0) + in.stock_y;
        p.area_cx1 = (cen ? in.cx1 : p.ex1) + in.stock_x; p.area_cy1 = (cen ? in.cy1 : p.ey1) + in.stock_y;
        const bool against = in.bracket_on && stock_snap_of(in.machine, true, L, W, in.stock_x, in.stock_y) == StockSnap::Bracket;
        const double tol = std::isfinite(in.reach_tol) ? in.reach_tol : reach_tol(in.machine, against);
        p.reach_tol = tol;
        const ReachRect rr = machine_reach(in.machine);
        p.spare_left = p.area_cx0 - rr.x0; p.spare_front = p.area_cy0 - rr.y0;
        p.spare_right = rr.x1 - p.area_cx1; p.spare_back = rr.y1 - p.area_cy1;
        char b[260];
        auto side = [&](const char* nm, double spare) {
            if (spare >= tol - 1e-6) return;
            if (spare < -1e-6) std::snprintf(b, sizeof b, "the %s %.2f mm out of reach", nm, -spare);
            else std::snprintf(b, sizeof b, "the %s only %.2f mm inside the reach (%.1f mm needed: board placed by the plate's edges)", nm, spare, tol);
            p.area_problems.push_back(b);
        };
        side("left", p.spare_left);
        side("front", p.spare_front);
        side("right", p.spare_right);
        side("back", p.spare_back);
        if (r.embed && r.trace) {  // our own boundary trace runs the first bit's centre round the working area (+ radius)
            const double tmin = std::min({p.area_bx0 - rr.x0, p.area_by0 - rr.y0, rr.x1 - p.area_bx1, rr.y1 - p.area_by1});
            if (tmin < tol - 1e-6) {
                std::snprintf(b, sizeof b, "the boundary trace (path + tool radius) %.2f mm %s", std::fabs(tmin),
                              tmin < 0 ? "out of reach" : "inside the reach only");
                p.area_problems.push_back(b);
            }
        }
        p.area_fits = p.area_problems.empty();
        std::snprintf(b, sizeof b, "Path area X %.1f\xE2\x80\x93%.1f, Y %.1f\xE2\x80\x93%.1f (tool centre, bed)", p.area_cx0, p.area_cx1, p.area_cy0,
                      p.area_cy1);
        p.area_line = b;
        if (p.area_fits) {
            std::snprintf(b, sizeof b, " \xE2\x80\x94 in the Z1's reach \xE2\x9C\x93 (spare: left %.1f, front %.1f, right %.1f, back %.1f mm)",
                          p.spare_left, p.spare_front, p.spare_right, p.spare_back);
            p.area_line += b;
        } else {
            p.area_line += " \xE2\x80\x94 out of the Z1's reach: ";
            for (size_t i = 0; i < p.area_problems.size(); ++i) p.area_line += (i ? ", " : "") + p.area_problems[i];
        }
        // clamps only: against the bracket the working area always overlaps it by the tool radius (the guard's bracket
        // clearance line says what matters there)
        for (auto& k : in.clamps)
            if (p.area_bx0 < k.x1 && p.area_bx1 > k.x0 && p.area_by0 < k.y1 && p.area_by1 > k.y0)
                p.area_notes.push_back("the working area reaches over " + std::string(k.bracket ? "the " : "clamp '") + k.name +
                                       (k.bracket ? "" : "'") + " (the guard checks every move's height there)");
    }

    // ---- 0. work origin from the L-bracket (no motion): G10 L2 P0 with anchor 1 + the origin's offset from the inside corner
    const bool against = in.have_bed && in.bracket_on &&
                         stock_snap_of(in.machine, true, L, W, in.stock_x, in.stock_y) == StockSnap::Bracket;
    if (against) {
        const Bracket& bk = in.machine.bracket;
        p.origin_dx = in.stock_x + sh.x - bk.ix();
        p.origin_dy = in.stock_y + sh.y - bk.iy();
        if (r.bracket_origin) {
            RoutineStep s;
            s.kind = "origin_set";
            s.title = "Work origin from the L-bracket";
            s.verified = false;
            s.evidence = "the command Makera Studio sends live for an origin \"from anchor 1\"; anchor 1's machine coordinates from the "
                         "Z1 built-in config";
            p.have_origin_set = true;
            p.g10_x = bk.anchor_mx + p.origin_dx;
            p.g10_y = bk.anchor_my + p.origin_dy;
            s.gcode = {"G10 L2 P0 X" + f2(p.g10_x) + " Y" + f2(p.g10_y)};
            s.detail = "No motion. Sets X0 Y0 at (" + f2(p.origin_dx) + ", " + f2(p.origin_dy) +
                       ") from the L-bracket's inside corner (anchor 1 at machine X " + f2(bk.anchor_mx) + " Y " + f2(bk.anchor_my) +
                       (bk.anchor_measured ? "" : ", UNVERIFIED: the Z1 built-in value; your machine's may differ") +
                       "). Push the stock firmly into the bracket's corner first.";
            p.steps.push_back(s);
        } else {
            p.bracket_origin_manual = true;
        }
    }
    if (!r.any() && !(r.sensor_step && in.first_tool > 0)) return p;

    bool z_probe = r.z_probe;
    if (in.origin.z_bed && r.xy_probe && !z_probe) {
        z_probe = true;
        p.warnings.push_back("Z0 is the bed but the XY probe sets Z0 on the stock top: the Z probe (on the bed) is switched on so Z0 ends up "
                             "on the bed.");
    }

    // ---- 1. change to the probe
    if (r.needs_probe() || z_probe) {
        RoutineStep s;
        s.kind = "probe_change";
        s.title = "Change to the wired probe";
        s.verified = false;
        s.evidence = "T0 is a probe in the Z1 firmware; M495 runs the same change itself. Makera never writes T0 M6 into a file";
        s.gcode = {"T0 M6"};
        s.detail = "The machine stops, lifts and moves to the change position, and beeps. Plug in the wired probe, then confirm "
                   "(main button or Confirm in the app). The firmware measures the probe on the tool-length sensor.";
        p.steps.push_back(s);
    }

    // ---- 2. XY origin probe (before the Z probe: the corner probe sets Z0 at its corner, and the Z point is in X0/Y0)
    if (r.xy_probe) {
        RoutineStep s;
        s.kind = "xy_probe";
        s.verified = false;
        s.evidence = "M480 outside-corner / boss-centre probe in the Z1 firmware and Makera's controller; Makera sends it live, never in a file";
        p.have_xy = true;
        if (corner) {
            const int sx = corner_sx(in.origin.corner), sy = corner_sy(in.origin.corner);
            const double cx = sx > 0 ? 0 : L, cy = sy > 0 ? 0 : W;
            p.xy_start = {cx + sx * r.xy_inset, cy + sy * r.xy_inset, 0};
            p.xy_touch = {p.xy_start, {cx - sx * rt, p.xy_start.y, -r.xy_depth}, {p.xy_start.x, cy - sy * rt, -r.xy_depth}};
            s.title = std::string("XY corner probe (") + corner_words(in.origin.corner) + ")";
            char b[96];
            std::snprintf(b, sizeof b, "M480.%d X%s Y%s Z%s D%s", corner_probe_subcode(in.origin.corner), f2(r.xy_dist).c_str(),
                          f2(r.xy_dist).c_str(), f2(r.xy_depth).c_str(), f2(r.probe_tip).c_str());
            // M400: the firmware's corner probe starts from the *real-time* position when its line arrives and does not
            // wait for queued moves, so the move to the start point must be finished first
            s.gcode = {"G0 X" + f2(ox(p.xy_start.x)) + " Y" + f2(oy(p.xy_start.y)), "M400", b};
            s.detail = "Moves the probe (at the top of travel) over the stock " + f2(r.xy_inset) + " mm in from the corner, waits until "
                       "it is there (M400), probes the top (Z0), "
                       "then moves " + f2(r.xy_dist - r.xy_inset) + " mm past each side face, lowers to " + f2(r.xy_depth) +
                       " mm below the top and probes the face. X0 / Y0 = the faces, allowing for the " + f2(r.probe_tip) +
                       " mm stylus. Ends over the corner at the top of travel.";
            if (r.xy_inset < rt + 1) p.warnings.push_back("XY probe: start inset is smaller than the stylus radius + 1 mm.");
            if (r.xy_dist < r.xy_inset + rt + 2)
                p.warnings.push_back("XY probe: the probe distance must exceed the inset + stylus radius + 2 mm, or it starts inside the stock.");
            if (2 * r.xy_inset >= std::min(L, W)) p.warnings.push_back("XY probe: the stock is too small for this start inset.");
        } else {
            p.xy_start = {L / 2, W / 2, 0};
            const double dx = L / 2 + r.xy_dist, dy = W / 2 + r.xy_dist;
            p.xy_touch = {p.xy_start, {-rt, W / 2, -r.xy_depth}, {L + rt, W / 2, -r.xy_depth}, {L / 2, -rt, -r.xy_depth}, {L / 2, W + rt, -r.xy_depth}};
            s.title = "XY centre probe (all four faces)";
            char b[96];
            std::snprintf(b, sizeof b, "M480.10 X%s Y%s Z%s D%s", f2(dx).c_str(), f2(dy).c_str(), f2(r.xy_depth).c_str(), f2(r.probe_tip).c_str());
            s.gcode = {"G0 X" + f2(ox(p.xy_start.x)) + " Y" + f2(oy(p.xy_start.y)), "M400", b};
            s.detail = "Moves the probe over the stock centre, waits until it is there (M400), probes the top (Z0), then each pair of "
                       "opposite faces " + f2(r.xy_depth) +
                       " mm below the top. X0 / Y0 = midway between the faces.";
        }
        if (!(r.xy_depth > 0.3) || r.xy_depth > H - 0.5) p.warnings.push_back("XY probe: the face depth must be between 0.3 mm and the stock height - 0.5 mm.");
        if (against) p.warnings.push_back("XY probe with the stock against the L-bracket: the probe moves out past the faces where the bracket is.");
        s.points = p.xy_touch;
        p.steps.push_back(s);
    }

    // ---- leveling grid (computed before the Z probe: in the automatic mode its first point is the probe point)
    if (r.level) {
        const double m = std::max(r.level_margin, rt + 0.5);
        const double gx0 = std::max(p.ex0, 0.0) + m, gx1 = std::min(p.ex1, L) - m;
        const double gy0 = std::max(p.ey0, 0.0) + m, gy1 = std::min(p.ey1, W) - m;
        const int nx = std::clamp(r.level_nx, 2, 15), ny = std::clamp(r.level_ny, 2, 15);
        if (nx != r.level_nx || ny != r.level_ny) p.warnings.push_back("Leveling: points per side limited to 2..15 (the firmware's grid).");
        if (gx1 - gx0 < 1 || gy1 - gy0 < 1) {
            p.warnings.push_back("Leveling skipped: the job area minus the edge margin is empty.");
        } else {
            p.have_grid = true;
            p.grid_x0 = gx0; p.grid_y0 = gy0; p.grid_w = gx1 - gx0; p.grid_d = gy1 - gy0;
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    const int ii = j % 2 ? nx - 1 - i : i;  // the firmware's back-and-forth order
                    p.grid.push_back({gx0 + p.grid_w * ii / (nx - 1), gy0 + p.grid_d * j / (ny - 1), 0});
                }
        }
    }

    // ---- 3. leveling (before the centre Z probe, which then sets Z0 with the correction on: one probe change)
    if (p.have_grid) {
        RoutineStep s;
        s.kind = "leveling";
        s.verified = false;
        s.evidence = "M495 leveling -> firmware rectangular grid (G32) with firmware compensation; Makera sends it live, never in a file";
        const int nx = std::clamp(r.level_nx, 2, 15), ny = std::clamp(r.level_ny, 2, 15);
        s.title = "Surface leveling " + std::to_string(nx) + " x " + std::to_string(ny);
        char b[120];
        std::snprintf(b, sizeof b, "M495 X%sY%sA%sB%sI%dJ%dH%s", f2(ox(p.grid_x0)).c_str(), f2(oy(p.grid_y0)).c_str(), f2(p.grid_w).c_str(),
                      f2(p.grid_d).c_str(), nx, ny, f2(r.level_height).c_str());
        s.gcode = {b, "G0 Z" + f2(oz(in.safe_z))};
        s.detail = "Probes " + std::to_string(nx * ny) + " points over X " + f2(ox(p.grid_x0)) + ".." + f2(ox(p.grid_x0 + p.grid_w)) + ", Y " +
                   f2(oy(p.grid_y0)) + ".." + f2(oy(p.grid_y0 + p.grid_d)) + ", moving " + f2(r.level_height) +
                   " mm above the surface between points. The firmware then corrects every later move by the measured height "
                   "(bilinear, relative to the first point). The correction is lost at reset.";
        if (in.origin.z_bed) s.detail += " Z0 is the bed: the correction follows the stock top, through-cuts included.";
        s.points = p.grid;
        p.steps.push_back(s);
    }

    // ---- 4. Z probe (centre of the stock top by default)
    if (z_probe) {
        RoutineStep s;
        s.kind = "z_probe";
        s.verified = false;
        s.evidence = "M495 Z probe in the Z1 firmware; Makera sends it live (buffered before play), never in a file";
        V3 pt;
        if (r.z_point_mode == 2) pt = {r.z_x, r.z_y, 0};
        else if (in.origin.z_bed) pt = {10, -10, 0};
        else if (r.z_point_mode == 1) {
            if (p.have_grid) pt = p.grid.front();
            else if (corner) {
                const int sx = corner_sx(in.origin.corner), sy = corner_sy(in.origin.corner);
                pt = {(sx > 0 ? 0 : L) + sx * 10.0, (sy > 0 ? 0 : W) + sy * 10.0, 0};
            } else pt = {L / 2, W / 2, 0};
        } else {
            pt = {L / 2, W / 2, 0};
            const std::string why = z_point_problem(pt.x, pt.y, in, rt);
            if (!why.empty()) {
                // nearest safe point on a 1 mm grid over the stock top
                double best = 1e300;
                V3 bp = pt;
                for (double y = 0; y <= W; y += 1)
                    for (double x = 0; x <= L; x += 1) {
                        const double d = std::hypot(x - pt.x, y - pt.y);
                        if (d >= best || !z_point_problem(x, y, in, rt).empty()) continue;
                        best = d;
                        bp = {x, y, 0};
                    }
                if (best < 1e300) {
                    p.z_moved = true;
                    char b[240];
                    std::snprintf(b, sizeof b, "Z probe moved from the stock centre to X %s Y %s (%.1f mm away): %s.", f2(ox(bp.x)).c_str(),
                                  f2(oy(bp.y)).c_str(), best, why.c_str());
                    p.z_note = b;
                    p.warnings.push_back(p.z_note);
                    pt = bp;
                } else {
                    p.z_note = "No safe Z probe point on the stock top: " + why + ". Move the clamps or set the point by hand.";
                    p.warnings.push_back(p.z_note);
                }
            }
        }
        p.z_wanted = (r.z_point_mode == 0 && !in.origin.z_bed) ? V3{L / 2, W / 2, 0} : pt;
        const bool on_stock = pt.x >= rt && pt.x <= L - rt && pt.y >= rt && pt.y <= W - rt;
        pt.z = on_stock ? 0 : -H;
        p.z_point = pt;
        p.have_z = true;
        if (r.z_point_mode == 2 && !in.origin.z_bed && on_stock) {
            const std::string why = z_point_problem(pt.x, pt.y, in, rt);
            if (!why.empty()) p.warnings.push_back("Z probe point: " + why + ".");
        }
        if (in.origin.z_bed && on_stock)
            p.warnings.push_back("Z probe: Z0 is the bed but the probe point is on the stock: Z0 would be the stock top. Move the point "
                                 "onto the bed beside the stock.");
        if (!in.origin.z_bed && !on_stock)
            p.warnings.push_back("Z probe: the point is off the stock: Z0 would be the bed, not the stock top. Move it onto the stock.");
        if (p.have_grid && !in.origin.z_bed && std::hypot(pt.x - p.grid.front().x, pt.y - p.grid.front().y) > 1)
            p.warnings.push_back("Z probe after leveling: Z0 is set at the probe point while the firmware's correction (relative to the "
                                 "first grid point) is on. UNVERIFIED whether the firmware allows for it; if not, every depth is off by "
                                 "the height difference between the two points.");
        s.title = in.origin.z_bed ? "Z probe on the bed (Z0 = bed)"
                  : r.z_point_mode == 0 ? (p.z_moved ? "Z probe on the stock top (moved from the centre)" : "Z probe at the centre of the stock top")
                                        : "Z probe on the stock top (Z0 = top)";
        char b[96];
        std::snprintf(b, sizeof b, "M495 X%sY%sO%sF%s", f2(ox(p.ex0)).c_str(), f2(oy(p.ey0)).c_str(), f2(pt.x - p.ex0).c_str(),
                      f2(pt.y - p.ey0).c_str());
        s.gcode = {b, "G0 Z" + f2(oz(in.safe_z))};
        s.detail = "Lifts to the top of travel, moves over X " + f2(ox(pt.x)) + " Y " + f2(oy(pt.y)) +
                   ", probes down (fast, then slow) and sets Z0 at the touch point. Then the file lifts to safe Z.";
        s.points = {pt};
        p.steps.push_back(s);
    }

    // ---- 5. boundary trace: corners of the working area
    const double cx[5] = {p.ex0, p.ex0, p.ex1, p.ex1, p.ex0}, cy[5] = {p.ey0, p.ey1, p.ey1, p.ey0, p.ey0};
    auto trace_step = [&](bool with_change) {
        RoutineStep s;
        s.kind = "trace";
        p.have_trace = true;
        for (int k = 0; k < 4; ++k) s.points.push_back({cx[k], cy[k], in.safe_z});
        const std::string area = in.extent_has_radius ? "the working area (every toolpath + the tool radius)" : "the job's X/Y extent";
        if (r.trace_mode == 1) {
            s.title = "Boundary trace (probe laser, top of travel)";
            s.verified = false;
            s.evidence = "M495 margin scan in the Z1 firmware; Makera sends it live, never in a file";
            char b[96];
            std::snprintf(b, sizeof b, "M495 X%sY%sC%sD%s", f2(ox(p.ex0)).c_str(), f2(oy(p.ey0)).c_str(), f2(ox(p.ex1)).c_str(), f2(oy(p.ey1)).c_str());
            s.gcode = {b};
            s.detail = "With the probe loaded, the machine switches on the probe's laser and traces " + area +
                       " at the top of travel (1000 mm/min). Watch the laser dot.";
        } else {
            s.title = "Boundary trace with T" + std::to_string(in.first_tool) + " (safe Z, spindle off)";
            s.verified = true;
            s.evidence = "plain G0 moves, the dialect of every Makera export";
            if (with_change) s.gcode.push_back("T" + std::to_string(in.first_tool) + " M6");
            s.gcode.push_back("G0 Z" + f2(oz(in.safe_z)));
            for (int k = 0; k < 5; ++k) s.gcode.push_back("G0 X" + f2(ox(cx[k])) + " Y" + f2(oy(cy[k])));
            s.detail = (with_change ? "After the change to T" + std::to_string(in.first_tool) +
                                          (in.first_tool_name.empty() ? std::string() : " (" + in.first_tool_name + ")") + ", the bit"
                                    : std::string("The bit")) +
                       " traces " + area + " " + f2(in.safe_z) + " mm above the stock top with the spindle off. Watch that it stays "
                       "where you expect and clear of the bracket and clamps.";
        }
        p.steps.push_back(s);
    };
    if (r.trace && r.trace_mode == 1) trace_step(false);  // needs the probe loaded: before the bit change

    // ---- 6. tool-length measurement at the sensor: the first bit's change right after the probing
    const bool sensor = r.sensor_step && in.first_tool > 0;
    if (sensor) {
        RoutineStep s;
        s.kind = "sensor";
        s.title = "Tool-length measurement at the sensor (T" + std::to_string(in.first_tool) + ")";
        s.verified = true;
        s.evidence = "T<n> M6 is in every Makera export; the firmware measures every changed bit on the tool-length sensor";
        s.gcode = {"T" + std::to_string(in.first_tool) + " M6"};
        s.detail = "Change to T" + std::to_string(in.first_tool) + (in.first_tool_name.empty() ? std::string() : " (" + in.first_tool_name + ")") +
                   ": unplug the probe, fit the bit, confirm. The firmware lifts, goes to the tool-length sensor and measures the bit, "
                   "so the Z0 found with the probe is right for the bit.";
        p.have_sensor = true;
        p.steps.push_back(s);
    }
    if (r.trace && r.trace_mode == 0) trace_step(!sensor);

    // ---- reach / clamp heads-up (the guard checks the exact moves)
    if (in.have_bed) {
        std::vector<KeepOut> zones = in.clamps;
        if (in.bracket_on) for (auto& k : bracket_keepouts(in.machine.bracket)) zones.push_back(k);
        auto check = [&](double x, double y, double z_stock, double rad, const std::string& what) {
            const double bx = x + in.stock_x, by = y + in.stock_y, bz = z_stock + H;
            // the probe's centre against the machine's reach (soft limits), not the plate's edges
            const ReachRect rr = machine_reach(in.machine);
            (void)rad;
            if (bx < rr.x0 || by < rr.y0 || bx > rr.x1 || by > rr.y1) {
                char b[220];
                std::snprintf(b, sizeof b, "%s at bed X%.1f Y%.1f is out of reach (the machine reaches X %.2f..%.2f, Y %.2f..%.2f).", what.c_str(), bx, by,
                              rr.x0, rr.x1, rr.y0, rr.y1);
                p.warnings.push_back(b);
            }
            for (auto& k : zones) {
                const double kc = keepout_clearance(in.machine, k);
                if (!std::isnan(k.z_top) && bz >= k.z_top + kc) continue;
                if (footprint_dist(k, bx, by) < rad + kc) {
                    p.warnings.push_back(what + " hits " + (k.bracket ? "the " + k.name : "clamp '" + k.name + "'") + ".");
                    break;
                }
            }
        };
        if (p.have_xy) {
            if (corner) {
                const int sx = corner_sx(in.origin.corner), sy = corner_sy(in.origin.corner);
                const double ccx = sx > 0 ? 0 : L, ccy = sy > 0 ? 0 : W;
                check(ccx - sx * (r.xy_dist - r.xy_inset), p.xy_start.y, -r.xy_depth, rt, "XY probe (X face)");
                check(p.xy_start.x, ccy - sy * (r.xy_dist - r.xy_inset), -r.xy_depth, rt, "XY probe (Y face)");
            } else {
                check(-r.xy_dist, W / 2, -r.xy_depth, rt, "XY probe (left)");
                check(L + r.xy_dist, W / 2, -r.xy_depth, rt, "XY probe (right)");
                check(L / 2, -r.xy_dist, -r.xy_depth, rt, "XY probe (front)");
                check(L / 2, W + r.xy_dist, -r.xy_depth, rt, "XY probe (back)");
            }
        }
        if (p.have_z) check(p.z_point.x, p.z_point.y, p.z_point.z, rt, "Z probe point");
        for (auto& g : p.grid) { size_t n0 = p.warnings.size(); check(g.x, g.y, 0, rt, "Leveling point"); if (p.warnings.size() > n0) break; }
        if (p.have_trace)
            for (int k = 0; k < 4; ++k) {
                const double xs[4] = {p.ex0, p.ex0, p.ex1, p.ex1}, ys[4] = {p.ey0, p.ey1, p.ey1, p.ey0};
                size_t n0 = p.warnings.size();
                check(xs[k], ys[k], in.safe_z, 0, "Boundary trace corner");
                if (p.warnings.size() > n0) break;
            }
    }
    return p;
}

void routines_from_json(const Json& r, RoutineSettings& R) {
    auto flag = [&](const char* k, bool d) { const Json* v = r.get(k); return v && v->t == Json::T::Bool ? v->b : d; };
    auto num = [&](const char* k, double d) { const Json* v = r.get(k); return v && v->t == Json::T::Num ? v->num : d; };
    auto str = [&](const char* k, const std::string& d) { const Json* v = r.get(k); return v && v->t == Json::T::Str ? v->str : d; };
    R.embed = flag("embed", true);  // older job files had no "embed" key: their routines were in the file
    R.probe_tip = num("probe_tip", R.probe_tip);
    R.xy_probe = flag("xy_probe", R.xy_probe);
    R.xy_inset = num("xy_inset", R.xy_inset);
    R.xy_dist = num("xy_dist", R.xy_dist);
    R.xy_depth = num("xy_depth", R.xy_depth);
    R.z_probe = flag("z_probe", R.z_probe);
    const std::string zm = str("z_point_mode", "");
    if (zm == "centre" || zm == "center") R.z_point_mode = 0;
    else if (zm == "auto") R.z_point_mode = 1;
    if (const Json* zp = r.get("z_point"))
        if (zp->t == Json::T::Arr && zp->arr.size() == 2) {
            R.z_point_mode = 2;
            R.z_x = zp->arr[0].num_or(0);
            R.z_y = zp->arr[1].num_or(0);
        }
    R.sensor_step = flag("sensor_step", R.sensor_step);
    R.bracket_origin = flag("bracket_origin", R.bracket_origin);
    R.level = flag("level", R.level);
    R.level_nx = (int)num("level_nx", R.level_nx);
    R.level_ny = (int)num("level_ny", R.level_ny);
    R.level_margin = num("level_margin", R.level_margin);
    R.level_height = num("level_height", R.level_height);
    R.trace = flag("trace", R.trace);
    R.trace_mode = str("trace_mode", "bit") == "laser" ? 1 : 0;
    if (!(R.probe_tip > 0)) throw std::runtime_error("job: routines probe_tip must be > 0");
}

std::string routines_to_json(const RoutineSettings& R) {
    auto tf = [](bool b) { return std::string(b ? "true" : "false"); };
    std::string s = "{\"embed\": " + tf(R.embed) + ", \"probe_tip\": " + f2(R.probe_tip) + ", \"xy_probe\": " + tf(R.xy_probe) +
                    ", \"xy_inset\": " + f2(R.xy_inset) + ", \"xy_dist\": " + f2(R.xy_dist) + ", \"xy_depth\": " + f2(R.xy_depth) +
                    ", \"z_probe\": " + tf(R.z_probe);
    if (R.z_point_mode == 2) s += ", \"z_point\": [" + f2(R.z_x) + ", " + f2(R.z_y) + "]";
    else s += std::string(", \"z_point_mode\": \"") + (R.z_point_mode == 1 ? "auto" : "centre") + "\"";
    s += ", \"sensor_step\": " + tf(R.sensor_step) + ", \"bracket_origin\": " + tf(R.bracket_origin);
    s += ", \"level\": " + tf(R.level) + ", \"level_nx\": " + std::to_string(R.level_nx) + ", \"level_ny\": " + std::to_string(R.level_ny) +
         ", \"level_margin\": " + f2(R.level_margin) + ", \"level_height\": " + f2(R.level_height) + ", \"trace\": " + tf(R.trace) +
         ", \"trace_mode\": \"" + (R.trace_mode == 1 ? "laser" : "bit") + "\"}";
    return s;
}

std::vector<std::string> routine_lines(const RoutinePlan& p) {
    std::vector<std::string> out;
    if (p.steps.empty()) return out;
    out.push_back("; Burin machine routines. UNVERIFIED in a file: Makera sends these live before play.");
    out.push_back("; Leave the app's Auto Z, leveling and framing options OFF (they would run twice).");
    for (auto& s : p.steps) {
        out.push_back("; Burin routine: " + s.title + (s.verified ? "" : " (UNVERIFIED)"));
        for (auto& l : s.gcode) out.push_back(l);
    }
    out.push_back("; Burin routines end");
    return out;
}

std::string routine_sheet(const RoutineSettings& r, const RoutinePlan& p, const std::vector<std::pair<int, std::string>>& tool_changes) {
    std::string s = "## Machine routines (in file order)\n\n";
    if (p.steps.empty()) {
        s += "No routines in this file. Set the work origin by hand: " + p.sentence + "\n\n";
    } else {
        s += r.embed ? "These routines are **written into the G-code**. In the phone app leave Auto Z, leveling and framing **off**.\n\n"
                     : "Routines are **not** written into the file (*write routines into the file* is off). Use the app's start options "
                       "instead.\n\n";
        s += "| # | Routine | G-code | Status | What happens |\n|---|---|---|---|---|\n";
        int n = 0;
        for (auto& st : p.steps) {
            std::string code;
            for (auto& l : st.gcode) {
                if (!code.empty()) code += "<br>";
                code += "`" + l + "`";
                if (code.size() > 200) { code += "<br>…"; break; }
            }
            s += "| " + std::to_string(++n) + " | " + st.title + " | " + code + " | " + (st.verified ? "VERIFIED" : "**UNVERIFIED**") + " | " +
                 st.detail + " |\n";
        }
        for (auto& tc : tool_changes)
            s += "| " + std::to_string(++n) + " | Tool change to T" + std::to_string(tc.first) + " + length measurement | `T" +
                 std::to_string(tc.first) + " M6` | VERIFIED | Manual change to " + tc.second +
                 "; confirm only after the probe is unplugged. The firmware measures the bit on the tool sensor. |\n";
        s += "\n";
    }
    if (p.have_xy) {
        if (p.xy_touch.size() == 3) {
            s += "- **Before starting:** set a rough XY origin within " + fmt2(std::max(1.0, r.xy_inset - r.probe_tip / 2 - 1)) +
                 " mm of the corner (laser crosshair is fine). The probe starts " + fmt2(r.xy_inset) + " mm in from it.\n";
            s += "- **Edges that must be square:** the two side faces meeting at that corner, flat and vertical for at least " +
                 fmt2(r.xy_depth + 1) + " mm below the top and " + fmt2(r.xy_inset + 5) + " mm along each face from the corner. "
                 "Nothing may stand within " + fmt2(r.xy_dist - r.xy_inset + 5) + " mm outside those faces.\n";
        } else {
            s += "- **Before starting:** set a rough XY origin near the stock centre. All four side faces must be square and free for " +
                 fmt2(r.xy_dist + 5) + " mm outside the stock.\n";
        }
    }
    s += "- Probe stylus diameter used: " + fmt2(r.probe_tip) + " mm (**UNVERIFIED**: measure it).\n";
    for (auto& w : p.warnings) s += "- **Warning:** " + w + "\n";
    s += "\n";
    return s;
}

}  // namespace z1
