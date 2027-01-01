#include "z1cam/guard.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "z1cam/json.hpp"
#include "z1cam/thread.hpp"
#include "z1cam/mesh_index.hpp"
#include "z1cam/scene.hpp"
#include "z1cam/cancel.hpp"

namespace z1 {

namespace {

double kvnum(const HeaderRecord* r, const char* k, double d) {
    if (!r) return d;
    auto it = r->kv.find(k);
    return it == r->kv.end() ? d : std::atof(it->second.c_str());
}

void write_bmp(const std::string& path, int w, int h, const std::vector<unsigned char>& rgb) {
    int row = (w * 3 + 3) & ~3;
    int size = 54 + row * h;
    std::vector<unsigned char> buf(size, 0);
    auto put32 = [&](int off, int v) { for (int i = 0; i < 4; ++i) buf[off + i] = (unsigned char)(v >> (8 * i)); };
    buf[0] = 'B'; buf[1] = 'M';
    put32(2, size); put32(10, 54); put32(14, 40); put32(18, w); put32(22, h);
    buf[26] = 1; buf[28] = 24; put32(34, row * h);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const unsigned char* p = &rgb[((size_t)y * w + x) * 3];
            unsigned char* q = &buf[54 + (size_t)y * row + x * 3];  // BMP rows bottom-up == our y-up
            q[0] = p[2]; q[1] = p[1]; q[2] = p[0];
        }
    std::ofstream f(path, std::ios::binary);
    f.write((const char*)buf.data(), buf.size());
}

}  // namespace


ParseEnv guard_parse_env(const GuardOptions& o) {
    ParseEnv e;
    e.expand = o.expand_routines;
    e.probe_tip = o.probe_tip;
    if (o.use_machine) {
        e.stock_x = o.stock_x;
        e.stock_y = o.stock_y;
        e.sensor_x = o.machine.sensor_x;
        e.sensor_y = o.machine.sensor_y;
        e.z_travel = o.machine.z_travel;
        e.clear_z = o.machine.clear_z;
        for (auto& k : o.machine.keepouts)
            if (k.id == "tool_sensor" && !std::isnan(k.z_top)) e.sensor_top = k.z_top;
        e.anchor_known = true;
        e.anchor_mx = o.machine.bracket.anchor_mx;
        e.anchor_my = o.machine.bracket.anchor_my;
        e.anchor_bx = o.machine.bracket.ix();
        e.anchor_by = o.machine.bracket.iy();
    }
    return e;
}

GuardReport run_guard(const GuardOptions& o) {
    auto T0 = std::chrono::steady_clock::now();
    GuardReport R;
    const ParseEnv penv = guard_parse_env(o);
    GCodeFile g = o.gcode_text.empty() ? load_gcode(o.gcode, &penv) : parse_gcode(o.gcode_text, o.gcode, &penv);
    R.lint = lint_z1(g);
    R.routines = g.routines;
    R.origin_shift = g.origin_shift;
    R.origin_type = g.origin_type;
    // tool-change trips (the firmware measuring a tool) are expected at the sensor
    auto is_change_trip = [](const Move& m) { return m.fw && m.fwkind == 1; };

    // stock
    const HeaderRecord* st = g.first("STOCK");
    R.L = kvnum(st, "length", 0);
    R.W = kvnum(st, "width", 0);
    R.H = kvnum(st, "height", 0);
    if (R.L <= 0 || R.W <= 0 || R.H <= 0) throw std::runtime_error("no usable ;@MKR|STOCK record");

    // tools
    Json lib;
    bool have_lib = false;
    if (o.library_json.t == Json::T::Obj) { lib = o.library_json; have_lib = true; }
    else if (!o.library.empty()) { lib = load_json_file(o.library); have_lib = true; }
    R.tools = tools_from_header(g, have_lib ? &lib : nullptr);
    if (R.tools.empty()) throw std::runtime_error("no ;@MKR|TOOL records");
    for (auto& t : R.tools) {
        if (t.probe) continue;  // the probe's nominal geometry is covered by the routines note
        // the tool-length sensor sets each bit's Z, so an unmeasured stick-out is no longer an open risk of its own:
        // it is assumed from the shoulder length (LS) and the collar warning (cut depth within 3 mm of it) covers it. Notes only.
        if (std::isnan(t.stickout))
            R.notes.push_back("T" + std::to_string(t.number) + " (" + t.name + "): stick-out unknown (no shoulder length): collar not modelled");
        else if (t.stickout_assumed)
            R.notes.push_back("T" + std::to_string(t.number) + " (" + t.name + "): stick-out ASSUMED " + std::to_string(t.stickout).substr(0, 5) +
                              " mm (the shoulder length); collar modelled at the shank radius there");
        else {
            if (t.stickout_example)
                R.notes.push_back("T" + std::to_string(t.number) + " (" + t.name + "): stick-out is an example value, check it on your bit");
            if (std::isnan(t.collar_r))
                R.unchecked.push_back("T" + std::to_string(t.number) + ": collar outline unknown, collar checked at shank radius only");
            if (std::isnan(t.nut_r))
                R.unchecked.push_back("T" + std::to_string(t.number) + ": collet-nut outline unknown, not checked");
        }
    }
    // the machine's own config.txt gives the soft limits and axis rates (machine file "reach"); X / Y travel is
    // checked below. The Z soft limit depends on each bit's length in the holder (not known): never near it on a bed job.
    if (o.use_machine)
        R.notes.push_back("machine reach: X/Y soft limits checked (" + reach_source_label(o.machine) +
                          "); the Z soft limit is not checked (it needs each bit's length; a bed job stays far above it)");
    if (!g.routine_lines.empty() || std::any_of(g.routines.begin(), g.routines.end(), [](const RoutineEvent& e) { return e.unverified; })) {
        R.unchecked.push_back("machine routines in this file (probing / leveling / trace) are UNVERIFIED on the Z1: Makera sends them live, "
                              "never in a file. Their motion is modelled from the firmware source; probe stylus length and housing are "
                              "nominal");
    }
    for (auto& e : g.routine_errors) R.routine_notes.push_back(e.text);
    throw_if_cancelled();

    std::vector<Violation> viol;
    auto add_v = [&](Violation v) { viol.push_back(std::move(v)); };

    // --- rectangle / stock-bottom / spindle checks (cheap, per move end points + samples)
    {
        std::map<int, Violation> rect, bottom;
        for (auto& m : g.moves) {
            if (m.fw) continue;  // routine moves: the probe works outside the stock by design; tool-change trips go to the sensor
            if (std::isnan(m.b.x) || std::isnan(m.b.z)) continue;
            int n = 1;
            if (!std::isnan(m.a.x) && !std::isnan(m.a.z)) {
                double len = std::hypot(m.b.x - m.a.x, m.b.y - m.a.y);
                n = std::max(1, (int)std::ceil(len / 0.5));
            }
            for (int k = 1; k <= n; ++k) {
                double u = (double)k / n;
                double x = std::isnan(m.a.x) ? m.b.x : m.a.x + (m.b.x - m.a.x) * u;
                double y = std::isnan(m.a.y) ? m.b.y : m.a.y + (m.b.y - m.a.y) * u;
                double z = std::isnan(m.a.z) ? m.b.z : m.a.z + (m.b.z - m.a.z) * u;
                if (z < 0) {
                    double d = std::max({0.0 - x, x - R.L, 0.0 - y, y - R.W});
                    if (d > o.rect_tol + 1e-9) {
                        auto& v = rect[m.line];
                        if (d > v.depth) v = {"outside_rect", m.line, x, y, z, d, "tool centre outside the material rectangle below the stock top"};
                    }
                }
                if (z < -R.H - 1e-9) {
                    double d = -R.H - z;
                    auto& v = bottom[m.line];
                    if (d > v.depth) v = {"below_stock", m.line, x, y, z, d, "tool tip below the stock bottom (spoilboard)"};
                }
            }
        }
        for (auto& kv : rect) add_v(kv.second);
        for (auto& kv : bottom) add_v(kv.second);
    }

    // --- machine keep-outs (tool-length sensor ...): every known part of the tool body, on every
    // move (cuts, plunges, rapids), must stay `clearance` away from each keep-out footprint while
    // that part is below the keep-out's top (unknown top = full height).
    if (!o.use_machine) {
        R.unchecked.push_back("machine keep-outs (tool-length sensor) not checked: no machine file");
        if (!o.clamps.empty()) R.unchecked.push_back("clamps not checked: the stock's position on the bed is unknown (no machine file)");
        R.unchecked.push_back("bed limits not checked: no machine file");
    } else {
        const Machine& M = o.machine;
        for (auto& msg : check_stock_on_bed(M, R.L, R.W, o.stock_x, o.stock_y))
            add_v({"keepout", 0, o.stock_x, o.stock_y, 0, 0, msg});
        for (auto& msg : stock_overhang(M, R.L, R.W, o.stock_x, o.stock_y)) R.app.warnings.push_back(msg);
        {  // the work origin: not under a clamp. it need not be reachable itself (Makera's app sets it
           // from anchor 1 + an offset without moving there), but jogging to it would halt the machine: a warning
            const V3 os = g.origin_shift;
            const double bx = os.x + o.stock_x, by = os.y + o.stock_y;
            const ReachRect rr = machine_reach(M);
            if (rr.x0 - bx > 1e-6 || bx - rr.x1 > 1e-6 || rr.y0 - by > 1e-6 || by - rr.y1 > 1e-6) {
                char b[260];
                std::snprintf(b, sizeof b, "the work origin (bed X %.2f Y %.2f) is out of the machine's reach: set it in Makera's app with "
                              "Set Origin -> Anchor1 + offset, never by jogging to it (\"Current Pos\")", bx, by);
                R.app.warnings.push_back(b);
            }
            for (auto& k : o.clamps)
                if (footprint_dist(k, bx, by) < M.clearance)
                    add_v({"clamp", 0, os.x, os.y, os.z, M.clearance - footprint_dist(k, bx, by),
                           "the work origin (" + g.origin_type + ") is under or next to clamp '" + k.name + "': it cannot be probed or set there"});
            for (auto& k : M.keepouts)
                if (!k.bracket && footprint_dist(k, bx, by) < keepout_clearance(M, k))  // the bracket corner is an origin on purpose
                    add_v({"keepout", 0, os.x, os.y, os.z, keepout_clearance(M, k) - footprint_dist(k, bx, by),
                           "the work origin is on or next to the " + k.name});
        }

        for (auto& k : M.keepouts)
            if (!k.measured)
                R.unchecked.push_back("keep-out '" + k.name + "': provisional size" +
                                      (std::isnan(k.z_top) ? ", height unknown (treated as full height)" : "") +
                                      ", not measured on this machine");
        // body parts per tool: (radius, height of the part's lowest point above the tip)
        std::map<int, std::vector<std::pair<double, double>>> parts;
        for (auto& t : R.tools) {
            auto& p = parts[t.number];
            // the cutting part's widest radius up to the flute length, the shank above it (a narrow bit on a
            // wider shank is not a shank-wide cylinder down to its tip)
            const double rc = std::max(t.r_cut, t.R);
            p.push_back({rc, 0.0});
            if (t.shank_r > rc + 1e-9) p.push_back({t.shank_r, std::max(0.0, t.flute)});
            if (!std::isnan(t.stickout) && !std::isnan(t.collar_eff_r)) p.push_back({t.collar_eff_r, t.stickout});
            if (!std::isnan(t.nut_r) && !std::isnan(t.nut_bottom)) p.push_back({t.nut_r, t.nut_bottom});
        }
        double reach = 0;
        for (auto& kv : parts) for (auto& pr : kv.second) reach = std::max(reach, pr.first);
        reach += M.clearance;
        std::map<int, Violation> ko, cl, bed;
        const ReachRect mreach = machine_reach(M);  // the tool centre's reach on the bed plate
        for (auto& k : M.keepouts)
            if (k.bracket) R.bracket_clear_h = INFINITY;
        struct Zone { const KeepOut* k; bool clamp; };
        std::vector<Zone> zones;
        for (auto& k : M.keepouts) zones.push_back({&k, false});
        for (auto& k : o.clamps) zones.push_back({&k, true});
        for (auto& m : g.moves) {
            if (std::isnan(m.b.x) || std::isnan(m.b.y) || std::isnan(m.b.z)) continue;
            auto pit = parts.find(m.tool);
            if (pit == parts.end()) continue;
            const bool trip = is_change_trip(m);
            int n = 1;
            if (!std::isnan(m.a.x) && !std::isnan(m.a.y) && !std::isnan(m.a.z)) {
                double len = std::hypot(m.b.x - m.a.x, m.b.y - m.a.y);
                n = std::max(1, (int)std::ceil(len / 0.5));
            }
            for (int k = 0; k <= n; ++k) {
                if (k == 0 && n > 1 && (std::isnan(m.a.x) || std::isnan(m.a.z))) continue;
                double u = (double)k / n;
                double x = std::isnan(m.a.x) ? m.b.x : m.a.x + (m.b.x - m.a.x) * u;
                double y = std::isnan(m.a.y) ? m.b.y : m.a.y + (m.b.y - m.a.y) * u;
                double z = std::isnan(m.a.z) ? m.b.z : m.a.z + (m.b.z - m.a.z) * u;
                const double bx = x + o.stock_x, by = y + o.stock_y, bz = z + R.H;
                {  // the tool centre inside the machine's reach (soft limits), with the placement's tolerance
                    // (firmware routine moves go to machine positions: no placement tolerance)
                    const double tol = m.fw ? 0.0 : o.reach_tol;
                    // left, front, right, back
                    const double sides[4] = {mreach.x0 + tol - bx, mreach.y0 + tol - by, bx - (mreach.x1 - tol), by - (mreach.y1 - tol)};
                    int worst = 0;
                    for (int q = 1; q < 4; ++q)
                        if (sides[q] > sides[worst]) worst = q;
                    const double over = sides[worst];
                    if (over > 1e-6) {
                        auto& v = bed[m.line * 4 + (m.fw ? 1 : 0)];
                        if (over > v.depth) {
                            static const char* side_name[4] = {"left", "front", "right", "back"};
                            const double lim[4] = {mreach.x0, mreach.y0, mreach.x1, mreach.y1};
                            const double past = over - tol;  // > 0: beyond the soft limit itself
                            char b[320];
                            if (past > 1e-6)
                                std::snprintf(b, sizeof b, "%s at bed X%.2f Y%.2f: %.2f mm beyond the machine's reach at the %s (%s %s %.2f): "
                                              "the machine halts with a soft limit",
                                              m.fw ? "routine move" : m.motion == 0 ? "rapid" : "cut", bx, by, past, side_name[worst],
                                              worst % 2 ? "Y" : "X", worst < 2 ? "from" : "up to", lim[worst]);
                            else
                                std::snprintf(b, sizeof b, "%s at bed X%.2f Y%.2f: only %.2f mm inside the machine's reach at the %s (%s %s %.2f); "
                                              "a board placed by the plate's edges needs %.1f mm (the plate is tied to anchor 1 only by a photo)",
                                              m.fw ? "routine move" : m.motion == 0 ? "rapid" : "cut", bx, by, tol - over, side_name[worst],
                                              worst % 2 ? "Y" : "X", worst < 2 ? "from" : "up to", lim[worst], tol);
                            v = {"outside_bed", m.line, x, y, z, over, b};
                            v.fw = m.fw;
                            v.routine = m.routine;
                        }
                    }
                }
                // at the firmware's clearance height (machine Z clear_z, -3 on this machine) nothing on the bed can be reached
                const bool at_top = bz >= M.z_travel + M.clear_z - 0.01;
                for (auto& zn : zones) {
                    const KeepOut& kz = *zn.k;
                    if (at_top) break;
                    if (!zn.clamp && trip) continue;  // the firmware measures tools on the sensor: expected there
                    double d = footprint_dist(kz, bx, by);
                    if (d >= reach) continue;
                    const double kc = keepout_clearance(M, kz);
                    if (kz.bracket)  // how tall a bracket this move would still clear
                        for (auto& pr : pit->second)
                            if (d < pr.first + kc) R.bracket_clear_h = std::min(R.bracket_clear_h, bz + pr.second - kc);
                    for (auto& pr : pit->second) {
                        if (!std::isnan(kz.z_top) && bz + pr.second >= kz.z_top + kc) continue;
                        double depth = pr.first + kc - d;
                        if (depth <= 1e-9) continue;
                        auto& v = (zn.clamp ? cl : ko)[m.line * 4 + (m.fw ? 1 : 0)];
                        if (depth > v.depth) {
                            char b[240];
                            std::snprintf(b, sizeof b, "%s (r %.2f mm at %.1f mm above the tip) within %.2f mm of %s%s, %s at bed X%.2f Y%.2f",
                                          m.tool == 0 ? "probe" : "tool", pr.first, pr.second, kc, zn.clamp ? "clamp " : "the ",
                                          kz.name.c_str(), m.fw ? "routine move" : m.motion == 0 ? "rapid" : "cut", bx, by);
                            v = {zn.clamp ? "clamp" : "keepout", m.line, x, y, z, depth, b};
                            v.fw = m.fw;
                            v.routine = m.routine;
                        }
                    }
                }
            }
        }
        for (auto& kv : ko) add_v(kv.second);
        for (auto& kv : cl) add_v(kv.second);
        for (auto& kv : bed) add_v(kv.second);

        // --- what Makera's app does with this file. Its Auto Z "Recommended" point is the path origin (the
        // smallest X / Y of the file's moves) + half the path size = the centre of the path box (seen on a real job);
        // its margin scan drives the probe laser round the path box (Carvera controller source: M495 X Y C D from the file's
        // extent). The stock outline is checked too: which outline Makera's Z1 app scans is UNVERIFIED.
        if (o.app_checks) {
            auto& A = R.app;
            A.ran = true;
            A.reach = mreach;
            A.tol = o.reach_tol;
            double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
            for (auto& m : g.moves) {
                if (m.fw || std::isnan(m.b.x) || std::isnan(m.b.y)) continue;
                x0 = std::min(x0, m.b.x); x1 = std::max(x1, m.b.x);
                y0 = std::min(y0, m.b.y); y1 = std::max(y1, m.b.y);
            }
            if (x1 < x0) { x0 = 0; y0 = 0; x1 = R.L; y1 = R.W; }
            A.px0 = x0; A.py0 = y0; A.px1 = x1; A.py1 = y1;
            const double sx = o.stock_x, sy = o.stock_y, tol = o.reach_tol;
            A.left = x0 + sx - mreach.x0; A.front = y0 + sy - mreach.y0; A.right = mreach.x1 - (x1 + sx); A.back = mreach.y1 - (y1 + sy);
            A.s_left = sx - mreach.x0; A.s_front = sy - mreach.y0; A.s_right = mreach.x1 - (sx + R.L); A.s_back = mreach.y1 - (sy + R.W);
            char b[400];
            auto sides_text = [&](double l, double f, double r, double k) {
                char t[160];
                std::snprintf(t, sizeof t, "left %.1f, front %.1f, right %.1f, back %.1f mm", l, f, r, k);
                return std::string(t);
            };
            // which sides fail and by how much, in words ("the front 2.83 mm out of reach")
            auto short_sides = [&](double l, double f, double r, double k, double need) {
                std::string s;
                const double v[4] = {l, f, r, k};
                static const char* nm[4] = {"left", "front", "right", "back"};
                for (int q = 0; q < 4; ++q)
                    if (v[q] < need - 1e-6) {
                        char t[120];
                        if (v[q] < -1e-6) std::snprintf(t, sizeof t, "the %s %.2f mm out of reach", nm[q], -v[q]);
                        else std::snprintf(t, sizeof t, "the %s only %.2f mm inside the reach (%.1f mm needed)", nm[q], v[q], need);
                        s += (s.empty() ? "" : ", ") + std::string(t);
                    }
                return s;
            };
            const double pmin = std::min({A.left, A.front, A.right, A.back});
            A.moves_ok = A.scan_ok = pmin >= tol - 1e-6;
            // which way the board (or the job on it) has to go, side by side ("move the board back by at least 0.57 mm")
            std::string advice;
            {
                const double need[4] = {tol - A.left, tol - A.front, tol - A.right, tol - A.back};
                static const char* dir[4] = {"right", "back", "left", "forward"};
                const bool x_both = need[0] > 1e-6 && need[2] > 1e-6, y_both = need[1] > 1e-6 && need[3] > 1e-6;
                if (x_both || y_both) {
                    advice = std::string("The job is ") + (x_both ? "wider" : "deeper") + " than the machine's reach: make it smaller";
                } else {
                    for (int q = 0; q < 4; ++q) {
                        if (need[q] <= 1e-6) continue;
                        char t[120];
                        std::snprintf(t, sizeof t, "%s %s by at least %.2f mm", advice.empty() ? "" : " and", dir[q], need[q]);
                        advice += t;
                    }
                    advice = (o.against_bracket ? "Move the job on the stock" : "Move the board") + advice +
                             (o.against_bracket ? "" : ", or use Snap to bracket");
                }
            }
            if (A.scan_ok) {
                std::snprintf(b, sizeof b, "Moves and Makera's margin scan (path box X %.2f..%.2f, Y %.2f..%.2f on the bed): in reach; spare %s",
                              x0 + sx, x1 + sx, y0 + sy, y1 + sy, sides_text(A.left, A.front, A.right, A.back).c_str());
                A.lines.push_back(b);
            } else {
                const std::string ss = short_sides(A.left, A.front, A.right, A.back, tol);
                std::snprintf(b, sizeof b, "Makera's margin scan runs round the path box (X %.2f..%.2f, Y %.2f..%.2f on the bed): %s; the scan "
                              "and the moves there can halt the machine with a soft limit. %s.",
                              x0 + sx, x1 + sx, y0 + sy, y1 + sy, ss.c_str(), advice.c_str());
                A.lines.push_back(b);
                Violation v{"app_scan", 0, x0, y0, 0, tol - pmin, b};
                v.part = "reach";
                add_v(v);
            }
            // Auto Z probe points: reachable, on the stock top away from its edges (probe tip + 1 mm), not under a clamp;
            // on a file that starts after a cut it is noted when the point is already cut (Auto Z must be off there, as the setup sheet
            // says). Candidates: the path-box centre ("Recommended" and the default in the phone app 1.0.5)
            // and, when GuardOptions::autoz_corner is set, the path corner + the Path Origin offset (app 1.0.0's 5 / 5). The one to use
            // is named; when none works, the usable point nearest the centre (or the corner + offset) is searched for on the stock top
            // and given as Path Origin offsets.
            const double edge = o.probe_tip / 2 + 1;
            bool reach_reason = false;
            auto probe_check = [&](double qx, double qy, bool& on_cut, bool& by_reach) -> std::string {  // stock frame
                const double px = qx + sx, py = qy + sy;
                std::string why;
                on_cut = false;
                by_reach = false;
                const double pr = std::min({px - mreach.x0, py - mreach.y0, mreach.x1 - px, mreach.y1 - py});
                if (pr < tol - 1e-6) {
                    why = pr < 0 ? "it is out of the machine's reach" : "it is too close to the edge of the reach";
                    by_reach = true;
                } else if (qx < edge || qy < edge || qx > R.L - edge || qy > R.W - edge) {
                    why = "it is not on the stock top";
                } else {
                    for (auto& k : o.clamps)
                        if (footprint_dist(k, px, py) < edge + M.clearance) { why = "clamp '" + k.name + "' covers it"; break; }
                }
                if (why.empty() && o.initial_stock) {
                    const float zt = o.initial_stock->at(qx, qy, 0.f);
                    if (zt < -0.01f) on_cut = true;
                }
                return why;
            };
            const auto cands = autoz_candidates(x0, y0, x1, y1, o.autoz_off_x, o.autoz_off_y);
            A.probe = {cands[0].x, cands[0].y, 0};
            for (size_t ci = 0; ci < cands.size(); ++ci) {
                if ((ci == 0 && !o.autoz_centre) || (ci == 1 && !o.autoz_corner)) continue;
                GuardReport::AppReach::AutoZ z;
                z.p = cands[ci];
                bool br = false;
                z.problem = probe_check(z.p.x, z.p.y, z.on_cut, br);
                z.ok = z.problem.empty();
                reach_reason |= br;
                if (ci == 0) {
                    A.probe_ok = z.ok;
                    A.probe_problem = z.problem;
                    A.probe_on_cut = z.on_cut;
                }
                A.autoz.push_back(z);
            }
            for (size_t i = 0; i < A.autoz.size(); ++i)
                if (A.autoz[i].ok && !A.autoz[i].on_cut) { A.autoz_use = (int)i; break; }
            if (A.autoz_use < 0)
                for (size_t i = 0; i < A.autoz.size(); ++i)
                    if (A.autoz[i].ok) { A.autoz_use = (int)i; break; }
            if (A.autoz_use < 0) {  // neither: the nearest usable point to the corner + offset, in 1 mm steps over the stock top
                double best = 1e300;
                for (double qy = std::ceil(edge); qy <= R.W - edge; qy += 1)
                    for (double qx = std::ceil(edge); qx <= R.L - edge; qx += 1) {
                        bool oc = false, br = false;
                        if (!probe_check(qx, qy, oc, br).empty() || oc) continue;
                        const double tx = o.autoz_corner ? x0 + o.autoz_off_x : cands[0].x;
                        const double ty = o.autoz_corner ? y0 + o.autoz_off_y : cands[0].y;
                        const double d = std::hypot(qx - tx, qy - ty);
                        if (d < best) {
                            best = d;
                            A.autoz_alt.name = "Auto Z at the path corner + an offset";
                            A.autoz_alt.x = qx;
                            A.autoz_alt.y = qy;
                            A.autoz_alt.ox = qx - x0;
                            A.autoz_alt.oy = qy - y0;
                            A.autoz_alt_found = true;
                        }
                    }
            }
            {
                auto fx = [&](double v) { return v - g.origin_shift.x; };
                auto fy = [&](double v) { return v - g.origin_shift.y; };
                for (auto& z : A.autoz) {
                    if (z.ok)
                        std::snprintf(b, sizeof b, "%s probes file X %.2f Y %.2f (bed X %.2f Y %.2f)%s", z.p.name.c_str(), fx(z.p.x), fy(z.p.y),
                                      z.p.x + sx, z.p.y + sy,
                                      z.on_cut ? ": already cut by an earlier pass, so Auto Z must be OFF for this file (the Z-reference block "
                                                 "sets Z)"
                                               : ", in reach, on uncut stock: fine");
                    else
                        std::snprintf(b, sizeof b, "%s would probe file X %.2f Y %.2f (bed X %.2f Y %.2f), but %s", z.p.name.c_str(), fx(z.p.x),
                                      fy(z.p.y), z.p.x + sx, z.p.y + sy, z.problem.c_str());
                    A.lines.push_back(b);
                }
                char c[160];
                if (A.autoz_use >= 0) {
                    const auto& z = A.autoz[A.autoz_use];
                    if (A.autoz_use == 0 && o.autoz_centre) A.autoz_choice = "Recommended";
                    else {
                        std::snprintf(c, sizeof c, "Path Origin, offsets X %.2f / Y %.2f", z.p.ox, z.p.oy);
                        A.autoz_choice = c;
                    }
                } else if (A.autoz_alt_found) {
                    std::snprintf(c, sizeof c, "Path Origin, offsets X %.2f / Y %.2f", A.autoz_alt.ox, A.autoz_alt.oy);
                    A.autoz_choice = c;
                    std::snprintf(b, sizeof b, "Neither Auto Z point works: type offsets X %.2f / Y %.2f from the path corner in Makera's app "
                                  "(probes file X %.2f Y %.2f, in reach, on uncut stock)", A.autoz_alt.ox, A.autoz_alt.oy, fx(A.autoz_alt.x),
                                  fy(A.autoz_alt.y));
                    A.lines.push_back(b);
                } else if (!A.autoz.empty()) {
                    std::snprintf(b, sizeof b, "No point on the stock top can be probed by Auto Z (%s). Do not use Auto Z: set Z by hand.",
                                  A.autoz[0].problem.c_str());
                    A.lines.push_back(b);
                    Violation v{"app_probe", 0, A.probe.x, A.probe.y, 0, 0, b};
                    v.part = reach_reason ? "reach" : "";
                    add_v(v);
                }
            }
            // the stock outline (the other candidate scan outline, and where a probe "at the stock's edge" goes)
            const double smin = std::min({A.s_left, A.s_front, A.s_right, A.s_back});
            A.stock_ok = smin >= tol - 1e-6;
            if (A.stock_ok) {
                std::snprintf(b, sizeof b, "Stock outline: in reach; spare %s", sides_text(A.s_left, A.s_front, A.s_right, A.s_back).c_str());
                A.lines.push_back(b);
            } else {
                std::snprintf(b, sizeof b, "Stock outline: %s. Makera's margin scan follows the path box, not the board; probing or "
                              "jogging along that edge of the board by hand halts the machine",
                              short_sides(A.s_left, A.s_front, A.s_right, A.s_back, tol).c_str());
                if (o.stock_outline_error) {
                    A.lines.push_back(b);
                    add_v({"app_scan", 0, 0, 0, 0, tol - smin, b});
                } else {
                    A.warnings.push_back(b);
                }
            }
        }
    }

    // --- model gouge check
    std::shared_ptr<Scene> scp;        // kept for the per-op leftover after the simulation
    std::shared_ptr<MeshIndex> tidxp;
    if (!o.model.empty()) {
        auto TG = std::chrono::steady_clock::now();
        std::string pl = o.placement;
        if (pl == "auto") {
            const HeaderRecord* cam = g.first("CAM");
            pl = (cam && cam->kv.count("id") && cam->kv.at("id") == "MakeraStudio") ? "makera" : "top";
        }
        scp = std::make_shared<Scene>(build_scene(o.model, R.L, R.W, R.H, pl, o.outside == Outside::StockTop, o.model_transform));
        apply_edge_band(*scp, o.edge_band);
        Scene& sc = *scp;
        R.place_dx = sc.dx; R.place_dy = sc.dy; R.place_dz = sc.dz;
        for (auto& n : sc.notes) R.notes.push_back(n);
        {  // the model must lie on the stock: a part hanging off it is silently not carved
            const auto& b0 = sc.model.bmin;
            const auto& b1 = sc.model.bmax;
            const double cx = (std::max(b0.x, 0.0) + std::min(b1.x, R.L)) / 2, cy = (std::max(b0.y, 0.0) + std::min(b1.y, R.W)) / 2;
            struct Side { double over; const char* name; double x, y, z; } sides[] = {
                {-b0.x, "left", 0, cy, 0}, {b1.x - R.L, "right", R.L, cy, 0}, {-b0.y, "front", cx, 0, 0}, {b1.y - R.W, "back", cx, R.W, 0},
                {b1.z, "top", cx, cy, 0}, {-R.H - b0.z, "bottom", cx, cy, -R.H}};
            for (auto& sd : sides)
                if (sd.over > 0.01) {
                    char b[200];
                    std::snprintf(b, sizeof b, "the model reaches %.2f mm beyond the stock's %s side: that part is not carved", sd.over, sd.name);
                    add_v({"model_outside", 0, sd.x, sd.y, sd.z, sd.over, b});
                }
        }
        if (sc.silhouette_coverage < 0.995 && o.outside == Outside::StockTop && !sc.silhouette_frame)
            R.unchecked.push_back("outside-the-model rule applied to the bounding rectangle only (silhouette is not rectangular)");
        R.model_used = true;
        const Mesh& m = sc.target;
        MeshIndex idx_model(sc.model, 1.0);
        tidxp = std::make_shared<MeshIndex>(m, 1.0);
        MeshIndex& idx = *tidxp;
        const double zmax = m.bmax.z;
        // build samples
        struct S { double x, y, z; int line; int tool; };
        std::vector<S> samples;
        for (auto& mv : g.moves) {
            if (mv.fw || o.design_toolpaths.count(mv.toolpath)) continue;  // routine moves / 2D ops (design check)
            if (std::isnan(mv.a.x) || std::isnan(mv.a.z) || std::isnan(mv.b.z)) continue;
            double len = std::sqrt((mv.b.x - mv.a.x) * (mv.b.x - mv.a.x) + (mv.b.y - mv.a.y) * (mv.b.y - mv.a.y) +
                                   (mv.b.z - mv.a.z) * (mv.b.z - mv.a.z));
            int n = std::max(1, (int)std::ceil(len / o.gouge_step));
            for (int k = (samples.empty() ? 0 : 1); k <= n; ++k) {
                double u = (double)k / n;
                double z = mv.a.z + (mv.b.z - mv.a.z) * u;
                if (z >= zmax) continue;  // cannot touch anything
                samples.push_back({mv.a.x + (mv.b.x - mv.a.x) * u, mv.a.y + (mv.b.y - mv.a.y) * u, z, mv.line, mv.tool});
            }
        }
        R.gouge_samples = (long long)samples.size();
        std::map<int, const Tool*> tmap;
        for (auto& t : R.tools) tmap[t.number] = &t;
        // Lateral tolerance: the same tool shrunk sideways by gouge_tol. A sample that only gouges
        // with the full-size tool is a tangent contact with a (near-)vertical wall within tolerance.
        std::map<int, Tool> shrunk;
        for (auto& t : R.tools) {
            Tool u = t;
            u.R = std::max(1e-3, t.R - o.gouge_tol);
            u.rt = std::max(0.0, t.rt - o.gouge_tol);
            u.shank_r = std::max(1e-3, t.shank_r - o.gouge_tol);
            u.finalize();
            shrunk[t.number] = u;
        }
        std::vector<long long> tangent(64, 0);
        int nth = o.threads > 0 ? o.threads : (int)std::max(1u, std::thread::hardware_concurrency());
        std::vector<std::map<int, Violation>> per(nth);
        std::vector<double> gmax(nth, 0);
        std::vector<long long> checked(nth, 0);
        std::atomic<size_t> next{0};
        const size_t chunk = 4096;
        std::vector<std::vector<long long>> hist(nth, std::vector<long long>(8, 0));
        const bool dumping = !o.dump.empty();
        std::vector<float> dump_full(dumping ? samples.size() : 0), dump_model(dumping ? samples.size() : 0);
        std::vector<double> mmax(nth, 0);
        auto work = [&](int ti) {
            auto ctx = idx.make_ctx();
            auto ctxm = idx_model.make_ctx();
            for (;;) {
                if (cancel_requested()) break;
                size_t s0 = next.fetch_add(chunk);
                if (s0 >= samples.size()) break;
                size_t s1 = std::min(samples.size(), s0 + chunk);
                for (size_t s = s0; s < s1; ++s) {
                    const S& p = samples[s];
                    auto it = tmap.find(p.tool);
                    if (it == tmap.end()) continue;
                    double zs = idx.drop(p.x, p.y, *it->second, ctx);
                    ++checked[ti];
                    if (dumping) {
                        dump_full[s] = (float)zs;
                        dump_model[s] = (float)idx_model.drop(p.x, p.y, *it->second, ctxm);
                    }
                    if (zs == -kInf) continue;
                    double d = zs - p.z;
                    if (d > o.gouge_tol) {
                        const Tool& sh = shrunk.at(p.tool);
                        double zss = idx.drop(p.x, p.y, sh, ctx);
                        if (zss == -kInf || zss - p.z <= o.gouge_tol) { ++tangent[ti % 64]; continue; }
                        gmax[ti] = std::max(gmax[ti], d);
                        // which surface decides? model-only drop (lateral tolerance applied the same way)
                        double zm = idx_model.drop(p.x, p.y, sh, ctxm);
                        double dm = zm == -kInf ? -kInf : zm - p.z;
                        bool model_gouge = dm > o.gouge_tol;
                        double dd = model_gouge ? dm : d;
                        if (model_gouge) {
                            mmax[ti] = std::max(mmax[ti], dm);
                            static const double edges[7] = {0.03, 0.05, 0.1, 0.2, 0.5, 1.0, 5.0};
                            int b = 0;
                            while (b < 7 && dm > edges[b]) ++b;
                            hist[ti][b]++;
                        }
                        auto& v = per[ti][p.line * 2 + (model_gouge ? 0 : 1)];
                        if (dd > v.depth)
                            v = {model_gouge ? "gouge" : "stock_top", p.line, p.x, p.y, p.z, dd,
                                 model_gouge ? "tool below the model surface"
                                             : "cuts the uncut stock top outside the model"};
                    }
                }
            }
        };
        std::vector<std::thread> th;
        for (int i = 0; i < nth; ++i) th.emplace_back(work, i);
        for (auto& t : th) t.join();
        throw_if_cancelled();
        if (dumping) {
            std::FILE* fp = std::fopen(o.dump.c_str(), "w");
            if (fp) {
                std::fprintf(fp, "line,x,y,z,drop_full,drop_model\n");
                for (size_t i = 0; i < samples.size(); ++i)
                    std::fprintf(fp, "%d,%.4f,%.4f,%.4f,%.5f,%.5f\n", samples[i].line, samples[i].x, samples[i].y, samples[i].z,
                                 dump_full[i], dump_model[i]);
                std::fclose(fp);
            }
        }
        std::map<int, Violation> merged;
        for (auto& mp : per)
            for (auto& kv : mp) {
                auto& v = merged[kv.first];
                if (kv.second.depth > v.depth) v = kv.second;
            }  // key = line*2 + kind
        for (auto& kv : merged) add_v(kv.second);
        for (double v : gmax) R.gouge_max = std::max(R.gouge_max, v);
        for (double v : mmax) R.model_gouge_max = std::max(R.model_gouge_max, v);
        for (auto v : tangent) R.tangent_samples += v;
        {
            char nb[200];
            std::snprintf(nb, sizeof nb, "%lld samples touch a surface only within the %.3f mm lateral tolerance (tangent to steep walls); not counted",
                          R.tangent_samples, o.gouge_tol);
            R.notes.push_back(nb);
        }
        if (!o.cutout_toolpaths.empty()) {
            // a cut-out runs beside the model through the whole stock: every sample against the model alone
            auto cc = idx_model.make_ctx();
            std::map<int, Violation> cv;
            for (auto& mv : g.moves) {
                if (mv.fw || !o.cutout_toolpaths.count(mv.toolpath)) continue;
                if (std::isnan(mv.a.x) || std::isnan(mv.a.z) || std::isnan(mv.b.x) || std::isnan(mv.b.z)) continue;
                auto it = tmap.find(mv.tool);
                if (it == tmap.end()) continue;
                const double len = std::sqrt((mv.b.x - mv.a.x) * (mv.b.x - mv.a.x) + (mv.b.y - mv.a.y) * (mv.b.y - mv.a.y) + (mv.b.z - mv.a.z) * (mv.b.z - mv.a.z));
                const int n = std::max(1, (int)std::ceil(len / o.gouge_step));
                for (int k = 0; k <= n; ++k) {
                    const double u = (double)k / n, x = mv.a.x + (mv.b.x - mv.a.x) * u, y = mv.a.y + (mv.b.y - mv.a.y) * u, z = mv.a.z + (mv.b.z - mv.a.z) * u;
                    if (z >= sc.model.bmax.z) continue;
                    ++R.gouge_checked;
                    const double dz = idx_model.drop(x, y, shrunk.at(mv.tool), cc) - z;
                    if (!(dz > o.gouge_tol)) continue;
                    R.model_gouge_max = std::max(R.model_gouge_max, dz);
                    R.gouge_max = std::max(R.gouge_max, dz);
                    auto& v = cv[mv.line];
                    if (dz > v.depth) v = {"gouge", mv.line, x, y, z, dz, "the cut-out runs into the model"};
                }
            }
            for (auto& kv : cv) add_v(kv.second);
        }
        R.model_gouge_hist.assign(8, 0);
        for (auto& h : hist) for (int b = 0; b < 8; ++b) R.model_gouge_hist[b] += h[b];
        for (auto c : checked) R.gouge_checked += c;
        R.seconds_gouge = std::chrono::duration<double>(std::chrono::steady_clock::now() - TG).count();
    }
    if (o.design_check && (o.model.empty() || !o.design_toolpaths.empty())) {
        // --- 2D: every cutting sample's footprint must stay inside the regions allowing its depth
        auto TG = std::chrono::steady_clock::now();
        R.design_used = true;
        std::vector<double> e;
        for (auto& a : o.design_allowed) e.push_back(a.depth);
        std::sort(e.begin(), e.end());
        e.erase(std::unique(e.begin(), e.end(), [](double a, double b) { return std::fabs(a - b) < 1e-9; }), e.end());
        std::vector<RegionIndex> U;
        for (double ek : e) {
            MPoly u;
            for (auto& a : o.design_allowed)
                if (a.depth >= ek - 1e-9) u = unite(u, a.region);
            U.emplace_back(u, 2.0);
        }
        std::map<int, const Tool*> tool_of;
        for (auto& t : R.tools) tool_of[t.number] = &t;
        std::map<int, Violation> dv;
        const double tol_z = o.gouge_tol, tol_lat = o.gouge_tol;
        MeshIndex::Ctx sctx;
        if (tidxp && !o.surface_toolpaths.empty()) sctx = tidxp->make_ctx();
        for (auto& m : g.moves) {
            if (m.fw || (!o.design_toolpaths.empty() && !o.design_toolpaths.count(m.toolpath))) continue;
            if (std::isnan(m.a.x) || std::isnan(m.a.y) || std::isnan(m.a.z) || std::isnan(m.b.x) || std::isnan(m.b.y) || std::isnan(m.b.z)) continue;
            if (std::min(m.a.z, m.b.z) >= -tol_z) continue;
            auto ti = tool_of.find(m.tool);
            if (ti == tool_of.end()) continue;
            const Tool& t = *ti->second;
            double len = std::sqrt((m.b.x - m.a.x) * (m.b.x - m.a.x) + (m.b.y - m.a.y) * (m.b.y - m.a.y) + (m.b.z - m.a.z) * (m.b.z - m.a.z));
            int n = std::max(1, (int)std::ceil(len / 0.1));
            for (int k = 0; k <= n; ++k) {
                double u = (double)k / n;
                double x = m.a.x + (m.b.x - m.a.x) * u, y = m.a.y + (m.b.y - m.a.y) * u, z = m.a.z + (m.b.z - m.a.z) * u;
                double cd = -z;
                if (o.surface_toolpaths.count(m.toolpath)) {
                    if (!tidxp) { cd = 1e9; }  // cannot measure from a surface without the model: refuse
                    else {
                        const double d = tidxp->drop(x, y, t, sctx);
                        cd = (std::isfinite(d) ? std::min(0.0, d) : 0.0) - z;
                    }
                }
                if (cd <= tol_z) continue;
                ++R.design_samples;
                double worst = 0;
                std::string why;
                for (size_t lk = 0; lk <= e.size(); ++lk) {
                    const double e_prev = lk == 0 ? 0 : e[lk - 1];
                    const double h = cd - e_prev - tol_z;  // tool parts lower than e_prev + tol_z
                    if (h <= 0) break;
                    const double rho = t.radius_at_height(h);
                    double amount = 0;
                    if (lk == e.size()) {
                        amount = cd - e_prev;
                        if (amount > worst) { worst = amount; why = "deeper than any operation allows"; }
                        break;
                    }
                    if (!U[lk].inside(x, y)) {
                        amount = rho + U[lk].boundary_dist(x, y, rho + 5);
                    } else {
                        double dd = U[lk].boundary_dist(x, y, rho);
                        if (dd < rho - tol_lat) amount = rho - dd;
                    }
                    if (amount > worst) {
                        worst = amount;
                        char b[160];
                        std::snprintf(b, sizeof b, "tool cuts %.3f mm outside the area allowed at %.2f mm depth", amount, e[lk]);
                        why = b;
                    }
                }
                if (worst > 0) {
                    auto& v = dv[m.line];
                    if (worst > v.depth) v = {"design", m.line, x, y, z, worst, why};
                }
            }
        }
        for (auto& kv : dv) add_v(kv.second);
        R.seconds_gouge += std::chrono::duration<double>(std::chrono::steady_clock::now() - TG).count();
        R.design_used = true;
    }
    for (auto& t : R.tools)
        if (t.thread_d > 0) {  // 
            R.threads = check_threads(g, R.tools, o.initial_stock.get(), viol);
            break;
        }
    {
        std::set<int> told;
        for (auto& h : R.threads)
            if (told.insert(h.tool).second)
                for (auto& t : R.tools)
                    if (t.number == h.tool)
                        R.unchecked.push_back("T" + std::to_string(t.number) + " " + thread_name(t) + ": how tight the thread is depends on the mill's teeth, which the library does "
                                              "not describe. Cut one in scrap and try a screw first");
    }
    if (o.model.empty() && !o.design_check) R.unchecked.push_back("no model given: gouge check not run");

    // --- per-operation leftover: material above the target surface after each toolpath (model area, 0.5 mm samples)
    std::map<int, std::array<double, 3>> leftover;  // toolpath -> max, mean, fraction above 0.1 mm
    std::vector<std::array<double, 3>> lsamp;       // x, y, target z
    if (scp && tidxp) {
        const Scene& sc = *scp;
        Tool pin;
        pin.kind = ToolKind::Flat;
        pin.R = 0.01;
        pin.flute = 1;
        pin.finalize();
        auto c = tidxp->make_ctx();
        const double x0 = std::max(0.0, sc.fx0), x1 = std::min(R.L, sc.fx1), y0 = std::max(0.0, sc.fy0), y1 = std::min(R.W, sc.fy1);
        for (double y = y0 + 0.25; y < y1; y += 0.5)
            for (double x = x0 + 0.25; x < x1; x += 0.5) {
                double tz = tidxp->drop(x, y, pin, c);
                if (tz > -kInf) lsamp.push_back({x, y, tz});
            }
    }
    SimOptions so = o.sim;
    auto dump_stock = [&](int tp, const SimResult& s) {
        if (o.op_stock_prefix.empty()) return;
        const std::string base = o.op_stock_prefix + "_tp" + std::to_string(tp);
        std::ofstream f(base + ".f32", std::ios::binary);
        f.write((const char*)s.stock.data(), (std::streamsize)(s.stock.size() * sizeof(float)));
        std::ofstream j(base + ".json");
        j << "{\"nx\": " << s.nx << ", \"ny\": " << s.ny << ", \"x0\": " << s.x0 << ", \"y0\": " << s.y0 << ", \"res\": " << s.res
          << ", \"air\": -1e9, \"frame\": \"stock (X0 Y0 front-left, Z0 top)\"}\n";
    };
    if (!o.op_stock_prefix.empty() && lsamp.empty()) so.on_toolpath_end = dump_stock;
    if (!lsamp.empty())
        so.on_toolpath_end = [&](int tp, const SimResult& s) {
            dump_stock(tp, s);
            double mx = 0, sum = 0;
            long long n = 0, above = 0;
            for (auto& p : lsamp) {
                const int i = (int)std::floor((p[0] - s.x0) / s.res), j = (int)std::floor((p[1] - s.y0) / s.res);
                if (i < 0 || j < 0 || i >= s.nx || j >= s.ny) continue;
                const float v = s.stock[(size_t)j * s.nx + i];
                if (v <= -1e8f) continue;
                const double d = std::max(0.0, (double)v - p[2]);
                mx = std::max(mx, d);
                sum += d;
                ++n;
                above += d > 0.1;
            }
            if (n) leftover[tp] = {mx, sum / n, (double)above / n};
        };

    // --- stock simulation: collisions, rapids, spindle-off cutting
    if (o.initial_stock && o.initial_stock->ok()) {
        so.initial = o.initial_stock.get();
        R.notes.push_back("simulated from " + (o.initial_note.empty() ? std::string("the stock earlier passes left") : o.initial_note) +
                          ", not from a fresh block");
    }
    if (o.run_sim) R.sim = simulate(g, R.tools, R.L, R.W, R.H, so);
    else R.unchecked.push_back("stock simulation skipped (--no-sim): collisions/rapids not checked");
    std::map<int, const Tool*> tool_of;
    for (auto& t : R.tools) tool_of[t.number] = &t;
    for (auto& h : R.sim.hits) {
        Violation v;
        v.line = h.line; v.x = h.x; v.y = h.y; v.z = h.z; v.depth = h.depth;
        v.toolpath = h.toolpath; v.tool = h.tool; v.fw = h.fw; v.routine = h.routine;
        if (h.fw || h.tool == 0) {
            v.kind = "collision";
            v.part = h.tool == 0 ? "probe" : "routine";
            const std::string what = h.routine >= 0 && h.routine < (int)g.routines.size() ? g.routines[h.routine].title : "routine";
            v.detail = (h.tool == 0 ? "probe body in material during: " : "tool in material during: ") + what;
        } else if (h.rapid) {
            v.kind = "rapid";
            v.part = "body";
            v.detail = "rapid (G0) move touches material";
        } else {
            v.part = part_name(h.part);
            v.kind = "collision";
            v.detail = v.part + " in material (non-cutting part)";
            auto ti = tool_of.find(h.tool);
            if (h.part == Part::Shank && ti != tool_of.end() && -h.z > ti->second->flute + 1e-6) {
                v.kind = "reach";
                char b[200];
                std::snprintf(b, sizeof b, "beyond the tool's reach: tip %.2f mm below the stock top, cutting length %.2f mm; shank in material",
                              -h.z, ti->second->flute);
                v.detail = b;
            }
        }
        add_v(v);
    }
    if (o.under) R.unchecked.push_back("second side: how exactly the turned board lines up with the first side, and whether its middle bends, cannot be checked (try it in scrap first)");
    if (!o.cutout_toolpaths.empty()) {  // from the simulated stock, not from the plan
        if (!scp || !o.run_sim) R.unchecked.push_back("the tabs were not checked (no model or no simulation)");
        else {
            const MeshIndex mi(scp->model, 1.0);
            R.hold = check_hold(stock_grid(R.sim), scp->model, mi, R.L, R.W, R.H, o.under.get());
            const double hx = (scp->fx0 + scp->fx1) / 2, hy = (scp->fy0 + scp->fy1) / 2;
            if (!R.hold.held || !R.hold.frame_ok) add_v({"hold", 0, hx, hy, 0, R.H, R.hold.line});
            else if (R.hold.tabs < 2) add_v({"hold", 0, hx, hy, 0, R.H, "the part hangs on one tab: it can swing into the bit"});
            R.notes.push_back(R.hold.line);
        }
    }
    for (int l : R.sim.spindle_off_cut_lines) add_v({"spindle_off", l, 0, 0, 0, 0, "removes material with the spindle off"});
    for (auto& e : g.routine_errors) add_v({"routine", e.line, 0, 0, 0, 0, e.text});

    // --- op / tool of each violation (by G-code line)
    {
        std::map<int, std::pair<int, int>> info;  // line -> toolpath, tool
        for (auto& m : g.moves) info.emplace(m.line, std::make_pair(m.toolpath, m.tool));
        for (auto& v : viol) {
            if (v.tool >= 0 && v.toolpath > 0) continue;
            auto it = info.find(v.line);
            if (it != info.end()) { v.toolpath = it->second.first; if (v.tool < 0) v.tool = it->second.second; }
        }
    }

    std::stable_sort(viol.begin(), viol.end(), [](const Violation& a, const Violation& b) { return a.depth > b.depth; });
    // --- the reach per pass, the margin-scan box and the Auto Z points, in one verdict for the placement. A board
    // placed by eye (reach_soft): reach problems are warnings, listed apart; the machine's own soft limit still stops a move that
    // really is out of reach. Exact placements keep them as errors.
    if (o.use_machine && o.app_checks) {
        std::map<int, std::array<double, 4>> box;  // toolpath -> x0, y0, x1, y1 (stock frame, tool centre)
        for (auto& m : g.moves) {
            if (m.fw || std::isnan(m.b.x) || std::isnan(m.b.y)) continue;
            auto it = box.find(m.toolpath);
            if (it == box.end()) it = box.emplace(m.toolpath, std::array<double, 4>{1e300, 1e300, -1e300, -1e300}).first;
            auto& q = it->second;
            for (const V3* p : {&m.a, &m.b}) {
                if (std::isnan(p->x) || std::isnan(p->y)) continue;
                q[0] = std::min(q[0], p->x); q[1] = std::min(q[1], p->y);
                q[2] = std::max(q[2], p->x); q[3] = std::max(q[3], p->y);
            }
        }
        std::map<int, std::string> names;
        for (auto* tp : g.all("TOOLPATH")) {
            const int n = std::atoi(tp->kv.count("number") ? tp->kv.at("number").c_str() : "0");
            names[n] = tp->kv.count("name") ? tp->kv.at("name") : "";
        }
        for (auto& kv : o.op_names) names[kv.first] = kv.second;
        std::vector<ReachItem> items;
        for (auto& kv : box) {
            ReachItem it;
            auto nm = names.find(kv.first);
            it.what = kv.first == 0 ? std::string("the moves before the first pass")
                                    : (nm != names.end() && !nm->second.empty() ? nm->second : "pass " + std::to_string(kv.first));
            it.x0 = kv.second[0]; it.y0 = kv.second[1]; it.x1 = kv.second[2]; it.y1 = kv.second[3];
            if (it.x1 < it.x0) continue;
            items.push_back(it);
        }
        if (R.app.ran) {
            ReachItem sc;
            sc.what = "Makera's margin scan (the path box)";
            sc.x0 = R.app.px0; sc.y0 = R.app.py0; sc.x1 = R.app.px1; sc.y1 = R.app.py1;
            items.push_back(sc);
            for (size_t zi = 0; zi < R.app.autoz.size(); ++zi) {
                // exact placements: only the Auto Z point the sheet names (the other may be skipped); by eye: both, so Fit it in
                // brings either choice into reach
                if (!o.reach_soft && (int)zi != R.app.autoz_use) continue;
                const auto& z = R.app.autoz[zi];
                ReachItem pt;
                pt.what = "The " + z.p.name + " point";
                pt.point = true;
                pt.x0 = pt.x1 = z.p.x;
                pt.y0 = pt.y1 = z.p.y;
                items.push_back(pt);
            }
        }
        ReachRect rs = machine_reach(o.machine);
        rs.x0 -= o.stock_x; rs.x1 -= o.stock_x; rs.y0 -= o.stock_y; rs.y1 -= o.stock_y;
        R.reach = check_reach_items(o.cert, o.reach_tol, rs, items);
        if (o.reach_soft) {
            std::vector<Violation> keep;
            for (auto& v : viol) {
                const bool soft = (v.kind == "outside_bed" && !v.fw) || ((v.kind == "app_scan" || v.kind == "app_probe") && v.part == "reach");
                (soft ? R.reach_soft : keep).push_back(v);
            }
            viol = std::move(keep);
        }
    }
    R.violations = std::move(viol);

    // --- per-operation report
    {
        std::map<int, OpReport> ops;
        ops[0].name = "Machine routines";
        for (auto* tp : g.all("TOOLPATH")) {
            const int n = std::atoi(tp->kv.count("number") ? tp->kv.at("number").c_str() : "0");
            OpReport& r = ops[n];
            r.toolpath = n;
            r.name = tp->kv.count("name") ? tp->kv.at("name") : "toolpath " + std::to_string(n);
            r.tool = std::atoi(tp->kv.count("tool_number") ? tp->kv.at("tool_number").c_str() : "-1");
        }
        for (auto& kv : o.op_names) ops[kv.first].name = kv.second;
        const Reach rr = o.use_machine ? o.machine.reach : Reach{};
        const double xr = rr.x_rate, yr = rr.y_rate, zr = rr.z_rate;
        for (auto& m : g.moves) {
            OpReport& r = ops[m.toolpath];
            r.toolpath = m.toolpath;
            ++r.moves;
            if (std::isnan(m.a.x) || std::isnan(m.a.z) || std::isnan(m.b.x) || std::isnan(m.b.z)) continue;
            const double len = std::sqrt((m.b.x - m.a.x) * (m.b.x - m.a.x) + (m.b.y - m.a.y) * (m.b.y - m.a.y) + (m.b.z - m.a.z) * (m.b.z - m.a.z));
            (void)len;
            // a G1 runs at its feed slowed to each axis's max rate (Z 600 mm/min)
            const double t = m.motion == 0 ? rapid_seconds(m.a, m.b) : feed_seconds(m.a, m.b, m.feed, xr, yr, zr);
            if (m.fw) { r.fw_s += t; continue; }
            if (m.motion == 0) { r.rapid_s += t; continue; }
            r.cut_s += t;
            for (double zz : {m.a.z, m.b.z}) {  // Z range of the cutting (G1) moves
                r.zmin = std::isnan(r.zmin) ? zz : std::min(r.zmin, zz);
                r.zmax = std::isnan(r.zmax) ? zz : std::max(r.zmax, zz);
            }
        }
        for (auto& v : R.violations) {
            OpReport& r = ops[v.toolpath];
            ++r.problems;
            if (v.kind == "collision" || v.kind == "reach" || v.kind == "rapid" || v.kind == "clamp" || v.kind == "keepout") ++r.collisions;
            if (v.kind == "gouge") r.max_gouge = std::max(r.max_gouge, v.depth);
        }
        for (auto& kv : leftover) {
            auto it = ops.find(kv.first);
            if (it == ops.end()) continue;
            it->second.leftover_max = kv.second[0];
            it->second.leftover_mean = kv.second[1];
            it->second.leftover_frac = kv.second[2];
        }
        for (auto& kv : ops) {
            if (kv.first == 0 && kv.second.moves == 0 && kv.second.problems == 0 && g.routines.empty()) continue;
            R.ops.push_back(kv.second);
        }
    }

    bool lint_err = std::any_of(R.lint.begin(), R.lint.end(), [](const LintItem& i) { return i.sev == Sev::Error; });
    if (!R.violations.empty() || lint_err) R.verdict = "FAIL";
    else if (!R.unchecked.empty()) R.verdict = "UNCHECKED";
    else R.verdict = "PASS";
    R.seconds_total = std::chrono::duration<double>(std::chrono::steady_clock::now() - T0).count();
    return R;
}

std::string text_summary(const GuardReport& r, const GuardOptions& o) {
    std::ostringstream s;
    char b[512];
    s << "burin-guard: " << o.gcode << "\n";
    s << "VERDICT: " << r.verdict << "\n\n";
    std::snprintf(b, sizeof b, "stock %.3g x %.3g x %.3g mm; model: %s", r.L, r.W, r.H, r.model_used ? o.model.c_str() : "(none)");
    s << b << "\n";
    if (r.model_used) {
        std::snprintf(b, sizeof b, "model placement (bbox min corner): X%.3f Y%.3f Z%.3f", r.place_dx, r.place_dy, r.place_dz);
        s << b << "\n";
    }
    for (auto& t : r.tools) {
        std::snprintf(b, sizeof b, "T%d %s: R%.4g cut-radius %.4g flute %.4g shank-R %.4g stick-out %s", t.number, t.name.c_str(),
                      t.R, t.r_cut, t.flute, t.shank_r, std::isnan(t.stickout) ? "unknown" : std::to_string(t.stickout).c_str());
        s << b << "\n";
    }
    std::map<std::string, std::pair<int, double>> cnt;
    for (auto& v : r.violations) { auto& c = cnt[v.kind]; c.first++; c.second = std::max(c.second, v.depth); }
    s << "\nCHECKS\n";
    auto line = [&](const char* k, const char* label) {
        auto it = cnt.find(k);
        if (it == cnt.end()) std::snprintf(b, sizeof b, "  %-34s ok", label);
        else std::snprintf(b, sizeof b, "  %-34s FAIL  %d G-code lines, worst %.3f mm", label, it->second.first, it->second.second);
        s << b << "\n";
    };
    if (o.rotary) {  // 
        line("keepout", "clear of the chuck and tailstock");
        line("below_stock", "never below the rotation axis");
        if (r.hold.ran) line("hold", "part still held at both ends");
        if (r.model_used) line("gouge", "part not cut into (> 0.020 mm)");
        line("collision", "non-cutting parts clear of stock");
        line("rapid", "rapids clear of stock");
        line("spindle_off", "no cutting with spindle off");
    } else {
    line("outside_rect", "tool centre inside material rect");
    line("below_stock", "never below stock bottom");
    if (r.hold.ran) line("hold", "part still held by its tabs");
    if (o.use_machine) line("keepout", "clear of machine keep-outs");
    else s << "  machine keep-outs                  NOT RUN (no machine file)\n";
    if (r.model_used) {
        char lb[64];
        std::snprintf(lb, sizeof lb, "model surface not cut (> %.3f mm)", o.gouge_tol);
        line("gouge", lb);
        line("stock_top", "stock top outside model kept");
        line("model_outside", "model lies on the stock");
    } else if (r.design_used) {
        line("design", "only the design's areas cut");
    } else {
        s << "  gouge check                        NOT RUN (no model)\n";
    }
    line("collision", "non-cutting parts clear of stock");
    line("reach", "tool long enough for the depth");
    line("rapid", "rapids clear of stock");
    line("spindle_off", "no cutting with spindle off");
    if (o.use_machine) {
        line("outside_bed", "moves inside the machine's reach");
        if (r.app.ran) {
            line("app_scan", "Makera margin scan in reach");
            line("app_probe", "Makera Auto Z probe point usable");
        }
        line("clamp", "clear of the clamps");
    }
    }  // not rotary
    line("routine", "machine routines consistent");
    int le = 0, lw = 0;
    for (auto& i : r.lint) { if (i.sev == Sev::Error) ++le; else if (i.sev == Sev::Warning) ++lw; }
    std::snprintf(b, sizeof b, "  %-34s %s  %d errors, %d warnings", "Z1 dialect lint", le ? "FAIL" : "ok", le, lw);
    s << b << "\n";
    if (r.model_used && !r.model_gouge_hist.empty()) {
        static const char* bins[8] = {"0.02-0.03", "0.03-0.05", "0.05-0.1", "0.1-0.2", "0.2-0.5", "0.5-1", "1-5", ">5"};
        s << "\nMODEL GOUGE DEPTHS (samples per bin, mm)\n ";
        for (int i = 0; i < 8; ++i) s << " " << bins[i] << ":" << r.model_gouge_hist[i];
        std::snprintf(b, sizeof b, "\n  max model gouge %.4f mm\n", r.model_gouge_max);
        s << b;
    }
    if (!r.unchecked.empty()) {
        s << "\nUNCHECKED\n";
        for (auto& u : r.unchecked) s << "  - " << u << "\n";
    }
    if (!r.lint.empty()) {
        s << "\nLINT\n";
        for (auto& i : r.lint) {
            std::snprintf(b, sizeof b, "  [%s] %s%s %s", sev_name(i.sev), i.line ? ("L" + std::to_string(i.line) + " ").c_str() : "",
                          i.rule.c_str(), i.msg.c_str());
            s << b << "\n";
        }
    }
    if (!r.violations.empty()) {
        s << "\nWORST LOCATIONS (G-code line, tool tip X Y Z, depth)\n";
        std::map<std::string, int> shown;
        for (auto& v : r.violations) {
            if (shown[v.kind]++ >= o.max_list) continue;
            const V3 f{v.x - r.origin_shift.x, v.y - r.origin_shift.y, v.z - r.origin_shift.z};
            std::snprintf(b, sizeof b, "  %-12s L%-8d X%9.3f Y%9.3f Z%8.3f  %7.3f mm  op %d T%d  %s", v.kind.c_str(), v.line, f.x, f.y, f.z, v.depth,
                          v.toolpath, v.tool, v.detail.c_str());
            s << b << "\n";
        }
    }
    if (!r.ops.empty()) {
        s << "\nPER OPERATION (op, tool, cut min, rapid min, routine min, Z range, max gouge, leftover max/mean, problems)\n";
        for (auto& op : r.ops) {
            std::snprintf(b, sizeof b, "  %2d %-32s T%-3d %7.1f %6.1f %6.1f  Z %7.2f..%-7.2f gouge %.3f  left %s  %d", op.toolpath,
                          op.name.substr(0, 32).c_str(), op.tool, op.cut_s / 60, op.rapid_s / 60, op.fw_s / 60, op.zmin, op.zmax, op.max_gouge,
                          std::isnan(op.leftover_max) ? "-" : (std::to_string(op.leftover_max).substr(0, 5) + "/" +
                                                                std::to_string(op.leftover_mean).substr(0, 5)).c_str(),
                          op.problems);
            s << b << "\n";
        }
    }
    if (r.app.ran) {  // 
        s << "\nMAKERA APP AND REACH\n";
        for (auto& l : r.app.lines) s << "  - " << l << "\n";
        for (auto& w : r.app.warnings) s << "  - WARNING: " << w << "\n";
    }
    if (r.reach.ran && r.reach.short_any()) {  // the reach for the placement, in one sentence per item
        s << "\nREACH (" << place_cert_title(r.reach.cert) << (r.reach.is_warning() ? ": a warning, not a refusal" : ": refused") << ")\n";
        for (auto& l : r.reach.lines) s << "  - " << l << "\n";
        if (!r.reach_soft.empty())
            s << "  (" << r.reach_soft.size() << " G-code lines / checks listed as warnings: the machine's soft limit stops a move that really "
                 "is out of reach)\n";
    }
    s << "\nNOTES\n";
    for (auto& n : r.notes) s << "  - " << n << "\n";
    for (auto& t : r.tools)
        for (auto& n : t.notes) s << "  - T" << t.number << ": " << n << "\n";
    std::snprintf(b, sizeof b, "\ntime: total %.1f s (gouge %.1f s on %lld samples, sim %.1f s on %lld samples)\n", r.seconds_total,
                  r.seconds_gouge, r.gouge_checked, r.sim.seconds, r.sim.samples);
    s << b;
    return s.str();
}

void write_reports(const GuardReport& r, const GuardOptions& o) {
    if (o.out_prefix.empty()) return;
    {
        std::ofstream f(o.out_prefix + ".txt");
        f << text_summary(r, o);
    }
    {
        std::ofstream f(o.out_prefix + ".json");
        f << "{\n  \"verdict\": \"" << r.verdict << "\",\n";
        f << "  \"gcode\": \"" << json_escape(o.gcode) << "\",\n  \"model\": \"" << json_escape(o.model) << "\",\n";
        f << "  \"stock\": [" << r.L << ", " << r.W << ", " << r.H << "],\n";
        f << "  \"placement\": [" << r.place_dx << ", " << r.place_dy << ", " << r.place_dz << "],\n";
        f << "  \"model_gouge_max\": " << r.model_gouge_max << ", \"model_gouge_hist\": [";
        for (size_t i = 0; i < r.model_gouge_hist.size(); ++i) f << (i ? ", " : "") << r.model_gouge_hist[i];
        f << "],\n";
        f << "  \"gouge_tol\": " << o.gouge_tol << ", \"gouge_max\": " << r.gouge_max << ", \"gouge_samples\": " << r.gouge_checked << ",\n";
        f << "  \"sim\": {\"res\": " << r.sim.res << ", \"samples\": " << r.sim.samples << ", \"collision_samples\": " << r.sim.collision_samples
          << ", \"max_collision_depth\": " << r.sim.max_depth << ", \"rapid_samples\": " << r.sim.rapid_samples
          << ", \"max_rapid_depth\": " << r.sim.max_rapid_depth << "},\n";
        f << "  \"unchecked\": [";
        for (size_t i = 0; i < r.unchecked.size(); ++i) f << (i ? ", " : "") << "\"" << json_escape(r.unchecked[i]) << "\"";
        f << "],\n";
        if (r.app.ran) {  // 
            const auto& A = r.app;
            f << "  \"reach\": {\"x0\": " << A.reach.x0 << ", \"y0\": " << A.reach.y0 << ", \"x1\": " << A.reach.x1 << ", \"y1\": " << A.reach.y1
              << ", \"tol\": " << A.tol << ", \"path_box\": [" << A.px0 << ", " << A.py0 << ", " << A.px1 << ", " << A.py1 << "], \"spare\": ["
              << A.left << ", " << A.front << ", " << A.right << ", " << A.back << "], \"stock_spare\": [" << A.s_left << ", " << A.s_front << ", "
              << A.s_right << ", " << A.s_back << "], \"probe\": [" << A.probe.x << ", " << A.probe.y << "], \"moves_ok\": " << (A.moves_ok ? "true" : "false")
              << ", \"scan_ok\": " << (A.scan_ok ? "true" : "false") << ", \"probe_ok\": " << (A.probe_ok ? "true" : "false")
              << ", \"stock_ok\": " << (A.stock_ok ? "true" : "false") << ", \"warnings\": [";
            for (size_t i = 0; i < A.warnings.size(); ++i) f << (i ? ", " : "") << "\"" << json_escape(A.warnings[i]) << "\"";
            f << "]},\n";
        }
        f << "  \"lint\": [\n";
        for (size_t i = 0; i < r.lint.size(); ++i)
            f << "    {\"sev\": \"" << sev_name(r.lint[i].sev) << "\", \"line\": " << r.lint[i].line << ", \"rule\": \"" << r.lint[i].rule
              << "\", \"msg\": \"" << json_escape(r.lint[i].msg) << "\"}" << (i + 1 < r.lint.size() ? "," : "") << "\n";
        f << "  ],\n  \"violations\": [\n";
        for (size_t i = 0; i < r.violations.size(); ++i) {
            auto& v = r.violations[i];
            f << "    {\"kind\": \"" << v.kind << "\", \"part\": \"" << v.part << "\", \"line\": " << v.line << ", \"op\": " << v.toolpath
              << ", \"tool\": " << v.tool << ", \"x\": " << v.x << ", \"y\": " << v.y << ", \"z\": " << v.z
              << ", \"depth\": " << v.depth << ", \"detail\": \"" << json_escape(v.detail) << "\"}" << (i + 1 < r.violations.size() ? "," : "")
              << "\n";
        }
        f << "  ],\n  \"ops\": [\n";
        for (size_t i = 0; i < r.ops.size(); ++i) {
            auto& op = r.ops[i];
            auto jn = [](double v) { return std::isnan(v) ? std::string("null") : std::to_string(v); };
            f << "    {\"op\": " << op.toolpath << ", \"name\": \"" << json_escape(op.name) << "\", \"tool\": " << op.tool
              << ", \"cut_s\": " << op.cut_s << ", \"rapid_s\": " << op.rapid_s << ", \"routine_s\": " << op.fw_s << ", \"zmin\": " << jn(op.zmin)
              << ", \"zmax\": " << jn(op.zmax) << ", \"max_gouge\": " << op.max_gouge << ", \"leftover_max\": " << jn(op.leftover_max)
              << ", \"leftover_mean\": " << jn(op.leftover_mean) << ", \"problems\": " << op.problems << ", \"collisions\": " << op.collisions
              << "}" << (i + 1 < r.ops.size() ? "," : "") << "\n";
        }
        f << "  ],\n  \"seconds\": " << r.seconds_total << "\n}\n";
    }
    // maps: final stock depth with collisions (red/yellow) and rapids (magenta) overlaid
    const SimResult& s = r.sim;
    if (s.nx > 0) {
        std::vector<unsigned char> img((size_t)s.nx * s.ny * 3, 0);
        double zmin = 0;
        for (float v : s.stock) if (v > -1e8f) zmin = std::min(zmin, (double)v);
        for (size_t i = 0; i < s.stock.size(); ++i) {
            unsigned char* p = &img[i * 3];
            float v = s.stock[i];
            if (v <= -1e8f) continue;
            double t = zmin < 0 ? std::clamp((double)v / zmin, 0.0, 1.0) : 0;  // 0 = top, 1 = deepest
            unsigned char gch = (unsigned char)(230 - 190 * t);
            p[0] = (unsigned char)(gch * 0.85); p[1] = gch; p[2] = (unsigned char)(std::min(255.0, gch * 1.1));
            if (s.hitmap[i] > 0) {
                double h = std::min(1.0, s.hitmap[i] / 2.0);
                p[0] = 255; p[1] = (unsigned char)(220 * (1 - h)); p[2] = 0;
            }
            if (s.rapidmap[i] > 0) { p[0] = 220; p[1] = 0; p[2] = 255; }
        }
        write_bmp(o.out_prefix + "_map.bmp", s.nx, s.ny, img);
    }
}

}  // namespace z1
