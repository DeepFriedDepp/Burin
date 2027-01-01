#include "z1cam/gcode.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "z1cam/origin.hpp"

namespace z1 {

const HeaderRecord* GCodeFile::first(const std::string& key) const {
    for (auto& r : header)
        if (r.key == key) return &r;
    return nullptr;
}

std::vector<const HeaderRecord*> GCodeFile::all(const std::string& key) const {
    std::vector<const HeaderRecord*> out;
    for (auto& r : header)
        if (r.key == key) out.push_back(&r);
    return out;
}

namespace {
std::string fmt_code(char L, double v) {
    char b[32];
    if (v == std::floor(v)) std::snprintf(b, sizeof b, "%c%d", L, (int)v);
    else std::snprintf(b, sizeof b, "%c%g", L, v);
    return b;
}
double kvd(const HeaderRecord* r, const char* k) {
    if (!r) return NAN;
    auto it = r->kv.find(k);
    return it == r->kv.end() ? NAN : std::atof(it->second.c_str());
}
bool known(const V3& p) { return !std::isnan(p.x) && !std::isnan(p.y) && !std::isnan(p.z); }

// Geometry of the stock and the machine in *file* coordinates, for modelling routine motion.
struct Geo {
    bool ok = false;
    double top = 0, bed = 0, clr = 0;          // stock top, bed top, firmware clearance height
    double x0 = 0, x1 = 0, y0 = 0, y1 = 0;     // stock rectangle
    double sx = 0, sy = 0, stop = 0;           // tool-sensor measuring point and its top
    bool on_stock(double x, double y) const { return x >= x0 && x <= x1 && y >= y0 && y <= y1; }
    double surface(double x, double y) const { return on_stock(x, y) ? top : bed; }
};
}  // namespace

GCodeFile parse_gcode(const std::string& text, const std::string& name, const ParseEnv* envp) {
    GCodeFile g;
    g.path = name;
    const ParseEnv env = envp ? *envp : ParseEnv{};
    g.expanded = env.expand;
    g.probe_tip = env.probe_tip;
    double x = NAN, y = NAN, z = NAN;  // file coordinates
    int motion = -1;
    bool absolute = true;
    double feed = 0;
    int tool = -1, pending_tool = -1, toolpath = 0;
    bool spindle = false;
    bool in_thumb = false;
    int cur_block = -1;    // open "; Burin routine:" block
    // what the routines set the origin to (0 = set by hand, assumed right)
    int xy_ref = 0;        // OriginCorner + 1
    int z_ref = 0;         // 1 = stock top, 2 = bed
    bool origin_checked = false;
    Geo geo;
    bool geo_tried = false;
    auto get_geo = [&]() -> const Geo& {
        if (geo_tried) return geo;
        geo_tried = true;
        const HeaderRecord* st = g.first("STOCK");
        const double L = kvd(st, "length"), W = kvd(st, "width"), H = kvd(st, "height");
        if (!(L > 0) || !(W > 0) || !(H > 0)) {
            g.routine_errors.push_back({0, "no usable ;@MKR|STOCK record: routine motion not modelled"});
            return geo;
        }
        const V3 s = g.origin_shift;
        geo.ok = true;
        geo.top = -s.z; geo.bed = -H - s.z;
        geo.clr = env.z_travel + env.clear_z - H - s.z;  // config.txt clearance_z -3 (was -1, the donor file)
        geo.x0 = -s.x; geo.x1 = L - s.x; geo.y0 = -s.y; geo.y1 = W - s.y;
        geo.sx = env.sensor_x - env.stock_x - s.x;
        geo.sy = env.sensor_y - env.stock_y - s.y;
        geo.stop = env.sensor_top - H - s.z;
        return geo;
    };

    size_t pos = 0;
    int ln = 0;
    std::string line;
    int ev = -1;  // routine event the synthetic moves of the current line belong to
    int seg_kind = 2;
    V3 cur{NAN, NAN, NAN};
    auto seg = [&](V3 to, int mot, double f, int tl) {
        Move m;
        m.a = cur;
        m.b = to;
        m.motion = mot;
        m.feed = f;
        m.tool = tl;
        m.toolpath = toolpath;
        m.line = ln;
        m.spindle = false;
        m.fw = true;
        m.fwkind = (unsigned char)seg_kind;
        m.routine = ev;
        if (known(cur)) g.moves.push_back(m);
        cur = to;
    };
    auto open_event = [&](const std::string& kind, const std::string& title, bool unverified) {
        if (cur_block >= 0) {
            ev = cur_block;
            RoutineEvent& r = g.routines[ev];
            if (r.kind == "block") r.kind = kind;
            return;
        }
        RoutineEvent r;
        r.line = ln;
        r.kind = kind;
        r.title = title;
        r.unverified = unverified;
        r.tool = tool;
        r.move_begin = g.moves.size();
        g.routines.push_back(r);
        ev = (int)g.routines.size() - 1;
    };
    auto close_event = [&]() {
        if (ev >= 0) {
            g.routines[ev].move_end = g.moves.size();
            g.routines[ev].tool = tool;
        }
        if (ev != cur_block) ev = -1;
    };
    auto model_tool_change = [&](int newt) {
        const Geo& G = get_geo();
        if (!G.ok) return;
        cur = {x, y, z};
        const V3 P = cur;
        const bool k = known(P);
        const int saved_kind = seg_kind;
        seg_kind = 1;
        if (k && P.z < G.clr) seg({P.x, P.y, G.clr}, 0, 0, tool);
        if (k) seg({G.sx, G.sy, G.clr}, 0, 0, newt);
        else cur = {G.sx, G.sy, G.clr};
        seg({G.sx, G.sy, G.stop}, 1, env.probe_fast, newt);
        seg({G.sx, G.sy, G.stop + 1}, 0, 0, newt);
        seg({G.sx, G.sy, G.stop}, 1, env.probe_slow, newt);
        seg({G.sx, G.sy, G.clr}, 0, 0, newt);
        if (k) seg({P.x, P.y, G.clr}, 0, 0, newt);
        x = cur.x; y = cur.y; z = cur.z;
        seg_kind = saved_kind;
    };
    auto probe_down = [&](double px, double py, double zs, double f) {
        seg({px, py, zs}, 1, f, 0);
        seg({px, py, zs + 1}, 0, 0, 0);
        seg({px, py, zs}, 1, env.probe_slow / 2, 0);
    };

    while (pos <= text.size()) {
        size_t e = text.find('\n', pos);
        if (e == std::string::npos) e = text.size();
        line.assign(text, pos, e - pos);
        pos = e + 1;
        ++ln;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        // trim
        size_t s0 = line.find_first_not_of(" \t");
        if (s0 == std::string::npos) { if (e == text.size()) break; continue; }
        std::string s = line.substr(s0);
        if (s[0] == ';') {
            if (s.find("thumbnail_image_begin") != std::string::npos) in_thumb = true;
            if (in_thumb) {
                ++g.thumbnail_lines;
                if (s.find("thumbnail_image_end") != std::string::npos) in_thumb = false;
                continue;
            }
            if (s.compare(0, 6, ";@MKR|") == 0) {
                HeaderRecord r;
                r.line = ln;
                std::stringstream ss(s.substr(6));
                std::string part;
                bool firstp = true;
                while (std::getline(ss, part, '|')) {
                    if (firstp) { r.key = part; firstp = false; continue; }
                    auto eq = part.find('=');
                    if (eq != std::string::npos) r.kv[part.substr(0, eq)] = part.substr(eq + 1);
                }
                if (r.key == "TOOLPATH_START") {
                    toolpath = std::atoi(r.kv["toolpath_number"].c_str());
                    g.events.push_back({ln, s});
                    if (cur_block >= 0) { g.routines[cur_block].move_end = g.moves.size(); cur_block = -1; }
                }
                if (r.key == "ORIGIN") {
                    WorkOrigin o;
                    auto it = r.kv.find("type_name");
                    if (it != r.kv.end() && origin_from_type_name(it->second, o)) {
                        g.origin_type = it->second;
                        g.origin_known = true;
                        const HeaderRecord* st = g.first("STOCK");
                        const double L = kvd(st, "length"), W = kvd(st, "width"), H = kvd(st, "height");
                        if (L > 0 && W > 0 && H > 0) g.origin_shift = origin_in_stock(o, L, W, H);
                    }
                }
                g.header.push_back(std::move(r));
            } else {
                // our routine blocks: "; Burin routine: <title>" ... "; Burin routines end"
                static const std::string kBlk = "; Burin routine: ", kEnd = "; Burin routines end";
                if (s.compare(0, kBlk.size(), kBlk) == 0) {
                    if (cur_block >= 0) g.routines[cur_block].move_end = g.moves.size();
                    RoutineEvent r;
                    r.line = ln;
                    r.kind = "block";
                    r.title = s.substr(kBlk.size());
                    r.unverified = r.title.find("UNVERIFIED") != std::string::npos;
                    auto p = r.title.find(" (UNVERIFIED)");
                    if (p != std::string::npos) r.title.erase(p);
                    if (r.title.rfind("Boundary trace", 0) == 0) r.kind = "trace";
                    if (r.title.rfind("Tool-length measurement", 0) == 0) r.kind = "sensor";
                    if (r.title.rfind("Work origin", 0) == 0) r.kind = "origin_set";
                    r.tool = tool;
                    r.move_begin = g.moves.size();
                    g.routines.push_back(r);
                    cur_block = (int)g.routines.size() - 1;
                } else if (s.compare(0, kEnd.size(), kEnd) == 0 && cur_block >= 0) {
                    g.routines[cur_block].move_end = g.moves.size();
                    cur_block = -1;
                }
            }
            if (e == text.size()) break;
            continue;
        }
        // strip comments
        std::string code;
        code.reserve(s.size());
        int paren = 0;
        for (char c : s) {
            if (c == ';' && paren == 0) break;
            if (c == '(') { ++paren; continue; }
            if (c == ')') { if (paren) --paren; continue; }
            if (!paren) code += c;
        }
        // words
        std::vector<std::pair<char, double>> words;
        bool bad = false;
        {
            size_t i = 0;
            while (i < code.size()) {
                char L = (char)std::toupper((unsigned char)code[i]);
                if (std::isspace((unsigned char)L)) { ++i; continue; }
                if (!std::isalpha((unsigned char)L)) { bad = true; break; }
                ++i;
                while (i < code.size() && code[i] == ' ') ++i;
                const char* st = code.c_str() + i;
                char* en = nullptr;
                // G-code numbers are decimal only. strtod also reads hexadecimal ("G0X10.12" would be
                // G with 0x10.12 = 16.07): take [+-]digits[.digits] and convert that alone
                size_t q = i;
                if (q < code.size() && (code[q] == '+' || code[q] == '-')) ++q;
                const size_t dstart = q;
                while (q < code.size() && std::isdigit((unsigned char)code[q])) ++q;
                if (q < code.size() && code[q] == '.') ++q;
                while (q < code.size() && std::isdigit((unsigned char)code[q])) ++q;
                if (q == dstart || (q == dstart + 1 && code[dstart] == '.')) { bad = true; break; }
                const std::string numtxt = code.substr(i, q - i);
                double v = std::strtod(numtxt.c_str(), nullptr);
                en = const_cast<char*>(code.c_str() + q);
                {
                    std::string num(st, (size_t)(en - st));
                    auto dot = num.find('.');
                    if (dot != std::string::npos) {
                        int dec = (int)(num.size() - dot - 1);
                        if (dec > g.max_decimals[L]) g.max_decimals[L] = dec;
                    }
                }
                i = (size_t)(en - code.c_str());
                words.push_back({L, v});
            }
        }
        if (bad || words.empty()) {
            g.unknown_lines.push_back({ln, s});
            if (e == text.size()) break;
            continue;
        }
        int routine_m = 0;  // 480 / 495
        double routine_v = 0;
        for (auto& w : words) {
            g.letters[w.first]++;
            if (w.first == 'G' || w.first == 'M' || w.first == 'T') g.codes[fmt_code(w.first, w.second)]++;
            if (w.first == 'M') {
                const int mv = (int)std::floor(w.second + 1e-9);
                if (mv == 480 || mv == 495) { routine_m = mv; routine_v = w.second; }
            }
        }
        if (!routine_m && !g.axis_a_line)
            for (auto& w : words)
                if (w.first == 'A') g.axis_a_line = ln;

        bool g10 = false;
        for (auto& w : words)
            if (w.first == 'G' && std::fabs(w.second - 10) < 1e-9) g10 = true;
        if (g10) {
            // ---- G10: set a work-coordinate origin (the L-bracket origin). Never motion.
            g.events.push_back({ln, s});
            g.routine_lines.push_back({ln, s});
            std::map<char, double> P;
            for (auto& w : words)
                if (w.first != 'G') P[w.first] = w.second;
            open_event("origin_set", "Work origin (G10)", true);
            const long Lw = P.count('L') ? std::lround(P['L']) : -1, Pw = P.count('P') ? std::lround(P['P']) : 0;
            if (Lw != 2 || Pw != 0 || !P.count('X') || !P.count('Y') || P.count('Z')) {
                g.routine_errors.push_back({ln, "only G10 L2 P0 X.. Y.. (origin from the L-bracket) is understood: this line's effect on "
                                                "the origin is not modelled"});
            } else if (env.anchor_known) {
                // where X0 Y0 lands on the bed vs. where this file's origin corner of the stock is
                const double bx = env.anchor_bx + (P['X'] - env.anchor_mx), by = env.anchor_by + (P['Y'] - env.anchor_my);
                const double ex = env.stock_x + g.origin_shift.x, ey = env.stock_y + g.origin_shift.y;
                if (std::hypot(bx - ex, by - ey) > 0.05) {
                    char b[300];
                    std::snprintf(b, sizeof b, "G10 L2 puts X0 Y0 at bed X%.2f Y%.2f but this file's origin (%s) of the stock is at bed X%.2f "
                                  "Y%.2f: every move would be offset by %.2f mm", bx, by, g.origin_type.c_str(), ex, ey, std::hypot(bx - ex, by - ey));
                    g.routine_errors.push_back({ln, b});
                }
            }
            close_event();
            if (e == text.size()) break;
            continue;
        }
        if (routine_m) {
            // ---- machine routine command: its letters are parameters, never motion or feed
            g.events.push_back({ln, s});
            g.routine_lines.push_back({ln, s});
            std::map<char, double> P;
            for (auto& w : words)
                if (w.first != 'M') P[w.first] = w.second;
            const int sub = (int)std::lround((routine_v - routine_m) * 10);
            if (routine_m == 480) {
                const bool modelled = (sub >= 1 && sub <= 4) || sub == 10;
                open_event(modelled ? "xy_probe" : "probe_other", "XY probe (M480." + std::to_string(sub) + ")", true);
                if (!modelled) g.routine_errors.push_back({ln, "M480." + std::to_string(sub) + " is not modelled: its motion is not simulated"});
                const double r = (P.count('D') ? std::fabs(P['D']) : env.probe_tip) / 2;
                g.probe_tip = 2 * r;
                const double dx = P.count('X') ? std::fabs(P['X']) : 20, dy = P.count('Y') ? std::fabs(P['Y']) : 20;
                const double depth = P.count('Z') ? std::fabs(P['Z']) : 2;
                if (tool != 0 && tool != 9999)
                    g.routine_errors.push_back({ln, "M480 probing without the probe loaded (no T0 M6 before it): the bit would be driven "
                                                    "into the stock"});
                const Geo& G = get_geo();
                cur = {x, y, z};
                if (sub >= 1 && sub <= 4) {
                    static const OriginCorner kc[5] = {OriginCorner::FrontLeft, OriginCorner::BackLeft, OriginCorner::BackRight,
                                                       OriginCorner::FrontRight, OriginCorner::FrontLeft};
                    xy_ref = (int)kc[sub] + 1;
                } else if (sub == 10) {
                    xy_ref = (int)OriginCorner::Centre + 1;
                }
                if (modelled) z_ref = (G.ok && known(cur) && !G.on_stock(cur.x, cur.y)) ? 2 : 1;
                if (env.expand && modelled && G.ok && known(cur)) {
                    const V3 S = cur;
                    const double zs = G.surface(S.x, S.y);
                    probe_down(S.x, S.y, zs, env.probe_slow);
                    seg(S, 0, 0, 0);
                    auto side = [&](int axis, int sgn, double dist, double face) {
                        // move out by dist from the start, lower, probe towards the face (sgn: direction into the stock)
                        const double out = (axis == 0 ? S.x : S.y) - sgn * dist;
                        const double contact = face - sgn * r;
                        double travel = sgn * (contact - out);
                        auto at = [&](double v, double zz) { return axis == 0 ? V3{v, S.y, zz} : V3{S.x, v, zz}; };
                        seg(at(out, S.z), 0, 0, 0);
                        seg(at(out, G.top - depth), 0, 0, 0);
                        if (travel < 0) {
                            g.routine_errors.push_back({ln, std::string("XY probe: moving out ") + (axis ? "in Y" : "in X") +
                                                                " does not clear the stock face (start too far outside the stock)"});
                            travel = 0;
                        }
                        double reach = std::min(travel, dist * (sub == 10 ? 2 : 1));
                        if (travel > dist * (sub == 10 ? 2 : 1))
                            g.routine_errors.push_back({ln, std::string("XY probe: the ") + (axis ? "Y" : "X") +
                                                                " face is out of the probe's travel (the firmware alarms)"});
                        seg(at(out + sgn * reach, G.top - depth), 1, env.probe_slow, 0);
                        seg(at(out + sgn * reach - sgn * 1, G.top - depth), 0, 0, 0);
                        seg(at(out + sgn * reach, G.top - depth), 1, env.probe_slow / 2, 0);
                        seg(at(out + sgn * reach - sgn * 1, G.top - depth), 0, 0, 0);
                        seg(at(out + sgn * reach - sgn * 1, S.z), 0, 0, 0);
                        return out + sgn * reach;
                    };
                    if (sub >= 1 && sub <= 4) {
                        const int sgx = (sub == 1 || sub == 4) ? 1 : -1, sgy = (sub == 3 || sub == 4) ? 1 : -1;
                        side(0, sgx, dx, sgx > 0 ? G.x0 : G.x1);
                        seg(S, 0, 0, 0);
                        side(1, sgy, dy, sgy > 0 ? G.y0 : G.y1);
                        seg({sgx > 0 ? G.x0 : G.x1, sgy > 0 ? G.y0 : G.y1, S.z}, 0, 0, 0);
                    } else {
                        const double lx = side(0, 1, dx, G.x0);
                        seg(S, 0, 0, 0);
                        const double rx = side(0, -1, dx, G.x1);
                        seg({(lx + rx) / 2, S.y, S.z}, 0, 0, 0);
                        const double fy = side(1, 1, dy, G.y0);
                        seg({cur.x, S.y, S.z}, 0, 0, 0);
                        const double by = side(1, -1, dy, G.y1);
                        seg({(lx + rx) / 2, (fy + by) / 2, S.z}, 0, 0, 0);
                    }
                    x = cur.x; y = cur.y; z = cur.z;
                } else if (env.expand && modelled && !known(cur)) {
                    g.routine_errors.push_back({ln, "M480 with an unknown start position: probe motion not modelled"});
                }
                close_event();
            } else {  // M495
                if (sub == 3) {
                    open_event("xyz_block", "XYZ probe block (M495.3)", true);
                    g.routine_errors.push_back({ln, "M495.3 (probe block) is not modelled: its motion is not simulated"});
                    close_event();
                } else if (!P.count('X') || !P.count('Y')) {
                    g.routine_errors.push_back({ln, "M495 without X and Y: the firmware refuses it"});
                } else {
                    const bool margin = P.count('C') && P.count('D');
                    const bool zprobe = P.count('O') > 0;
                    const bool level = P.count('A') && P.count('B') && P.count('I') && P.count('J') && P.count('H');
                    const bool go_p = P.count('P') > 0;
                    std::string title = "M495:";
                    if (margin) title += " trace";
                    if (zprobe) title += " Z probe";
                    if (level) title += " leveling";
                    if (go_p) title += " go to origin";
                    open_event(zprobe ? "z_probe" : level ? "leveling" : margin ? "margin" : "goto", title, true);
                    const double X = P['X'], Y = P['Y'];
                    const bool need_probe = margin || zprobe || level;
                    if (need_probe && !(tool == 0 || (tool == 9999 && !margin))) {
                        if (env.expand) model_tool_change(0);
                        tool = 0;
                    }
                    const Geo& G = get_geo();
                    cur = {x, y, z};
                    if (zprobe && G.ok) z_ref = G.on_stock(X + P['O'], Y + (P.count('F') ? P['F'] : 0)) ? 1 : 2;
                    if (env.expand && G.ok) {
                        auto up = [&]() {
                            if (known(cur) && cur.z < G.clr) seg({cur.x, cur.y, G.clr}, 0, 0, tool);
                            else if (!known(cur)) cur = {G.sx, G.sy, G.clr};
                        };
                        if (margin) {
                            const double C = P['C'], D = P['D'];
                            seg_kind = 3;
                            up();
                            seg({X, Y, G.clr}, 0, 0, tool);
                            seg({X, D, G.clr}, 1, env.margin_rate, tool);
                            seg({C, D, G.clr}, 1, env.margin_rate, tool);
                            seg({C, Y, G.clr}, 1, env.margin_rate, tool);
                            seg({X, Y, G.clr}, 1, env.margin_rate, tool);
                            seg_kind = 2;
                        }
                        if (zprobe) {
                            const double px = X + P['O'], py = Y + (P.count('F') ? P['F'] : 0);
                            up();
                            seg({px, py, G.clr}, 0, 0, tool);
                            const double zs = G.surface(px, py);
                            probe_down(px, py, zs, env.probe_fast);
                            seg({px, py, zs + 1}, 0, 0, tool);
                        }
                        if (level) {
                            const double A = P['A'], B = P['B'], H = P['H'];
                            const int I = std::max(2, (int)std::lround(P['I'])), J = std::max(2, (int)std::lround(P['J']));
                            if (!known(cur)) up();
                            seg({X, Y, cur.z}, 0, 0, tool);  // the firmware moves at the current height
                            const double z1 = G.surface(X, Y);
                            probe_down(X, Y, z1, env.probe_fast);
                            const double trav = z1 + H;
                            seg({X, Y, trav}, 0, 0, tool);
                            for (int j = 0; j < J; ++j)
                                for (int i = 0; i < I; ++i) {
                                    const int ii = j % 2 ? I - 1 - i : i;
                                    const double px = X + A * ii / (I - 1), py = Y + B * j / (J - 1);
                                    seg({px, py, trav}, 0, 0, tool);
                                    const double zs = G.surface(px, py);
                                    seg({px, py, zs}, 1, env.probe_fast, tool);
                                    seg({px, py, trav}, 0, 0, tool);
                                }
                        }
                        if (go_p) {
                            seg_kind = 3;
                            up();
                            seg({X, Y, G.clr}, 0, 0, tool);
                            seg_kind = 2;
                        }
                        x = cur.x; y = cur.y; z = cur.z;
                    }
                    close_event();
                }
            }
            if (e == text.size()) break;
            continue;
        }

        // ---- ordinary line
        double nx = x, ny = y, nz = z;
        bool has_xyz = false, nonmotion = false, m6 = false;
        for (auto& w : words) {
            const char L = w.first;
            const double v = w.second;
            switch (L) {
                case 'G': {
                    int gv = (int)std::lround(v);
                    if (gv >= 0 && gv <= 3 && v == gv) motion = gv;
                    else {
                        nonmotion = true;
                        if (gv == 90) { absolute = true; g.saw_g90 = true; g.absolute = true; }
                        else if (gv == 91) { absolute = false; g.absolute = false; }
                        else if (gv == 21) { g.metric = true; g.saw_g21 = true; }
                        else if (gv == 20) { g.metric = false; }
                    }
                    break;
                }
                case 'X': nx = (absolute || std::isnan(x)) ? v : x + v; has_xyz = true; break;
                case 'Y': ny = (absolute || std::isnan(y)) ? v : y + v; has_xyz = true; break;
                case 'Z': nz = (absolute || std::isnan(z)) ? v : z + v; has_xyz = true; break;
                case 'F': feed = v; break;
                case 'T': pending_tool = (int)std::lround(v); nonmotion = true; break;
                case 'M': {
                    int mv = (int)std::lround(v);
                    nonmotion = true;
                    if (mv == 3 || mv == 4) spindle = true;
                    else if (mv == 5 || mv == 2 || mv == 30) spindle = false;
                    else if (mv == 6) m6 = true;
                    break;
                }
                case 'S': nonmotion = true; break;
                default: break;
            }
        }
        if (nonmotion) g.events.push_back({ln, s});
        if (m6 && pending_tool != tool) {  // M6 applies the T word wherever it is on the line; same tool = no-op
            const bool probe = pending_tool == 0 || pending_tool == 9999;
            open_event(probe ? "probe_change" : "tool_change",
                       probe ? std::string("Change to the probe (T") + std::to_string(pending_tool) + ")"
                             : "Tool change to T" + std::to_string(pending_tool) + " + length measurement",
                       probe);
            if (probe) g.routine_lines.push_back({ln, s});
            if (env.expand) model_tool_change(pending_tool);
            tool = pending_tool;
            spindle = false;  // the firmware stops the spindle for a change
            close_event();
            nx = has_xyz ? nx : x;
            ny = has_xyz ? ny : y;
            nz = has_xyz ? nz : z;
        } else if (m6) {
            tool = pending_tool;
        }
        if (has_xyz && motion >= 0) {
            if (!g.first_motion_line) g.first_motion_line = ln;
            Move m;
            m.a = {x, y, z};
            m.b = {nx, ny, nz};
            m.motion = motion;
            m.feed = feed;
            m.tool = tool;
            m.toolpath = toolpath;
            m.line = ln;
            m.spindle = spindle;
            m.routine = cur_block;
            if (!origin_checked && motion == 1 && !m.fw) {
                origin_checked = true;
                WorkOrigin fo;
                origin_from_type_name(g.origin_type, fo);
                if (xy_ref && xy_ref - 1 != (int)fo.corner)
                    g.routine_errors.push_back({ln, std::string("the XY probe sets X0 Y0 at the ") + corner_words((OriginCorner)(xy_ref - 1)) +
                                                        " but this file's origin is the " + corner_words(fo.corner) + ": every move would be offset"});
                if (z_ref && (z_ref == 2) != fo.z_bed)
                    g.routine_errors.push_back({ln, std::string("Z0 is probed on the ") + (z_ref == 2 ? "bed" : "stock top") +
                                                        " but this file expects Z0 at the " + (fo.z_bed ? "bed" : "stock top") +
                                                        ": every depth would be wrong by the stock height"});
            }
            g.moves.push_back(m);
        }
        x = nx; y = ny; z = nz;
        if (e == text.size()) break;
    }
    if (cur_block >= 0) g.routines[cur_block].move_end = g.moves.size();
    // file frame -> stock frame
    const V3 sh = g.origin_shift;
    if (sh.x != 0 || sh.y != 0 || sh.z != 0)
        for (auto& m : g.moves) {
            m.a = {m.a.x + sh.x, m.a.y + sh.y, m.a.z + sh.z};
            m.b = {m.b.x + sh.x, m.b.y + sh.y, m.b.z + sh.z};
        }
    g.n_lines = ln;
    return g;
}

GCodeFile load_gcode(const std::string& path, const ParseEnv* env) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open G-code " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return parse_gcode(ss.str(), path, env);
}

}  // namespace z1
