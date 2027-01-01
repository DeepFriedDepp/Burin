#include "z1cam/post.hpp"
#include "z1cam/speed.hpp"
#include "z1cam/gcode.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace z1 {

void mkr_head(std::ostream& h) { h << ";@MKR|BEGIN\n;@MKR|SCHEMA|v=1.0.0\n;@MKR|MACHINE|id=Z1|name=Makera Z1\n"; }
void mkr_stock(std::ostream& h, const Job& job, double diameter, double origin_x) {
    auto rec = [](const std::string& s) { std::string r; for (char c : s) r += c == '|' || c == '=' || c == '\n' || c == '\r' ? ' ' : c; return r; };
    h << ";@MKR|MATERIAL|id=|name1=" << rec(job.material_name1) << "|name2=" << rec(job.material_name2) << "\n";
    h << ";@MKR|STOCK|id=cuboid|length=" << fmt2(job.L) << "|width=" << fmt2(job.W) << "|height=" << fmt2(job.H) << "|diameter=" << fmt2(diameter) << "\n";
    WorkOrigin o;  // the record needs one of the known names; the real origin is said in the comment lines and on the setup sheet
    h << ";@MKR|ORIGIN|id=" << origin_record_id(o) << "|type_name=" << origin_type_name(o) << "|x=" << fmt2(origin_x) << "|y=0|z=0\n";
    h << ";@MKR|CAM|id=Burin|name=Burin|v=0.1.0\n;@MKR|UNIT|value=mm\n;@MKR|MAXFEEDRATE|value=" << fmt2(job.max_feed) << "\n";
}

std::string fmt2(double v) {
    char b[48];
    double r = std::round(v * 100.0) / 100.0;
    if (r == 0) r = 0;  // no "-0"
    std::snprintf(b, sizeof b, "%.2f", r);
    std::string s = b;
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    if (s == "-0") s = "0";
    return s;
}

std::string restart_marker_line(const GcodeFormat& f, int op, int kind, int number) {
    char b[80];
    if (f.short_markers) {
        static const char K[] = {'R', 'L', 'P', 'S'};
        std::snprintf(b, sizeof b, ";%c%d.%d", K[std::clamp(kind, 0, 3)], op, number);
    } else {
        std::snprintf(b, sizeof b, "; RESTART op %d %s %d", op, restart_kind_name(kind), number);
    }
    return b;
}

std::string gcode_file_text(const std::string& g, const GcodeFormat& f) {
    if (!f.crlf) return g;
    std::string o;
    o.reserve(g.size() + g.size() / 12);
    char prev = 0;
    for (char c : g) {
        if (c == '\n' && prev != '\r') o += '\r';
        o += c;
        prev = c;
    }
    return o;
}

bool parse_restart_marker(const std::string& line, int& op, int& kind, int& number) {
    std::string s = line;
    while (!s.empty() && (s.back() == '\r' || s.back() == ' ')) s.pop_back();
    char k[16] = {0};
    if (std::sscanf(s.c_str(), "; RESTART op %d %15s %d", &op, k, &number) == 3) {
        const std::string ks = k;
        kind = ks == "row" ? 0 : ks == "level" ? 1 : ks == "rest" ? 2 : 3;
        return true;
    }
    char c = 0;
    char tail = 0;
    if (s.size() >= 4 && s[0] == ';' && std::sscanf(s.c_str(), ";%c%d.%d%c", &c, &op, &number, &tail) == 3) {
        kind = c == 'R' ? 0 : c == 'L' ? 1 : c == 'P' ? 2 : c == 'S' ? 3 : -1;
        return kind >= 0;
    }
    return false;
}

namespace {
// header numbers: up to 4 decimals (tool sizes like 3.175 must survive), trailing zeros removed
std::string fmt4(double v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.4f", v);
    std::string s = b;
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    if (s == "-0") s = "0";
    return s;
}
// header text: only characters seen in Makera's records (no '|' separators, no quotes)
std::string safe_text(const std::string& in) {
    std::string o;
    for (char c : in) {
        if (c == '|') o += '/';
        else if (c == '"') o += "in";
        else if ((unsigned char)c >= 0x20 && c != ';') o += c;
    }
    return o;
}
std::string type_name(const Tool& t) {
    switch (t.kind) {
        case ToolKind::Flat: return "Flat End";
        case ToolKind::Ball: return "Ball Nose";
        case ToolKind::VBit: return "Engraving";
    }
    return "Flat End";
}
}  // namespace

std::string air_test_gcode(bool auto_mode) {
    std::ostringstream o;
    o << "; Burin air test. UNVERIFIED: run it with no bit cutting, hand near the stop button.\n"
         "; Before: home the machine and set the work origin on your stock as usual (Z0 = stock top). The file moves only Z, to\n"
         "; 20 mm above Z0, and never moves X or Y.\n";
    o << "G90 G21\n";
    if (!auto_mode) {
        o << "; Spindle stays OFF. The spindle-fan air switch: on 5 s, off, on 5 s, off. Note whether the air starts and stops.\n"
             "M5\nG0 Z20\n"
             "M811 S100\nG4 S5\nM812\nG4 S3\n"
             "M811 S100\nG4 S5\nM812\n"
             "M02\n";
    } else {
        o << "; Auto Blow test: the air should follow the spindle. The spindle runs 5 s at 8000 rpm, 20 mm above the stock.\n"
             "; Use a bit that is safe to spin in the air.\n"
             "M5\nG0 Z20\n"
             "M331.1\nS8000 M3\nG4 S5\nM5\nG4 S3\nM332.1\n"
             "M02\n";
    }
    return o.str();
}

RoutinePlan job_routine_plan(const Job& job, const std::vector<OpPath>& ops, double ex0, double ey0, double ex1, double ey1,
                             double cx0, double cy0, double cx1, double cy1) {
    RoutineInput in;
    in.cx0 = cx0; in.cy0 = cy0; in.cx1 = cx1; in.cy1 = cy1;
    in.L = job.L; in.W = job.W; in.H = job.H;
    in.origin = job.origin;
    in.safe_z = job.safe_z;
    in.ex0 = ex0; in.ey0 = ey0; in.ex1 = ex1; in.ey1 = ey1;
    if (!ops.empty()) { in.first_tool = ops[0].op.tool_number; in.first_tool_name = ops[0].tool.name; }
    if (!job.machine_file.empty()) {
        in.have_bed = true;
        in.stock_x = job.stock_x; in.stock_y = job.stock_y;
        in.machine = job.machine;
    }
    in.clamps = job.clamps;
    in.bracket_on = job.bracket_on && in.have_bed;
    in.extent_has_radius = !ops.empty();
    return plan_routines(job.routines, in);
}

ReachVerdict toolpath_reach(const Job& job, const std::vector<OpPath>& ops) {
    ReachVerdict V;
    if (job.machine_file.empty()) return V;
    std::vector<ReachItem> items;
    double c0 = 1e300, d0 = 1e300, c1 = -1e300, d1 = -1e300;
    for (auto& P : ops) {
        if (P.empty && P.pts.empty()) continue;
        ReachItem it;
        it.what = P.op.name;
        it.x0 = it.x1 = P.start_x;
        it.y0 = it.y1 = P.start_y;
        for (auto& p : P.pts) { it.x0 = std::min(it.x0, p.x); it.x1 = std::max(it.x1, p.x); it.y0 = std::min(it.y0, p.y); it.y1 = std::max(it.y1, p.y); }
        c0 = std::min(c0, it.x0); c1 = std::max(c1, it.x1); d0 = std::min(d0, it.y0); d1 = std::max(d1, it.y1);
        items.push_back(it);
    }
    if (items.empty()) return V;
    ReachItem sc;
    sc.what = "Makera's margin scan (the path box)";
    sc.x0 = c0; sc.y0 = d0; sc.x1 = c1; sc.y1 = d1;
    items.push_back(sc);
    for (auto& z : autoz_candidates(c0, d0, c1, d1)) {
        ReachItem pt;
        pt.what = "The " + z.name + " point";
        pt.point = true;
        pt.x0 = pt.x1 = z.x;
        pt.y0 = pt.y1 = z.y;
        items.push_back(pt);
    }
    return check_reach_items(job.place_cert(), job_reach_tol(job), job_reach_stock(job), items);
}

std::vector<std::string> reach_header_comments(const Job& job, const std::vector<OpPath>& ops) {
    std::vector<std::string> out;
    if (job.machine_file.empty() || !job.reach_warn || job.place_cert() != PlaceCert::Eye) return out;
    const ReachVerdict V = toolpath_reach(job, ops);
    if (!V.is_warning()) return out;
    auto ascii = [](std::string s) {
        std::string t;
        for (unsigned char c : s) t += c < 128 && c != '\r' && c != '\n' ? (char)c : ' ';
        return t;
    };
    out.push_back("REACH WARNING (board placed by eye): " + ascii(V.headline));
    out.push_back("Exported anyway: where the board really is decides. The machine's soft limit stops the job if it cannot reach.");
    out.push_back("Fit it in (Burin, step 4) moves the job into reach instead.");
    out.push_back("");
    return out;
}

std::string post_z1(const Job& job, const std::vector<OpPath>& ops, PostStats* stats, RoutinePlan* plan_out, const PostOptions* po) {
    PostStats st;
    const PostOptions none;
    if (!po) po = &none;
    const bool routines = job.routines.embed && !po->no_routines;
    // ---- work origin: the file is written relative to it (internal = stock frame)
    const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
    // ---- job extent (stock frame) for the routines
    {
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        // the working area: every toolpath of every op plus that op's tool radius. relief
        // finishing / detail add, per point, only the bit's cutting radius at the stock top (the cone above the stock cuts
        // nothing; the guard checks the tool centre against the bed and the whole body against clamps)
        for (auto& P : ops) {
            const double r = std::max(P.tool.r_cut, P.tool.R);
            const bool relief_fin = is_finish(P.op.type);
            double a0 = P.start_x, a1 = P.start_x, b0 = P.start_y, b1 = P.start_y;
            if (relief_fin) {
                const double r0 = P.tool.radius_at_height(0);
                a0 -= r0; a1 += r0; b0 -= r0; b1 += r0;
                for (auto& p : P.pts) {
                    const double rp = std::min(r, P.tool.radius_at_height(std::max(0.0, -p.z)));
                    a0 = std::min(a0, p.x - rp); a1 = std::max(a1, p.x + rp); b0 = std::min(b0, p.y - rp); b1 = std::max(b1, p.y + rp);
                }
                x0 = std::min(x0, a0); x1 = std::max(x1, a1);
                y0 = std::min(y0, b0); y1 = std::max(y1, b1);
                continue;
            }
            for (auto& p : P.pts) { a0 = std::min(a0, p.x); a1 = std::max(a1, p.x); b0 = std::min(b0, p.y); b1 = std::max(b1, p.y); }
            x0 = std::min(x0, a0 - r); x1 = std::max(x1, a1 + r);
            y0 = std::min(y0, b0 - r); y1 = std::max(y1, b1 + r);
        }
        if (x1 < x0) { x0 = 0; y0 = 0; x1 = job.L; y1 = job.W; }
        st.ex0 = x0; st.ey0 = y0; st.ex1 = x1; st.ey1 = y1;
        // the path box (tool centre) - what the firmware's soft limits and Makera's margin scan see
        double c0 = 1e300, d0 = 1e300, c1 = -1e300, d1 = -1e300;
        for (auto& P : ops) {
            c0 = std::min(c0, P.start_x); c1 = std::max(c1, P.start_x); d0 = std::min(d0, P.start_y); d1 = std::max(d1, P.start_y);
            for (auto& p : P.pts) { c0 = std::min(c0, p.x); c1 = std::max(c1, p.x); d0 = std::min(d0, p.y); d1 = std::max(d1, p.y); }
        }
        if (c1 < c0) { c0 = x0; d0 = y0; c1 = x1; d1 = y1; }
        st.cx0 = c0; st.cy0 = d0; st.cx1 = c1; st.cy1 = d1;
    }
    RoutinePlan plan = job_routine_plan(job, ops, st.ex0, st.ey0, st.ex1, st.ey1, st.cx0, st.cy0, st.cx1, st.cy1);
    // ---- body first (so the header TIME can be filled in)
    std::ostringstream body;
    for (auto& c : reach_header_comments(job, ops)) body << "; " << c << "\n";  // 
    for (auto& c : po->top_comments) body << "; " << c << "\n";
    if (!po->top_comments.empty()) body << "\n";
    body << "G90 G21\n";
    {  // Speed Mode named in the file (a comment, so the ;@MKR header keeps its shape)
        int top = 0;
        for (auto& P : ops) top = std::max(top, (int)op_speed(job, P.op));
        if (top > 0) body << "; " << speed_banner((SpeedLevel)top) << "\n";
    }
    // the tool in the spindle (-1 = unknown): a toolpath whose bit is already loaded gets no second change
    // (never two consecutive tool changes to the same tool)
    int loaded = -1;
    if (routines)
        for (auto& l : routine_lines(plan)) {
            body << l << "\n";
            int n = -1;
            if (std::sscanf(l.c_str(), "T%d M6", &n) == 1) loaded = n;
        }
    double cx = NAN, cy = NAN, cz = NAN, cf = NAN;  // last written position (origin frame)
    double* op_secs = nullptr;
    // word text. 7.2 options (off by default) drop the leading zero / the spaces / a repeated G0 / G1.
    const GcodeFormat& gf = job.gcode;
    auto num = [&](double v) {
        std::string t = fmt2(v);
        if (gf.no_leading_zero) {
            if (t.rfind("0.", 0) == 0) t.erase(0, 1);
            else if (t.rfind("-0.", 0) == 0) t.erase(1, 1);
        }
        return t;
    };
    const char* sp = gf.no_spaces ? "" : " ";
    // the axis max rates from the machine model (config.txt of the measured machine)
    const double xrate = job.machine.reach.x_rate, yrate = job.machine.reach.y_rate, zrate = job.machine.reach.z_rate;
    int last_motion = -1;  // the motion word in force (7.2 modal_motion); -1 = write it
    // force: every word written (a restart line), so the lines after it read the same whatever came before
    auto move = [&](int motion, double xs, double ys, double zs, double f, bool force = false) {
        const double x = xs - sh.x, y = ys - sh.y, z = zs - sh.z;
        const bool mword = !gf.modal_motion || force || motion != last_motion;
        std::string line = mword ? (motion == 0 ? "G0" : "G1") : "";
        auto word = [&](char c, double v) {
            // never "G0X..": a strtod-based reader takes "0X10.12" as a hexadecimal number (our own parser did)
            if (!line.empty()) line += (gf.no_spaces && line == "G0") ? " " : sp;
            line += c;
            line += num(v);
        };
        bool any = false;
        const bool xch = std::isnan(cx) || fmt2(x) != fmt2(cx), ych = std::isnan(cy) || fmt2(y) != fmt2(cy);
        if (force || xch) { word('X', x); any = true; }
        if (force || ych) { word('Y', y); any = true; }
        if (force || std::isnan(cz) || fmt2(z) != fmt2(cz)) { word('Z', z); any = true; }
        if (!any) return;
        // a Z-only G1 (plunge, retract at feed) is written at no more than the Z axis's max rate: the firmware would
        // slow it to that anyway (gamma_max_rate, config.txt), and the file should say what the machine does
        double fw = f;
        if (motion == 1 && !xch && !ych && !std::isnan(cz) && f > zrate) { fw = zrate; ++st.z_capped; }
        if (motion == 1 && (force || std::isnan(cf) || fw != cf)) { word('F', fw); cf = fw; }
        last_motion = motion;
        if (!std::isnan(cx) && !std::isnan(cy) && !std::isnan(cz)) {
            double L = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy) + (z - cz) * (z - cz));
            if (motion == 1) {
                // the feed, slowed so no axis exceeds its max rate (Z 600 mm/min)
                const double t = feed_seconds({cx, cy, cz}, {x, y, z}, fw, xrate, yrate, zrate);
                st.cut_seconds += t;
                if (op_secs) *op_secs += t;
            } else {
                st.rapid_length += L;
                if (job.rapid_feed_estimate > 0) st.rapid_seconds += L / job.rapid_feed_estimate * 60.0;
            }
        }
        cx = x; cy = y; cz = z;
        body << line << "\n";
    };
    st.op_cut_seconds.assign(ops.size(), 0.0);
    bool auto_open = false;  // Auto Blow switched on by this file and not yet off
    for (size_t i = 0; i < ops.size(); ++i) {
        const OpPath& P = ops[i];
        op_secs = &st.op_cut_seconds[i];
        body << ";@MKR|TOOLPATH_START|toolpath_number=" << (i + 1) << "\n";
        if (i > 0) body << "M5\n";
        if (auto_open) { body << "M332.1\n"; auto_open = false; ++st.air_lines; }  // Auto Blow off after the spindle stopped
        body << "\n; T" << P.op.tool_number << "-" << safe_text(P.tool.name) << "\n\n";
        if (P.op.tool_number != loaded) body << "T" << P.op.tool_number << " M6\n";
        loaded = P.op.tool_number;
        // (UNVERIFIED, written only with job.air_in_file): Auto = Makera's auto-blow mode (M331.1: the air follows
        // the spindle, on at M3, off at M5, so never during tool changes or probing); On = the spindle-fan air switch (M811 S100)
        // for the whole pass after the spindle starts, off (M400 + M812) when the pass's moves are done
        const int air = job.air_in_file ? P.op.air : 0;
        const int opnum = i < po->op_numbers.size() ? po->op_numbers[i] : (int)i + 1;
        // a resume starts this pass at one of its restart marks
        const bool resume = i == 0 && po->resume_mark >= 0 && po->resume_mark < (int)P.marks.size();
        const size_t from = resume ? P.marks[po->resume_mark].pt : 0;
        const double sx = resume ? P.pts[from].x : P.start_x, sy = resume ? P.pts[from].y : P.start_y;
        // XY first (Z unknown after the tool change), then spindle, safe Z, start Z
        cx = cy = cz = NAN;  // position unknown after M6
        last_motion = -1;    // the start sequence below writes its own G0 lines
        body << "G0 X" << fmt2(sx - sh.x) << " Y" << fmt2(sy - sh.y) << "\n";
        cx = sx - sh.x; cy = sy - sh.y;
        if (air == 2) { body << "M331.1\n"; auto_open = true; ++st.air_lines; }
        body << "S" << fmt2(P.op.rpm) << " M3\n";
        if (air == 1) { body << "M811 S100\n"; ++st.air_lines; }
        body << "G0 Z" << fmt2(job.safe_z - sh.z) << "\n";
        cz = job.safe_z - sh.z;
        cf = NAN;
        size_t mk = 0;
        if (resume) {
            const PathPt& q = P.pts[from];
            const double az = std::isnan(po->resume_approach_z) ? job.start_z : std::min(job.start_z, po->resume_approach_z);
            move(0, sx, sy, std::max(az, q.z), 0);
            if (!gf.short_markers) body << "; RESUME: plunge to the restart point\n";
            if (q.z < std::max(az, q.z)) move(1, sx, sy, q.z, P.op.plunge_feed);
            mk = (size_t)po->resume_mark;
        } else {
            move(0, P.start_x, P.start_y, job.start_z, 0);
        }
        // a cutting point that lies exactly on the line from the last written point to the next one (in the written
        // 0.01 mm coordinates), with the same feed, is not written: the machine moves along the very same line. Never a restart
        // point, never the first point of the pass or of a resume, never next to a rapid.
        std::vector<char> skip(P.pts.size(), 0);
        if (gf.merge) {
            std::vector<char> marked(P.pts.size(), 0);
            for (auto& m : P.marks)
                if (m.pt < marked.size()) marked[m.pt] = 1;
            auto W = [&](const PathPt& p, long long& X, long long& Y, long long& Z) {
                X = std::llround(std::round((p.x - sh.x) * 100.0));
                Y = std::llround(std::round((p.y - sh.y) * 100.0));
                Z = std::llround(std::round((p.z - sh.z) * 100.0));
            };
            size_t anchor = from;
            for (size_t k = from + 1; k + 1 < P.pts.size(); ++k) {
                const PathPt &a = P.pts[anchor], &b = P.pts[k], &c = P.pts[k + 1];
                bool ok = !marked[k] && b.motion == 1 && c.motion == 1 && b.feed == c.feed && (k > from + 1 || !resume);
                if (ok) {
                    long long ax, ay, az, bx, by, bz, qx, qy, qz;
                    W(a, ax, ay, az);
                    W(b, bx, by, bz);
                    W(c, qx, qy, qz);
                    const long long ux = bx - ax, uy = by - ay, uz = bz - az, vx = qx - ax, vy = qy - ay, vz = qz - az;
                    const bool col = uy * vz - uz * vy == 0 && uz * vx - ux * vz == 0 && ux * vy - uy * vx == 0;
                    const long long dot = ux * vx + uy * vy + uz * vz, uu = ux * ux + uy * uy + uz * uz, vv = vx * vx + vy * vy + vz * vz;
                    ok = col && uu > 0 && dot > 0 && uu < vv;  // b strictly between a and c
                }
                if (ok) skip[k] = 1;
                else anchor = k;
            }
        }
        for (size_t k = from; k < P.pts.size(); ++k) {
            const PathPt& p = P.pts[k];
            bool force = false;
            while (mk < P.marks.size() && P.marks[mk].pt < k) ++mk;
            if (mk < P.marks.size() && P.marks[mk].pt == k) {
                body << restart_marker_line(gf, opnum, P.marks[mk].kind, P.marks[mk].number) << "\n";
                force = true;
                ++mk;
            }
            if (skip[k]) continue;
            move(p.motion, p.x, p.y, p.z, p.feed, force);
        }
        if (air == 1) { body << "M400\nM812\n"; st.air_lines += 2; }
    }
    op_secs = nullptr;
    if (!std::isnan(cx)) move(0, cx + sh.x, cy + sh.y, job.safe_z, 0);
    body << "M05\n";
    if (auto_open) { body << "M332.1\n"; ++st.air_lines; }
    body << "G28\nM02\n";

    // ---- header records (same keys and order as Makera Studio's exports)
    std::ostringstream h;
    mkr_head(h);
    h << ";@MKR|MATERIAL|id=|name1=" << safe_text(job.material_name1) << "|name2=" << safe_text(job.material_name2) << "\n";
    h << ";@MKR|STOCK|id=cuboid|length=" << fmt2(job.L) << "|width=" << fmt2(job.W) << "|height=" << fmt2(job.H) << "|diameter=0\n";
    // ORIGIN x/y/z: the origin in Makera's scene, where the stock is centred on (0,0,0)
    h << ";@MKR|ORIGIN|id=" << origin_record_id(job.origin) << "|type_name=" << origin_type_name(job.origin) << "|x=" << fmt2(sh.x - job.L / 2)
      << "|y=" << fmt2(sh.y - job.W / 2) << "|z=" << fmt2(sh.z + job.H / 2) << "\n";
    h << ";@MKR|CAM|id=Burin|name=Burin|v=0.1.0\n";
    h << ";@MKR|UNIT|value=mm\n";
    h << ";@MKR|MAXFEEDRATE|value=" << fmt2(job.max_feed) << "\n";
    std::vector<int> seen;
    for (auto& P : ops) {
        const Tool& t = P.tool;
        bool dup = false;
        for (int n : seen) dup |= n == P.op.tool_number;
        if (dup) continue;
        seen.push_back(P.op.tool_number);
        double d = 2 * t.R, tip = t.kind == ToolKind::VBit ? 2 * t.rt : 2 * t.R;
        h << ";@MKR|TOOL|number=" << P.op.tool_number << "|id=" << safe_text(t.id) << "|name=" << safe_text(t.name)
          << "|type=" << type_name(t) << "|handlediameter=" << fmt4(2 * t.shank_r) << "|sticklength=0|shoulderlength=" << fmt4(t.flute)
          << "|flutelength=" << fmt4(t.flute) << "|diameter=" << fmt4(d) << "|tipdiameter=" << fmt4(tip)
          << "|cornerradius=" << fmt4(t.kind == ToolKind::Ball ? t.R : 0) << "|angle=0|halfAngle=" << fmt4(t.half_angle) << "\n";
    }
    h << ";@MKR|TIME|seconds=" << fmt2(st.cut_seconds + st.rapid_seconds) << "\n";
    for (size_t i = 0; i < ops.size(); ++i)
        h << ";@MKR|TOOLPATH|number=" << (i + 1) << "|tool_number=" << ops[i].op.tool_number << "|name=[T" << ops[i].op.tool_number
          << "]" << safe_text(ops[i].op.name) << "\n";
    h << ";@MKR|END\n\n";
    std::string out = h.str() + body.str();
    for (char c : out) st.lines += c == '\n';

    if (stats) *stats = st;
    if (plan_out) *plan_out = std::move(plan);
    return out;
}

}  // namespace z1
