#include "z1cam/reach.hpp"

#include <algorithm>
#include <cstdio>
#include <regex>
#include <sstream>

namespace z1 {

const char* place_cert_key(PlaceCert c) {
    switch (c) {
        case PlaceCert::Bracket: return "bracket";
        case PlaceCert::Machine: return "machine";
        default: return "eye";
    }
}
const char* place_cert_title(PlaceCert c) {
    switch (c) {
        case PlaceCert::Bracket: return "Against the L-bracket";
        case PlaceCert::Machine: return "Origin from the machine";
        default: return "Placed by eye";
    }
}

static std::string f2(double v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.2f", v);
    std::string s = b;
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') s.pop_back();
        if (!s.empty() && s.back() == '.') s.pop_back();
    }
    if (s == "-0") s = "0";
    return s;
}

MachineOrigin parse_dollar_hash(const std::string& text) {
    MachineOrigin o;
    o.text = text;
    // "[G54:-208.7631,-212.3094,-50.0000]", also without brackets or with spaces; PRB carries ":1" after its numbers. The motion
    // firmware prints the tool length row as "TL0" (digit zero, v1.1.2 SimpleShell; see data/vectors); "TLO" accepted too.
    static const std::regex re(R"((G5[4-9](?:\.[0-9])?|G28|G30|G92|TL0|TLO|PRB)\s*:\s*([-+0-9.eE]+(?:\s*,\s*[-+0-9.eE]+)*))",
                               std::regex::icase);
    bool g54 = false;
    int g54_count = 0;
    double last54[3] = {0, 0, 0};
    for (auto it = std::sregex_iterator(text.begin(), text.end(), re); it != std::sregex_iterator(); ++it) {
        std::string key = (*it)[1].str();
        for (auto& ch : key) ch = (char)std::toupper((unsigned char)ch);
        std::vector<double> v;
        std::stringstream ss((*it)[2].str());
        std::string tok;
        while (std::getline(ss, tok, ',')) {
            try {
                v.push_back(std::stod(tok));
            } catch (...) {
            }
        }
        if (key == "G54") {
            if (v.size() < 2) continue;
            if (g54_count && (std::fabs(v[0] - last54[0]) > 1e-6 || std::fabs(v[1] - last54[1]) > 1e-6))
                o.warnings.push_back("The text has two different G54 rows: the last one is used.");
            ++g54_count;
            for (size_t k = 0; k < 3; ++k) o.g54[k] = k < v.size() ? v[k] : 0;
            for (int k = 0; k < 3; ++k) last54[k] = o.g54[k];
            g54 = true;
            if (v.size() < 3) o.warnings.push_back("The G54 row has no Z: Z taken as 0 (only X / Y matter for the reach).");
        } else if (key == "G92") {
            if (v.size() < 2) continue;
            for (size_t k = 0; k < 3; ++k) o.g92[k] = k < v.size() ? v[k] : 0;
            o.have_g92 = true;
        } else if (key == "TLO" || key == "TL0") {
            if (!v.empty()) o.tlo = v[0];
        }
    }
    if (!g54) {
        o.error = "No G54 row found. Paste the whole answer to $# from Makera's MDI (the lines like [G54:-208.7631,-212.3094,-50.0000]).";
        return o;
    }
    // a G54 that cannot be on this machine (machine coordinates are negative, within about 400 mm)
    if (o.g54[0] > 1 || o.g54[1] > 1 || o.g54[0] < -400 || o.g54[1] < -400)
        o.warnings.push_back("G54 X " + f2(o.g54[0]) + ", Y " + f2(o.g54[1]) + " is not where a Z1 work origin can be (machine X / Y run "
                             "from about -207 to -1): check the paste.");
    if (!o.have_g92)
        o.warnings.push_back("No G92 row in the text: G92 taken as zero. Paste the whole $# answer to be sure.");
    else if (!o.g92_zero())
        o.warnings.push_back("G92 IS NOT ZERO (X " + f2(o.g92[0]) + ", Y " + f2(o.g92[1]) + ", Z " + f2(o.g92[2]) +
                             "): an extra offset on top of G54 is active, so the work origin is G54 + G92. Burin uses G54 + G92; if you "
                             "did not set it on purpose, clear it (G92.1) and paste $# again.");
    o.ok = true;
    return o;
}

ReachRect work_reach_from_origin(const Machine& m, double wx, double wy) {
    ReachRect r;
    r.x0 = m.reach.x_min - wx;
    r.y0 = m.reach.y_min - wy;
    r.x1 = m.reach.x_max - wx;
    r.y1 = m.reach.y_max - wy;
    return r;
}

double front_rule(const Machine& m) {
    const double y = machine_reach(m).y0 + m.reach.plate_tol;
    return std::max(0.0, std::ceil(y - 1e-9));
}
std::string front_rule_line(const Machine& m) {
    return "Keep the board at least " + f2(front_rule(m)) + " mm back from the plate's front edge.";
}

ReachVerdict check_reach_items(PlaceCert cert, double tol, const ReachRect& reach, const std::vector<ReachItem>& items) {
    ReachVerdict V;
    V.ran = true;
    V.cert = cert;
    V.tol = tol;
    V.reach = reach;
    for (int q = 0; q < 4; ++q) V.need[q] = V.beyond[q] = -1e300;
    static const char* side[4] = {"left", "front", "right", "back"};
    double worst = 0;
    int worst_i = -1;
    std::vector<std::string> sentences(items.size());
    for (size_t i = 0; i < items.size(); ++i) {
        const ReachItem& it = items[i];
        const double raw[4] = {reach.x0 - it.x0, reach.y0 - it.y0, it.x1 - reach.x1, it.y1 - reach.y1};  // > 0 = past the limit
        std::string out_part, near_part;
        double item_worst = 0;
        for (int q = 0; q < 4; ++q) {
            V.need[q] = std::max(V.need[q], raw[q] + tol);
            V.beyond[q] = std::max(V.beyond[q], raw[q]);
            if (raw[q] + tol <= 1e-6) continue;
            item_worst = std::max(item_worst, raw[q] + tol);
            if (raw[q] > 1e-6) {
                out_part += std::string(out_part.empty() ? "" : " and ") + (it.point ? "" : "the ") + side[q] + " " + f2(raw[q]) + " mm";
            } else {
                near_part += std::string(near_part.empty() ? "" : " and ") + "at the " + side[q] + " only " + f2(-raw[q]) + " mm inside it";
            }
        }
        if (item_worst <= 1e-6) continue;
        std::string s;
        if (!out_part.empty()) {
            if (it.point)
                s = it.what + " is out of the machine's reach (" + out_part + " beyond it).";
            else
                s = "The " + out_part + " of " + it.what + (out_part.find(" and ") != std::string::npos ? " are" : " is") +
                    " out of the machine's reach.";
            if (!near_part.empty()) s.pop_back(), s += "; " + near_part + ".";
        } else {
            s = it.what + " comes close to the edge of the machine's reach (" + near_part + "); a board placed by eye keeps " + f2(tol) +
                " mm in hand.";
        }
        sentences[i] = s;
        V.lines.push_back(s);
        if (item_worst > worst) { worst = item_worst; worst_i = (int)i; }
    }
    if (worst_i >= 0) {
        V.headline = sentences[worst_i];
        if (V.lines.size() > 1) {
            V.headline.pop_back();
            V.headline += " (and " + std::to_string(V.lines.size() - 1) + " more).";
        }
    }
    if (items.empty())
        for (int q = 0; q < 4; ++q) V.need[q] = V.beyond[q] = -1e9;
    return V;
}

std::vector<AutoZPoint> autoz_candidates(double px0, double py0, double px1, double py1, double off_x, double off_y) {
    std::vector<AutoZPoint> out;
    AutoZPoint c;
    c.name = "Auto Z \"Recommended\" (the path-box centre)";
    c.x = (px0 + px1) / 2;
    c.y = (py0 + py1) / 2;
    c.ox = (px1 - px0) / 2;
    c.oy = (py1 - py0) / 2;
    out.push_back(c);
    AutoZPoint k;
    k.name = "Auto Z at the path corner + " + f2(off_x) + " / " + f2(off_y) + " mm";
    k.x = px0 + off_x;
    k.y = py0 + off_y;
    k.ox = off_x;
    k.oy = off_y;
    out.push_back(k);
    return out;
}

static std::string move_words(double dx, double dy) {
    std::string s;
    if (std::fabs(dy) > 1e-9) s += f2(std::fabs(dy)) + " mm " + (dy > 0 ? "back" : "forward");
    if (std::fabs(dx) > 1e-9) s += (s.empty() ? "" : " and ") + f2(std::fabs(dx)) + " mm " + (dx > 0 ? "right" : "left");
    return s;
}

FitPlan plan_fit(const FitInput& in) {
    FitPlan P;
    const ReachVerdict& v = in.v;
    if (!v.short_any()) {
        P.why_not = "Everything is in reach already.";
        return P;
    }
    // per axis: the move needed (from the short side) and the room on the other side
    double d[2] = {0, 0};
    double lo[2] = {0, 0}, hi[2] = {0, 0};  // allowed move range per axis (reach only)
    static const char* ax_word[2] = {"wider", "deeper"};
    for (int a = 0; a < 2; ++a) {
        const double nlo = v.need[a], nhi = v.need[a + 2];  // left / front short -> move +; right / back short -> move -
        if (nlo > 1e-6 && nhi > 1e-6) {
            P.why_not = std::string("The job is ") + ax_word[a] + " than the machine's reach (with " + f2(v.tol) +
                        " mm kept for a board placed by eye): it cannot be fitted in by moving it.";
            return P;
        }
        lo[a] = nlo;   // move at least this (if > 0)
        hi[a] = -nhi;  // move at most this (if nhi < 0 there is room)
        if (nlo > 1e-6) d[a] = nlo;
        else if (nhi > 1e-6) d[a] = -nhi;
        // need on both ends of the allowed range
        if (lo[a] > hi[a] + 1e-9) {
            P.why_not = std::string("The job is ") + ax_word[a] + " than the machine's reach: it cannot be fitted in by moving it.";
            return P;
        }
    }
    // round the move up a little (0.05 mm margin, 0.1 mm steps), within the room on the other side
    auto rounded = [&](int a, double step, double extra) {
        if (std::fabs(d[a]) < 1e-9) return 0.0;
        const double s = d[a] > 0 ? 1 : -1;
        double m = std::ceil((std::fabs(d[a]) + extra) / step - 1e-9) * step;
        double r = s * m;
        r = std::min(std::max(r, lo[a]), hi[a]);  // the allowed range: [lo, hi] (d is inside it)
        if (s > 0) r = std::max(r, d[a]);
        else r = std::min(r, d[a]);
        return r;
    };
    // 1) the carving moves inside the stock: "strict" keeps the bit's radius and the hand-cut tolerance on the side it moves toward,
    // "loose" only the bit's radius (the board then has to be cut more exactly; said in the sentence)
    bool m_strict = false, m_loose = false;
    double mdx = 0, mdy = 0;
    std::string m_why, m_cost;
    if (in.model_movable && std::isfinite(in.model_x0)) {
        mdx = rounded(0, 0.1, 0.05);
        mdy = rounded(1, 0.1, 0.05);
        const double r = in.bit_r;
        // the margin left on each side after the move (left, front, right, back)
        const double left[4] = {in.model_x0 + mdx, in.model_y0 + mdy, in.L - (in.model_x1 + mdx), in.W - (in.model_y1 + mdy)};
        const bool toward[4] = {mdx < -1e-9, mdy < -1e-9, mdx > 1e-9, mdy > 1e-9};
        static const char* nm[4] = {"left", "front", "right", "back"};
        m_loose = m_strict = true;
        for (int q = 0; q < 4; ++q) {
            if (!toward[q]) continue;
            if (left[q] < r - 1e-6) {
                m_loose = m_strict = false;
                m_why = nm[q];
            } else if (left[q] < std::max(r, in.hc[q]) - 1e-6) {
                m_strict = false;
                m_cost = "the board's " + std::string(nm[q]) + " margin drops to " + f2(left[q]) + " mm, so a hand-cut board may be at most " +
                         f2(left[q]) + " mm short there (the job allowed " + f2(in.hc[q]) + ")";
            }
        }
        if (!m_loose)
            P.why_not = "The stock has no room to move the carving: it would come closer than the bit's radius (" + f2(r) + " mm) to the stock's " +
                        m_why + " edge.";
    }
    const std::string m_sentence = "Carving moved " + move_words(mdx, mdy) + " on the board (the board stays where it is).";
    // 2) the board moves on the plate (by eye: whole millimetres; a short front also keeps the front-edge rule)
    bool b_ok = false;
    double sdx = 0, sdy = 0;
    std::string b_sentence, b_why;
    if (in.stock_movable && in.machine) {
        sdx = rounded(0, 1.0, 0.0);
        sdy = rounded(1, 1.0, 0.0);
        if (v.need[1] > 1e-6) {
            const double fr = front_rule(*in.machine);
            if (in.stock_y + sdy < fr && fr - in.stock_y <= hi[1] + 1e-9) sdy = fr - in.stock_y;
        }
        const double nx = in.stock_x + sdx, ny = in.stock_y + sdy;
        const auto probs = check_stock_on_bed(*in.machine, in.L, in.W, nx, ny, in.bracket_on);
        if (probs.empty()) {
            b_ok = true;
            b_sentence = "Board moved " + move_words(sdx, sdy) + " on the plate: put its front-left corner at X " + f2(nx) + ", Y " + f2(ny) +
                         " from the plate's front-left corner.";
        } else {
            b_why = "Moving the board would put it where it cannot go: " + probs[0];
        }
    } else {
        b_why = "The board's position is exact (against the bracket / from the machine): Burin does not move it.";
    }
    auto set_model = [&](FitPlan& p, bool alt) {
        const std::string s = m_strict ? m_sentence : m_sentence.substr(0, m_sentence.size() - 1) + "; " + m_cost + ".";
        if (alt) { p.alt_possible = true; p.alt_how = 1; p.alt_dx = mdx; p.alt_dy = mdy; p.alt_sentence = s; }
        else { p.possible = true; p.how = 1; p.dx = mdx; p.dy = mdy; p.sentence = s; }
    };
    auto set_board = [&](FitPlan& p, bool alt) {
        if (alt) { p.alt_possible = true; p.alt_how = 2; p.alt_dx = sdx; p.alt_dy = sdy; p.alt_sentence = b_sentence; }
        else { p.possible = true; p.how = 2; p.dx = sdx; p.dy = sdy; p.sentence = b_sentence; }
    };
    if (m_strict) {
        set_model(P, false);
        if (b_ok) set_board(P, true);
    } else if (b_ok) {
        set_board(P, false);
        if (m_loose) set_model(P, true);
    } else if (m_loose) {
        set_model(P, false);
    }
    if (P.possible) P.why_not.clear();
    else P.why_not += std::string(P.why_not.empty() ? "" : " ") + b_why;
    return P;
}

}  // namespace z1
