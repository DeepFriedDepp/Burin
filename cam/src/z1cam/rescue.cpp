#include "z1cam/rescue.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

#include "z1cam/origin.hpp"
#include "z1cam/post.hpp"

namespace z1 {

namespace {

std::vector<std::string> lines_of(const std::string& t) {
    std::vector<std::string> v;
    std::string cur;
    for (char c : t) {
        if (c == '\n') {
            if (!cur.empty() && cur.back() == '\r') cur.pop_back();
            v.push_back(cur);
            cur.clear();
        } else {
            cur += c;
        }
    }
    if (!cur.empty()) v.push_back(cur);
    return v;
}

// a number as the post writes it: up to 4 decimals, trailing zeros removed
std::string num4(double v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.4f", v);
    std::string s = b;
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    if (s == "-0") s = "0";
    return s;
}

// one G-code line split into words (comments dropped)
struct Words {
    std::vector<std::pair<char, double>> w;
    bool has(char c) const {
        for (auto& p : w)
            if (p.first == c) return true;
        return false;
    }
    double get(char c, double d = NAN) const {
        double v = d;
        for (auto& p : w)
            if (p.first == c) v = p.second;
        return v;
    }
};
Words words_of(const std::string& line) {
    Words W;
    size_t end = line.size();
    for (size_t i = 0; i < line.size(); ++i)
        if (line[i] == ';' || line[i] == '(') { end = i; break; }
    size_t i = 0;
    while (i < end) {
        const char c = (char)std::toupper((unsigned char)line[i]);
        if (std::isalpha((unsigned char)c)) {
            const char* s = line.c_str() + i + 1;
            char* e = nullptr;
            const double v = std::strtod(s, &e);
            if (e == s) { ++i; continue; }
            W.w.push_back({c, v});
            i = (size_t)(e - line.c_str());
        } else {
            ++i;
        }
    }
    return W;
}

struct ToolInfo { double r = 1.5875, shank_r = 1.5875, flute = 5; };

const char* kSide[4] = {"left", "front", "right", "back"};

}  // namespace

RescueResult rescue_filter(const std::string& gcode, const ReachRect& reach, const RescueOptions& o) {
    RescueResult Rr;
    ReachRect r = reach;
    r.x0 += o.margin; r.y0 += o.margin; r.x1 -= o.margin; r.y1 -= o.margin;
    Rr.reach = r;
    const std::vector<std::string> L = lines_of(gcode);
    // header: tools, stock, origin
    std::map<int, ToolInfo> tools;
    double sL = NAN, sW = NAN, ox = NAN, oy = NAN;
    for (auto& l : L) {
        if (l.rfind(";@MKR|", 0) != 0) continue;
        std::map<std::string, std::string> kv;
        std::stringstream ss(l.substr(6));
        std::string rec, tok;
        std::getline(ss, rec, '|');
        while (std::getline(ss, tok, '|')) {
            const size_t eq = tok.find('=');
            if (eq != std::string::npos) kv[tok.substr(0, eq)] = tok.substr(eq + 1);
        }
        auto d = [&](const char* k, double def) { return kv.count(k) ? std::atof(kv[k].c_str()) : def; };
        if (rec == "TOOL") {
            ToolInfo t;
            t.r = d("diameter", 3.175) / 2;
            t.shank_r = std::max(t.r, d("handlediameter", 2 * t.r) / 2);
            t.flute = d("flutelength", 5);
            tools[(int)d("number", 1)] = t;
        } else if (rec == "STOCK") {
            sL = d("length", NAN);
            sW = d("width", NAN);
        } else if (rec == "ORIGIN") {
            ox = d("x", NAN);
            oy = d("y", NAN);
        }
    }
    double sx0 = o.sx0, sy0 = o.sy0, sx1 = o.sx1, sy1 = o.sy1;
    if (std::isnan(sx0) && std::isfinite(sL) && std::isfinite(ox)) {  // ORIGIN x = origin - L/2 in Makera's centred scene
        const double shx = ox + sL / 2, shy = oy + sW / 2;
        sx0 = -shx; sx1 = sL - shx; sy0 = -shy; sy1 = sW - shy;
    }
    auto inside = [&](double x, double y) { return x >= r.x0 - 1e-9 && x <= r.x1 + 1e-9 && y >= r.y0 - 1e-9 && y <= r.y1 + 1e-9; };
    auto is_motion = [](const Words& W, int& mode) {  // updates the modal motion; true = this line moves X / Y / Z
        bool other = false;
        for (auto& p : W.w) {
            if (p.first == 'G') {
                const int g = (int)std::lround(p.second * 10);
                if (g == 0 || g == 10) mode = g / 10;
                else if (g == 20 || g == 30) mode = 2;
                else if (g == 900 || g == 210 || g == 170 || g == 940 || g == 400 || g == 490 || g == 800 || g == 540) {
                } else other = true;  // G28, G10, G92, G53, G38.x, G91 ...: not a plain move
            }
            if (p.first == 'M') other = true;
        }
        return !other && (W.has('X') || W.has('Y') || W.has('Z'));
    };
    // ---- pass 1: which motion lines stay, what is removed
    std::vector<int> keep(L.size(), -1);  // -1 not a motion line, 0 dropped, 1 kept
    {
        int mode = 0;
        double x = NAN, y = NAN, z = NAN;
        bool g91 = false;
        for (size_t i = 0; i < L.size(); ++i) {
            const Words W = words_of(L[i]);
            for (auto& p : W.w) {
                if (p.first == 'G' && std::lround(p.second * 10) == 910) g91 = true;
                if (p.first == 'G' && std::lround(p.second * 10) == 280) x = y = z = NAN;  // G28: back home
            }
            if (g91) { Rr.refusal = "The file uses relative moves (G91): not supported by the rescue export."; return Rr; }
            if (!is_motion(W, mode)) continue;
            if (mode == 2) { Rr.refusal = "The file has arcs (G2 / G3): not supported by the rescue export."; return Rr; }
            const double nx = W.get('X', x), ny = W.get('Y', y), nz = W.get('Z', z);
            const bool a_known = !std::isnan(x) && !std::isnan(y), b_known = !std::isnan(nx) && !std::isnan(ny);
            bool ok = true;
            auto mark = [&](double px, double py) {
                if (px < r.x0 - 1e-9) Rr.side[0] = true;
                if (py < r.y0 - 1e-9) Rr.side[1] = true;
                if (px > r.x1 + 1e-9) Rr.side[2] = true;
                if (py > r.y1 + 1e-9) Rr.side[3] = true;
            };
            if (b_known && !inside(nx, ny)) { ok = false; mark(nx, ny); }
            if (a_known && !inside(x, y)) { ok = false; mark(x, y); }
            if (!b_known) ok = true;  // nothing known about X / Y yet (a Z-only move at the start)
            const double len = a_known && b_known && !std::isnan(z) && !std::isnan(nz) ? std::sqrt((nx - x) * (nx - x) + (ny - y) * (ny - y) + (nz - z) * (nz - z)) : 0;
            if (mode == 1) Rr.cut_len += len;
            keep[i] = ok ? 1 : 0;
            if (!ok) {
                ++Rr.dropped;
                Rr.dropped_lines.push_back((int)i + 1);
                if (mode == 1) Rr.dropped_cut_len += len;
                if (b_known) { Rr.dx0 = std::min(Rr.dx0, nx); Rr.dx1 = std::max(Rr.dx1, nx); Rr.dy0 = std::min(Rr.dy0, ny); Rr.dy1 = std::max(Rr.dy1, ny); }
            } else {
                ++Rr.kept;
            }
            x = nx; y = ny; z = nz;
        }
    }
    if (Rr.kept == 0) { Rr.refusal = "No move of the file is in the machine's reach with this origin."; return Rr; }
    // the file's safe Z (highest G0 Z) for the re-approaches
    double clear = o.clear_z;
    if (std::isnan(clear)) {
        int mode = 0;
        clear = -1e300;
        for (auto& l : L) {
            const Words W = words_of(l);
            if (is_motion(W, mode) && mode == 0 && W.has('Z')) clear = std::max(clear, W.get('Z'));
        }
        if (clear < -1e299) clear = 15;
    }
    // distance from a point to the removed strip (only the sides where something was removed)
    auto strip_dist = [&](double px, double py) {
        double d = 1e300;
        if (Rr.side[0]) d = std::min(d, px - r.x0);
        if (Rr.side[1]) d = std::min(d, py - r.y0);
        if (Rr.side[2]) d = std::min(d, r.x1 - px);
        if (Rr.side[3]) d = std::min(d, r.y1 - py);
        return d;
    };
    // ---- pass 2: write
    std::ostringstream out;
    int mode = 0, tool = -1;
    double x = NAN, y = NAN, z = NAN, feed = NAN, plunge = o.plunge;
    double ex = NAN, ey = NAN, ez = NAN;  // where the written program is
    bool dirty = false;                   // a move was dropped since the last written move: re-approach, then a full line
    bool force_full = false;              // the next written motion line restates G, X, Y, Z (and F)
    auto emit = [&](const std::string& s) { out << s << "\n"; };
    for (size_t i = 0; i < L.size(); ++i) {
        const std::string& line = L[i];
        const Words W = words_of(line);
        for (auto& p : W.w)
            if (p.first == 'T') tool = (int)std::lround(p.second);
        const ToolInfo ti = tools.count(tool) ? tools[tool] : ToolInfo();
        const int mode_before = mode;
        const bool mv = is_motion(W, mode);
        const double nf = W.get('F', feed);
        if (!mv) {
            for (auto& p : W.w)
                if (p.first == 'G' && std::lround(p.second * 10) == 280) { x = y = z = NAN; ex = ey = ez = NAN; }
            emit(line);
            feed = nf;
            continue;
        }
        const double nx = W.get('X', x), ny = W.get('Y', y), nz = W.get('Z', z);
        // the pass's own plunge feed: a Z-only G1 going down
        if (mode == 1 && !W.has('X') && !W.has('Y') && W.has('Z') && !std::isnan(z) && nz < z && std::isnan(o.plunge)) plunge = nf;
        if (keep[i] == 0) {
            dirty = true;
            // keep the words that are not motion (none in a Burin file, but a hand-made file may have them)
            std::string rest;
            for (auto& p : W.w)
                if (p.first == 'S' || p.first == 'M' || p.first == 'T') rest += std::string(rest.empty() ? "" : " ") + p.first + num4(p.second);
            if (!rest.empty()) emit(rest);
            x = nx; y = ny; z = nz; feed = nf;
            continue;
        }
        const double pf = std::isnan(plunge) ? 300 : plunge;
        bool full = force_full;
        force_full = false;
        // a re-approach after a gap: lift to clearance, rapid over the next kept start, down (rapid to Z low_z at most), feed down
        if (dirty) {
            const bool same = !std::isnan(ex) && std::fabs(ex - x) < 1e-6 && std::fabs(ey - y) < 1e-6 && std::fabs(ez - z) < 1e-6;
            if (!same && !std::isnan(x) && !std::isnan(y) && !std::isnan(z)) {
                emit("; RESCUE: re-approach after the removed moves");
                if (std::isnan(ez) || ez < clear - 1e-9) emit("G0 Z" + num4(clear));
                emit("G0 X" + num4(x) + " Y" + num4(y));
                if (z >= o.low_z - 1e-9) emit("G0 Z" + num4(z));
                else {
                    emit("G0 Z" + num4(o.low_z));
                    emit("G1 Z" + num4(z) + " F" + num4(pf));
                }
                ++Rr.reapproaches;
            }
            full = true;
            dirty = false;
        }
        // near the removed strip, no rapid below low_z: lift, move, feed down
        // (a rapid that moves sideways below low_z, or comes down below it; a straight lift out of a cut is fine)
        const bool sideways = std::fabs(nx - x) > 1e-9 || std::fabs(ny - y) > 1e-9;
        const bool low = (sideways && std::min(z, nz) < o.low_z - 1e-9) || (nz < z && nz < o.low_z - 1e-9);
        if (mode == 0 && !std::isnan(z) && !std::isnan(x) && low && std::min(strip_dist(x, y), strip_dist(nx, ny)) < ti.r + 1.0) {
            if (z < o.low_z - 1e-9) emit("G0 Z" + num4(o.low_z));
            emit("G0 X" + num4(nx) + " Y" + num4(ny));
            if (nz < o.low_z - 1e-9) emit("G1 Z" + num4(nz) + " F" + num4(pf));
            else emit("G0 Z" + num4(nz));
            ++Rr.low_rapids;
            ex = nx; ey = ny; ez = nz;
            x = nx; y = ny; z = nz; feed = nf;
            force_full = true;  // the modal G / F differ from the original now: the next line restates them
            continue;
        }
        // the shank must stay out of the uncut strip: tip at least flute - 0.1 above the strip's top within the shank's radius
        if (mode == 1 && std::min(strip_dist(x, y), strip_dist(nx, ny)) < ti.shank_r) {
            const double zmin = std::min(std::isnan(z) ? nz : z, nz);
            if (zmin < o.strip_top - (ti.flute - 0.1) - 1e-9) {
                char b[400];
                std::snprintf(b, sizeof b, "line %zu goes to Z %.2f within the shank's radius (%.2f mm) of the strip the machine cannot reach; "
                              "the material standing there (top Z %.2f) would meet the shank above the %.2f mm cutting length. Not rescued.",
                              i + 1, zmin, ti.shank_r, o.strip_top, ti.flute);
                Rr.refusal = b;
                return Rr;
            }
        }
        if (full) {
            std::string s = std::string(mode == 0 ? "G0" : "G1") + " X" + num4(nx) + " Y" + num4(ny) + " Z" + num4(nz);
            if (mode == 1) s += " F" + num4(std::isnan(nf) ? pf : nf);
            emit(s);
        } else {
            emit(line);
        }
        (void)mode_before;
        ex = nx; ey = ny; ez = nz;
        x = nx; y = ny; z = nz; feed = nf;
    }
    Rr.text = out.str();
    // the strips, from the stock's edges
    if (std::isfinite(sx0)) {
        Rr.strip[0] = std::max(0.0, r.x0 - sx0);
        Rr.strip[1] = std::max(0.0, r.y0 - sy0);
        Rr.strip[2] = std::max(0.0, sx1 - r.x1);
        Rr.strip[3] = std::max(0.0, sy1 - r.y1);
    }
    char b[400];
    for (int q = 0; q < 4; ++q) {
        if (!Rr.side[q]) continue;
        const double lim[4] = {r.x0, r.y0, r.x1, r.y1};
        std::snprintf(b, sizeof b, "Removed: a %s mm strip along the %s edge of the stock (file %s %s %s)", num4(std::round(Rr.strip[q] * 100) / 100).c_str(),
                      kSide[q], q % 2 ? "Y" : "X", q < 2 ? "below" : "above", num4(std::round(lim[q] * 100) / 100).c_str());
        Rr.summary.push_back(b);
    }
    const double pct = Rr.cut_len > 0 ? 100 * Rr.dropped_cut_len / Rr.cut_len : 0;
    std::snprintf(b, sizeof b, "%.1f %% of the cutting (%.0f of %.0f mm): sand it by hand.", pct, Rr.dropped_cut_len, Rr.cut_len);
    Rr.summary.push_back(b);
    std::snprintf(b, sizeof b, "%lld moves removed, %lld kept; %lld re-approaches (lift to Z %s, rapid over, feed down at F%s below Z %s); %lld low "
                  "rapids near the strip lifted to Z %s.", Rr.dropped, Rr.kept, Rr.reapproaches, num4(clear).c_str(),
                  num4(std::isnan(plunge) ? 300 : plunge).c_str(), num4(o.low_z).c_str(), Rr.low_rapids, num4(o.low_z).c_str());
    Rr.summary.push_back(b);
    Rr.ok = true;
    return Rr;
}

std::vector<LintItem> lint_reach(const std::string& gcode, const ReachRect& r) {
    std::vector<LintItem> out;
    const std::vector<std::string> L = lines_of(gcode);
    int mode = 0;
    double x = NAN, y = NAN;
    for (size_t i = 0; i < L.size(); ++i) {
        const Words W = words_of(L[i]);
        bool other = false;
        for (auto& p : W.w) {
            if (p.first == 'G') {
                const int g = (int)std::lround(p.second * 10);
                if (g == 0 || g == 10) mode = g / 10;
                else if (g == 280) { x = y = NAN; other = true; }
                else if (g == 20 || g == 30) mode = 2;
                else if (g != 900 && g != 210 && g != 170 && g != 940 && g != 400 && g != 490 && g != 800 && g != 540) other = true;
            }
            if (p.first == 'M') other = true;
        }
        if (other || !(W.has('X') || W.has('Y'))) continue;
        x = W.get('X', x);
        y = W.get('Y', y);
        if (std::isnan(x) || std::isnan(y)) continue;
        if (x < r.x0 - 1e-6 || x > r.x1 + 1e-6 || y < r.y0 - 1e-6 || y > r.y1 + 1e-6) {
            char b[200];
            std::snprintf(b, sizeof b, "X%.3f Y%.3f is out of the machine's reach with this origin (X %.3f..%.3f, Y %.3f..%.3f)", x, y, r.x0, r.x1,
                          r.y0, r.y1);
            out.push_back({Sev::Error, (int)i + 1, "reach", b});
        }
    }
    return out;
}

std::vector<std::string> rescue_block(const MachineOrigin& origin, const RescueResult& f) {
    std::vector<std::string> block;
    char b[400];
    std::snprintf(b, sizeof b, "RESCUE FILE: only the moves the machine can reach with the origin read from it ($#: G54 X %.4f Y %.4f%s).",
                  origin.g54[0], origin.g54[1], origin.g92_zero() ? "" : " + G92");
    block.push_back(b);
    for (auto& s : f.summary) block.push_back(s);
    block.push_back("Z REFERENCE: the job already ran on this stock. Keep the existing Z0 and the origin.");
    block.push_back("In Makera's app: Auto Z OFF, margin scan OFF, do not set the origin again (Set Origin: just Next, never Apply");
    block.push_back("Settings or Same As CAM: the sheet shows remembered numbers, not the machine's).");
    block.push_back("");
    return block;
}

std::string with_rescue_block(const std::string& text_in, const std::vector<std::string>& block) {
    std::string text = text_in;
    const std::string key = ";@MKR|END\n";
    size_t at = text.find(key);
    std::string ins;
    for (auto& l : block) ins += l.empty() ? std::string("\n") : "; " + l + "\n";
    if (at == std::string::npos) return ins + text;
    at += key.size();
    if (at < text.size() && text[at] == '\n') ++at;
    text.insert(at, ins);
    return text;
}

std::string with_time_record(const std::string& text_in, double seconds) {
    std::string text = text_in;
    const std::string key = ";@MKR|TIME|seconds=";
    const size_t at = text.find(key);
    if (at == std::string::npos || !std::isfinite(seconds)) return text;
    const size_t a = at + key.size(), b = text.find_first_of("\r\n|", a);
    text.replace(a, (b == std::string::npos ? text.size() : b) - a, num4(std::round(seconds * 100) / 100));
    return text;
}

RescuePart export_rescue(const Job& job, const PipelineResult& R, const std::vector<int>& paths_in, const MachineOrigin& origin,
                         const std::string& name, int threads, const RescueOptions& opt_in) {
    RescuePart RP;
    RP.origin = origin;
    ExportPart& E = RP.part;
    E.name = name;
    std::vector<int> paths = paths_in;
    std::sort(paths.begin(), paths.end());
    paths.erase(std::unique(paths.begin(), paths.end()), paths.end());
    E.paths = paths;
    auto refuse = [&](const std::string& why) {
        E.verdict = "REFUSED";
        E.refusal = why;
        return RP;
    };
    if (job.machine_file.empty()) return refuse("The rescue export needs the machine file (the reach).");
    if (!origin.ok) return refuse(origin.error.empty() ? "Paste the machine's $# answer first." : origin.error);
    if (R.paths.empty() || R.chain.size() != R.paths.size() + 1) return refuse("Calculate the job first.");
    if (!R.guard_ran) return refuse("Calculate the job with the safety check first.");
    if (paths.empty()) return refuse("No pass is ticked.");
    if (paths.front() < 0 || paths.back() >= (int)R.paths.size()) return refuse("A ticked pass is not in the last calculation.");
    for (size_t k = 1; k < paths.size(); ++k)
        if (paths[k] != paths[k - 1] + 1) return refuse("Tick consecutive passes (each was planned on the stock the one before leaves).");
    Job J = job;
    J.machine_origin = origin;
    J.use_machine_origin = true;
    E.after_first = paths.front() > 0;
    for (int p = 0; p < paths.front(); ++p) {
        const OpPath& P = *R.paths[p];
        E.assumed_done.push_back("op " + std::to_string(p + 1) + " " + P.op.name + " (T" + std::to_string(P.op.tool_number) + " " + P.tool.name + ")");
    }
    const std::string text0 = export_text(J, R, paths, &E.probe);
    const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
    const ReachRect wr = work_reach_from_origin(job.machine, origin.wx(), origin.wy());
    RescueOptions opt = opt_in;
    opt.sx0 = -sh.x; opt.sx1 = job.L - sh.x; opt.sy0 = -sh.y; opt.sy1 = job.W - sh.y;
    {  // the highest material standing in the strip the rescue leaves uncut (stock before the first exported pass)
        const StockGrid& S = *R.chain[paths.front()];
        float top = -1e30f;
        const double rx0 = wr.x0 + opt.margin + sh.x, ry0 = wr.y0 + opt.margin + sh.y, rx1 = wr.x1 - opt.margin + sh.x, ry1 = wr.y1 - opt.margin + sh.y;
        for (double yy = 0.05; yy < job.W; yy += 0.25)
            for (double xx = 0.05; xx < job.L; xx += 0.25) {
                if (xx >= rx0 && xx <= rx1 && yy >= ry0 && yy <= ry1) continue;
                top = std::max(top, S.at(xx, yy, 0.f));
            }
        opt.strip_top = top > -1e29f ? (double)top - sh.z : 0.0 - sh.z;
    }
    RP.filter = rescue_filter(text0, wr, opt);
    if (!RP.filter.ok) return refuse("Rescue not possible: " + RP.filter.refusal);
    if (RP.filter.dropped == 0) RP.filter.summary.insert(RP.filter.summary.begin(), "Nothing had to be removed: every move is in reach with this origin.");
    const std::vector<std::string> block = rescue_block(origin, RP.filter);
    const std::string text = with_rescue_block(RP.filter.text, block);
    E.seconds = estimate_export_seconds(text);
    E.gcode = with_time_record(text, E.seconds);  // the removed moves are not in the time any more
    RP.lint = lint_reach(E.gcode, wr);
    // the guard: on the stock the passes before leave, the stock where G54 puts it (exact), no Makera-app checks (Auto Z and the
    // margin scan are off for a rescue)
    GuardOptions go = R.guard_options;
    job_stock_position(J, go.stock_x, go.stock_y);
    go.cert = PlaceCert::Machine;
    go.reach_tol = 0;
    go.reach_soft = false;
    go.app_checks = false;
    std::string note = E.after_first ? "the stock ops 1-" + std::to_string(paths.front()) + " leave" : std::string("the uncut block");
    E.guard = guard_export(R, go, E.gcode, name, paths, E.after_first ? R.chain[paths.front()] : nullptr, note, threads);
    E.verdict = E.guard.verdict;
    if (!RP.lint.empty()) {
        E.verdict = "FAIL";
        E.refusal = "The reach lint found " + std::to_string(RP.lint.size()) + " move(s) out of reach (first: line " +
                    std::to_string(RP.lint[0].line) + ": " + RP.lint[0].msg + ").";
    } else if (E.verdict == "FAIL") {
        E.refusal = text_summary(E.guard, go);
    }
    // the setup sheet: the rescue section first, then the usual part sheet
    {
        std::string s = "# Rescue file: " + name + "\n\nG-code: `" + name + ".nc`  \nGuard verdict: **" + E.verdict + "**; reach lint: **" +
                        (RP.lint.empty() ? std::string("every move in reach") : std::to_string(RP.lint.size()) + " move(s) out of reach") + "**\n\n";
        s += "## Read first\n\n";
        for (auto& l : block)
            if (!l.empty()) s += "- " + l + "\n";
        s += "\n## Origin\n\n";
        for (auto& l : origin_lines(J)) s += "- " + l + "\n";
        for (auto& w : origin.warnings) s += "- **" + w + "**\n";
        s += "\n";
        ExportPart tmp = E;
        tmp.after_first = E.after_first;
        s += part_sheet_text(J, R, tmp);
        E.setup_sheet = s;
    }
    return RP;
}

}  // namespace z1
