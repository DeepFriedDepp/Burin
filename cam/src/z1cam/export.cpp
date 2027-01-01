#include "z1cam/export.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <sstream>

#include "z1cam/cancel.hpp"
#include "z1cam/origin.hpp"

namespace z1 {

namespace {

std::vector<std::string> split_lines(const std::string& t) {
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

bool starts(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }

double estimate_s(const GCodeFile& g) {
    double s = 0;
    for (auto& m : g.moves) {
        if (m.fw || std::isnan(m.a.x) || std::isnan(m.b.x) || std::isnan(m.a.z) || std::isnan(m.b.z)) continue;
        if (m.motion == 0) s += rapid_seconds(m.a, m.b);
        else if (m.feed > 0)
            s += feed_seconds(m.a, m.b, m.feed);  // Z at most 600 mm/min
    }
    return s;
}

// the path minimum corner (file coordinates) of a file's program moves
bool path_min_corner(const std::string& gcode, double& x, double& y) {
    GCodeFile g = parse_gcode(gcode, "<part>");
    x = y = 1e300;
    for (auto& m : g.moves) {
        if (m.fw || m.toolpath <= 0 || std::isnan(m.b.x) || std::isnan(m.b.y)) continue;
        x = std::min(x, m.b.x);
        y = std::min(y, m.b.y);
    }
    if (x > 1e299) return false;
    x -= g.origin_shift.x;
    y -= g.origin_shift.y;
    return true;
}

std::string op_line(const PipelineResult& R, int p) {
    const OpPath& P = *R.paths[p];
    char b[300];
    std::snprintf(b, sizeof b, "op %d %s (T%d %s)", p + 1, P.op.name.c_str(), P.op.tool_number, P.tool.name.c_str());
    return b;
}

}  // namespace

GuardReport guard_export(const PipelineResult& R, const GuardOptions& base, const std::string& text, const std::string& name,
                         const std::vector<int>& paths, std::shared_ptr<const StockGrid> initial, const std::string& note, int threads) {
    GuardOptions go = base;
    go.gcode = name + ".nc";
    go.gcode_text = text;
    go.initial_stock = std::move(initial);
    go.initial_note = note;
    go.threads = threads;
    go.op_names.clear();
    go.design_toolpaths.clear();
    go.surface_toolpaths.clear();
    go.cutout_toolpaths.clear();
    for (size_t k = 0; k < paths.size(); ++k) {
        const int n = (int)k + 1, full = paths[k] + 1;
        if (paths[k] < (int)R.op_names.size()) go.op_names[n] = R.op_names[paths[k]];
        if (R.design_toolpaths.count(full)) go.design_toolpaths.insert(n);
        if (R.surface_toolpaths.count(full)) go.surface_toolpaths.insert(n);
        if (R.cutout_toolpaths.count(full)) go.cutout_toolpaths.insert(n);
    }
    if (!R.guard_options.model.empty() && R.design_toolpaths.empty()) go.design_check = false;
    return run_guard(go);
}

double estimate_export_seconds(const std::string& gcode) { return estimate_s(parse_gcode(gcode, "<part>")); }

namespace {

GuardReport guard_part(const PipelineResult& R, const std::string& text, const std::string& name, const std::vector<int>& paths,
                       std::shared_ptr<const StockGrid> initial, const std::string& note, int threads) {
    return guard_export(R, R.guard_options, text, name, paths, std::move(initial), note, threads);
}

}  // namespace

std::string part_sheet_text(const Job& job, const PipelineResult& R, const ExportPart& E) {
    std::string s;
    char b[600];
    s += "# Setup sheet: " + E.name + "\n\nG-code: `" + E.name + ".nc`  \nGuard verdict: **" + E.verdict + "**";
    s += E.after_first ? " (simulated on the stock the earlier passes leave)\n\n" : " (simulated from the uncut block)\n\n";
    if (E.after_first) {
        s += "## Z reference (read first)\n\n";
        for (auto& l : zref_lines(E.probe, true)) s += l + "\n";
        s += "\n";
    }
    if (E.resume) {
        s += "## Resume\n\n- " + E.how + "\n";
        std::snprintf(b, sizeof b, "- Entry: tool change and sensor measurement for T%d, spindle on, rapid at safe Z to X %s Y %s, down to Z %s, "
                      "plunge at the plunge feed to Z %s (file coordinates), then the rest of the pass exactly as in the full job file.\n",
                      R.paths[E.resume_path]->op.tool_number, fmt2(E.restart_x - origin_in_stock(job.origin, job.L, job.W, job.H).x).c_str(),
                      fmt2(E.restart_y - origin_in_stock(job.origin, job.L, job.W, job.H).y).c_str(),
                      fmt2(E.entry_z - origin_in_stock(job.origin, job.L, job.W, job.H).z).c_str(),
                      fmt2(E.restart_z - origin_in_stock(job.origin, job.L, job.W, job.H).z).c_str());
        s += b;
        s += std::string("- The pass after `; ") + E.restart_comment + "` " +
             (E.matches_full ? "matches the full job file line for line (" + std::to_string(E.matched_lines) + " lines)."
                             : "does NOT match the full job file: do not run this file.") + "\n\n";
    }
    s += "## Passes in this file\n\n| Op | Pass | T | Bit |\n|---|---|---|---|\n";
    for (int p : E.paths) {
        const OpPath& P = *R.paths[p];
        std::snprintf(b, sizeof b, "| %d | %s | T%d | %s |\n", p + 1, P.op.name.c_str(), P.op.tool_number, P.tool.name.c_str());
        s += b;
    }
    if (!E.assumed_done.empty()) {
        s += "\n## Assumed already done\n\n";
        for (auto& a : E.assumed_done) s += "- " + a + "\n";
        s += "\nThe guard simulated this file on the stock those passes leave. If one of them did not finish, do not run this file.\n";
    }
    s += "\n## Bits, in order\n\n";
    std::set<int> seen;
    for (int p : E.paths)
        if (seen.insert(R.paths[p]->op.tool_number).second)
            s += "- T" + std::to_string(R.paths[p]->op.tool_number) + " " + R.paths[p]->tool.name + "\n";
    for (auto& w : R.collar_warnings)  // the job's collar warnings for this file's bits
        for (int tn : seen)
            if (w.find("with T" + std::to_string(tn) + " ") != std::string::npos) s += "\n**Collar:** " + w + "\n";
    s += std::string("\n**Bits:** ") + kBitSwapWarning + "\n";
    s += "\n## On the machine and in Makera's app\n\n";
    for (auto& l : makera_app_steps(job, E.guard, E.after_first)) s += "- " + l + "\n";
    if (E.guard.app.ran) {
        s += "\n**Reach** (tool centre):\n\n";
        for (auto& l : E.guard.app.lines) s += "- " + l + "\n";
        for (auto& w : E.guard.app.warnings) s += "- **Note:** " + w + "\n";
    }
    std::snprintf(b, sizeof b, "\n## Time\n\n- Estimated **%s** (cutting at the file's feeds + rapids at the firmware's limits; no tool changes or spin-up)\n",
                  hms(E.seconds).c_str());
    s += b;
    s += "\n## Guard (burin-guard)\n\n";
    for (auto& n : E.guard.notes)
        if (n.find("simulated from") != std::string::npos) s += "- " + n + "\n";
    if (!E.guard.unchecked.empty()) {
        s += "\n**Not verified (treat as open risks):**\n\n";
        for (auto& u : E.guard.unchecked) s += "- " + u + "\n";
    }
    if (!E.guard.violations.empty()) {
        s += "\n**Problems:**\n\n";
        int n = 0;
        for (auto& v : E.guard.violations) {
            if (++n > 20) { s += "- ... " + std::to_string(E.guard.violations.size() - 20) + " more\n"; break; }
            std::snprintf(b, sizeof b, "- line %d (toolpath %d): %s %s, %.3f mm, %s\n", v.line, v.toolpath, v.kind.c_str(), v.part.c_str(), v.depth,
                          v.detail.c_str());
            s += b;
        }
    }
    return s;
}

std::string path_type_word(const OpPath& P) { return op_type_key(P.op.type); }

int line_at_percent(const std::string& text, double percent) {
    const double target = std::clamp(percent, 0.0, 100.0) / 100.0 * (double)text.size();
    double acc = 0;
    int line = 1;
    for (char c : text) {
        acc += 1;
        if (acc >= target && acc > 0) return line;
        if (c == '\n') ++line;
    }
    return line;
}

ProbeSpot find_probe_spot(const Job& job, const StockGrid& S, const std::string& gcode, double need_r) {
    ProbeSpot ps;
    ps.need_r = need_r;
    if (!S.ok()) return ps;
    const int nx = S.nx, ny = S.ny;
    // cells of uncut stock top, away from the sides a hand-cut stock may be short on (they move with the size difference)
    double xa = 0, xb = job.L, ya = 0, yb = job.W;
    const double tol = job.handcut_tol > 0 ? job.handcut_tol : 0;
    const int sx = corner_sx(job.origin.corner), sy = corner_sy(job.origin.corner);
    if (job.handcut_x) { if (sx > 0) xb -= tol; else if (sx < 0) xa += tol; else { xa += tol / 2; xb -= tol / 2; } }
    if (job.handcut_y) { if (sy > 0) yb -= tol; else if (sy < 0) ya += tol; else { ya += tol / 2; yb -= tol / 2; } }
    std::vector<float> d((size_t)nx * ny, 0.f);
    const float BIG = 1e9f;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            const double x = S.x0 + (i + 0.5) * S.res, y = S.y0 + (j + 0.5) * S.res;
            const float v = S.z[(size_t)j * nx + i];
            if (x > xa && x < xb && y > ya && y < yb && v > -0.02f) d[(size_t)j * nx + i] = BIG;
        }
    // two-pass chamfer distance (in cells) to the nearest cell that is not uncut top
    const float a = 1.f, c = 1.41421356f;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            float& v = d[(size_t)j * nx + i];
            if (v == 0) continue;
            auto at = [&](int ii, int jj) { return (ii < 0 || jj < 0 || ii >= nx || jj >= ny) ? 0.f : d[(size_t)jj * nx + ii]; };
            v = std::min({v, at(i - 1, j) + a, at(i, j - 1) + a, at(i - 1, j - 1) + c, at(i + 1, j - 1) + c});
        }
    for (int j = ny - 1; j >= 0; --j)
        for (int i = nx - 1; i >= 0; --i) {
            float& v = d[(size_t)j * nx + i];
            if (v == 0) continue;
            auto at = [&](int ii, int jj) { return (ii < 0 || jj < 0 || ii >= nx || jj >= ny) ? 0.f : d[(size_t)jj * nx + ii]; };
            v = std::min({v, at(i + 1, j) + a, at(i, j + 1) + a, at(i + 1, j + 1) + c, at(i - 1, j + 1) + c});
        }
    double best = 0, bd = 1e300;
    int bi = -1, bj = -1;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            const double r = (d[(size_t)j * nx + i] - 0.5) * S.res;
            if (r <= 0) continue;
            const double x = S.x0 + (i + 0.5) * S.res, y = S.y0 + (j + 0.5) * S.res;
            const double dc = std::hypot(x - job.L / 2, y - job.W / 2);
            // the widest spot; among (nearly) equal ones the one nearest the stock's centre
            if (r > best + 0.05 || (r > best - 0.05 && dc < bd)) {
                if (r > best) best = r;
                bd = dc;
                bi = i;
                bj = j;
            }
        }
    if (bi < 0) return ps;
    ps.x = S.x0 + (bi + 0.5) * S.res;
    ps.y = S.y0 + (bj + 0.5) * S.res;
    ps.r = best;
    ps.found = best >= need_r;
    const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
    ps.fx = ps.x - sh.x;
    ps.fy = ps.y - sh.y;
    double cx, cy;
    if (!gcode.empty() && path_min_corner(gcode, cx, cy)) {
        ps.ox = ps.fx - cx;
        ps.oy = ps.fy - cy;
        ps.have_offset = true;
    }
    return ps;
}

std::vector<std::string> zref_lines(const ProbeSpot& p, bool md) {
    std::vector<std::string> v;
    const std::string B = md ? "**" : "";
    const std::string bullet = md ? "- " : "";
    v.push_back(bullet + "Z REFERENCE: this file starts on stock that earlier passes already cut. The stock centre is no longer the stock top.");
    v.push_back(bullet + B + "Keep the existing Z0 (Auto Z OFF) if the machine hasn't been power-cycled and the stock hasn't moved." + B);
    // what to switch in Makera's app for a partial / resume file
    v.push_back(bullet + B + "In Makera's app: Auto Z OFF, margin scan OFF. Set Origin: just Next (never Apply Settings or Same As CAM)." + B);
    char b[400];
    if (p.found) {
        std::snprintf(b, sizeof b, "If you must re-probe: probe at X %s Y %s (an uncut spot at stock-top height), not the centre.", fmt2(p.fx).c_str(),
                      fmt2(p.fy).c_str());
        v.push_back(bullet + B + b + B);
        if (p.have_offset) {
            std::snprintf(b, sizeof b, "  In Makera's app with the probe point from the Path Origin: offset X %s, Y %s mm (UNVERIFIED on the Z1 app; the "
                          "work coordinates above are the sure form).", fmt2(p.ox).c_str(), fmt2(p.oy).c_str());
            v.push_back(md ? std::string("  - ") + (b + 2) : std::string(b));
        }
        std::snprintf(b, sizeof b, "  The spot has %s mm of uncut top around it (the probe needs %s).", fmt2(p.r).c_str(), fmt2(p.need_r).c_str());
        v.push_back(md ? std::string("  - ") + (b + 2) : std::string(b));
    } else {
        std::snprintf(b, sizeof b, "Don't re-probe; keep Z0. No uncut stock-top spot is big enough for the probe (widest: %s mm around, needs %s).",
                      fmt2(p.r).c_str(), fmt2(p.need_r).c_str());
        v.push_back(bullet + B + b + B);
    }
    return v;
}

ExportPart export_selection(const Job& job, const PipelineResult& R, const std::vector<int>& paths_in, const std::string& name, int threads) {
    ExportPart E;
    E.name = name;
    std::vector<int> paths = paths_in;
    std::sort(paths.begin(), paths.end());
    paths.erase(std::unique(paths.begin(), paths.end()), paths.end());
    E.paths = paths;
    auto refuse = [&](const std::string& why) {
        E.verdict = "REFUSED";
        E.refusal = why;
        return E;
    };
    if (R.paths.empty() || R.chain.size() != R.paths.size() + 1) return refuse("Calculate the job first.");
    if (!R.guard_ran) return refuse("Calculate the job with the safety check first.");
    if (paths.empty()) return refuse("No pass is ticked.");
    if (paths.front() < 0 || paths.back() >= (int)R.paths.size()) return refuse("A ticked pass is not in the last calculation.");
    for (size_t k = 1; k < paths.size(); ++k)
        if (paths[k] != paths[k - 1] + 1)
            return refuse("Op " + std::to_string(paths[k] + 1) + " was planned on the stock op " + std::to_string(paths[k - 1] + 2) +
                          " leaves: tick op " + std::to_string(paths[k - 1] + 2) + " too, or untick the passes after it.");
    E.after_first = paths.front() > 0;
    for (int p = 0; p < paths.front(); ++p) E.assumed_done.push_back(op_line(R, p));
    E.gcode = export_text(job, R, paths, &E.probe);
    E.seconds = estimate_s(parse_gcode(E.gcode, name));
    std::string note = E.after_first ? "the stock ops 1-" + std::to_string(paths.front()) + " leave" : std::string();
    E.guard = guard_part(R, E.gcode, name, paths, E.after_first ? R.chain[paths.front()] : nullptr, note, threads);
    E.verdict = E.guard.verdict;
    E.setup_sheet = part_sheet_text(job, R, E);
    return E;
}

std::string export_text(const Job& job, const PipelineResult& R, const std::vector<int>& paths, ProbeSpot* probe) {
    if (paths.empty() || R.chain.size() != R.paths.size() + 1) return {};
    const bool after_first = paths.front() > 0;
    std::vector<OpPath> ops;
    PostOptions po;
    for (int p : paths) {
        ops.push_back(*R.paths[p]);
        po.op_numbers.push_back(p + 1);
    }
    po.no_routines = after_first;
    PostStats st;
    if (after_first) {
        const std::string draft = post_z1(job, ops, &st, nullptr, &po);
        const ProbeSpot ps = find_probe_spot(job, *R.chain[paths.front()], draft);
        if (probe) *probe = ps;
        po.top_comments = zref_lines(ps, false);
        po.top_comments.push_back("Assumes already done: ops 1-" + std::to_string(paths.front()) + ". Starts at op " + std::to_string(paths.front() + 1) + ".");
    }
    return post_z1(job, ops, &st, nullptr, &po);
}

std::vector<std::pair<std::string, std::vector<int>>> per_bit_groups(const PipelineResult& R, const std::string& job_name) {
    std::vector<std::pair<std::string, std::vector<int>>> out;
    std::map<std::string, int> used;
    for (size_t p = 0; p < R.paths.size();) {
        size_t q = p + 1;
        while (q < R.paths.size() && R.paths[q]->op.tool_number == R.paths[p]->op.tool_number) ++q;
        std::vector<int> g;
        for (size_t k = p; k < q; ++k) g.push_back((int)k);
        std::string nm = job_name + "_T" + std::to_string(R.paths[p]->op.tool_number) + "_" + path_type_word(*R.paths[p]);
        if (++used[nm] > 1) nm += "_" + std::to_string(used[nm]);
        out.push_back({nm, g});
        p = q;
    }
    return out;
}

std::vector<ExportPart> export_per_bit(const Job& job, const PipelineResult& R, const std::string& job_name, int threads) {
    std::vector<ExportPart> out;
    for (auto& g : per_bit_groups(R, job_name)) {
        throw_if_cancelled();
        out.push_back(export_selection(job, R, g.second, g.first, threads));
    }
    return out;
}

ExportPart export_resume(const Job& job, const PipelineResult& R, const ResumeRequest& rq, const std::string& job_name, int threads) {
    ExportPart E;
    E.resume = true;
    auto refuse = [&](const std::string& why) {
        E.verdict = "REFUSED";
        E.refusal = why;
        return E;
    };
    if (R.paths.empty() || R.chain.size() != R.paths.size() + 1) return refuse("Calculate the job first.");
    if (!R.guard_ran) return refuse("Calculate the job with the safety check first.");
    const std::string& F = rq.file_text.empty() ? R.gcode : rq.file_text;
    std::vector<int> FP = rq.file_paths;
    if (FP.empty())
        for (size_t p = 0; p < R.paths.size(); ++p) FP.push_back((int)p);
    const auto lines = split_lines(F);
    // 1. the failure point as a line of the running file
    int L = 0;
    std::string how;
    char b[400];
    if (rq.by == ResumeRequest::By::Line) {
        L = (int)std::llround(rq.value);
        how = "Makera's app showed line " + std::to_string(L);
    } else if (rq.by == ResumeRequest::By::Percent) {
        L = line_at_percent(F, rq.value);
        std::snprintf(b, sizeof b, "%.1f %% done (of the file's bytes, as Makera's app counts) = line %d", rq.value, L);
        how = b;
    } else {
        const ParseEnv env = guard_parse_env(R.guard_options);
        GCodeFile g = parse_gcode(F, "<running>", &env);
        const long long mv = std::llround(rq.value);
        if (mv < 0 || mv >= (long long)g.moves.size()) return refuse("That point is not in the file.");
        L = g.moves[(size_t)mv].line;
        how = "the timeline point (move " + std::to_string(mv) + ") = line " + std::to_string(L);
    }
    if (L < 1 || L > (int)lines.size()) return refuse("Line " + std::to_string(L) + " is not in the file (it has " + std::to_string(lines.size()) + " lines).");
    E.failed_line = L;
    // 2. the toolpath section and the last restart point at or before that line
    int local = 0, last_kind = -1, last_num = 0;
    for (int i = 0; i < L; ++i) {
        const std::string& s = lines[i];
        if (starts(s, ";@MKR|TOOLPATH_START|toolpath_number=")) {
            local = std::atoi(s.c_str() + std::string(";@MKR|TOOLPATH_START|toolpath_number=").size());
            last_kind = -1;
        } else if (!s.empty() && s[0] == ';') {  // "; RESTART op 2 row 37" or ";R2.37"
            int opn = 0, kd = 0, num = 0;
            if (parse_restart_marker(s, opn, kd, num)) {
                last_kind = kd;
                last_num = num;
            }
        }
    }
    if (local < 1) local = 1;
    if (local > (int)FP.size()) return refuse("Line " + std::to_string(L) + " is in toolpath " + std::to_string(local) + ", which this file does not have.");
    const int p = FP[local - 1];
    if (p < 0 || p >= (int)R.paths.size()) return refuse("That toolpath is not in the last calculation.");
    const OpPath& P = *R.paths[p];
    int mi = 0;
    for (size_t k = 0; k < P.marks.size(); ++k)
        if (P.marks[k].kind == last_kind && P.marks[k].number == last_num) mi = (int)k;
    if (last_kind < 0) mi = 0;
    // 3. back up
    const int kind = P.marks.empty() ? 3 : P.marks[mi].kind;
    const int back = rq.back >= 0 ? rq.back : (kind == 0 ? 2 : kind == 3 ? 0 : 1);
    const int mb = std::max(0, mi - back);
    if (P.marks.empty()) return refuse("This pass has no restart points.");
    const RestartMark& M = P.marks[mb];
    std::snprintf(b, sizeof b, "RESTART op %d %s %d", p + 1, restart_kind_name(M.kind), M.number);
    E.restart_comment = b;
    E.restart_line = restart_marker_line(job.gcode, p + 1, M.kind, M.number);
    std::snprintf(b, sizeof b, "; failure in %s at the %s %d; backed up %d restart point(s) to %s %d", op_line(R, p).c_str(),
                  restart_kind_name(P.marks[mi].kind), P.marks[mi].number, mi - mb, restart_kind_name(M.kind), M.number);
    E.how = how + b;
    E.resume_path = p;
    E.resume_mark = mb;
    // 4. the stock at the restart point: the earlier passes + this pass up to the restart line
    std::shared_ptr<const StockGrid> at = R.chain[p];
    if (M.pt > 0) {
        PostOptions po1;
        po1.no_routines = true;
        po1.op_numbers = {p + 1};
        PostStats t1;
        const std::string own = post_z1(job, {P}, &t1, nullptr, &po1);
        const auto ol = split_lines(own);
        int cl = 0;
        for (int i = 0; i < (int)ol.size(); ++i)
            if (ol[i] == E.restart_line) { cl = i + 1; break; }
        if (!cl) return refuse("Internal: the restart line is missing from the pass's own file.");
        GCodeFile g1 = parse_gcode(own, "<own>");
        size_t nmov = 0;
        while (nmov < g1.moves.size() && g1.moves[nmov].line < cl) ++nmov;
        at = simulate_op(job, P, *R.chain[p], std::max<size_t>(1, nmov));
    }
    // 5. entry height: 1 mm over the stock around the restart point (within the tool's widest radius), never above start Z
    const PathPt& q = P.pts[M.pt];
    E.restart_x = q.x; E.restart_y = q.y; E.restart_z = q.z;
    double top = q.z;
    {
        const double rr = P.tool.max_r() + 0.05;
        for (double dy = -rr; dy <= rr; dy += at->res)
            for (double dx = -rr; dx <= rr; dx += at->res) {
                if (dx * dx + dy * dy > rr * rr) continue;
                const float v = at->at(q.x + dx, q.y + dy, -1e9f);
                if (v > -1e8f) top = std::max(top, (double)v);
            }
    }
    E.entry_z = std::min(job.start_z, std::ceil((top + 1.0) * 100 - 1e-6) / 100);
    // 6. the file
    E.paths.push_back(p);
    if (rq.later)
        for (int k = p + 1; k < (int)R.paths.size(); ++k) E.paths.push_back(k);
    E.after_first = true;
    for (int k = 0; k < p; ++k) E.assumed_done.push_back(op_line(R, k));
    E.assumed_done.push_back(op_line(R, p) + " up to `; " + E.restart_comment + "`");
    std::vector<OpPath> ops;
    PostOptions po;
    for (int k : E.paths) {
        ops.push_back(*R.paths[k]);
        po.op_numbers.push_back(k + 1);
    }
    po.no_routines = true;
    po.resume_mark = mb;
    po.resume_approach_z = E.entry_z;
    PostStats st;
    const std::string draft = post_z1(job, ops, &st, nullptr, &po);
    E.probe = find_probe_spot(job, *at, draft);
    po.top_comments = zref_lines(E.probe, false);
    po.top_comments.push_back("RESUME of op " + std::to_string(p + 1) + " (" + P.op.name + ") from " + E.restart_comment + ". Failed at line " +
                              std::to_string(L) + " of the running file.");
    E.gcode = post_z1(job, ops, &st, nullptr, &po);
    E.name = job_name + "_resume_op" + std::to_string(p + 1) + "_" + restart_kind_name(M.kind) + std::to_string(M.number);
    E.seconds = estimate_s(parse_gcode(E.gcode, E.name));
    // 7. the pass after the restart line must read exactly as in the full job file
    {
        const auto full = split_lines(R.gcode), mine = split_lines(E.gcode);
        const std::string key = E.restart_line;
        int fa = -1, ma = -1;
        for (int i = 0; i < (int)full.size(); ++i)
            if (full[i] == key) { fa = i; break; }
        for (int i = 0; i < (int)mine.size(); ++i)
            if (mine[i] == key) { ma = i; break; }
        if (fa >= 0 && ma >= 0) {
            int n = 0;
            bool ok = true;
            for (int i = fa; i < (int)full.size(); ++i) {
                if (starts(full[i], ";@MKR|TOOLPATH_START")) break;
                const int j = ma + (i - fa);
                if (j >= (int)mine.size() || mine[j] != full[i]) { ok = false; break; }
                ++n;
            }
            E.matches_full = ok && n > 0;
            E.matched_lines = n;
        }
    }
    E.guard = guard_part(R, E.gcode, E.name, E.paths, at, "the stock at the restart point (earlier passes complete + op " + std::to_string(p + 1) +
                         " up to " + E.restart_comment + ")", threads);
    E.verdict = E.guard.verdict;
    if (!E.matches_full && E.verdict != "FAIL") {
        E.verdict = "REFUSED";
        E.refusal = "The resumed pass does not read the same as the full job file after the restart line.";
    }
    E.setup_sheet = part_sheet_text(job, R, E);
    return E;
}

}  // namespace z1
