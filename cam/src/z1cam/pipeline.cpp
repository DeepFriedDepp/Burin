#include "z1cam/pipeline.hpp"

#include <chrono>
#include <filesystem>
#include <cmath>
#include <cstdio>
#include <set>

#include "z1cam/scene.hpp"
#include "z1cam/cancel.hpp"
#include "z1cam/speed.hpp"
#include "z1cam/stocksim.hpp"
#include "z1cam/thread.hpp"
#include "z1cam/toolpath2d.hpp"

namespace z1 {

const char* const kBitSwapWarning =
    "If you put a different bit in the machine, change it in Burin and re-export. The checks only cover the bits in this file.";

std::vector<std::string> makera_app_steps(const Job& job, const GuardReport& gr, bool after_first, std::string* banner) {
    std::vector<std::string> out;
    std::vector<std::string> chain;  // the banner's steps
    char b[600];
    const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
    const std::string z0 = job.origin.z_bed ? "Z0 = the bed" : "Z0 = top of the stock";
    if (job.machine_file.empty()) {
        out.push_back("No machine file: the reach and the placement are not checked. Set the origin at the stock's " +
                      std::string(corner_words(job.origin.corner)) + " (" + z0 + ") in Makera's app.");
        if (banner) *banner = "";
        return out;
    }
    const Machine& M = job.machine;
    const bool against = job.against_bracket();
    const PlaceCert cert = job.place_cert();
    double sx = 0, sy = 0;
    job_stock_position(job, sx, sy);
    double ox = 0, oy = 0;
    anchor1_offset(M, sx + sh.x, sy + sh.y, ox, oy);
    double kx = 0, ky = 0;  // the stock's front-left corner from anchor 1
    anchor1_offset(M, sx, sy, kx, ky);
    if (cert == PlaceCert::Machine) {  // the origin was read from the machine ($#): leave it as it is
        std::snprintf(b, sizeof b, "**Origin from the machine**: G54 X %s, Y %s (pasted from `$#`%s). The board stays where it is; do not set "
                      "the origin again.", fmt2(job.machine_origin.g54[0]).c_str(), fmt2(job.machine_origin.g54[1]).c_str(),
                      job.machine_origin.g92_zero() ? "" : ", plus a G92 offset");
        out.push_back(b);
        chain.push_back("Origin from the machine (leave it)");
        out.push_back("In Makera's app: **Set Origin: just Next** (never Apply Settings or Same As CAM: the sheet shows remembered numbers; "
                      "if it asks whether to apply changes, say no).");
        chain.push_back("Set Origin: Next");
    } else if (against) {
        out.push_back("**Board against the L-bracket**: push the stock's front-left corner firmly into the bracket's inside corner (anchor 1).");
        chain.push_back("Board against the L-bracket");
        out.push_back("In Makera's app: **Set Stock: Anchor1** (the stock's corner is anchor 1; this step only draws the board in the app "
                      "and keeps Set Origin on Anchor1: nothing is sent to the machine).");
        chain.push_back("Set Stock: Anchor1");
    } else {
        std::snprintf(b, sizeof b, "**Board at bed X %s, Y %s** (its front-left corner, measured from the bed plate's front-left corner)%s. "
                      "Snap to bracket is the safer placement: the plate's edges are known to anchor 1 only to about +-%s mm.",
                      fmt2(job.stock_x).c_str(), fmt2(job.stock_y).c_str(),
                      job.bracket_on ? "; not against the L-bracket" : "; L-bracket off the bed", fmt2(M.reach.plate_tol).c_str());
        out.push_back(b);
        std::snprintf(b, sizeof b, "Board at bed X %s, Y %s", fmt2(job.stock_x).c_str(), fmt2(job.stock_y).c_str());
        chain.push_back(b);
        // Set Stock (app 1.0.5) only draws the board in the app's preview and sends nothing; Anchor1 would draw it
        // in the bracket corner, so Custom. The stock's corner from anchor 1 is given for reference.
        std::snprintf(b, sizeof b, "In Makera's app: **Set Stock: Custom** (it only draws the board in the app; nothing is sent to the "
                      "machine). The stock's front-left corner is X %s / Y %s from anchor 1.", fmt2(kx).c_str(), fmt2(ky).c_str());
        out.push_back(b);
        chain.push_back("Set Stock: Custom");
        out.push_back("**" + front_rule_line(M) + "** (the machine cannot reach the plate's front " + fmt2(machine_reach(M).y0) +
                      " mm; " + fmt2(M.reach.plate_tol) + " mm more for a board placed by eye)");
    }
    if (cert != PlaceCert::Machine) {
        std::snprintf(b, sizeof b, "**Set Origin: Anchor1, X offset %s, Y offset %s**, then **Apply Settings** (that is what sends it to the "
                      "machine; %s; the work origin at the stock's %s). Not \"Same As CAM\" (it takes the offsets from the file and assumes "
                      "the board sits in the bracket corner). Never \"Current Pos\": jogging to the board's edge can halt the machine.",
                      fmt2(ox).c_str(), fmt2(oy).c_str(), z0.c_str(), corner_words(job.origin.corner));
        out.push_back(b);
        std::snprintf(b, sizeof b, "Set Origin: Anchor1, %s / %s", fmt2(ox).c_str(), fmt2(oy).c_str());
        chain.push_back(b);
    }
    const auto& A = gr.app;
    if (after_first) {
        out.push_back("**Auto Z: OFF** (this file starts after a cut; the Z reference block keeps Z0).");
        chain.push_back("Auto Z: OFF");
    } else if (!A.ran) {
        out.push_back("Auto Z: not checked (the guard did not run the reach checks).");
        chain.push_back("Auto Z: not checked");
    } else if (A.autoz_use >= 0 && A.autoz[A.autoz_use].on_cut) {
        out.push_back("**Auto Z: OFF**: the point it would probe is already cut (the Z reference block keeps Z0).");
        chain.push_back("Auto Z: OFF");
    } else if (A.autoz_use >= 0 || A.autoz_alt_found) {
        // which Auto Z choice to make in Makera's app for this file
        const AutoZPoint& p = A.autoz_use >= 0 ? A.autoz[A.autoz_use].p : A.autoz_alt;
        const bool centre = A.autoz_use == 0 && A.autoz_choice == "Recommended";
        if (centre)
            std::snprintf(b, sizeof b, "**Auto Z: \"Recommended\"**: it probes file X %s Y %s, the centre of the path box (in reach, on uncut "
                          "stock).", fmt2(p.x - sh.x).c_str(), fmt2(p.y - sh.y).c_str());
        else
            std::snprintf(b, sizeof b, "**Auto Z: Path Origin, type the offsets X %s / Y %s**: it probes file X %s Y %s (in reach, on uncut "
                          "stock).", fmt2(p.ox).c_str(), fmt2(p.oy).c_str(), fmt2(p.x - sh.x).c_str(), fmt2(p.y - sh.y).c_str());
        std::string l = b;
        for (size_t i = 0; i < A.autoz.size(); ++i) {
            if ((int)i == A.autoz_use) continue;
            const auto& z = A.autoz[i];
            if (z.ok && !z.on_cut) l += " " + z.p.name + " (file X " + fmt2(z.p.x - sh.x) + " Y " + fmt2(z.p.y - sh.y) + ") is fine too.";
            else if (!z.ok) l += " Not " + z.p.name + ": " + z.problem + ".";
        }
        out.push_back(l);
        chain.push_back(centre ? std::string("Auto Z: Recommended") : "Auto Z: offsets " + fmt2(p.ox) + " / " + fmt2(p.oy));
    } else {
        out.push_back("**Auto Z: do NOT use it**: " + A.probe_problem + ". Set Z by hand on the stock top inside the reach.");
        chain.push_back("Auto Z: NO");
    }
    if (A.ran) {
        if (A.scan_ok) {
            std::snprintf(b, sizeof b, "**Margin scan: OK** (Auto-Scan, the switch on the Set Origin card): it follows the path box (the "
                          "file's X / Y extent, not the board), in reach (spare left %s, front %s, right %s, back %s mm).",
                          fmt2(A.left).c_str(), fmt2(A.front).c_str(), fmt2(A.right).c_str(), fmt2(A.back).c_str());
            out.push_back(b);
            chain.push_back("margin scan OK");
        } else {
            out.push_back("**Margin scan: NO**: it follows the path box, and the path box is out of the machine's reach for this placement; "
                          "the scan (and the job) would halt.");
            chain.push_back("margin scan NO");
        }
    }
    if (job.air_in_file) {
        std::string a;
        for (auto& o : job.ops)
            if (o.air) a += (a.empty() ? "" : ", ") + o.name + (o.air == 2 ? " Auto" : " On");
        out.push_back(a.empty() ? "Air in the file: on, but no toolpath asks for air; Auto Blow (Assist Options, before Run) as you like."
                                : "Air is in the file (UNVERIFIED, after your air test): " + a + ". Leave Auto Blow in the app off.");
    } else {
        out.push_back("Air: not in the file; Auto Blow in Makera's app (Assist Options) as you like. Set it before Run: the app offers no "
                      "Auto Blow switch while the job runs.");
    }
    // the last steps of app 1.0.5's Machining Guide, as its code sends them
    out.push_back("Tool Confirmation: when the app asks, answer for what is really in the spindle (\"Probe Confirmed\" only when the probe is "
                  "in the collet).");
    out.push_back("Run: the app sends one automation line (Auto Z / scan / leveling as chosen; with all of them off the machine still first "
                  "moves to the path's front-left corner at clearance height) and starts the file straight after.");
    if (banner) {
        std::string t;
        for (size_t i = 0; i < chain.size(); ++i) t += (i ? " \xE2\x86\x92 " : "") + chain[i];
        *banner = t;
    }
    return out;
}

std::map<int, double> local_depths(const std::vector<OpPath>& ops, const std::vector<std::shared_ptr<const StockGrid>>& chain) {
    std::map<int, double> out;
    if (chain.size() < ops.size()) return out;
    for (size_t i = 0; i < ops.size(); ++i) {
        const Tool& t = ops[i].tool;
        const double r = std::isnan(t.collar_eff_r) ? t.shank_lim : std::max(t.shank_lim, t.collar_eff_r);
        const StockGrid M = max_filter(*chain[i], r);
        double d = 0;
        for (auto& p : ops[i].pts) {
            if (p.motion != 1) continue;
            const float v = M.at(p.x, p.y, -1e9f);
            if (v > -1e8f) d = std::max(d, (double)v - p.z);
        }
        double& o = out[ops[i].op.tool_number];
        o = std::max(o, d);
    }
    return out;
}

std::vector<std::string> collar_warnings(const std::vector<OpPath>& ops, double within,
                                         const std::vector<std::shared_ptr<const StockGrid>>* chain) {
    std::vector<std::string> out;
    std::set<int> done;
    const bool local = chain && chain->size() >= ops.size();
    auto local_depth = [&](size_t i) {
        const OpPath& o = ops[i];
        const Tool& t = o.tool;
        const double r = std::isnan(t.collar_eff_r) ? t.shank_lim : std::max(t.shank_lim, t.collar_eff_r);
        const StockGrid M = max_filter(*(*chain)[i], r);
        double d = 0;
        for (auto& p : o.pts) {
            if (p.motion != 1) continue;
            const float v = M.at(p.x, p.y, -1e9f);
            if (v > -1e8f) d = std::max(d, (double)v - p.z);
        }
        return d;
    };
    for (auto& P : ops) {
        if (!done.insert(P.op.tool_number).second) continue;
        double deepest = 0;
        for (size_t i = 0; i < ops.size(); ++i)
            if (ops[i].op.tool_number == P.op.tool_number) deepest = std::min(deepest, local ? -local_depth(i) : ops[i].zmin);
        const Tool& t = P.tool;
        const double depth = -deepest;
        if (std::isnan(t.stickout) || depth <= 0) continue;
        if (depth + within < t.stickout - 1e-9) continue;  // more than `within` mm to spare: say nothing
        char b[400];
        std::snprintf(b, sizeof b, "This job cuts %s mm deep%s with T%d (%s). Check that the bit shows at least %s mm below its collar%s.",
                      fmt2(depth).c_str(), local ? " below the material around the bit" : "", P.op.tool_number, t.name.c_str(), fmt2(std::ceil((depth + within) * 10 - 1e-9) / 10).c_str(),
                      t.stickout_assumed ? (" (assumed stick-out: the shoulder length " + fmt2(t.stickout) + " mm)").c_str()
                                         : ((t.stickout_example ? " (example stick-out " : " (measured stick-out ") + fmt2(t.stickout) + " mm)").c_str());
        out.push_back(b);
    }
    return out;
}

namespace {

// simulate the file on a stock `dl` / `dw` mm longer / wider (negative = shorter), anchored at the work
// origin's corner (the size difference lands on the far sides: the worst corner), and list what it does that the nominal
// simulation does not.
std::vector<std::string> handcut_variant(const Job& job, const GCodeFile& g0, const std::vector<Tool>& tools, const SimResult& nominal,
                                         double dl, double dw, const Scene* sc) {
    std::vector<std::string> out;
    char b[400];
    const int sx = corner_sx(job.origin.corner), sy = corner_sy(job.origin.corner);
    const double shx = sx > 0 ? 0.0 : sx < 0 ? dl : dl / 2, shy = sy > 0 ? 0.0 : sy < 0 ? dw : dw / 2;
    const double L2 = job.L + dl, W2 = job.W + dw;
    const std::string what = (dl < 0 || dw < 0 ? "smaller" : "larger");
    const double dd = std::max(std::fabs(dl), std::fabs(dw));
    // the model must still fit on the stock
    if (sc) {
        const double x0 = sc->fx0 + shx, x1 = sc->fx1 + shx, y0 = sc->fy0 + shy, y1 = sc->fy1 + shy;
        const double over = std::max({-x0, x1 - L2, -y0, y1 - W2});
        if (over > 0.01) {
            std::snprintf(b, sizeof b, "stock %s mm %s: the model reaches %s mm past the stock's edge (it would be cut off)", fmt2(dd).c_str(),
                          what.c_str(), fmt2(over).c_str());
            out.push_back(b);
        }
    }
    // the larger stock must still sit on the bed clear of the sensor (and the bracket when it is on)
    if (!job.machine_file.empty()) {
        const double bx = job.stock_x - shx, by = job.stock_y - shy;
        for (auto& p : check_stock_on_bed(job.machine, L2, W2, bx, by, job.bracket_on))
            out.push_back("stock " + fmt2(dd) + " mm " + what + ": " + p);
    }
    GCodeFile g = g0;
    if (shx != 0 || shy != 0)
        for (auto& m : g.moves) {
            m.a.x -= shx; m.b.x -= shx;
            m.a.y -= shy; m.b.y -= shy;
        }
    SimOptions so;
    SimResult r = simulate(g, tools, L2, W2, job.H, so);
    std::set<int> nominal_lines;
    for (auto& h : nominal.hits) nominal_lines.insert(h.line);
    int n = 0;
    for (auto& h : r.hits) {
        if (nominal_lines.count(h.line)) continue;
        if (++n > 5) continue;
        std::snprintf(b, sizeof b, "stock %s mm %s: line %d (toolpath %d) %s touches material %s mm deep at X %s Y %s Z %s",
                      fmt2(dd).c_str(), what.c_str(), h.line, h.toolpath, h.rapid ? "a rapid (G0)" : (std::string("the ") + part_name(h.part)).c_str(),
                      fmt2(h.depth).c_str(), fmt2(h.x + shx).c_str(), fmt2(h.y + shy).c_str(), fmt2(h.z).c_str());
        out.push_back(b);
    }
    if (n > 5) out.push_back("... and " + std::to_string(n - 5) + " more lines on the " + what + " stock");
    if (r.spindle_off_cut_samples > nominal.spindle_off_cut_samples)
        out.push_back("stock " + fmt2(dd) + " mm " + what + ": cutting with the spindle off");
    return out;
}

std::string setup_sheet(const Job& job, const Scene* scp, const Design* dsn, const std::vector<OpPath>& ops, const PostStats& ps,
                        const GuardReport& gr, const std::string& ncname, const RoutinePlan& plan, const PipelineResult::Handcut& handcut,
                        const std::vector<std::string>& collar, const PipelineResult::Speed& speed,
                        const std::map<int, double>& local_depth = {}) {
    char b[512];
    std::string s;
    auto add = [&](const std::string& t) { s += t; };
    add("# Setup sheet: " + job.name + "\n\n");
    add("G-code: `" + ncname + "`  \nGuard verdict: **" + gr.verdict + "**\n\n");
    if (gr.reach.is_warning() && job.reach_warn) {  // exported anyway
        add("**REACH WARNING (board placed by eye): " + gr.reach.headline + "**\n\n");
        for (auto& l : gr.reach.lines) add("- " + l + "\n");
        add("- Exported anyway: where the board really is decides. If it is out of reach, the machine stops with a soft limit there (safe, "
            "but the job is unfinished). *Fit it in* (step 4) moves the job into reach instead.\n\n");
    }
    if (speed.on) {
        add("**" + speed_banner((SpeedLevel)speed.level) + "**  \n");
        if (!speed.time_line.empty()) add("Estimated time Normal -> Speed: **" + speed.time_line + "**  \n" + speed.acc_line + "  \n");
        for (auto& pl : speed.pass_lines) add("- " + pl + "  \n");
        for (auto& n : speed.notes) add("- " + n + "\n");
        add("\n");
    }
    add("## Stock and origin\n\n");
    std::snprintf(b, sizeof b, "- Stock: **%s x %s x %s mm** (X x Y x Z)\n", fmt2(job.L).c_str(), fmt2(job.W).c_str(), fmt2(job.H).c_str());
    add(b);
    if (job.margin_known()) {
        // per axis; a factory edge is exact, only the hand-cut sides get the tolerance
        const double mx = std::isfinite(job.mx()) ? job.mx() : 0, my = std::isfinite(job.my()) ? job.my() : 0;
        const std::string tol = fmt2(job.handcut_tol > 0 ? job.handcut_tol : 2);
        const std::string how = std::fabs(mx - my) < 1e-9 ? "the model + " + fmt2(mx) + " mm each side"
                                                          : "the model + " + fmt2(mx) + " mm each side in X, " + fmt2(my) + " mm in Y";
        const std::string which = job.handcut_x && job.handcut_y ? "Anything within +-" + tol + " mm works."
                                  : job.handcut_y ? "Cut the length (Y) by hand within +-" + tol + " mm; the width (X) is the board's factory edge."
                                  : job.handcut_x ? "Cut the width (X) by hand within +-" + tol + " mm; the length (Y) is a factory edge."
                                                  : "Both sides are factory edges.";
        std::snprintf(b, sizeof b, "- **Cut your stock to %s x %s mm** (%s), at least %s mm thick. %s\n", fmt2(job.L).c_str(), fmt2(job.W).c_str(),
                      how.c_str(), fmt2(job.H).c_str(), which.c_str());
        add(b);
        if (job.border_x || job.border_y)
            add(std::string("- The model has its own border along ") + (job.border_x && job.border_y ? "X and Y" : job.border_x ? "X" : "Y") +
                ": no extra stock there.\n");
    }
    if (handcut.ran) {
        add("- Hand-cut stock check: **" + handcut.line + "**\n");
        for (auto& p : handcut.problems) add("  - " + p + "\n");
    }
    if (!job.machine_file.empty()) {
        double psx = 0, psy = 0;
        job_stock_position(job, psx, psy);
        std::snprintf(b, sizeof b,
                      "- Stock's front-left corner at **bed X %s, Y %s** (from the front-left corner of the bed plate%s). The guard checked "
                      "the machine's reach, the sensor and the clamps for this position.\n",
                      fmt2(psx).c_str(), fmt2(psy).c_str(), job.place_cert() == PlaceCert::Machine ? ", from the machine's G54" : "");
        add(b);
        // / §4
        const PlaceCert pc = job.place_cert();
        add(std::string("- Placement: **") + place_cert_title(pc) + "**: " +
            (pc == PlaceCert::Eye ? "an estimate (" + fmt2(job.machine.reach.plate_tol) + " mm of reach kept in hand)."
             : pc == PlaceCert::Bracket ? std::string("exact (the stock is referenced to anchor 1, what the soft limits use).")
                                        : std::string("exact (the work origin read from the machine with `$#`).")) + "\n");
        if (pc == PlaceCert::Eye) add("- **" + front_rule_line(job.machine) + "**\n");
        for (auto& l : origin_lines(job)) add("- " + l + "\n");
    }
    if (job.against_bracket()) {
        std::snprintf(b, sizeof b, "- **Push the stock into the L-bracket's inside corner** (bed X %s, Y %s). Bracket size and height are "
                      "%s.\n", fmt2(job.machine.bracket.ix()).c_str(), fmt2(job.machine.bracket.iy()).c_str(),
                      job.machine.bracket.measured ? "measured" : "**UNVERIFIED** (Makera's model, height guessed)");
        add(b);
        if (plan.have_origin_set)
            add("- XY origin: set by the file (`G10 L2 P0`, " + fmt2(plan.origin_dx) + ", " + fmt2(plan.origin_dy) +
                " from anchor 1). **UNVERIFIED**: needs the machine's anchor-1 coordinates.\n");
        else
            add("- XY origin: **set it in the app before starting**: work origin (" + fmt2(plan.origin_dx) + ", " + fmt2(plan.origin_dy) +
                ") from anchor 1 (the file does not set it).\n");
    } else if (job.bracket_on) {
        add("- The L-bracket is on the bed; the stock is **not** against it, so the XY origin is not taken from it.\n");
    }
    if (job.bracket_on && !std::isnan(gr.bracket_clear_h)) {
        const double hb = job.machine.bracket.height;
        if (std::isinf(gr.bracket_clear_h))
            add("- L-bracket: no move comes near it, whatever its height.\n");
        else {
            std::snprintf(b, sizeof b, "- **L-bracket: every move clears a bracket up to %s mm tall** (the check used %s mm%s). %s\n",
                          fmt2(gr.bracket_clear_h).c_str(), fmt2(hb).c_str(), job.machine.bracket.measured ? ", measured" : ", **UNVERIFIED guess**",
                          job.machine.bracket.measured ? "" : "Measure your bracket's height: if it is taller than that, do not run this file.");
            add(b);
        }
    }
    if (plan.area_known) add("- " + plan.area_line + ".\n");
    for (auto& n : plan.area_notes) add("- Note: " + n + ".\n");
    {
        const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
        // without routines in the file, Makera's app sets the origin
        const std::string os = job.routines.embed ? origin_sentence(job.origin)
                                                  : std::string("Set it in Makera's app at the ") + corner_words(job.origin.corner) + " of the stock; Z0 = " +
                                                        (job.origin.z_bed ? "the bed." : "top of the stock.");
        add("- **Work origin: " + os + "** The file's coordinates are relative to it (header `ORIGIN` " + origin_type_name(job.origin) +
            "); the file has no G54.\n");
        std::snprintf(b, sizeof b, "- In the file's coordinates the stock spans X %s..%s, Y %s..%s, Z %s..%s.\n", fmt2(-sh.x).c_str(),
                      fmt2(job.L - sh.x).c_str(), fmt2(-sh.y).c_str(), fmt2(job.W - sh.y).c_str(), fmt2(-job.H - sh.z).c_str(),
                      fmt2(-sh.z).c_str());
        add(b);
    }
    for (auto& c : job.clamps) {
        std::snprintf(b, sizeof b, "- Clamp **%s**: bed X %s..%s, Y %s..%s, height %s (keep-out checked by the guard)\n", c.name.c_str(),
                      fmt2(c.x0).c_str(), fmt2(c.x1).c_str(), fmt2(c.y0).c_str(), fmt2(c.y1).c_str(),
                      std::isnan(c.z_top) ? "unknown (full height)" : (fmt2(c.z_top) + " mm").c_str());
        add(b);
    }
    if (scp) {
        const Scene& sc = *scp;
        std::snprintf(b, sizeof b, "- Model in G-code coordinates: X %s..%s, Y %s..%s, Z %s..%s (placement `%s`)\n", fmt2(sc.fx0).c_str(),
                      fmt2(sc.fx1).c_str(), fmt2(sc.fy0).c_str(), fmt2(sc.fy1).c_str(), fmt2(sc.model.bmin.z).c_str(),
                      fmt2(sc.model.bmax.z).c_str(), job.placement.c_str());
        add(b);
        add(std::string("- Border around the model: ") + (sc.frame ? "left uncut (stock top is never cut there)" : "cut to floor (your choice)") + "\n\n");
    }
    if (dsn) {
        std::snprintf(b, sizeof b, "- Design `%s`: %zu shapes, in G-code coordinates X %s..%s, Y %s..%s (placement `%s`)\n\n",
                      std::filesystem::path(dsn->path).filename().string().c_str(), dsn->shapes.size(), fmt2(dsn->x0).c_str(),
                      fmt2(dsn->x1).c_str(), fmt2(dsn->y0).c_str(), fmt2(dsn->y1).c_str(), job.design_placement.c_str());
        add(b);
    }
    add("## Bits, in order\n\n| T | Tool | Type | Cutting length | Deepest cut | Stick-out | Collar |\n|---|---|---|---|---|---|---|\n");
    std::set<int> done;
    for (auto& P : ops) {
        if (!done.insert(P.op.tool_number).second) continue;
        const Tool& t = P.tool;
        double deepest = 0;
        for (auto& o : ops)
            if (o.op.tool_number == P.op.tool_number) deepest = std::min(deepest, o.zmin);
        // the tool-length sensor sets each bit's Z; the stick-out only matters for the collar
        std::string so = std::isnan(t.stickout) ? "-" : fmt2(t.stickout) + (t.stickout_assumed ? " mm (assumed: shoulder length)" : t.stickout_example ? " mm (example: check yours)" : " mm (measured)");
        std::string col = "-";
        // the collar meets the material standing around the bit, so it is judged by the local depth when known
        auto ld = local_depth.find(P.op.tool_number);
        const double coll_depth = ld != local_depth.end() ? ld->second : -deepest;
        if (!std::isnan(t.stickout)) {
            const double spare = t.stickout - coll_depth;
            col = spare < 3 - 1e-9 ? "**check: the bit must show at least " + fmt2(std::ceil((coll_depth + 3) * 10 - 1e-9) / 10) + " mm below its collar**"
                                   : "fine (" + fmt2(spare) + " mm to spare)";
        }
        const std::string dc = fmt2(-deepest) + " mm" + (ld != local_depth.end() ? " (" + fmt2(ld->second) + " mm below the material around it)" : std::string());
        std::snprintf(b, sizeof b, "| T%d | %s | %s | %s mm | %s | %s | %s |\n", P.op.tool_number,
                      t.name.c_str(), t.is_drill ? "drill" : t.kind == ToolKind::Flat ? "flat" : (t.kind == ToolKind::Ball ? "ball" : "V-bit"),
                      fmt2(t.flute).c_str(), dc.c_str(), so.c_str(), col.c_str());
        add(b);
    }
    for (auto& w : collar) add("\n**Collar:** " + w + "\n");
    add(std::string("\n**Bits:** ") + kBitSwapWarning + "\n");
    {  // placement and Makera's app, from the guard's reach checks
        add("\n## On the machine and in Makera's app\n\n");
        for (auto& l : makera_app_steps(job, gr, false)) add("- " + l + "\n");
        if (gr.app.ran) {
            add("\n**Reach** (tool centre; " + reach_source_label(job.machine) + "):\n\n");
            for (auto& l : gr.app.lines) add("- " + l + "\n");
            for (auto& w : gr.app.warnings) add("- **Note:** " + w + "\n");
        }
    }
    if (ps.z_capped > 0) {
        std::snprintf(b, sizeof b, "\n%lld plunges / Z-only moves are written at %s mm/min, the Z axis's max rate (config.txt): the machine "
                      "would slow them to that anyway.\n", ps.z_capped, fmt2(job.machine.reach.z_rate).c_str());
        add(b);
    }
    if (!job.routines.embed) {
        // Makera's app is the sender; it probes, runs Auto Z, the margin scan and Auto Blow
        // in the order of the app's Machining Guide (1.0.5: Set Stock, Set Origin with Auto-Scan, Auto Z, Assist Options, Run)
        add("\n## Checklist for Makera's app\n\n"
            "- [ ] Set Stock as above\n"
            "- [ ] Origin at the stock's **" + std::string(corner_words(job.origin.corner)) + ", " + (job.origin.z_bed ? "Z0 on the bed" : "top") +
            "** (set as above, Apply Settings)\n"
            "- [ ] **Margin scan** (Auto-Scan) as above\n"
            "- [ ] **Auto Z on** for this full file (it starts on uncut stock top). Files that start after a cut say Auto Z OFF.\n"
            "- [ ] " + std::string(job.air_in_file ? "Auto Blow off (the file switches the air)" : "Auto Blow as you like, set before Run") + "\n");
        std::string order;
        std::set<int> seen;
        for (auto& P : ops)
            if (seen.insert(P.op.tool_number).second) order += (order.empty() ? "" : ", ") + ("T" + std::to_string(P.op.tool_number) + " " + P.tool.name);
        add("- [ ] Bits in order: " + order + "\n\nThe file has no probing or origin commands of its own: it starts at the first bit's `T" +
            std::to_string(ops.empty() ? 1 : ops[0].op.tool_number) + " M6`.\n");
    }
    if (job.routines.embed) {
        std::vector<std::pair<int, std::string>> changes;
        // the first bit is already loaded by the routines (tool-sensor step, or the trace with its own change)
        const bool first_loaded = job.routines.embed && !ops.empty() && (plan.have_sensor || (plan.have_trace && job.routines.trace_mode == 0));
        int last = first_loaded ? ops[0].op.tool_number : -1;
        for (auto& P : ops)
            if (P.op.tool_number != last) { changes.push_back({P.op.tool_number, P.tool.name}); last = P.op.tool_number; }
        add("\n" + routine_sheet(job.routines, plan, changes));
    }
    add("\n## Operations\n\n| # | Operation | Tool | Feed / plunge / rpm | Stepover | Notes |\n|---|---|---|---|---|---|\n");
    for (size_t i = 0; i < ops.size(); ++i) {
        auto& P = ops[i];
        std::string notes;
        for (auto& n : P.notes) notes += n + "; ";
        std::snprintf(b, sizeof b, "| %zu | %s | T%d | %s / %s / %s | %s mm | %s |\n", i + 1, P.op.name.c_str(), P.op.tool_number,
                      fmt2(P.op.feed).c_str(), fmt2(P.op.plunge_feed).c_str(), fmt2(P.op.rpm).c_str(), fmt2(P.stepover_used).c_str(),
                      notes.c_str());
        add(b);
    }
    if (!gr.ops.empty()) {
        double tc = 0, tr = 0, tf = 0, gmax = 0;
        int probs = 0;
        for (auto& o : gr.ops) { tc += o.cut_s; tr += o.rapid_s; tf += o.fw_s; gmax = std::max(gmax, o.max_gouge); probs += o.problems; }
        add("\n## Per-operation report\n\n");
        std::snprintf(b, sizeof b, "**Whole job:** cutting %.1f min, rapids %.1f min (firmware rapid limits), routines %.1f min (probing at "
                      "firmware speeds; manual changes not timed); max model gouge %s mm; %d problem lines.\n\n",
                      tc / 60, tr / 60, tf / 60, fmt2(gmax).c_str(), probs);
        add(b);
        add("| Op | Name | Tool | Time (min) | Z min / max | Max gouge | Leftover max / mean | Collisions | Problems |\n|---|---|---|---|---|---|---|---|---|\n");
        for (auto& o : gr.ops) {
            std::snprintf(b, sizeof b, "| %d | %s | %s | %.1f | %s / %s | %s | %s | %d | %d |\n", o.toolpath, o.name.c_str(),
                          o.tool < 0 ? "-" : ("T" + std::to_string(o.tool)).c_str(), (o.cut_s + o.rapid_s + o.fw_s) / 60,
                          std::isnan(o.zmin) ? "-" : fmt2(o.zmin).c_str(), std::isnan(o.zmax) ? "-" : fmt2(o.zmax).c_str(),
                          fmt2(o.max_gouge).c_str(),
                          std::isnan(o.leftover_max) ? "-" : (fmt2(o.leftover_max) + " / " + fmt2(o.leftover_mean) + " mm").c_str(),
                          o.collisions, o.problems);
            add(b);
        }
        add("\nZ values are in the stock frame (0 = stock top). Leftover = material above the model surface after the op, sampled every "
            "0.5 mm over the model.\n");
    }
    add("\nEach relief pass is planned on the stock the passes before it leave (it skips what they already cut).\n");
    std::snprintf(b, sizeof b, "\n## Time\n\n- Cutting (G1 length / feed, Z at most %s mm/min): **%.0f min**\n", fmt2(job.machine.reach.z_rate).c_str(),
                  ps.cut_seconds / 60);
    add(b);
    if (job.rapid_feed_estimate > 0)
        std::snprintf(b, sizeof b, "- Rapids: %.0f min at an assumed %s mm/min\n", ps.rapid_seconds / 60, fmt2(job.rapid_feed_estimate).c_str());
    else
        std::snprintf(b, sizeof b, "- Rapids: %.1f m of G0 travel, time not estimated (Z1 rapid rate unknown, OPEN)\n", ps.rapid_length / 1000);
    add(b);
    add("- Not included: acceleration, tool changes, spindle spin-up.\n\n");
    add("## Guard (burin-guard)\n\n");
    if (!gr.unchecked.empty()) {
        add("**Not verified (treat as open risks):**\n\n");
        for (auto& u : gr.unchecked) add("- " + u + "\n");
        add("\n");
    }
    std::snprintf(b, sizeof b, "Checked %lld gouge samples and %lld simulation samples in %.0f s.\n\n", gr.gouge_checked, gr.sim.samples,
                  gr.seconds_total);
    add(b);
    if (job.routines.embed)
        add("## Before running\n\n"
            "1. Boundary trace in air: Z zero 20 mm above the stock, hand on the stop button.\n"
            "2. Probing routines one at a time, lowest feed, hand on the stop button. Check each probe touches where this sheet says. "
            "UNVERIFIED routines need extra caution.\n"
            "3. Leveling grid on scrap.\n4. The job on scrap.\n5. The real piece.\n"
            "Restart from step 1 after any change to the post-processor.\n");
    else
        add("## Before running\n\n1. Watch Makera's margin scan: it traces the path box over your stock (hand near the stop button).\n"
            "2. New settings or a new bit: run it on scrap first, hand near the stop button.\n");
    return s;
}

// the part stays in its stock; how to get it out
std::string cutout_sheet(const Job& job, const std::vector<OpPath>& ops, const GuardReport& gr, const EdgeLeft& edge) {
    std::string s = "\n## Cutting the part free\n\n";
    const V3 sh = origin_in_stock(job.origin, job.L, job.W, job.H);
    for (auto& P : ops) {
        if (P.op.type != OpType::Cutout || P.tabs.empty()) continue;
        s += "- **" + P.op.name + "** cuts round the part through " + (job.sp.through > 0 ? "what the first side left (down to " + fmt2(job.sp.through) + " mm below this face)" : "the whole stock (" + fmt2(job.H) + " mm)") + " and leaves **" + std::to_string(P.tabs.size()) +
             " tabs**, " + fmt2(P.tabs[0].width) + " mm wide and " + fmt2(P.tabs[0].height) + " mm thick, " + (job.sp.through > 0 ? "in the web" : "at the bottom") + ". At least " + fmt2(P.frame_width) +
             " mm of stock stays around the cut" + (job.handcut_tol > 0 ? ", even on a board cut " + fmt2(job.handcut_tol) + " mm short" : "") + ".\n";
        s += "- Tab positions (file X / Y): ";
        for (size_t i = 0; i < P.tabs.size(); ++i) s += (i ? ", " : "") + fmt2(P.tabs[i].x - sh.x) + " / " + fmt2(P.tabs[i].y - sh.y);
        s += ".\n";
    }
    if (gr.hold.ran) s += "- Checked on the simulated stock: " + gr.hold.line + ".\n";
    if (!(job.sp.through > 0)) s += "- The cut ends exactly at the bottom of a " + fmt2(job.H) + " mm board. Put scrap under the board: a thinner board lets the bit into what is below it. A "
         "thicker one leaves a skin to cut through by hand.\n";
    s += "- Hold the **frame** down (clamps or tape), not only the part. When the job is done, take the whole board off, saw the tabs through from the back and "
         "sand them flush.\n";
    if (edge.ran && edge.max > 0.2) {
        char b[400];
        std::snprintf(b, sizeof b, "- **Edge to finish by hand:** the bits could not reach all of the edge. Up to %.1f mm of stock is left "
                      "above the model there, over %.0f %% of the outer 3 mm.\n", edge.max, 100 * edge.frac);
        s += b;
    }
    return s;
}

}  // namespace

std::string thread_sheet(const GuardReport& g) {
    if (g.threads.empty()) return "";
    std::string s = "\n## Threads\n\n| Thread | X (file) | Y (file) | Mill goes down | Hole was open | Cut to |\n|---|---|---|---|---|---|\n";
    for (auto& h : g.threads)
        for (auto& t : g.tools)
            if (t.number == h.tool)
                s += "| " + thread_name(t) + " | " + fmt2(h.x - g.origin_shift.x) + " | " + fmt2(h.y - g.origin_shift.y) + " | " + fmt2(h.depth) + " mm | " + fmt2(h.clear) + " mm | " +
                     fmt2(h.diameter) + " mm |\n";
    s += "\n- **Cut one thread in scrap first** and try a real screw. Too tight: raise *Fit* by 0.05 mm at a time (step 2, the thread's settings). How tight it comes out depends on the "
         "mill's teeth, which Makera's library does not describe (UNVERIFIED).\n"
         "- The hole must be free of chips before the thread mill goes in: stop at its bit change and blow the holes out.\n"
         "- The mill turns with a full thread from about one turn above its lowest point. In a blind hole, use a screw that ends 1 to 2 turns above the bottom.\n";
    return s;
}

std::string override_section(const GuardReport& g, const std::string& reason) {
    std::string s = "\n## GUARD OVERRIDE\n\n**This file was exported although the guard refused it.** Reason given: \"" + reason +
                    "\"\n\n| Kind | Part | Op | Tool | Line | X | Y | Z (file) | Depth (mm) | Detail |\n|---|---|---|---|---|---|---|---|---|---|\n";
    char b[512];
    int n = 0;
    for (auto& v : g.violations) {
        if (++n > 200) { s += "| … | | | | | | | | | " + std::to_string(g.violations.size() - 200) + " more |\n"; break; }
        const double fx = v.x - g.origin_shift.x, fy = v.y - g.origin_shift.y, fz = v.z - g.origin_shift.z;
        std::snprintf(b, sizeof b, "| %s | %s | %d | %s | %d | %.2f | %.2f | %.2f | %.3f | %s |\n", v.kind.c_str(), v.part.c_str(), v.toolpath,
                      v.tool < 0 ? "-" : ("T" + std::to_string(v.tool)).c_str(), v.line, fx, fy, fz, v.depth, v.detail.c_str());
        s += b;
    }
    for (auto& l : g.lint)
        if (l.sev == Sev::Error) s += "| lint | | | | " + std::to_string(l.line) + " | | | | | " + l.rule + ": " + l.msg + " |\n";
    return s + "\n";
}

namespace {
std::string g17(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}
// Engraving that follows the relief: every cutting move below the stock top is cut into pieces of at
// most `step` mm and each point is lowered by the height of the target surface under the tool (the same exact
// drop-cutter the relief finishing uses), so the groove keeps its depth below the relief: z = drop(x, y) + z_flat.
// Moves at or above the stock top (clearances, rapids) stay as they are; over the uncut stock top drop = 0.
}  // namespace
void project_onto_surface(OpPath& P, const MeshIndex& idx, const Tool& t, double step) {
    auto ctx = idx.make_ctx();
    auto surf = [&](double x, double y) {
        const double d = idx.drop(x, y, t, ctx);
        return std::isfinite(d) ? std::min(0.0, d) : 0.0;
    };
    auto grid = [](double v) { return std::round(v * 100) / 100; };          // the 0.01 mm output grid
    auto up = [](double z) { return std::ceil(z * 100 - 1e-6) / 100; };      // Z rounded up: never deeper than asked
    std::vector<PathPt> out;
    out.reserve(P.pts.size() * 2);
    double zmin = 0;
    // between two emitted points the straight move must not dip below (surface - depth): split where the chord
    // is more than `tol` below it at the quarter points, down to 0.02 mm pieces
    const double tol = 0.004;
    std::function<void(const PathPt&, const PathPt&, double, double, int)> refine = [&](const PathPt& a, const PathPt& b, double za, double zb, int depth) {
        const double len = std::hypot(b.x - a.x, b.y - a.y);
        bool split = false;
        if (len > 0.02 && depth < 12)
            for (double u : {0.25, 0.5, 0.75}) {
                const double x = a.x + (b.x - a.x) * u, y = a.y + (b.y - a.y) * u, zf = za + (zb - za) * u;
                const double want = surf(x, y) + zf, chord = a.z + (b.z - a.z) * u;
                if (chord < want - tol) { split = true; break; }
            }
        if (split) {
            PathPt m = b;
            m.x = grid((a.x + b.x) / 2);
            m.y = grid((a.y + b.y) / 2);
            const double zm = (za + zb) / 2;
            m.z = up(surf(m.x, m.y) + zm);
            refine(a, m, za, zm, depth + 1);
            refine(m, b, zm, zb, depth + 1);
            return;
        }
        out.push_back(b);
        zmin = std::min(zmin, b.z);
    };
    for (size_t i = 0; i < P.pts.size(); ++i) {
        const PathPt& b = P.pts[i];
        if (i == 0 || b.motion != 1 || (b.z >= 0 && P.pts[i - 1].z >= 0)) {
            PathPt q = b;
            if (q.motion == 1 && q.z < 0) q.z = up(surf(q.x, q.y) + q.z);
            out.push_back(q);
            zmin = std::min(zmin, q.z);
            continue;
        }
        const PathPt& a = P.pts[i - 1];
        const double len = std::hypot(b.x - a.x, b.y - a.y);
        const int n = std::max(1, (int)std::ceil(len / step));
        PathPt prev = out.back();
        double zprev = a.z;  // the flat (unprojected) Z at prev
        for (int k = 1; k <= n; ++k) {
            const double u = (double)k / n;
            PathPt q = b;
            q.x = grid(a.x + (b.x - a.x) * u);
            q.y = grid(a.y + (b.y - a.y) * u);
            const double zf = a.z + (b.z - a.z) * u;
            q.z = zf < 0 ? up(surf(q.x, q.y) + zf) : zf;
            if (zf < 0 && zprev < 0) refine(prev, q, zprev, zf, 0);
            else { out.push_back(q); zmin = std::min(zmin, q.z); }
            prev = out.back();
            zprev = zf;
        }
    }
    P.pts = std::move(out);
    P.zmin = zmin;
    P.notes.push_back("follows the relief surface: depth measured from the surface under the tool");
}
namespace {

std::string op_key(const Operation& o) {
    std::string k = std::to_string((int)o.type) + "|" + o.name + "|" + o.tool_id + "|" + std::to_string(o.tool_number);
    for (double v : {o.rpm, o.feed, o.plunge_feed, o.stepdown, o.stepover, o.stock_to_leave, o.scallop, o.sample_step, o.leave_tol,
                     o.angle, o.boundary_offset})
        k += "|" + g17(v);
    k += "|" + std::to_string((int)o.air) + std::to_string((int)o.on_reach_refuse) + "|" + o.preset_material;
    k += "|sp" + g17(o.speed_scallop) + (o.low_lifts ? "L" : "");
    if (is_2d(o.type)) {
        k += "|2d|" + std::to_string((int)o.side) + "|" + g17(o.depth) + "|" + std::to_string((int)o.climb) + "|" + std::to_string(o.tabs) + "|" +
             g17(o.tab_width) + "|" + g17(o.tab_height) + "|" + g17(o.peck) + "|" + g17(o.ramp_angle) + "|" + g17(o.chamfer_width) +
             (o.follow_surface ? "|fs" : "") + (o.type == OpType::Cutout ? "|fr" + g17(o.frame_min) + std::to_string((int)o.clear_edge) : std::string()) +
             (o.type == OpType::Thread ? "|th" + std::to_string(o.passes) + "," + g17(o.thread_fit) : std::string()) + "|s";
        for (int s : o.shapes) k += std::to_string(s) + ",";
    }
    return k;
}
}  // namespace

namespace {
// Speed Mode: the operations as Speed Mode plans them (Off: unchanged), with a note per changed operation
std::vector<Operation> speed_ops(const Job& job, std::vector<std::string>* notes, bool* any, double relief_depth = 0,
                                 std::vector<std::string>* holds = nullptr) {
    std::vector<Operation> out;
    *any = false;
    for (size_t i = 0; i < job.ops.size(); ++i) {
        const Operation& op = job.ops[i];
        const SpeedLevel lv = op_speed(job, op);
        if (lv == SpeedLevel::Off || op.type == OpType::Cutout || op.type == OpType::Thread) { out.push_back(op); continue; }  // a full-depth slot is never sped up
        // roughing stays at Normal when a later bit has a short flute
        const std::string hold = speed_rough_hold(job, i, relief_depth);
        if (!hold.empty()) {
            out.push_back(op);
            *any = true;
            if (notes) notes->push_back(op.name + ": " + hold);
            if (holds) holds->push_back(hold);
            continue;
        }
        *any = true;
        std::vector<std::string> n;
        Tool t;
        try { t = tool_from_library(job, op.tool_id, op.tool_number); } catch (...) { out.push_back(op); continue; }
        out.push_back(speed_adjust(op, t, lv, job.max_feed, &n));
        std::string line = op.name + " (" + speed_name(lv) + "): ";
        for (size_t i = 0; i < n.size(); ++i) line += (i ? "; " : "") + n[i];
        if (notes) notes->push_back(line);
    }
    return out;
}
// the job time as the guard's per-operation report counts it: G1 length / feed, G0 at the firmware's rapid limits
double estimate_seconds(const GCodeFile& g) {
    double s = 0;
    for (auto& m : g.moves) {
        if (m.fw || std::isnan(m.a.x) || std::isnan(m.b.x)) continue;
        if (m.motion == 0) s += rapid_seconds(m.a, m.b);
        else if (m.feed > 0) s += feed_seconds(m.a, m.b, m.feed);  // Z at most 600 mm/min
    }
    return s;
}
}  // namespace

FinePreview fine_preview(const Job& job, const PipelineResult& R, double wx0, double wy0, double wx1, double wy1, double res) {
    FinePreview F;
    const auto t0 = std::chrono::steady_clock::now();
    if (R.gcode.empty() || !R.guard_ran) { F.error = "Calculate the job first."; return F; }
    wx0 = std::max(0.0, wx0); wy0 = std::max(0.0, wy0); wx1 = std::min(job.L, wx1); wy1 = std::min(job.W, wy1);
    if (!(wx1 > wx0 + 4 * res) || !(wy1 > wy0 + 4 * res)) { F.error = "The area is outside the stock."; return F; }
    // the last finishing / detail pass decides the rows (direction, base spacing, where its lattice starts)
    const OpPath* fin = nullptr;
    for (auto& p : R.paths)
        if (p && p->op.type == OpType::Finishing) fin = p.get();
    if (!fin)
        for (auto& p : R.paths)
            if (p && is_finish(p->op.type)) fin = p.get();
    if (!fin || !(fin->stepover_used > 0)) { F.error = "No finishing pass in this job."; return F; }
    const ParseEnv env = guard_parse_env(R.guard_options);
    const GCodeFile g = parse_gcode(R.gcode, "preview.nc", &env);
    SimOptions so;
    so.res = res;
    so.step = res;
    so.wx0 = wx0; so.wy0 = wy0; so.wx1 = wx1; so.wy1 = wy1;
    const SimResult sr = simulate(g, R.guard.tools, R.guard.L, R.guard.W, R.guard.H, so);
    F.x0 = sr.x0; F.y0 = sr.y0; F.res = sr.res; F.nx = sr.nx; F.ny = sr.ny; F.z = sr.stock;
    F.pitch = fin->stepover_used;
    F.rows_along_x = fin->op.angle == 0;
    // the ridge per (period, column): rows along X -> periods along Y (and the reverse)
    const int N = std::max(3, (int)std::lround(F.pitch / res));
    const int M = 3 * N;
    auto at = [&](int u, int v) {  // u along the rows, v across
        return F.rows_along_x ? F.z[(size_t)v * F.nx + u] : F.z[(size_t)u * F.nx + v];
    };
    const int nu = F.rows_along_x ? F.nx : F.ny, nv = F.rows_along_x ? F.ny : F.nx;
    const double v0 = F.rows_along_x ? F.y0 : F.x0;
    const double lat = F.rows_along_x ? fin->start_y : fin->start_x;  // a row of the finishing pass
    // first period boundary: half a period before a lattice row
    double off = std::fmod(lat - F.pitch / 2 - v0, F.pitch);
    if (off < 0) off += F.pitch;
    std::vector<float> sl, fl;
    for (int c0 = (int)std::lround(off / res); c0 + N <= nv; c0 += N) {
        const int jc = c0 + N / 2;
        if (jc - M < 0 || jc + M >= nv) continue;
        for (int u = 1; u + 1 < nu; ++u) {
            const float a = at(u, jc - M), b = at(u, jc + M);
            if (a < -1e8f || b < -1e8f) continue;
            const double gv = (b - a) / (2.0 * M * res);
            double lo = 1e9, hi = -1e9, mean = 0;
            bool okp = true;
            for (int k = 0; k < N; ++k) {
                const float zz = at(u, c0 + k);
                if (zz < -1e8f) { okp = false; break; }
                const double e = zz - gv * (c0 + k - jc) * res;
                lo = std::min(lo, e); hi = std::max(hi, e);
                mean += zz;
            }
            if (!okp) continue;
            const float l2 = at(u - 1, jc), r2 = at(u + 1, jc);
            const double gu = (l2 < -1e8f || r2 < -1e8f) ? 0 : (r2 - l2) / (2 * res);
            const double tilt = std::atan(std::hypot(gu, gv)) * 180 / M_PI;
            (tilt >= 5 ? sl : fl).push_back((float)(hi - lo));
        }
    }
    auto stats = [](std::vector<float>& v, double& m, double& p99) {
        if (v.empty()) return;
        double s = 0;
        for (float x : v) s += x;
        m = s / v.size();
        const size_t k = (size_t)std::floor(0.99 * (v.size() - 1));
        std::nth_element(v.begin(), v.begin() + (long)k, v.end());
        p99 = v[k];
    };
    F.slope_n = (long long)sl.size();
    F.flat_n = (long long)fl.size();
    stats(sl, F.slope_mean, F.slope_p99);
    stats(fl, F.flat_mean, F.flat_p99);
    F.ok = true;
    F.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return F;
}

std::shared_ptr<const StockGrid> simulate_op(const Job& job, const OpPath& P, const StockGrid& from, size_t max_moves) {
    PostOptions po;
    po.no_routines = true;
    PostStats tmp;
    GCodeFile g1 = parse_gcode(post_z1(job, {P}, &tmp, nullptr, &po), "<chain>");
    Tool t = P.tool;
    t.number = P.op.tool_number;
    SimOptions so;
    so.initial = &from;
    so.max_moves = max_moves;
    return std::make_shared<const StockGrid>(stock_grid(simulate(g1, {t}, job.L, job.W, job.H, so)));
}

std::string hms(double sec) {
    const long long m = (long long)std::llround(sec / 60);
    char b[40];
    if (m >= 60) std::snprintf(b, sizeof b, "%lld h %lld m", m / 60, m % 60);
    else std::snprintf(b, sizeof b, "%lld m", m);
    return b;
}

EdgeBand wanted_edge_band(const Job& job) {
    EdgeBand B;
    const Operation* cut = nullptr;
    for (auto& o : job.ops)
        if (o.type == OpType::Cutout) cut = &o;
    const bool side = job.sp.side >= 0;  // one side of a two-sided part: always, down to its web
    if (((!cut || !cut->clear_edge) && !side) || !job.outside_stock_top || job.kind != "relief3d") return B;
    double w = 0, flute = 1e9;
    for (auto& o : job.ops) {
        if (is_2d(o.type)) continue;
        Tool t;
        try { t = tool_from_library(job, o.tool_id, o.tool_number); } catch (...) { return B; }
        if (o.type == OpType::Roughing) {  // wide enough that at least one row of it runs along every side
            const double so = op_speed(job, o) == SpeedLevel::Off ? o.stepover : std::max(o.stepover, 0.8 * 2 * t.R);
            const double lv = std::max(0.0, o.stock_to_leave) + (op_speed(job, o) == SpeedLevel::Off ? 0.0 : 0.3);
            w = std::max(w, 2 * (t.R + lv) + so + 0.15);
        } else {
            w = std::max(w, 2 * std::max(t.r_cut, t.shank_lim) + 0.4);
        }
        flute = std::min(flute, t.flute - 0.2);
    }
    if (side) {
        if (w > 0) { B.width = std::ceil(w * 10 - 1e-9) / 10; B.z = job.sp.trench_z; }
        return B;
    }
    const TabSizes ts = auto_tabs({cut->tabs, cut->tab_width, cut->tab_height}, job.H, 400, 3);
    const double depth = std::min(flute, job.H - ts.height - 0.3);
    if (!(w > 0) || !(depth > 0.2)) return B;
    B.width = std::ceil(w * 10 - 1e-9) / 10;
    B.z = -depth;
    return B;
}

void cutout_border_needed(const Job& job, double& bx, double& by) {
    bx = by = 0;
    for (auto& o : job.ops) {
        if (o.type != OpType::Cutout) continue;
        double d = 3.175;
        try { d = 2 * tool_from_library(job, o.tool_id, o.tool_number).R; } catch (...) {}
        d = std::max(d, wanted_edge_band(job).width);
        bx = std::max(bx, cutout_border(d, o.frame_min, job.handcut_x ? job.handcut_tol : 0));
        by = std::max(by, cutout_border(d, o.frame_min, job.handcut_y ? job.handcut_tol : 0));
    }
}

PipelineResult run_pipeline(const Job& job, int threads, const ProgressFn& progress, const std::string& nc_name, PipelineCache* cache,
                            bool run_guard) {
    if (job.kind == "rotary4") return run_rotary(job, threads, progress, nc_name, run_guard);  // its own planner and guard
    PipelineResult R;
    if (job.kind == "cnc3d") {  // two files: run_twosided calls this once per side
        R.verdict = "REFUSED";
        R.refusal = "A two-sided job makes one file per side.";
        return R;
    }
    auto T0 = std::chrono::steady_clock::now();
    auto say = [&](const std::string& m) {
        char b[32];
        std::snprintf(b, sizeof b, "[%6.1fs] ", std::chrono::duration<double>(std::chrono::steady_clock::now() - T0).count());
        R.log.push_back(b + m);
        if (progress) progress(R.log.back());
    };
    try {
        if (!job.machine_file.empty()) {
            auto probs = check_stock_on_bed(job.machine, job.L, job.W, job.stock_x, job.stock_y, job.bracket_on);
            if (!probs.empty()) {
                std::string msg = "Stock position on the bed refused:";
                for (auto& p : probs) msg += "\n- " + p;
                throw RefusedError(msg);
            }
            for (auto& op : job.ops)
                if (op.tool_number < 1 || op.tool_number > job.machine.max_tool_number)
                    throw RefusedError(op.name + ": tool number T" + std::to_string(op.tool_number) + " is outside T1..T" +
                                       std::to_string(job.machine.max_tool_number) + " (Makera's sender limit)");
        }
        for (size_t i = 0; i + 1 < job.ops.size(); ++i)  // 
            if (job.ops[i].type == OpType::Cutout)
                throw RefusedError(job.ops[i].name + " REFUSED: \"" + job.ops[i + 1].name + "\" would run after it, on a part that is already cut free. Move the cut-out "
                                   "to the end of the list.");
        std::vector<OpPath> ops;
        std::vector<OpPath> normal_ops;  // Speed Mode: the job at Normal (comparison only)
        std::vector<Allowed2D> allowed2d;
        std::shared_ptr<Scene> scp;
        std::shared_ptr<Design> dsp;
        std::string all_op_keys;
        if (job.kind == "cnc2d") {
            std::error_code ec;
            auto mt = std::filesystem::last_write_time(job.design, ec);
            const std::string dkey = "2d|" + job.design + "|" + std::to_string(ec ? 0 : (long long)mt.time_since_epoch().count()) + "|" +
                                     job.design_placement + "|" + g17(job.L) + "|" + g17(job.W) + "|" + g17(job.H);
            if (job.design_mem) {
                dsp = std::make_shared<Design>(*job.design_mem);
            } else if (cache && cache->design && cache->design_key == dkey) {
                dsp = cache->design;
            } else {
                dsp = std::make_shared<Design>(load_design(job.design));
                place_design(*dsp, job.L, job.W, job.design_placement);
                if (cache) {
                    cache->design_key = dkey;
                    cache->design = dsp;
                    cache->ops.clear();
                    cache->allowed2d.clear();
                }
            }
            R.design = dsp;
            for (auto& n : dsp->notes) say("design: " + n);
            const std::string job_key = dkey + "|" + g17(job.safe_z) + "|" + g17(job.start_z) + "|" + g17(job.max_feed) + "|" + job.tool_library +
                                        "|" + job.makera_library;
            std::map<std::string, std::shared_ptr<const OpPath>> used;
            std::map<std::string, std::shared_ptr<const std::vector<Allowed2D>>> used_a;
            if (cache) { cache->ops_reused = cache->ops_built = 0; cache->guard_reused = false; }
            bool any_speed = false;
            const std::vector<Operation> eff2 = speed_ops(job, &R.speed.notes, &any_speed);
            R.speed.on = any_speed;
            for (auto& op : eff2) {
                throw_if_cancelled();
                const std::string key = job_key + "#" + op_key(op);
                all_op_keys += "{" + op_key(op) + "}";
                if (cache) {
                    auto it = cache->ops.find(key);
                    auto ia = cache->allowed2d.find(key);
                    if (it != cache->ops.end() && ia != cache->allowed2d.end()) {
                        say(op.name + ": unchanged, reusing the last result");
                        ops.push_back(*it->second);
                        allowed2d.insert(allowed2d.end(), ia->second->begin(), ia->second->end());
                        used[key] = it->second;
                        used_a[key] = ia->second;
                        ++cache->ops_reused;
                        continue;
                    }
                }
                say(op.name + ": generating with " + op.tool_id);
                Tool t = tool_from_library(job, op.tool_id, op.tool_number);
                std::vector<Allowed2D> A;
                OpPath P2d = make_2d(job, op, t, *dsp, &A);
                char b[200];
                std::snprintf(b, sizeof b, "%s: %zu points, %d paths, %d depth levels, deepest Z %s", op.name.c_str(), P2d.pts.size(), P2d.rows,
                              P2d.levels, fmt2(P2d.zmin).c_str());
                say(b);
                for (auto& n : P2d.notes) say("  " + n);
                if (cache) {
                    used[key] = std::make_shared<const OpPath>(P2d);
                    used_a[key] = std::make_shared<const std::vector<Allowed2D>>(A);
                    ++cache->ops_built;
                }
                ops.push_back(std::move(P2d));
                allowed2d.insert(allowed2d.end(), A.begin(), A.end());
            }
            if (cache) {
                cache->ops = std::move(used);
                cache->allowed2d = std::move(used_a);
            }
        } else {
        // relief jobs may carry a design for their 2D operations (engrave, V-carve, cut-out, drill)
        std::string dkey;
        if (job.has_design()) {
            std::error_code ec;
            auto mt = std::filesystem::last_write_time(job.design, ec);
            dkey = "2d|" + job.design + "|" + std::to_string(ec ? 0 : (long long)mt.time_since_epoch().count()) + "|" + job.design_placement +
                   "|" + g17(job.L) + "|" + g17(job.W) + "|" + g17(job.H);
            if (cache && cache->design && cache->design_key == dkey) {
                dsp = cache->design;
            } else {
                dsp = std::make_shared<Design>(load_design(job.design));
                place_design(*dsp, job.L, job.W, job.design_placement);
                if (cache) {
                    cache->design_key = dkey;
                    cache->design = dsp;
                    cache->ops.clear();
                    cache->allowed2d.clear();
                }
            }
            R.design = dsp;
            for (auto& n : dsp->notes) say("design: " + n);
        }
        const EdgeBand want_band = wanted_edge_band(job);
        double frame_min = job.sp.side >= 0 ? job.sp.frame : 0;
        for (auto& o : job.ops)
            if (o.type == OpType::Cutout) frame_min = o.frame_min;
        const std::string band_key = want_band.on() ? "|eb" + g17(want_band.width) + "," + g17(want_band.z) + "," + g17(frame_min) + "," + g17(job.handcut_tol) +
                                                          std::to_string((int)job.handcut_x) + std::to_string((int)job.handcut_y) + std::to_string((int)job.origin.corner)
                                                    : std::string();
        const std::string scene_key = job.model + "|" + job.transform.key() + "|" + g17(job.L) + "|" + g17(job.W) + "|" + g17(job.H) + "|" + job.placement + "|" +
                                      std::to_string((int)job.outside_stock_top) + band_key;
        std::shared_ptr<MeshIndex> idxp;
        if (cache && cache->scene && cache->scene_key == scene_key) {
            scp = cache->scene;
            idxp = cache->index;
        } else {
            scp = std::make_shared<Scene>(build_scene(job.model, job.L, job.W, job.H, job.placement, job.outside_stock_top, job.transform));
            if (want_band.on()) {  // only where the frame of stock stays wide enough beside it
                double loss[4];
                handcut_loss(job, loss);
                const double need = want_band.width + frame_min - 1e-6;
                if (scp->fx0 - loss[0] >= need && scp->fy0 - loss[1] >= need && job.L - scp->fx1 - loss[2] >= need && job.W - scp->fy1 - loss[3] >= need)
                    apply_edge_band(*scp, {want_band.width, job.sp.side >= 0 ? want_band.z : std::max(want_band.z, scp->model.bmin.z), job.sp.side >= 0});
                else if (job.sp.side >= 0) throw RefusedError("REFUSED: not enough stock beside the part for the trench round it (step 1, Fit to model).");
            }
            idxp = std::make_shared<MeshIndex>(scp->target, 1.0);
            if (cache) {
                cache->scene_key = scene_key;
                cache->scene = scp;
                cache->index = idxp;
                cache->after.clear();
                cache->target_grid.reset();
                cache->ops.clear();
            }
        }
        const Scene& sc = *scp;
        const MeshIndex& idx = *idxp;
        R.dx = sc.dx; R.dy = sc.dy; R.dz = sc.dz;
        for (auto& n : sc.notes) say("scene: " + n);
        // everything in the job that the toolpaths depend on, besides the operations themselves
        const std::string job_key = scene_key + "|" + g17(job.safe_z) + "|" + g17(job.start_z) + "|" + g17(job.max_feed) + "|" +
                                    job.tool_library + "|" + job.makera_library + "|" + job.library_fingerprint + "|" + dkey;
        std::map<std::string, std::shared_ptr<const OpPath>> used;
        std::map<std::string, std::shared_ptr<const std::vector<Allowed2D>>> used_a;
        std::map<std::string, std::shared_ptr<const StockGrid>> used_after;
        if (cache) { cache->ops_reused = cache->ops_built = 0; cache->guard_reused = false; }
        // one stock chain. Every operation is simulated on its own, in job order, on the stock the operations before
        // it left; a relief pass is PLANNED on that stock (no air cutting, low lifts) and a finishing pass adds rest pre-passes
        // where it stands deeper than one bite. The keys include every operation before (reorder / disable / edit = re-plan).
        auto sim_on = [&](const OpPath& P, const StockGrid& from) { return simulate_op(job, P, from); };
        // one pass over a list of operations (the job's, or the job's as Speed Mode plans them); `main` = the file being made
        auto gen = [&](const std::vector<Operation>& list, std::vector<OpPath>& ops, std::vector<Allowed2D>& allowed2d, bool main) {
        auto say_m = [&](const std::string& m) { say(main ? m : "  (Normal, for the comparison) " + m); };
        std::string prev_keys;
        std::shared_ptr<const StockGrid> cur = std::make_shared<const StockGrid>(fresh_stock(job.L, job.W));
        if (main) { R.chain.clear(); R.paths.clear(); R.path_op.clear(); R.skipped.clear(); R.chain.push_back(cur); }
        int op_index = -1;
        for (auto& op : list) {
            ++op_index;
            throw_if_cancelled();
            // 2D operations are planned from the design alone; relief passes on the chain (their key holds every op before)
            const std::string key = job_key + (op.type == OpType::Cutout ? "|hc" + g17(job.handcut_tol) + std::to_string((int)job.handcut_x) + std::to_string((int)job.handcut_y) + std::to_string((int)job.origin.corner) + (job.sp.through > 0 ? "|th" + g17(job.sp.through) + "," + g17(job.sp.over) : std::string()) : std::string()) +
                                    "#" + op_key(op) + (is_2d(op.type) ? std::string() : "#prev:" + prev_keys) + "|ch" + (op.chain ? "1" : "0") +
                                    "|rt" + g17(op.rest_tol);
            prev_keys += "{" + op_key(op) + "|" + std::to_string((int)op.chain) + g17(op.rest_tol) + "}";
            auto finish_op = [&](std::shared_ptr<const OpPath> pp, std::shared_ptr<const StockGrid> after) {
                if (pp->empty) {
                    if (main) R.skipped.push_back(op.name + ": nothing left to cut on the stock the earlier passes leave (not in the file)");
                    return;
                }
                if (main) {
                    if (is_2d(op.type)) R.design_toolpaths.insert((int)ops.size() + 1);
                    if (op.type == OpType::Cutout) R.cutout_toolpaths.insert((int)ops.size() + 1);
                    if (op.follow_surface) R.surface_toolpaths.insert((int)ops.size() + 1);
                    R.paths.push_back(pp);
                    R.path_op.push_back(op_index);
                    R.chain.push_back(after);
                }
                ops.push_back(*pp);
                cur = after;
            };
            if (cache) {
                auto it = cache->ops.find(key);
                auto ia = cache->allowed2d.find(key);
                auto ib = cache->after.find(key);
                if (it != cache->ops.end() && ib != cache->after.end() && (!is_2d(op.type) || ia != cache->allowed2d.end())) {
                    say_m(op.name + ": unchanged, reusing the last result");
                    used[key] = it->second;
                    used_after[key] = ib->second;
                    if (is_2d(op.type)) {
                        allowed2d.insert(allowed2d.end(), ia->second->begin(), ia->second->end());
                        used_a[key] = ia->second;
                    }
                    ++cache->ops_reused;
                    finish_op(it->second, ib->second);
                    continue;
                }
            }
            say_m(op.name + ": generating with " + op.tool_id);
            Tool t = tool_from_library(job, op.tool_id, op.tool_number);
            if (is_2d(op.type)) {
                if (!dsp && op.type != OpType::Cutout) throw RefusedError(op.name + ": a 2D operation needs a design (SVG or DXF) on the relief job");
                std::vector<Allowed2D> A;
                OpPath P2d;
                if (op.type == OpType::Cutout) {
                    const MeshIndex mi(sc.model, 1.0);
                    P2d = make_cutout(job, op, t, sc.model, mi, &A, sc.band, want_band.width);
                } else P2d = make_2d(job, op, t, *dsp, &A);
                if (op.follow_surface) project_onto_surface(P2d, idx, t, 0.2);
                if (P2d.marks.empty() && !P2d.pts.empty()) P2d.marks.push_back({0, 3, 1});
                char b2[200];
                std::snprintf(b2, sizeof b2, "%s: %zu points, %d paths, %d depth levels, deepest Z %s", op.name.c_str(), P2d.pts.size(), P2d.rows,
                              P2d.levels, fmt2(P2d.zmin).c_str());
                say_m(b2);
                for (auto& n : P2d.notes) say_m("  " + n);
                auto pp = std::make_shared<const OpPath>(std::move(P2d));
                auto after = sim_on(*pp, *cur);
                if (cache) {
                    used[key] = pp;
                    used_a[key] = std::make_shared<const std::vector<Allowed2D>>(A);
                    used_after[key] = after;
                    ++cache->ops_built;
                }
                allowed2d.insert(allowed2d.end(), A.begin(), A.end());
                finish_op(pp, after);
                continue;
            }
            const StockGrid* before = op.chain ? cur.get() : nullptr;
            OpPath P = op.type == OpType::Roughing ? make_roughing(job, op, t, sc, idx, threads, before)
                                                  : make_finishing(job, op, t, sc, idx, threads, before);
            if (is_finish(op.type) && !ops.empty() && !P.empty) {
                // the stock left by the previous ops -> rest pre-passes where it is deeper than one bite
                int nl = add_rest_passes(job, P, *cur, 1.0);
                if (nl) say_m(op.name + ": added " + std::to_string(nl) + " rest pre-pass level(s)");
            }
            if (P.marks.empty() && !P.pts.empty()) P.marks.push_back({0, 3, 1});
            char b[200];
            std::snprintf(b, sizeof b, "%s: %zu points, %d rows%s, deepest Z %s", op.name.c_str(), P.pts.size(), P.rows,
                          P.levels ? (", " + std::to_string(P.levels) + " levels").c_str() : "", fmt2(P.zmin).c_str());
            say_m(P.empty ? op.name + ": nothing left to cut" : std::string(b));
            for (auto& n : P.notes) say_m("  " + n);
            auto pp = std::make_shared<const OpPath>(std::move(P));
            auto after = pp->empty ? cur : sim_on(*pp, *cur);
            if (cache) {
                used[key] = pp;
                used_after[key] = after;
                ++cache->ops_built;
            }
            finish_op(pp, after);
        }
        return prev_keys;
        };
        bool any_speed = false;
        // the relief's depth below the stock top (the whole stock when the border is cut to the floor)
        const double relief_depth = scp ? (job.outside_stock_top ? std::max(0.0, -scp->model.bmin.z) : job.H) : job.H;
        const std::vector<Operation> eff = speed_ops(job, &R.speed.notes, &any_speed, relief_depth, &R.speed.holds);
        R.speed.on = any_speed;
        for (auto& n : R.speed.notes) say("Speed Mode: " + n);
        all_op_keys = gen(eff, ops, allowed2d, true);
        // the same job at Normal, for the time and accuracy comparison (cached like any other toolpath)
        if (any_speed && run_guard) {
            std::vector<Allowed2D> na;
            gen(job.ops, normal_ops, na, false);
        }
        if (!R.cutout_toolpaths.empty()) {  // is the edge of the part carved down to the model?
            const MeshIndex mi(sc.model, 1.0);
            R.outline = std::make_shared<const MPoly>(model_outline(sc.model, mi));
            R.edge = edge_leftover(*R.chain.back(), mi, *R.outline);
        }
        if (cache) {
            cache->ops = std::move(used);
            cache->allowed2d = std::move(used_a);
            cache->after = std::move(used_after);
        }
        if (ops.empty()) throw RefusedError("nothing to cut: every operation found its area already cut by the ones before it");
        // detail still missed after each pass (material above the target by more than the detail tolerance)
        {
            double tol = 0.05;
            for (auto& op : job.ops)
                if (op.type == OpType::Detail) tol = op_rest_tol(op);
            R.missed_tol = tol;
            const double g = 0.25;
            const int gx = (int)std::floor(job.L / g), gy = (int)std::floor(job.W / g);
            std::shared_ptr<const std::vector<float>> tg = cache && cache->target_grid && cache->target_grid->size() == (size_t)gx * gy &&
                                                                   cache->scene_key == scene_key ? cache->target_grid : nullptr;
            if (!tg) {
                auto v = std::make_shared<std::vector<float>>((size_t)gx * gy, -1e9f);
                MeshIndex midx(sc.model, 1.0);
                Tool pin;
                pin.kind = ToolKind::Flat;
                pin.R = 0.01;
                pin.flute = 1;
                pin.finalize();
                auto c = idx.make_ctx();
                auto mc = midx.make_ctx();
                for (int j = 0; j < gy; ++j)
                    for (int i = 0; i < gx; ++i) {
                        const double x = (i + 0.5) * g, y = (j + 0.5) * g;
                        if (!midx.covered(x, y, mc)) continue;
                        const double z = idx.drop(x, y, pin, c);
                        if (std::isfinite(z)) (*v)[(size_t)j * gx + i] = (float)z;
                    }
                tg = v;
                if (cache) cache->target_grid = tg;
            }
            auto missed = [&](const StockGrid& s) {
                long long n = 0, over = 0;
                for (int j = 0; j < gy; ++j)
                    for (int i = 0; i < gx; ++i) {
                        const float t = (*tg)[(size_t)j * gx + i];
                        if (t < -1e8f) continue;
                        const float v = s.at((i + 0.5) * g, (j + 0.5) * g, -1e9f);
                        if (v < -1e8f) continue;
                        ++n;
                        over += v - t > tol;
                    }
                return n ? (double)over / n : 0.0;
            };
            R.missed_after.clear();
            for (size_t k = 1; k < R.chain.size(); ++k) R.missed_after.push_back(missed(*R.chain[k]));
            R.detail_path = -1;
            for (size_t k = 0; k < R.paths.size(); ++k)
                if (R.paths[k]->op.type == OpType::Detail) R.detail_path = (int)k;
            R.detail_nx = gx;
            R.detail_ny = gy;
            R.detail_res = g;
            R.detail_map.assign((size_t)gx * gy, 0.f);
            long long nm = 0, ncut = 0;
            const StockGrid& fin = *R.chain.back();
            for (int j = 0; j < gy; ++j)
                for (int i = 0; i < gx; ++i) {
                    const float t = (*tg)[(size_t)j * gx + i];
                    if (t < -1e8f) continue;
                    ++nm;
                    const double x = (i + 0.5) * g, y = (j + 0.5) * g;
                    const float v = fin.at(x, y, -1e9f);
                    float m = 0.f;
                    if (R.detail_path >= 0) {
                        const float a = R.chain[(size_t)R.detail_path]->at(x, y, -1e9f), b = R.chain[(size_t)R.detail_path + 1]->at(x, y, -1e9f);
                        if (a > -1e8f && b > -1e8f && a - b > 0.01f) { m = -1.f; ++ncut; }
                    }
                    if (v > -1e8f && v - t > tol) m = 1.f;
                    R.detail_map[(size_t)j * gx + i] = m;
                }
            R.detail_cut_frac = nm ? (double)ncut / nm : 0;
            for (auto& sk : R.skipped) say(sk);
        }
        }  // relief
        throw_if_cancelled();
        for (auto& P : ops) R.op_names.push_back(P.op.name);
        if (R.paths.empty() && !ops.empty()) {  // 2D jobs: the stock chain for partial and resume files
            auto cur = std::make_shared<const StockGrid>(fresh_stock(job.L, job.W));
            R.chain.assign(1, cur);
            for (size_t i = 0; i < ops.size(); ++i) {
                throw_if_cancelled();
                R.paths.push_back(std::make_shared<const OpPath>(ops[i]));
                R.path_op.push_back((int)i);
                cur = simulate_op(job, ops[i], *cur);
                R.chain.push_back(cur);
            }
        }
        R.gcode = post_z1(job, ops, &R.stats, &R.routines);
        for (auto& w : R.routines.warnings) say("routines: " + w);
        if (R.routines.area_known) {
            say(R.routines.area_line);
            // a job out of the machine's reach is refused by the guard, which names the moves, Makera's Auto Z point
            // and its margin-scan outline (no early refusal here, so the reasons are all listed)
        }
        {
            char b[120];
            std::snprintf(b, sizeof b, "posted %lld lines, cutting time %.0f min", R.stats.lines, R.stats.cut_seconds / 60);
            say(b);
        }
        if (!run_guard) {
            R.verdict = "NOT CHECKED";
            say("toolpaths ready (safety check not run)");
            return R;
        }
        GuardOptions go;
        go.gcode = nc_name;
        go.gcode_text = R.gcode;
        go.library = job.tool_library;
        go.library_json = job.library;  // the effective library (measured data + the user's edits)
        // Makera's entries after ours, so the guard finds a Makera bit's shoulder length (the assumed stick-out);
        // our measured / edited entries come first and win the lookup
        if (job.makera.t == Json::T::Obj)
            if (const Json* mk = job.makera.get("tools"))
                for (auto& kv : go.library_json.obj)
                    if (kv.first == "tools" && kv.second.t == Json::T::Arr) kv.second.arr.insert(kv.second.arr.end(), mk->arr.begin(), mk->arr.end());
        if (scp) {
            go.model = job.model;
            char pl[96];
            std::snprintf(pl, sizeof pl, "%.6f,%.6f,%.6f", scp->dx, scp->dy, scp->dz);
            go.placement = pl;
            go.model_transform = job.transform;
            go.model_transform.ox = go.model_transform.oy = 0;  // the explicit placement already includes the offset
            if (job.sp.side >= 0) go.edge_band = {scp->band, scp->band_z, true};
            go.under = job.sp.under;
            if (!R.design_toolpaths.empty()) {
                go.design_check = true;
                go.design_allowed = allowed2d;
                go.design_toolpaths = R.design_toolpaths;
                go.surface_toolpaths = R.surface_toolpaths;
                go.cutout_toolpaths = R.cutout_toolpaths;
                go.edge_band = {scp->band, scp->band_z, job.sp.side >= 0};
            }
        } else {
            go.design_check = true;
            go.design_allowed = allowed2d;
        }
        for (size_t i = 0; i < R.op_names.size(); ++i) go.op_names[(int)i + 1] = R.op_names[i];
        go.probe_tip = job.routines.probe_tip;
        go.clamps = job.clamps;
        go.outside = job.outside_stock_top ? Outside::StockTop : Outside::Floor;
        go.threads = threads;
        go.max_list = 30;
        if (!job.machine_file.empty()) {
            go.use_machine = true;
            go.machine = job.machine;
            go.stock_x = job.stock_x;
            go.stock_y = job.stock_y;
            if (job.bracket_on)  // the L-bracket is a keep-out like the sensor (its own small clearance: the stock is against it)
                for (auto& k : bracket_keepouts(job.machine.bracket)) go.machine.keepouts.push_back(k);
            // reach, with the placement's tolerance
            go.against_bracket = job.against_bracket();
            go.reach_tol = reach_tol(job.machine, go.against_bracket);
            go.stock_outline_error = job.reach_stock_error;
            // placement certainty; by eye the reach problems are a warning card, exact ones stay errors
            go.cert = job.place_cert();
            job_stock_position(job, go.stock_x, go.stock_y);
            go.reach_tol = job_reach_tol(job);
            go.reach_soft = job.reach_warn && go.cert == PlaceCert::Eye;
        }
        std::string gkey = std::to_string(std::hash<std::string>{}(R.gcode)) + "|" + std::to_string(R.gcode.size()) + "|" + go.model + "|" +
                           go.library + "|" + job.library_fingerprint + "|" + go.placement + "|" + std::to_string((int)go.outside) + "|" + std::to_string((int)go.use_machine) +
                           "|" + g17(go.stock_x) + "|" + g17(go.stock_y) + "|" + g17(go.machine.clearance);
        gkey += "|xf:" + go.model_transform.key() + "|eb" + g17(go.edge_band.width) + "," + g17(go.edge_band.z);
        if (!scp || !R.design_toolpaths.empty()) gkey += "|2d:" + (cache ? cache->design_key : job.design) + all_op_keys;
        if (go.under) gkey += "|un" + job.sp.under_key;
        for (int tp : go.surface_toolpaths) gkey += "|fs" + std::to_string(tp);
        for (auto& k : go.clamps)
            gkey += "|c" + g17(k.x0) + "," + g17(k.x1) + "," + g17(k.y0) + "," + g17(k.y1) + "," + g17(k.z_top);
        gkey += "|tip" + g17(go.probe_tip) + "|" + g17(go.machine.sensor_x) + "," + g17(go.machine.sensor_y) + "," + g17(go.machine.z_travel) +
                "," + std::to_string(go.machine.bed_x) + "," + std::to_string(go.machine.bed_y);
        for (auto& k : go.machine.keepouts)
            gkey += "|" + g17(k.x0) + "," + g17(k.x1) + "," + g17(k.y0) + "," + g17(k.y1) + "," + g17(k.z_top) + "," + std::to_string((int)k.measured) +
                    "," + g17(k.clearance);
        {  // reach
            const Reach& rq = go.machine.reach;
            gkey += "|rch" + g17(rq.x_min) + "," + g17(rq.y_min) + "," + g17(rq.x_max) + "," + g17(rq.y_max) + "," + g17(go.reach_tol) + "," +
                    std::to_string((int)go.stock_outline_error) + std::to_string((int)go.app_checks) + "," + g17(rq.x_rate) + "," + g17(rq.y_rate) +
                    "," + g17(rq.z_rate) + "|c" + std::to_string((int)go.cert) + (go.reach_soft ? "s" : "h") + g17(go.autoz_off_x) +
                    g17(go.autoz_off_y) + std::to_string((int)go.autoz_centre) + std::to_string((int)go.autoz_corner);
        }
        gkey += "|anc" + g17(go.machine.bracket.anchor_mx) + "," + g17(go.machine.bracket.anchor_my) + "," + g17(go.machine.bracket.ix()) + "," +
                g17(go.machine.bracket.iy());
        if (cache && cache->guard && cache->guard_key == gkey) {
            say("guard: G-code unchanged, reusing the last check");
            R.guard = *cache->guard;
            cache->guard_reused = true;
        } else {
            say(scp ? "guard: checking (exact gouge check + stock simulation)" : "guard: checking (design areas + stock simulation)");
            R.guard = z1::run_guard(go);
            throw_if_cancelled();
            if (cache) {
                cache->guard_key = gkey;
                cache->guard = std::make_shared<const GuardReport>(R.guard);
            }
        }
        R.guard_ran = true;
        R.guard_options = go;
        R.guard_options.gcode_text.clear();
        say("guard: " + R.guard.verdict);
        R.verdict = R.guard.verdict;
        if (R.verdict == "FAIL") R.refusal = text_summary(R.guard, go);
        // what Fit it in would do (only offered for a board placed by eye that is short)
        if (R.guard.reach.ran && R.guard.reach.short_any()) {
            FitInput fi;
            fi.v = R.guard.reach;
            fi.L = job.L;
            fi.W = job.W;
            if (scp && job.kind == "relief3d" && !job.has_design() &&
                (job.placement == "top" || job.placement == "makera" || job.placement == "floor")) {
                fi.model_x0 = scp->fx0; fi.model_y0 = scp->fy0; fi.model_x1 = scp->fx1; fi.model_y1 = scp->fy1;
                fi.model_movable = true;
            }
            for (auto& P : ops) fi.bit_r = std::max(fi.bit_r, std::max(P.tool.R, P.tool.r_cut));
            if (job.handcut_tol > 0) {  // the sides a shorter hand-cut board loses (as the hand-cut check models it)
                const int cx = corner_sx(job.origin.corner), cy = corner_sy(job.origin.corner);
                const double tx = job.handcut_x ? job.handcut_tol : 0, ty = job.handcut_y ? job.handcut_tol : 0;
                fi.hc[0] = cx < 0 ? tx : cx > 0 ? 0 : tx / 2;
                fi.hc[2] = cx > 0 ? tx : cx < 0 ? 0 : tx / 2;
                fi.hc[1] = cy < 0 ? ty : cy > 0 ? 0 : ty / 2;
                fi.hc[3] = cy > 0 ? ty : cy < 0 ? 0 : ty / 2;
            }
            fi.stock_x = job.stock_x;
            fi.stock_y = job.stock_y;
            fi.stock_movable = job.place_cert() == PlaceCert::Eye;
            fi.machine = &job.machine;
            fi.bracket_on = job.bracket_on;
            R.fit = plan_fit(fi);
            say("reach: " + R.guard.reach.headline + (R.fit.possible ? " Fit it in: " + R.fit.sentence : " " + R.fit.why_not) +
                (R.fit.alt_possible ? " Or: " + R.fit.alt_sentence : std::string()));
        }
        R.collar_warnings = collar_warnings(ops, 3.0, R.chain.size() == ops.size() + 1 ? &R.chain : nullptr);
        // hand-cut stock up to +-tol mm per axis (relief jobs)
        if (scp && job.handcut_tol > 0 && R.guard.sim.nx > 0) {
            say("hand-cut check: stock " + fmt2(job.handcut_tol) + " mm smaller and larger");
            const ParseEnv env = guard_parse_env(go);
            go.gcode_text = R.gcode;
            const GCodeFile g = parse_gcode(R.gcode, nc_name, &env);
            R.handcut.ran = true;
            R.handcut.tol = job.handcut_tol;
            const std::string axes_word = job.handcut_x && job.handcut_y ? std::string() : job.handcut_y ? std::string(" (length only: the width is a factory edge)") : std::string(" (width only)");
            for (double d : {-job.handcut_tol, job.handcut_tol}) {
                throw_if_cancelled();
                auto p = handcut_variant(job, g, R.guard.tools, R.guard.sim, job.handcut_x ? d : 0.0, job.handcut_y ? d : 0.0, scp.get());
                R.handcut.problems.insert(R.handcut.problems.end(), p.begin(), p.end());
            }
            R.handcut.safe = R.handcut.problems.empty();
            R.handcut.line = R.handcut.safe ? "Safe for hand-cut stock +-" + fmt2(job.handcut_tol) + " mm" + axes_word
                                             : "NOT safe for hand-cut stock +-" + fmt2(job.handcut_tol) + " mm" + axes_word + ": " +
                                                   std::to_string(R.handcut.problems.size()) + " problem(s)";
            say("hand-cut check: " + R.handcut.line);
        }
        // Speed Mode against Normal: time, accuracy (final stock difference over the model), collisions
        if (R.speed.on && R.guard.sim.nx > 0) {
            const ParseEnv env = guard_parse_env(go);
            const GCodeFile gs = parse_gcode(R.gcode, nc_name, &env);
            R.speed.t_speed = estimate_seconds(gs);
            if (!normal_ops.empty()) {
                say("Speed Mode: simulating the Normal job for the comparison");
                PostStats nst;
                // the comparison file is the job at Off: its banner and feeds say so (it carried the job's
                // Speed Mode banner)
                std::vector<OpPath> off_ops = normal_ops;
                for (auto& P : off_ops) P.op.speed = 0;
                R.speed.gcode_normal = post_z1(job, off_ops, &nst);
                // the time change per pass (cut time: G1 length / feed), so a pass that gets slower is not hidden
                // in the job total
                R.speed.pass_lines.clear();
                if (nst.op_cut_seconds.size() == R.stats.op_cut_seconds.size())
                    for (size_t k = 0; k < ops.size() && k < nst.op_cut_seconds.size(); ++k) {
                        const double a = nst.op_cut_seconds[k], c = R.stats.op_cut_seconds[k];
                        if (!(a > 0)) continue;
                        char pb[200];
                        std::snprintf(pb, sizeof pb, "%s %+.0f %% (%s -> %s)", ops[k].op.name.c_str(), (c / a - 1) * 100, hms(a).c_str(), hms(c).c_str());
                        R.speed.pass_lines.push_back(pb);
                        R.speed.pass_change.push_back(c / a - 1);
                    }
                const GCodeFile gn = parse_gcode(R.speed.gcode_normal, "normal.nc", &env);
                R.speed.t_normal = estimate_seconds(gn);
                SimOptions so;
                const SimResult sn = simulate(gn, R.guard.tools, R.guard.L, R.guard.W, R.guard.H, so);
                const SimResult& ss = R.guard.sim;
                R.speed.normal_hits = (int)sn.hits.size();
                R.speed.speed_hits = (int)ss.hits.size();
                if (sn.nx == ss.nx && sn.ny == ss.ny) {
                    // extra material left by Speed Mode, measured across the surface: from each point of the Speed surface to the
                    // nearest point of the Normal surface (cells within 1.5 mm), never more than the vertical difference. A vertical
                    // z-map difference alone reads a thin skin on a near-vertical wall as millimetres.
                    R.speed.nx = ss.nx; R.speed.ny = ss.ny; R.speed.x0 = ss.x0; R.speed.y0 = ss.y0; R.speed.res = ss.res;
                    R.speed.diff.assign(ss.stock.size(), 0.f);
                    const int nx = ss.nx, ny = ss.ny;
                    const double res = ss.res, cap = 1.5;
                    const int rr = (int)std::ceil(cap / res);
                    struct Off { int di, dj; double d; };
                    std::vector<Off> offs;
                    for (int dj = -rr; dj <= rr; ++dj)
                        for (int di = -rr; di <= rr; ++di) {
                            const double d = std::hypot(di, dj) * res;
                            if (d > 0 && d <= cap) offs.push_back({di, dj, d});
                        }
                    std::sort(offs.begin(), offs.end(), [](const Off& a, const Off& b) { return a.d < b.d; });
                    double mx = 0, sum = 0, vmax = 0, mn = 0;
                    long long n = 0;
                    const double fx0 = scp->fx0, fx1 = scp->fx1, fy0 = scp->fy0, fy1 = scp->fy1;
                    for (int j = 0; j < ny; ++j)
                        for (int i = 0; i < nx; ++i) {
                            const double x = ss.x0 + (i + 0.5) * res, y = ss.y0 + (j + 0.5) * res;
                            if (x < fx0 || x > fx1 || y < fy0 || y > fy1) continue;
                            const size_t k = (size_t)j * nx + i;
                            if (ss.stock[k] < -1e8f || sn.stock[k] < -1e8f) continue;
                            const double zs = ss.stock[k], dz = zs - (double)sn.stock[k];
                            vmax = std::max(vmax, dz);
                            mn = std::min(mn, dz);
                            ++n;
                            double t = std::max(0.0, dz);
                            for (auto& o : offs) {
                                if (o.d >= t) break;
                                const int ii = i + o.di, jj = j + o.dj;
                                if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                                const float zn = sn.stock[(size_t)jj * nx + ii];
                                if (zn < -1e8f) continue;
                                const double up = std::max(0.0, zs - (double)zn);
                                t = std::min(t, std::sqrt(o.d * o.d + up * up));
                            }
                            R.speed.diff[k] = (float)t;
                            mx = std::max(mx, t);
                            sum += t;
                        }
                    R.speed.acc_max = mx;
                    R.speed.acc_vmax = vmax;
                    R.speed.acc_min = mn;
                    R.speed.acc_mean = n ? sum / n : 0;
                }
            }
            SpeedLevel top = SpeedLevel::Off;
            for (auto& op : job.ops) top = std::max(top, op_speed(job, op));
            R.speed.level = (int)top;
            const SpeedBudget bud = speed_budget(top);
            R.speed.budget = bud.extra;  // the map shows extra material left: the level's walls / floors budget
            char b[300];
            if (R.speed.t_normal > 0) {
                std::snprintf(b, sizeof b, "%s -> %s, %+.0f %%", hms(R.speed.t_normal).c_str(), hms(R.speed.t_speed).c_str(),
                              (R.speed.t_speed / R.speed.t_normal - 1) * 100);
                R.speed.time_line = b;
                std::snprintf(b, sizeof b, "Accuracy vs Normal: up to %s mm more material (mean %s mm, measured across the surface) over the model; "
                              "budget %s mm%s", std::to_string(R.speed.acc_max).substr(0, 5).c_str(), std::to_string(R.speed.acc_mean).substr(0, 5).c_str(),
                              fmt2(R.speed.budget).c_str(), R.speed.acc_max <= R.speed.budget + 1e-9 ? " (within)" : " (OVER)");
                R.speed.acc_line = b;
                say("Speed Mode: time " + R.speed.time_line + "; " + R.speed.acc_line);
            }
        }
        // also for FAIL: an export with the refusal overridden needs a setup sheet
        makera_app_steps(job, R.guard, false, &R.makera_steps);
        R.setup_sheet = setup_sheet(job, scp.get(), dsp.get(), ops, R.stats, R.guard, nc_name, R.routines, R.handcut, R.collar_warnings, R.speed,
                                    R.chain.size() == ops.size() + 1 ? local_depths(ops, R.chain) : std::map<int, double>{});
        if (!R.cutout_toolpaths.empty()) {  // 
            const std::string sec = cutout_sheet(job, ops, R.guard, R.edge);
            const size_t at = R.setup_sheet.find("\n## Operations\n");
            if (at != std::string::npos) R.setup_sheet.insert(at, sec);
            else R.setup_sheet += sec;
        }
        if (const std::string sec = thread_sheet(R.guard); !sec.empty()) {
            const size_t at = R.setup_sheet.find("\n## Operations\n");
            if (at != std::string::npos) R.setup_sheet.insert(at, sec);
            else R.setup_sheet += sec;
        }
        if (!R.missed_after.empty()) {  // 
            std::string d = "\n## Detail\n\n";
            char b[300];
            for (size_t k = 0; k < R.paths.size() && k < R.missed_after.size(); ++k) {
                const auto& op = R.paths[k]->op;
                if (!is_finish(op.type)) continue;
                std::snprintf(b, sizeof b, "- After T%d %s: detail missed in **%.1f %%** of the relief (more than %s mm left)\n", op.tool_number,
                              op.name.c_str(), 100 * R.missed_after[k], fmt2(R.missed_tol).c_str());
                d += b;
            }
            if (R.detail_path >= 0) {
                std::snprintf(b, sizeof b, "- The detail pass cut %.1f %% of the relief.\n", 100 * R.detail_cut_frac);
                d += b;
            }
            for (auto& sk : R.skipped) d += "- " + sk + "\n";
            R.setup_sheet += d;
        }
    } catch (const CancelledError&) {
        R.verdict = "CANCELLED";
        R.refusal = "Calculation cancelled.";
        R.gcode.clear();
        R.guard_ran = false;
        say("cancelled");
    } catch (const RefusedError& e) {
        R.verdict = "REFUSED";
        R.refusal = e.what();
        R.gcode.clear();
        say("REFUSED");
    }
    return R;
}

std::vector<ToolChoice> list_tools(const Job& job) {
    std::vector<ToolChoice> out;
    std::set<std::string> measured_ids;
    auto add_from = [&](const Json& lib, bool is_measured) {
        const Json* arr = lib.get("tools");
        if (!arr) return;
        for (auto& e : arr->arr) {
            ToolChoice c;
            const Json* v;
            c.id = (v = e.get("id")) ? v->str_or("") : "";
            c.name = (v = e.get("name")) ? v->str_or(c.id) : c.id;
            c.type = (v = e.get("type")) ? v->str_or("") : "";
            c.metal = (v = e.get("metal")) && v->t == Json::T::Bool && v->b;
            auto numv = [&](const char* k) { const Json* x = e.get(k); return x && x->t == Json::T::Num ? x->num : 0.0; };
            c.tip = numv("tip_diameter");
            c.angle = numv("included_angle_deg");
            c.flute = numv("cutting_length");
            c.diameter = (c.type == "vbit" || c.type == "chamfer") ? (numv("max_diameter") > 0 ? numv("max_diameter") : numv("shank_diameter"))
                                                                    : (c.tip > 0 ? c.tip : numv("shank_diameter"));
            const Json* so = e.get("stickout");
            const Json* ex = e.get("stickout_example");  // an example value shipped with Burin: not your measurement
            c.measured = so && so->t == Json::T::Num && !(ex && ex->t == Json::T::Bool && ex->b);
            if (const Json* ps = e.get("presets"))
                for (auto& kv : ps->obj) c.materials.push_back(kv.first);
            c.shank = numv("shank_diameter");
            c.shoulder = numv("shoulder_length");
            c.corner = numv("corner_radius");
            c.max_diameter = numv("max_diameter");
            if (so && so->t == Json::T::Num) c.stickout = so->num;
            if ((v = e.get("number")) && v->t == Json::T::Num) c.number = (int)v->num;
            if ((v = e.get("atc_slot")) && v->t == Json::T::Num) c.atc_slot = (int)v->num;
            if ((v = e.get("group")) && v->t == Json::T::Arr)
                for (auto& g : v->arr) c.group.push_back(g.str_or(""));
            c.user = (v = e.get("user")) && v->t == Json::T::Bool && v->b;
            auto sub = [&](const char* o, const char* k) {
                const Json* x = e.get(o);
                const Json* y = x ? x->get(k) : nullptr;
                return y && y->t == Json::T::Num ? y->num : 0.0;
            };
            c.collar_d = sub("collar", "diameter");
            c.collar_h = sub("collar", "height");
            c.nut_d = sub("holder", "collet_nut_diameter");
            c.nut_h = sub("holder", "collet_nut_height");
            std::string mid = (v = e.get("makera_id")) ? v->str_or("") : "";
            c.makera_id = mid;
            c.own_entry = is_measured;
            if (is_measured) {
                if (!mid.empty() && c.measured) measured_ids.insert(mid);
                out.push_back(c);
            } else if (!measured_ids.count(mid)) {
                out.push_back(c);
            } else {
                // a measured entry exists for this Makera bit: keep the Makera entry (it has the presets),
                // marked measured, and drop nothing else
                c.measured = true;
                out.push_back(c);
            }
        }
    };
    add_from(job.library, true);
    if (job.makera.t == Json::T::Obj) add_from(job.makera, false);
    // owned: listed in the user library, or measured; one physical bit (same makera_id) owned = all its entries
    std::set<std::string> own(job.owned_ids.begin(), job.owned_ids.end()), own_mk;
    for (auto& c : out)
        if ((own.count(c.id) || c.measured) && !c.makera_id.empty()) own_mk.insert(c.makera_id);
    for (auto& c : out) c.owned = own.count(c.id) || c.measured || (!c.makera_id.empty() && own_mk.count(c.makera_id));
    return out;
}

bool fill_from_preset(const Job& job, Operation& op, const std::string& material) {
    const Json* te = find_tool_entry(job, op.tool_id);
    const Json* ps = te ? te->get("presets") : nullptr;
    // measured entries carry no presets: look the bit up in the Makera library by makera_id
    if (!ps && te) {
        const Json* mid = te->get("makera_id");
        if (mid && mid->t == Json::T::Str && job.makera.t == Json::T::Obj)
            if (const Json* arr = job.makera.get("tools"))
                for (auto& e : arr->arr)
                    if (const Json* m2 = e.get("makera_id"))
                        if (m2->str_or("") == mid->str) { ps = e.get("presets"); break; }
    }
    const Json* p = ps ? ps->get(material) : nullptr;
    if (!p) return false;
    auto num = [&](const char* k, double d) {
        const Json* v = p->get(k);
        return (v && v->t == Json::T::Num) ? v->num : d;
    };
    op.rpm = num("rpm", op.rpm);
    op.feed = num("feed", op.feed);
    op.plunge_feed = num("plunge_feed", op.plunge_feed);
    op.stepdown = num("stepdown", op.stepdown);
    op.stepover = num("stepover", op.stepover);
    op.preset_material = material;
    return true;
}

}  // namespace z1

namespace z1 {

const char* const kSetOriginSheetWarning =
    "Makera's Set Origin sheet shows remembered numbers, not the machine's. On a resumed or partial file never press Apply Settings or "
    "Same As CAM: just Next.";

std::vector<std::string> origin_lines(const Job& job) {
    std::vector<std::string> out;
    if (job.machine_file.empty()) return out;
    double gx = 0, gy = 0, ax = 0, ay = 0;
    job_g54(job, gx, gy, ax, ay);
    char b[600];
    std::snprintf(b, sizeof b, "**Origin: G54 X %.3f, Y %.3f** in machine coordinates = **(%.3f, %.3f) from Anchor1** (G54 minus anchor 1 "
                  "of config.txt, %.2f / %.2f: the formula of the subtitle on Makera's Coordinates page, so compare it with the app screen)%s.",
                  gx, gy, ax, ay, job.machine.reach.cfg_anchor_mx, job.machine.reach.cfg_anchor_my,
                  job.place_cert() == PlaceCert::Machine ? "; read from the machine with `$#`" : "; what Set Origin with the offsets below gives");
    out.push_back(b);
    if (job.place_cert() == PlaceCert::Machine && !job.machine_origin.g92_zero()) {
        std::snprintf(b, sizeof b, "**G92 IS NOT ZERO** (X %.3f, Y %.3f): included above (work origin = G54 + G92). Clear it (G92.1) unless "
                      "you set it on purpose.", job.machine_origin.g92[0], job.machine_origin.g92[1]);
        out.push_back(b);
    }
    out.push_back(std::string("**") + kSetOriginSheetWarning + "**");
    return out;
}

bool apply_fit(Job& job, const FitPlan& p, bool alt) {
    if (alt) {
        FitPlan a;
        a.possible = p.alt_possible;
        a.how = p.alt_how;
        a.dx = p.alt_dx;
        a.dy = p.alt_dy;
        return apply_fit(job, a, false);
    }
    if (!p.possible) return false;
    if (p.how == 1) {
        job.transform.ox += p.dx;
        job.transform.oy += p.dy;
        return true;
    }
    if (p.how == 2) {
        job.stock_x += p.dx;
        job.stock_y += p.dy;
        return true;
    }
    return false;
}

std::vector<std::string> export_summary_lines(const Job& job, const GuardReport& gr) {
    std::vector<std::string> out;
    if (job.machine_file.empty()) return out;
    if (gr.reach.is_warning() && job.reach_warn)
        out.push_back("REACH WARNING (board placed by eye): " + gr.reach.headline +
                      " Exported anyway: if the board is where Burin thinks, the machine stops with a soft limit there.");
    const PlaceCert pc = job.place_cert();
    if (pc == PlaceCert::Eye) out.push_back(front_rule_line(job.machine));
    out.push_back(std::string("Placement: ") + place_cert_title(pc) + (place_exact(pc) ? " (exact)." : " (an estimate)."));
    return out;
}

}  // namespace z1
