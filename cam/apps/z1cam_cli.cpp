// burin-cli: relief CAM for the Makera Z1. Job JSON -> toolpaths -> Z1 G-code -> z1guard gate.
// A file that fails the guard is never written as .nc: it is kept as .refused.nc with the
// locations listed (decision #8: refuse and list).
// Exit: 0 PASS, 1 REFUSED, 2 UNCHECKED (written, but something could not be verified), 3 error.
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <algorithm>
#include <map>
#include <memory>
#include <iterator>
#include <string>
#include <cmath>

#include "z1cam/export.hpp"
#include "z1cam/pipeline.hpp"
#include "z1cam/speed.hpp"
#include "z1cam/recommend.hpp"
#include "z1cam/rescue.hpp"
#include "z1cam/stocksim.hpp"
#include "z1cam/tool.hpp"

using namespace z1;

static void usage() {
    std::puts("usage: burin-cli JOB.json --out PREFIX [--threads N]\n"
              "       burin-cli JOB.json --recommend [--owned ID,ID,...] [--quality draft|normal|fine] [--material NAME]\n"
              "             prints the top-3 recommended bits per operation\n"
              "             --fine-first: bits finer than the smallest feature rank first\n"
              "       --speed off|fast|turbo   Speed Mode for the whole job; also writes PREFIX.normal.nc\n"
              "                                (the same job at Normal, for the comparison) and PREFIX.speed_map.f32/.json\n"
              "       --gcode plain|compact|smaller  G-code text: plain = unmerged, long markers; compact (default) =\n"
              "                                exact collinear merge, short restart markers (LF; CR LF is the job's \"crlf\");\n"
              "                                smaller = also the UNVERIFIED\n"
              "                                7.2 forms (modal G0/G1, no spaces, no leading zero)\n"
              "       --user-library FILE      the user tool library (owned bits, edits)\n"
              "  Reach and air:\n"
              "       --stock-at X,Y | --snap-bracket   the stock's front-left corner on the bed plate / in the L-bracket's corner\n"
              "       --bracket on|off         the L-bracket on the bed\n"
              "       --calibration FILE       Calibrate-reach JSON (as the app saves it) applied to the machine\n"
              "       --air-test PREFIX        write PREFIX_air_test.nc and PREFIX_air_test_auto.nc (UNVERIFIED; no job needed)\n"
              "       --rotary-test PREFIX     (4th-axis job) write PREFIX.nc + PREFIX.setup.md: the small file for scrap\n"
              "       --z-rate MM_MIN          Z max rate instead of the machine's (comparisons only)\n"
              "  Reach warnings, rescue:\n"
              "       --fit                    a board placed by eye that is short of reach: Fit it in (move the carving on the board,\n"
              "                                else the board on the plate) and recalculate, then write; --fit-alt: the other way\n"
              "       --reach-refuse           out of reach is refused even for a board placed by eye\n"
              "       --machine-origin FILE    the MDI answer to $# (text): the origin from the machine (exact placement)\n"
              "       --rescue A-B             with --machine-origin: write PREFIX_rescue_opsA-B.nc, passes A..B with only the moves the\n"
              "                                machine can reach (re-approaches after each gap; Auto Z OFF, margin scan OFF)\n"
              "       burin-cli --rescue-file FILE.nc --machine-origin DH.txt --machine M.json [--after EARLIER.nc ...] [--model STL]\n"
              "             [--tools LIB.json] [--placement P] --out PREFIX\n"
              "                                the same on a file that already ran (no job): the guard simulates it on the stock the\n"
              "                                --after files leave\n"
              "  Exports (after the full job; each file guard-checked on the stock it starts on):\n"
              "       --no-per-bit             do not write one file per bit (PREFIX_T<n>_<type>.nc, on by default)\n"
              "       --passes A-B             also write only ops A..B (1-based) as PREFIX_ops<A>-<B>.nc (earlier ops assumed done)\n"
              "       --resume-line N | --resume-percent P | --resume-move M\n"
              "                                write a resume file for the point where a pass failed (line / percent of the running\n"
              "                                file, or a move index of the full file); --resume-file FILE.nc --resume-ops A-B name\n"
              "                                the file that was running (default: the full job), --back N restart points (default\n"
              "                                2 rows / 1 level), --no-later (only that pass)\n"
              "writes PREFIX.nc + PREFIX.setup.md + PREFIX.guard.{txt,json,_map.bmp}\n"
              "or PREFIX.refused.nc when the guard fails\n"
              "exit: 0 PASS, 1 REFUSED, 2 UNCHECKED, 3 error");
}

static bool write_file(const std::string& path, const std::string& text) {
    std::ofstream f(path, std::ios::binary);
    f << text;
    return (bool)f;
}

static std::string read_text(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot read " + path);
    return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

// rescue a file that already ran (no job): only the moves in reach with the machine's origin, guard-checked on the
// stock the earlier files leave.
static int rescue_file_main(const std::string& file, const std::string& dh, const std::string& machine_path, const std::vector<std::string>& after,
                            const std::string& model, const std::string& lib, const std::string& placement, const std::string& out, int threads) {
    const std::string text = read_text(file);
    const MachineOrigin origin = parse_dollar_hash(read_text(dh));
    if (!origin.ok) { std::fprintf(stderr, "burin-cli: --machine-origin: %s\n", origin.error.c_str()); return 3; }
    for (auto& w : origin.warnings) std::printf("NOTE: %s\n", w.c_str());
    if (machine_path.empty()) { std::fprintf(stderr, "burin-cli: --rescue-file needs --machine FILE.json (the reach)\n"); return 3; }
    const Machine M = load_machine(machine_path);
    const GCodeFile g = parse_gcode(text, file);
    const HeaderRecord* st = g.first("STOCK");
    auto kv = [&](const char* k) { return st && st->kv.count(k) ? std::atof(st->kv.at(k).c_str()) : 0.0; };
    const double L = kv("length"), W = kv("width"), H = kv("height");
    if (L <= 0 || W <= 0 || H <= 0) { std::fprintf(stderr, "burin-cli: %s has no ;@MKR|STOCK record\n", file.c_str()); return 3; }
    const V3 sh = g.origin_shift;
    const ReachRect wr = work_reach_from_origin(M, origin.wx(), origin.wy());
    std::printf("reach in the file's coordinates (G54 X %.4f Y %.4f%s): X %.3f..%.3f, Y %.3f..%.3f\n", origin.g54[0], origin.g54[1],
                origin.g92_zero() ? "" : " + G92", wr.x0, wr.x1, wr.y0, wr.y1);
    // the stock the earlier files leave
    Json libj;
    const bool have_lib = !lib.empty();
    if (have_lib) libj = load_json_file(lib);
    std::shared_ptr<StockGrid> stock;
    for (auto& a : after) {
        const GCodeFile ga = parse_gcode(read_text(a), a);
        SimOptions so;
        so.initial = stock.get();
        const SimResult sr = simulate(ga, tools_from_header(ga, have_lib ? &libj : nullptr), L, W, H, so);
        stock = std::make_shared<StockGrid>(stock_grid(sr));
        std::printf("simulated %s (the stock it leaves)\n", a.c_str());
    }
    RescueOptions opt;
    opt.sx0 = -sh.x; opt.sx1 = L - sh.x; opt.sy0 = -sh.y; opt.sy1 = W - sh.y;
    if (stock) {
        float top = -1e30f;
        const double m = opt.margin;
        for (double yy = 0.05; yy < W; yy += 0.25)
            for (double xx = 0.05; xx < L; xx += 0.25) {
                const double fx = xx - sh.x, fy = yy - sh.y;
                if (fx >= wr.x0 + m && fx <= wr.x1 - m && fy >= wr.y0 + m && fy <= wr.y1 - m) continue;
                top = std::max(top, stock->at(xx, yy, 0.f));
            }
        opt.strip_top = (top > -1e29f ? (double)top : 0.0) - sh.z;
    } else {
        opt.strip_top = 0.0 - sh.z;
    }
    const RescueResult f = rescue_filter(text, wr, opt);
    if (!f.ok) { std::printf("REFUSED: %s\n", f.refusal.c_str()); return 1; }
    std::string res = with_rescue_block(f.text, rescue_block(origin, f));
    res = with_time_record(res, estimate_export_seconds(res));  // the rescue's own time
    const auto lint = lint_reach(res, wr);
    for (auto& s : f.summary) std::printf("%s\n", s.c_str());
    if (f.dropped)
        std::printf("removed moves' end points: X %.3f..%.3f, Y %.3f..%.3f (input lines %d..%d)\n", f.dx0, f.dx1, f.dy0, f.dy1, f.dropped_lines.front(),
                    f.dropped_lines.back());
    std::printf("reach lint: %s\n", lint.empty() ? "every move in reach" : (std::to_string(lint.size()) + " move(s) out of reach").c_str());
    GuardOptions go;
    go.gcode = out + ".nc";
    go.gcode_text = res;
    go.model = model;
    go.library = lib;
    if (!placement.empty()) go.placement = placement;
    go.use_machine = true;
    go.machine = M;
    go.stock_x = M.bracket.ix() + (origin.wx() - M.bracket.anchor_mx) - sh.x;
    go.stock_y = M.bracket.iy() + (origin.wy() - M.bracket.anchor_my) - sh.y;
    go.cert = PlaceCert::Machine;
    go.reach_tol = 0;
    go.app_checks = false;
    go.initial_stock = stock;
    go.initial_note = after.empty() ? std::string() : "the stock the --after files leave";
    go.threads = threads;
    go.out_prefix = out + ".guard";
    go.max_list = 30;
    const GuardReport gr = run_guard(go);
    write_reports(gr, go);
    std::string verdict = gr.verdict;
    if (!lint.empty()) verdict = "FAIL";
    std::remove((out + ".nc").c_str());
    std::remove((out + ".refused.nc").c_str());
    write_file(out + (verdict == "FAIL" ? ".refused.nc" : ".nc"), res);
    std::printf("guard: %s; wrote %s%s\n", gr.verdict.c_str(), out.c_str(), verdict == "FAIL" ? ".refused.nc" : ".nc");
    if (verdict == "FAIL") std::fputs(text_summary(gr, go).c_str(), stdout);
    return verdict == "FAIL" ? 1 : verdict == "UNCHECKED" ? 2 : 0;
}

int main(int argc, char** argv) {
    std::string jobpath, out, owned, quality = "normal", material, mklib, speed, userlib, passes, resume_file, resume_ops;
    bool recommend = false, per_bit = true, later = true, reach_report = false, fine_first = false;
    int threads = 0, back = -1;
    double resume_value = NAN;
    std::string gcode_fmt;  // plain | compact (default) | smaller
    std::string fine_area;  // X0,Y0,X1,Y1 (stock frame) for the fine preview numbers
    // placement overrides, Calibrate-reach file, air-test files, Z rate override (for comparisons)
    std::string stock_at, bracket, calib, air_test, rotary_test;
    bool fit = false, fit_alt = false, reach_refuse = false;
    std::string machine_origin, rescue, rescue_file, machine_file, model_file, tools_file, placement;
    std::vector<std::string> after;
    double z_rate = NAN;
    ResumeRequest::By resume_by = ResumeRequest::By::Line;
    auto range = [](const std::string& s, int& a, int& b) {
        a = b = 0;
        if (std::sscanf(s.c_str(), "%d-%d", &a, &b) == 2) return a >= 1 && b >= a;
        if (std::sscanf(s.c_str(), "%d", &a) == 1) { b = a; return a >= 1; }
        return false;
    };
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--out" && i + 1 < argc) out = argv[++i];
        else if (a == "--threads" && i + 1 < argc) threads = std::atoi(argv[++i]);
        else if (a == "--recommend") recommend = true;
        else if (a == "--fine-first") fine_first = true;
        else if (a == "--reach-report") { recommend = true; reach_report = true; }
        else if (a == "--owned" && i + 1 < argc) owned = argv[++i];
        else if (a == "--quality" && i + 1 < argc) quality = argv[++i];
        else if (a == "--material" && i + 1 < argc) material = argv[++i];
        else if (a == "--makera-library" && i + 1 < argc) mklib = argv[++i];
        else if (a == "--speed" && i + 1 < argc) speed = argv[++i];
        else if (a == "--user-library" && i + 1 < argc) userlib = argv[++i];
        else if (a == "--no-per-bit") per_bit = false;
        else if (a == "--per-bit") per_bit = true;
        else if (a == "--passes" && i + 1 < argc) passes = argv[++i];
        else if (a == "--resume-line" && i + 1 < argc) { resume_by = ResumeRequest::By::Line; resume_value = std::atof(argv[++i]); }
        else if (a == "--resume-percent" && i + 1 < argc) { resume_by = ResumeRequest::By::Percent; resume_value = std::atof(argv[++i]); }
        else if (a == "--resume-move" && i + 1 < argc) { resume_by = ResumeRequest::By::Move; resume_value = std::atof(argv[++i]); }
        else if (a == "--resume-file" && i + 1 < argc) resume_file = argv[++i];
        else if (a == "--resume-ops" && i + 1 < argc) resume_ops = argv[++i];
        else if (a == "--back" && i + 1 < argc) back = std::atoi(argv[++i]);
        else if (a == "--no-later") later = false;
        else if (a == "--gcode" && i + 1 < argc) gcode_fmt = argv[++i];
        else if (a == "--fine-preview" && i + 1 < argc) fine_area = argv[++i];
        else if (a == "--stock-at" && i + 1 < argc) stock_at = argv[++i];
        else if (a == "--bracket" && i + 1 < argc) bracket = argv[++i];
        else if (a == "--snap-bracket") stock_at = "bracket";
        else if (a == "--calibration" && i + 1 < argc) calib = argv[++i];
        else if (a == "--air-test" && i + 1 < argc) air_test = argv[++i];
        else if (a == "--rotary-test" && i + 1 < argc) rotary_test = argv[++i];
        else if (a == "--z-rate" && i + 1 < argc) z_rate = std::atof(argv[++i]);
        else if (a == "--fit") fit = true;
        else if (a == "--fit-alt") fit = fit_alt = true;
        else if (a == "--reach-refuse") reach_refuse = true;
        else if (a == "--machine-origin" && i + 1 < argc) machine_origin = argv[++i];
        else if (a == "--rescue" && i + 1 < argc) rescue = argv[++i];
        else if (a == "--rescue-file" && i + 1 < argc) rescue_file = argv[++i];
        else if (a == "--after" && i + 1 < argc) after.push_back(argv[++i]);
        else if (a == "--machine" && i + 1 < argc) machine_file = argv[++i];
        else if (a == "--model" && i + 1 < argc) model_file = argv[++i];
        else if (a == "--tools" && i + 1 < argc) tools_file = argv[++i];
        else if (a == "--placement" && i + 1 < argc) placement = argv[++i];
        else if (a == "-h" || a == "--help") { usage(); return 0; }
        else if (!a.empty() && a[0] == '-') { usage(); return 3; }
        else jobpath = a;
    }
    if (!air_test.empty()) {  // the air-test files (UNVERIFIED); nothing else is done
        const bool ok = write_file(air_test + "_air_test.nc", air_test_gcode(false)) && write_file(air_test + "_air_test_auto.nc", air_test_gcode(true));
        std::printf("%s %s_air_test.nc and %s_air_test_auto.nc\n", ok ? "wrote" : "could not write", air_test.c_str(), air_test.c_str());
        if (jobpath.empty()) return ok ? 0 : 3;
    }
    if (!rescue_file.empty()) {  // a file that already ran, no job
        if (machine_origin.empty() || out.empty()) { usage(); return 3; }
        try {
            return rescue_file_main(rescue_file, machine_origin, machine_file, after, model_file, tools_file, placement, out, threads);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "burin-cli: error: %s\n", e.what());
            return 3;
        }
    }
    if (jobpath.empty() || (out.empty() && !recommend)) { usage(); return 3; }
    try {
        Job job = load_job(jobpath);
        if (!calib.empty() && !job.machine_file.empty()) {  // 
            std::string err;
            if (!apply_reach_calibration(job.machine, reach_calibration_from_json(load_json_file(calib)), err)) {
                std::fprintf(stderr, "burin-cli: --calibration: %s\n", err.c_str());
                return 3;
            }
        }
        if (bracket == "on") job.bracket_on = true;
        else if (bracket == "off") job.bracket_on = false;
        if (stock_at == "bracket") {
            job.bracket_on = true;
            job.stock_x = job.machine.bracket.ix();
            job.stock_y = job.machine.bracket.iy();
        } else if (!stock_at.empty() && std::sscanf(stock_at.c_str(), "%lf,%lf", &job.stock_x, &job.stock_y) != 2) {
            usage();
            return 3;
        }
        if (std::isfinite(z_rate) && z_rate > 0) job.machine.reach.z_rate = z_rate;
        if (reach_refuse) job.reach_warn = false;
        if (!machine_origin.empty()) {
            job.machine_origin = parse_dollar_hash(read_text(machine_origin));
            if (!job.machine_origin.ok) { std::fprintf(stderr, "burin-cli: --machine-origin: %s\n", job.machine_origin.error.c_str()); return 3; }
            job.use_machine_origin = true;
            for (auto& w : job.machine_origin.warnings) std::printf("NOTE: %s\n", w.c_str());
        }
        if (!userlib.empty()) {
            job.user_library = userlib;
            apply_user_library(job, load_json_file(userlib));
        }
        if (!gcode_fmt.empty()) {  // 
            if (gcode_fmt == "plain") job.gcode = GcodeFormat::plain();
            else if (gcode_fmt == "smaller") job.gcode.modal_motion = job.gcode.no_spaces = job.gcode.no_leading_zero = true;
            else if (gcode_fmt != "compact") { usage(); return 3; }
        }
        if (!speed.empty()) {
            if (speed != "off" && speed != "fast" && speed != "turbo") { usage(); return 3; }
            job.speed = (int)speed_from_key(speed);
        }
        if (recommend) {
            if (!owned.empty()) {
                job.owned_ids.clear();
                size_t p = 0;
                while (p <= owned.size()) {
                    size_t c = owned.find(',', p);
                    if (c == std::string::npos) c = owned.size();
                    if (c > p) job.owned_ids.push_back(owned.substr(p, c - p));
                    p = c + 1;
                }
            }
            if (!material.empty()) job.material_name2 = material;
            if (!mklib.empty()) { job.makera_library = mklib; job.makera = load_json_file(mklib); }
            const auto tools = list_tools(job);
            Heightfield hf;
            if (!job.model.empty()) {
                Scene sc = build_scene(job.model, job.L, job.W, job.H, job.placement, job.outside_stock_top, job.transform);
                hf = target_heightfield(sc, 0, threads);
                std::printf("relief: %d x %d cells of %.2f mm, deepest %.2f mm, roughing volume %.1f cm3\n", hf.nx, hf.ny, hf.g, -hf.zmin,
                            hf.volume / 1000);
            }
            std::unique_ptr<Design> dsn;
            if (job.has_design()) {
                dsn = std::make_unique<Design>(load_design(job.design));
                place_design(*dsn, job.L, job.W, job.design_placement);
            }
            if (std::getenv("BURIN_VALLEY_STATS") && hf.ok()) {  // dev: residual statistics per ball size (calibration)
                for (double r : {0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0}) {
                    Tool b; b.kind = ToolKind::Ball; b.R = r; b.flute = 1e6; b.finalize();
                    std::printf("ball %.2f:", 2 * r);
                    for (double tol : {0.03, 0.05, 0.1, 0.15, 0.2, 0.3}) std::printf("  >%.2f %5.2f%%", tol, 100 * relief_residual(hf, b, tol, threads).frac_over);
                    std::printf("  max %.2f\n", relief_residual(hf, b, 0.0, threads).max);
                }
            }
            const Quality q = quality_from_key(quality);
            std::map<std::string, Residual> cache;
            std::map<std::string, LocalReach> rcache;
            // each op's picks on the stock the ops before it are predicted to leave
            const auto chain = hf.ok() ? predicted_chain(job, hf, threads) : std::vector<std::vector<float>>();
            std::printf("material %s, quality %s, owned: %d bits\n", job.material_name2.c_str(), quality_name(q),
                        (int)std::count_if(tools.begin(), tools.end(), [](const ToolChoice& c) { return c.owned; }));
            int opi = -1;
            for (auto& op : job.ops) {
                ++opi;
                RecInput in = rec_input_for(job, op, tools, hf.ok() ? &hf : nullptr, dsn.get(), q);
                in.threads = threads;
                in.residual_cache = &cache;
                in.reach_cache = &rcache;
                in.fine_first = fine_first;
                if (!chain.empty() && !is_2d(op.type)) in.stock_before = &chain[(size_t)opi];
                if (op.type == OpType::Detail) in.finer_than = finishing_radius_before(job, opi);
                RecResult r = recommend_bits(in, 3);
                std::printf("\n[%s] %s: depth %.2f mm%s%s\n", op_type_key(op.type), op.name.c_str(), in.depth,
                            r.feature.empty() ? "" : ", ", r.feature.c_str());
                if (r.none_marked) std::puts("  (no bit is marked owned: from the whole library)");
                int k = 0;
                for (auto& p : r.picks)
                    std::printf("  %d. %s [%s]%s\n     %s\n", ++k, tools[p.tool].name.c_str(), tools[p.tool].id.c_str(), p.owned ? " owned" : "",
                                p.reason.c_str());
                if (!r.none_reason.empty()) std::printf("  NONE: %s\n", r.none_reason.c_str());
                for (auto& p : r.library)
                    std::printf("  buy?  %s [%s]\n     %s\n", tools[p.tool].name.c_str(), tools[p.tool].id.c_str(), p.reason.c_str());
                // which owned relief bits the old rule (flute vs the depth from the stock top) and the local-reach
                // rule flag for this op
                if (reach_report && hf.ok() && !is_2d(op.type)) {
                    std::printf("  reach, owned %s bits: old rule (flute >= depth from the top + 1) vs local reach (p99.5 + %.1f <= flute)\n",
                                op.type == OpType::Roughing ? "flat" : "ball / V", kLocalReachMargin);
                    const std::vector<float>& before = chain[(size_t)opi];
                    for (auto& c : tools) {
                        if (!c.owned) continue;
                        if (op.type == OpType::Roughing ? c.type != "flat" : (c.type != "ball" && c.type != "vbit")) continue;
                        Tool t;
                        try { t = tool_from_library(job, c.id, 1); } catch (...) { continue; }
                        const LocalReach lr = local_reach(hf, before, t, 0.02, threads);
                        const double depth = -hf.zmin;
                        const bool old_flag = t.flute + 1e-9 < depth + kReachMargin;
                        const bool new_flag = lr.p995 + kLocalReachMargin > t.flute + 1e-9;
                        std::printf("    %-34s flute %5.1f | from top %5.2f -> %s | local max %5.2f p99.5 %5.2f over-flute %5.2f%% -> %s\n", c.name.c_str(), t.flute,
                                    depth, old_flag ? "FLAGGED" : "ok     ", lr.need, lr.p995, 100 * lr.frac_over, new_flag ? "FLAGGED" : (lr.need > t.flute ? "ok (might rub: estimate)" : "ok"));
                    }
                }
            }
            if (hf.ok()) {
                const DetailSuggestion ds = suggest_detail(job, tools, hf, q, threads, &cache, &rcache);
                std::printf("\n[detail] %s\n", ds.line.c_str());
                if (ds.tool >= 0)
                    std::printf("  pick: %s [%s], missed %.2f%% -> %.2f%% (tolerance %.2f mm), local reach %.2f mm (p99.5 %.2f)%s\n", tools[ds.tool].name.c_str(),
                                tools[ds.tool].id.c_str(), 100 * ds.missed_before, 100 * ds.missed_after, ds.tol, ds.reach.need, ds.reach.p995,
                                ds.have_detail ? " (the job already has a detail pass)" : "");
                for (auto& o : ds.others) std::printf("  also fits: %s, leaves %.2f%%\n", tools[o.first].name.c_str(), 100 * o.second);
            }
            return 0;
        }
        if (!rotary_test.empty()) {  // the small file for scrap
            if (job.kind != "rotary4") { std::fprintf(stderr, "burin-cli: --rotary-test needs a 4th-axis job\n"); return 3; }
            std::string sh;
            const std::string g = rotary_test_gcode(job, &sh);
            Job tj = job;
            tj.ops.resize(1);
            const GuardReport r = check_rotary(tj, g, nullptr, threads);
            std::printf("rotary test file: %s\n", r.verdict.c_str());
            if (r.verdict == "FAIL") {
                GuardOptions o;
                o.rotary = true;
                std::fputs(text_summary(r, o).c_str(), stdout);
                return 1;
            }
            if (!write_file(rotary_test + ".nc", g) || !write_file(rotary_test + ".setup.md", sh)) return 3;
        }
        if (job.kind == "cnc3d") {  // one file per side (and one for the dowel holes), one check of the finished part
            auto sl = out.find_last_of("/\\");
            const std::string base = sl == std::string::npos ? out : out.substr(sl + 1);
            const TwoSidedResult T = run_twosided(job, threads, [](const std::string& m) { std::printf("%s\n", m.c_str()); std::fflush(stdout); }, base);
            const PipelineResult* all[3] = {T.pins.get(), T.side[0].get(), T.side[1].get()};
            const Job* jobs[3] = {T.pin_job.get(), T.jobs[0].get(), T.jobs[1].get()};
            const std::string suf[3] = {pins_suffix(), side_suffix(0), side_suffix(1)};
            for (int k = 0; k < 3; ++k) std::remove((out + suf[k] + ".nc").c_str());
            const bool bad = T.verdict == "FAIL" || T.verdict == "REFUSED" || T.verdict == "CANCELLED";
            for (int k = 0; k < 3; ++k) {
                if (!all[k] || !all[k]->guard_ran) continue;
                GuardOptions go = all[k]->guard_options;
                go.gcode = base + suf[k] + ".nc";
                go.out_prefix = out + suf[k] + ".guard";
                go.max_list = 30;
                write_reports(all[k]->guard, go);
                const std::string f = out + suf[k] + (bad ? ".refused.nc" : ".nc");
                if (!write_file(f, gcode_file_text(all[k]->gcode, job.gcode))) { std::fprintf(stderr, "burin-cli: error: could not write %s\n", f.c_str()); return 3; }
                if (bad) continue;
                write_file(out + suf[k] + ".setup.md", all[k]->setup_sheet);
                std::printf("wrote %s: %s\n", f.c_str(), all[k]->verdict.c_str());
                if (per_bit && all[k]->paths.size() > 1)
                    for (auto& E : export_per_bit(*jobs[k], *all[k], base + suf[k], threads)) {
                        const std::string pre = out.substr(0, out.size() - base.size()) + E.name;
                        if (E.verdict == "REFUSED") { std::printf("  %s: REFUSED: %s\n", E.name.c_str(), E.refusal.c_str()); continue; }
                        write_file(pre + (E.verdict == "FAIL" ? ".refused.nc" : ".nc"), gcode_file_text(E.gcode, job.gcode));
                        write_file(pre + ".setup.md", E.setup_sheet);
                        std::printf("  %s: %s\n", E.name.c_str(), E.verdict.c_str());
                    }
            }
            if (bad) {
                std::printf("%s: %s\nNo file to run was written.\n", T.verdict.c_str(), T.refusal.c_str());
                return 1;
            }
            write_file(out + ".setup.md", T.sheet);
            std::printf("two-sided job: %s\n%s\n%s\nwrote %s.setup.md (the order of work)\n", T.verdict.c_str(), T.side[1]->guard.hold.line.c_str(), T.finished.line.c_str(), out.c_str());
            return T.verdict == "PASS" ? 0 : 2;
        }
        std::string nc = out + ".nc";
        auto slash = nc.find_last_of("/\\");
        std::string ncname = slash == std::string::npos ? nc : nc.substr(slash + 1);
        PipelineResult R = run_pipeline(job, threads, [](const std::string& m) { std::printf("%s\n", m.c_str()); std::fflush(stdout); }, ncname);
        // Fit it in, then recalculate and re-check (up to 3 rounds: a moved carving can plan slightly differently)
        for (int round = 0; fit && round < 3 && R.guard_ran && R.guard.reach.short_any() && (fit_alt ? R.fit.alt_possible : R.fit.possible);
             ++round) {
            std::printf("FIT IT IN: %s\n", (fit_alt ? R.fit.alt_sentence : R.fit.sentence).c_str());
            if (!fit_alt && R.fit.alt_possible) std::printf("  (the other way, --fit-alt: %s)\n", R.fit.alt_sentence.c_str());
            apply_fit(job, R.fit, fit_alt);
            R = run_pipeline(job, threads, [](const std::string& m) { std::printf("%s\n", m.c_str()); std::fflush(stdout); }, ncname);
        }
        if (fit && R.guard_ran)
            std::printf("after Fit it in: %s (model offset X %.2f Y %.2f, board at X %.2f Y %.2f)\n",
                        R.guard.reach.short_any() ? ("still short: " + R.guard.reach.headline).c_str() : "everything in reach",
                        job.transform.ox, job.transform.oy, job.stock_x, job.stock_y);
        if (R.verdict == "REFUSED") {
            std::printf("REFUSED: %s\nNo G-code was written.\n", R.refusal.c_str());
            return 1;
        }
        // guard reports (txt/json/map) always, next to the output
        GuardOptions go = R.guard_options;
        go.gcode = ncname;
        go.out_prefix = out + ".guard";
        go.max_list = 30;
        write_reports(R.guard, go);
        std::remove(nc.c_str());
        if (R.verdict == "FAIL") {
            write_file(out + ".refused.nc", gcode_file_text(R.gcode, job.gcode));
            std::puts("REFUSED: the guard found problems. No .nc was written. Locations:");
            std::fputs(R.refusal.c_str(), stdout);
            // the rescue is for exactly this case (the job, from the machine's origin, is out of reach): still written
            if (!rescue.empty() && job.use_machine_origin) {
                int a, b;
                if (!range(rescue, a, b)) { usage(); return 3; }
                std::vector<int> sel;
                for (int k = a; k <= b; ++k) sel.push_back(k - 1);
                const std::string base_name = ncname.substr(0, ncname.size() - 3);
                const RescuePart RP = export_rescue(job, R, sel, job.machine_origin, base_name + "_rescue_ops" + std::to_string(a) + "-" + std::to_string(b), threads);
                std::puts("rescue:");
                for (auto& l : RP.filter.summary) std::printf("  %s\n", l.c_str());
                std::printf("  reach lint: %s\n", RP.lint.empty() ? "every move in reach" : (std::to_string(RP.lint.size()) + " move(s) out of reach").c_str());
                const std::string pre = out.substr(0, out.size() - base_name.size()) + RP.part.name;
                if (RP.part.verdict == "REFUSED") std::printf("  %s: REFUSED: %s\n", RP.part.name.c_str(), RP.part.refusal.c_str());
                else {
                    const bool bad = RP.part.verdict == "FAIL";
                    write_file(pre + (bad ? ".refused.nc" : ".nc"), gcode_file_text(RP.part.gcode, job.gcode));
                    write_file(pre + ".setup.md", RP.part.setup_sheet);
                    std::printf("  %s%s: %s, %s\n", RP.part.name.c_str(), bad ? ".refused.nc" : ".nc", RP.part.verdict.c_str(), hms(RP.part.seconds).c_str());
                    if (bad) std::fputs(RP.part.refusal.c_str(), stdout);
                }
            }
            return 1;
        }
        if (!write_file(nc, gcode_file_text(R.gcode, job.gcode)) || !write_file(out + ".setup.md", R.setup_sheet)) {
            std::fprintf(stderr, "burin-cli: error: could not write %s\n", nc.c_str());
            return 3;
        }
        for (auto& l : export_summary_lines(job, R.guard)) std::printf("%s\n", l.c_str());  // the warning first
        std::printf("wrote %s and %s.setup.md\n", nc.c_str(), out.c_str());
        if (!R.makera_steps.empty()) std::printf("Makera app: %s\n", R.makera_steps.c_str());  // 
        if (!fine_area.empty()) {  // what step 3's fine preview shows for this area
            double a0, b0, a1, b1;
            if (std::sscanf(fine_area.c_str(), "%lf,%lf,%lf,%lf", &a0, &b0, &a1, &b1) == 4) {
                const FinePreview F = fine_preview(job, R, a0, b0, a1, b1, 0.03);
                if (!F.ok) std::printf("fine preview: %s\n", F.error.c_str());
                else
                    std::printf("fine preview X %.2f..%.2f Y %.2f..%.2f at %.2f mm (%.1f s): rows %.2f mm; slopes mean %.4f p99 %.4f (%lld); "
                                "flat mean %.4f p99 %.4f (%lld)\n", F.x0, F.x0 + F.nx * F.res, F.y0, F.y0 + F.ny * F.res, F.res, F.seconds, F.pitch,
                                F.slope_mean, F.slope_p99, F.slope_n, F.flat_mean, F.flat_p99, F.flat_n);
            }
        }
        if (R.speed.on && !R.speed.gcode_normal.empty()) {
            write_file(out + ".normal.nc", gcode_file_text(R.speed.gcode_normal, job.gcode));
            // the accuracy map: Speed - Normal final stock (float32, ny rows of nx, stock frame) + a small JSON description
            std::ofstream m(out + ".speed_map.f32", std::ios::binary);
            m.write((const char*)R.speed.diff.data(), (std::streamsize)(R.speed.diff.size() * sizeof(float)));
            char b[512];
            std::snprintf(b, sizeof b, "{\"nx\": %d, \"ny\": %d, \"x0\": %.6f, \"y0\": %.6f, \"res\": %.6f, \"acc_max\": %.6f, \"acc_mean\": %.6f, "
                          "\"acc_min\": %.6f, \"acc_vmax\": %.6f, \"t_normal\": %.1f, \"t_speed\": %.1f, \"normal_hits\": %d, \"speed_hits\": %d}\n", R.speed.nx, R.speed.ny,
                          R.speed.x0, R.speed.y0, R.speed.res, R.speed.acc_max, R.speed.acc_mean, R.speed.acc_min, R.speed.acc_vmax, R.speed.t_normal, R.speed.t_speed,
                          R.speed.normal_hits, R.speed.speed_hits);
            write_file(out + ".speed_map.json", b);
            std::printf("Speed Mode: %s; %s\n", R.speed.time_line.c_str(), R.speed.acc_line.c_str());
            for (auto& pl : R.speed.pass_lines) std::printf("  %s\n", pl.c_str());
        }
        // per-bit files, a range of passes, a resume file
        {
            const std::string base_name = ncname.substr(0, ncname.size() - 3);
            auto write_part = [&](const ExportPart& E) {
                const std::string pre = out.substr(0, out.size() - base_name.size()) + E.name;
                if (E.verdict == "REFUSED") {
                    std::printf("  %s: REFUSED: %s\n", E.name.c_str(), E.refusal.c_str());
                    return;
                }
                std::remove((pre + ".nc").c_str());
                std::remove((pre + ".refused.nc").c_str());
                write_file(pre + (E.verdict == "FAIL" ? ".refused.nc" : ".nc"), gcode_file_text(E.gcode, job.gcode));
                write_file(pre + ".setup.md", E.setup_sheet);
                std::string extra;
                if (E.after_first) extra += E.probe.found ? ", re-probe spot found" : ", no re-probe spot: keep Z0";
                if (E.resume)
                    extra += E.matches_full ? ", matches the full file after the restart line (" + std::to_string(E.matched_lines) + " lines)"
                                            : std::string(", DOES NOT match the full file");
                std::printf("  %s%s: %s, %s%s\n", E.name.c_str(), E.verdict == "FAIL" ? ".refused.nc" : ".nc", E.verdict.c_str(), hms(E.seconds).c_str(),
                            extra.c_str());
                if (E.resume) std::printf("    %s\n", E.how.c_str());
            };
            if (per_bit && R.paths.size() > 1) {
                std::puts("one file per bit:");
                for (auto& E : export_per_bit(job, R, base_name, threads)) write_part(E);
            }
            if (!passes.empty()) {
                int a, b;
                if (!range(passes, a, b)) { usage(); return 3; }
                std::vector<int> sel;
                for (int k = a; k <= b; ++k) sel.push_back(k - 1);
                std::puts("selected passes:");
                write_part(export_selection(job, R, sel, base_name + "_ops" + std::to_string(a) + "-" + std::to_string(b), threads));
            }
            if (!rescue.empty()) {  // 
                int a, b;
                if (!range(rescue, a, b) || !job.use_machine_origin) { std::puts("--rescue A-B needs --machine-origin FILE"); return 3; }
                std::vector<int> sel;
                for (int k = a; k <= b; ++k) sel.push_back(k - 1);
                std::puts("rescue:");
                const RescuePart RP = export_rescue(job, R, sel, job.machine_origin, base_name + "_rescue_ops" + std::to_string(a) + "-" + std::to_string(b), threads);
                for (auto& l : RP.filter.summary) std::printf("  %s\n", l.c_str());
                std::printf("  reach lint: %s\n", RP.lint.empty() ? "every move in reach" : (std::to_string(RP.lint.size()) + " move(s) out of reach").c_str());
                write_part(RP.part);
            }
            if (!std::isnan(resume_value)) {
                ResumeRequest rq;
                rq.by = resume_by;
                rq.value = resume_value;
                rq.back = back;
                rq.later = later;
                if (!resume_file.empty()) {
                    std::ifstream f(resume_file, std::ios::binary);
                    rq.file_text.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
                    int a, b;
                    if (!range(resume_ops, a, b)) { std::puts("--resume-file needs --resume-ops A-B"); return 3; }
                    for (int k = a; k <= b; ++k) rq.file_paths.push_back(k - 1);
                }
                std::puts("resume:");
                write_part(export_resume(job, R, rq, base_name, threads));
            }
        }
        if (R.verdict == "UNCHECKED") {
            std::puts("UNCHECKED items (see the setup sheet):");
            for (auto& u : R.guard.unchecked) std::printf("  - %s\n", u.c_str());
            return 2;
        }
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "burin-cli: error: %s\n", e.what());
        return 3;
    }
}
