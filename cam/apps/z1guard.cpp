// burin-guard: pre-run safety check for Makera Z1 G-code.
// Exit code: 0 PASS, 1 FAIL, 2 UNCHECKED, 3 usage/input error.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <stdexcept>
#include <string>

#include <cmath>
#include "z1cam/guard.hpp"
#include "z1cam/json.hpp"

static void usage() {
    std::puts(
        "usage: burin-guard JOB.nc [options]\n"
        "  --model FILE.stl        target model (enables the gouge check)\n"
        "  --tools FILE.json       measured tool library (stick-out, collar, holder)\n"
        "  --placement P           auto | makera | none | dx,dy,dz   (model bbox min corner, G-code coords)\n"
        "  --outside stock|floor   surface outside the model footprint (default stock = never cut)\n"
        "  --gouge-tol MM          default 0.02\n"
        "  --gouge-step MM         move sampling for the gouge check, default 0.05\n"
        "  --sim-res MM            stock z-map cell, default 0.1\n"
        "  --sim-tol MM            ignore collisions below this, default 0.05\n"
        "  --rect-tol MM           allowed tool-centre excursion outside the stock, default 0\n"
        "  --threads N             default: all cores\n"
        "  --out PREFIX            write PREFIX.txt, PREFIX.json, PREFIX_map.bmp\n"
        "  --list N                locations listed per category, default 50\n"
        "  --no-sim                skip the stock simulation (verdict at best UNCHECKED)\n"
        "  --dump FILE.csv         write every gouge-check sample with its exact drop height\n"
        "  --machine FILE.json     bed and keep-outs, e.g. data/machine_z1.json (tool-length sensor)\n"
        "  --stock-at X,Y          stock front-left corner on the bed, default 0,0\n"
        "  --transform R,S,SZ[,M]  model rotated R deg, scaled S (height SZ), mirrored if M=1, before placing\n"
        "  --op-stock PREFIX       write the simulated stock after each toolpath (PREFIX_tp<N>.f32 + .json)\n"
        "  --no-routines           do not model the firmware's own routine motion (tool-change trips, probing)\n"
        "  --against-bracket       the stock is in the L-bracket's corner (no placement tolerance on the reach; default when\n"
        "                          --stock-at is the bracket's inside corner)\n"
        "  --free-placement        the stock is placed by the plate's edges (the machine's plate tolerance on the reach)\n"
        "  --reach-tol MM          reach kept back, instead of the above\n"
        "  --stock-outline-error   the stock outline out of reach is an error (default: a warning)\n"
        "  --calibration FILE      Calibrate-reach JSON (as the app saves it) applied to the machine\n"
        "  --reach-warn            a board placed by eye (not against the bracket): out of reach is a warning, not a FAIL\n"
        "exit: 0 PASS, 1 FAIL, 2 UNCHECKED, 3 error");
}

int main(int argc, char** argv) {
    z1::GuardOptions o;
    int against = -1;          // -1 = from the stock position
    double reach_tol = NAN;    // NaN = from the machine and the placement
    std::string calib;
    bool reach_warn = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", a.c_str()); std::exit(3); }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") { usage(); return 0; }
        else if (a == "--model") o.model = next();
        else if (a == "--tools") o.library = next();
        else if (a == "--placement") o.placement = next();
        else if (a == "--outside") { std::string v = next(); o.outside = v == "floor" ? z1::Outside::Floor : z1::Outside::StockTop; }
        else if (a == "--gouge-tol") o.gouge_tol = std::atof(next().c_str());
        else if (a == "--gouge-step") o.gouge_step = std::atof(next().c_str());
        else if (a == "--sim-res") { o.sim.res = std::atof(next().c_str()); o.sim.step = o.sim.res; }
        else if (a == "--sim-tol") o.sim.tol = std::atof(next().c_str());
        else if (a == "--rect-tol") o.rect_tol = std::atof(next().c_str());
        else if (a == "--threads") o.threads = std::atoi(next().c_str());
        else if (a == "--out") o.out_prefix = next();
        else if (a == "--list") o.max_list = std::atoi(next().c_str());
        else if (a == "--no-sim") o.run_sim = false;
        else if (a == "--machine") { o.machine = z1::load_machine(next()); o.use_machine = true; }
        else if (a == "--transform") {
            std::string v = next();
            int mir = 0;
            if (std::sscanf(v.c_str(), "%lf,%lf,%lf,%d", &o.model_transform.rotate, &o.model_transform.scale, &o.model_transform.scale_z, &mir) < 3)
                throw std::runtime_error("--transform needs ROTATE,SCALE,SCALE_Z[,MIRROR]");
            o.model_transform.mirror = mir != 0;
        }
        else if (a == "--stock-at") {
            std::string v = next();
            if (std::sscanf(v.c_str(), "%lf,%lf", &o.stock_x, &o.stock_y) != 2) throw std::runtime_error("--stock-at needs X,Y");
        }
        else if (a == "--dump") o.dump = next();
        else if (a == "--op-stock") o.op_stock_prefix = next();
        else if (a == "--no-routines") o.expand_routines = false;
        // reach
        else if (a == "--against-bracket") against = 1;
        else if (a == "--free-placement") against = 0;
        else if (a == "--reach-tol") reach_tol = std::atof(next().c_str());
        else if (a == "--stock-outline-error") o.stock_outline_error = true;
        else if (a == "--calibration") calib = next();
        else if (a == "--reach-warn") reach_warn = true;
        else if (!a.empty() && a[0] == '-') { std::fprintf(stderr, "unknown option %s\n", a.c_str()); usage(); return 3; }
        else o.gcode = a;
    }
    if (o.gcode.empty()) { usage(); return 3; }
    try {
        if (o.use_machine) {
            if (!calib.empty()) {
                std::string err;
                if (!z1::apply_reach_calibration(o.machine, z1::reach_calibration_from_json(z1::load_json_file(calib)), err))
                    throw std::runtime_error("--calibration: " + err);
            }
            // the stock's corner at the bracket's inside corner = against the bracket, unless told otherwise
            if (against < 0)
                against = std::fabs(o.stock_x - o.machine.bracket.ix()) < 0.01 && std::fabs(o.stock_y - o.machine.bracket.iy()) < 0.01 ? 1 : 0;
            o.against_bracket = against == 1;
            o.reach_tol = std::isnan(reach_tol) ? z1::reach_tol(o.machine, o.against_bracket) : reach_tol;
            o.cert = o.against_bracket ? z1::PlaceCert::Bracket : z1::PlaceCert::Eye;
            o.reach_soft = reach_warn && !o.against_bracket;
        }
        z1::GuardReport r = z1::run_guard(o);
        std::fputs(z1::text_summary(r, o).c_str(), stdout);
        z1::write_reports(r, o);
        if (r.verdict == "PASS") return 0;
        if (r.verdict == "FAIL") return 1;
        return 2;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "burin-guard: error: %s\n", e.what());
        return 3;
    }
}
