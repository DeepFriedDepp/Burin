#include "z1cam/machine.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "z1cam/json.hpp"

namespace z1 {

namespace {
double num(const Json& o, const char* k, double d) {
    const Json* v = o.get(k);
    return (v && v->t == Json::T::Num) ? v->num : d;
}
std::string str(const Json& o, const char* k, const std::string& d) {
    const Json* v = o.get(k);
    return (v && v->t == Json::T::Str) ? v->str : d;
}
}  // namespace

Machine load_machine(const std::string& path) {
    Json j = load_json_file(path);
    Machine m;
    m.source = path;
    m.name = str(j, "name", "machine");
    if (const Json* b = j.get("bed")) {
        m.bed_x = num(*b, "x", m.bed_x);
        m.bed_y = num(*b, "y", m.bed_y);
    }
    m.clearance = num(j, "clearance", m.clearance);
    if (const Json* ks = j.get("keepouts")) m.keepouts = keepouts_from_json(*ks, path);
    if (const Json* b = j.get("bracket")) {
        Bracket& k = m.bracket;
        k.defined = true;
        k.x0 = num(*b, "x", k.x0);
        k.y0 = num(*b, "y", k.y0);
        k.arm_x = num(*b, "arm_x", k.arm_x);
        k.arm_y = num(*b, "arm_y", k.arm_y);
        k.width = num(*b, "width", k.width);
        k.height = num(*b, "height", k.height);
        k.clearance = num(*b, "clearance", k.clearance);
        const Json* me = b->get("measured");
        k.measured = me && me->t == Json::T::Bool && me->b;
        if (const Json* a = b->get("anchor1_machine")) {
            k.anchor_mx = num(*a, "x", k.anchor_mx);
            k.anchor_my = num(*a, "y", k.anchor_my);
            const Json* am = a->get("measured");
            k.anchor_measured = am && am->t == Json::T::Bool && am->b;
            k.anchor_source = str(*a, "source", k.anchor_source);
            // the config's value is what Makera's app calls "Anchor1"; a measured anchor may differ from it
            m.reach.cfg_anchor_mx = num(*a, "config_x", k.anchor_mx);
            m.reach.cfg_anchor_my = num(*a, "config_y", k.anchor_my);
        }
        if (!(k.width > 0) || !(k.arm_x > k.width) || !(k.arm_y > k.width) || !(k.height > 0))
            throw std::runtime_error(path + ": bracket needs width > 0, arms longer than the width and height > 0");
    }
    // soft limits (machine coordinates of the tool centre) and axis rates
    if (const Json* r = j.get("reach")) {
        Reach& R = m.reach;
        const Json* en = r->get("enabled");
        if (en && en->t == Json::T::Bool) R.enabled = en->b;
        R.x_min = num(*r, "x_min", R.x_min); R.y_min = num(*r, "y_min", R.y_min); R.z_min = num(*r, "z_min", R.z_min);
        R.x_max = num(*r, "x_max", R.x_max); R.y_max = num(*r, "y_max", R.y_max); R.z_max = num(*r, "z_max", R.z_max);
        R.min_source = str(*r, "min_source", R.min_source);
        R.max_source = str(*r, "max_source", R.max_source);
        R.plate_tol = num(*r, "plate_tol", R.plate_tol);
        R.x_rate = num(*r, "x_max_rate", R.x_rate); R.y_rate = num(*r, "y_max_rate", R.y_rate); R.z_rate = num(*r, "z_max_rate", R.z_rate);
        R.accel = num(*r, "acceleration", R.accel);
        if (!(R.x_max > R.x_min) || !(R.y_max > R.y_min) || !(R.z_rate > 0) || !(R.x_rate > 0) || !(R.y_rate > 0) || !(R.plate_tol >= 0))
            throw std::runtime_error(path + ": reach needs x_min < x_max, y_min < y_max, rates > 0 and plate_tol >= 0");
    }
    // the firmware measures tools at anchor 1 + (181, 181); anchor 1 = the bracket's inside corner
    m.sensor_x = m.bracket.ix() + 181;
    m.sensor_y = m.bracket.iy() + 181;
    if (const Json* sp = j.get("tool_sensor_point")) {
        m.sensor_x = num(*sp, "x", m.sensor_x);
        m.sensor_y = num(*sp, "y", m.sensor_y);
        m.sensor_explicit = true;
    }
    if (const Json* c = j.get("clamp")) {
        m.clamp.length = num(*c, "length", m.clamp.length);
        m.clamp.width = num(*c, "width", m.clamp.width);
        m.clamp.thickness = num(*c, "thickness", m.clamp.thickness);
        m.clamp.screw_head = num(*c, "screw_head", m.clamp.screw_head);
        const Json* me = c->get("screw_head_measured");
        m.clamp.screw_measured = me && me->t == Json::T::Bool && me->b;
    }
    if (const Json* p = j.get("probe_stylus")) {
        m.probe_stylus = num(*p, "diameter", m.probe_stylus);
        const Json* me = p->get("measured");
        m.probe_stylus_measured = me && me->t == Json::T::Bool && me->b;
    }
    if (const Json* fs = j.get("facts"))
        for (auto& e : fs->arr) {
            MachineFact f;
            f.item = str(e, "item", "");
            f.value = str(e, "value", "");
            f.status = str(e, "status", "Unverified");
            f.source = str(e, "source", "");
            m.facts.push_back(f);
        }
    m.z_travel = num(j, "z_travel", m.z_travel);
    if (const Json* cp = j.get("clearance_position")) {  // 
        m.clear_x = num(*cp, "x", m.clear_x);
        m.clear_y = num(*cp, "y", m.clear_y);
        m.clear_z = num(*cp, "z", m.clear_z);
    }
    m.max_tool_number = (int)num(j, "max_tool_number", m.max_tool_number);
    return m;
}

std::vector<KeepOut> keepouts_from_json(const Json& arr, const std::string& what) {
    std::vector<KeepOut> out;
    for (auto& e : arr.arr) {
        KeepOut k;
        k.id = str(e, "id", "keepout");
        k.name = str(e, "name", k.id);
        k.x0 = num(e, "x_min", NAN); k.x1 = num(e, "x_max", NAN);
        k.y0 = num(e, "y_min", NAN); k.y1 = num(e, "y_max", NAN);
        if (std::isnan(k.x0) || std::isnan(k.x1) || std::isnan(k.y0) || std::isnan(k.y1) || k.x1 <= k.x0 || k.y1 <= k.y0)
            throw std::runtime_error(what + ": keep-out '" + k.id + "' needs x_min < x_max and y_min < y_max");
        k.z_top = num(e, "z_top", NAN);
        const Json* me = e.get("measured");
        k.measured = me && me->t == Json::T::Bool && me->b;
        k.note = str(e, "note", "");
        out.push_back(k);
    }
    return out;
}

std::vector<KeepOut> bracket_keepouts(const Bracket& b) {
    std::vector<KeepOut> out;
    const char* note = "L-bracket arm (Makera anchor). Size from Makera's controller / Z1 config, height a guess: measure it.";
    KeepOut x;
    x.id = "bracket_x";
    x.name = "L-bracket (X arm)";
    x.x0 = b.x0; x.x1 = b.x0 + b.arm_x; x.y0 = b.y0; x.y1 = b.y0 + b.width;
    x.z_top = b.height;
    x.measured = b.measured;
    x.clearance = b.clearance;
    x.bracket = true;
    x.note = note;
    KeepOut y = x;
    y.id = "bracket_y";
    y.name = "L-bracket (Y arm)";
    y.x0 = b.x0; y.x1 = b.x0 + b.width; y.y0 = b.y0; y.y1 = b.y0 + b.arm_y;
    out.push_back(x);
    out.push_back(y);
    return out;
}

const char* stock_snap_key(StockSnap s) {
    switch (s) {
        case StockSnap::Bracket: return "bracket";
        case StockSnap::BracketX: return "bracket_x";
        case StockSnap::BracketY: return "bracket_y";
        case StockSnap::Centre: return "centre";
        default: return "";
    }
}
StockSnap stock_snap_from_key(const std::string& k) {
    if (k == "bracket") return StockSnap::Bracket;
    if (k == "bracket_x") return StockSnap::BracketX;
    if (k == "bracket_y") return StockSnap::BracketY;
    if (k == "centre" || k == "center") return StockSnap::Centre;
    return StockSnap::Free;
}

bool stock_snap_position(const Machine& m, StockSnap s, double L, double W, double cx, double cy, double& x, double& y) {
    const Bracket& b = m.bracket;
    auto clampv = [](double v, double lo, double hi) { return hi < lo ? lo : std::min(std::max(v, lo), hi); };
    switch (s) {
        case StockSnap::Bracket: x = b.ix(); y = b.iy(); return true;
        case StockSnap::BracketX:  // front face on the X arm, anywhere along it right of the Y arm
            y = b.iy();
            x = clampv(cx, b.ix(), m.bed_x - L);
            return true;
        case StockSnap::BracketY:  // left face on the Y arm, anywhere along it behind the X arm
            x = b.ix();
            y = clampv(cy, b.iy(), m.bed_y - W);
            return true;
        case StockSnap::Centre: x = (m.bed_x - L) / 2; y = (m.bed_y - W) / 2; return true;
        default: x = cx; y = cy; return true;
    }
}

StockSnap stock_snap_of(const Machine& m, bool bracket_on, double L, double W, double x, double y) {
    const double e = 0.01;
    if (bracket_on) {
        const Bracket& b = m.bracket;
        const bool on_x = std::fabs(y - b.iy()) < e && x >= b.ix() - e, on_y = std::fabs(x - b.ix()) < e && y >= b.iy() - e;
        if (on_x && on_y) return StockSnap::Bracket;
        if (on_x) return StockSnap::BracketX;
        if (on_y) return StockSnap::BracketY;
    }
    if (std::fabs(x - (m.bed_x - L) / 2) < e && std::fabs(y - (m.bed_y - W) / 2) < e) return StockSnap::Centre;
    return StockSnap::Free;
}

void snap_stock_drag(const Machine& m, bool bracket_on, double L, double W, double& x, double& y, double grid, double tol, double front,
                     bool* front_snapped) {
    if (front_snapped) *front_snapped = false;
    // candidates per axis: bracket face, bed edges (both sides), grid; the nearest within tol wins
    auto pick = [&](double v, std::vector<double> c) {
        double best = v, bd = tol;
        for (double t : c)
            if (std::fabs(t - v) <= bd) { bd = std::fabs(t - v); best = t; }
        if (best == v && grid > 0) {
            const double g = std::round(v / grid) * grid;
            if (std::fabs(g - v) <= tol) best = g;
        }
        return best;
    };
    std::vector<double> cx = {0.0, m.bed_x - L, (m.bed_x - L) / 2}, cy = {front > 0 ? front : 0.0, m.bed_y - W, (m.bed_y - W) / 2};
    if (bracket_on) { cx.push_back(m.bracket.ix()); cy.push_back(m.bracket.iy()); }
    x = pick(x, cx);
    y = pick(y, cy);
    if (front > 0 && y < front - 1e-9) {  // against the plate's front edge -> the front-edge rule
        y = front;
        if (front_snapped) *front_snapped = true;
    }
    // never onto the bracket: push out of its arms along the shorter way
    if (bracket_on) {
        for (auto& k : bracket_keepouts(m.bracket)) {
            if (!(x < k.x1 && x + L > k.x0 && y < k.y1 && y + W > k.y0)) continue;
            const double px = k.x1 - x, py = k.y1 - y;
            if (px < py) x = k.x1; else y = k.y1;
        }
    }
}

std::vector<std::string> check_stock_on_bed(const Machine& m, double L, double W, double sx, double sy, bool bracket_on) {
    std::vector<std::string> out;
    char b[256];
    // a board may overhang the plate (reach, not the plate, limits the job); its middle must be on the plate
    const double cx = sx + L / 2, cy = sy + W / 2;
    if (cx < 0 || cy < 0 || cx > m.bed_x || cy > m.bed_y) {
        std::snprintf(b, sizeof b, "stock %.1f x %.1f mm at bed X%.1f Y%.1f: its middle is off the %.0f x %.0f mm bed plate", L, W, sx, sy,
                      m.bed_x, m.bed_y);
        out.push_back(b);
    }
    for (auto& k : m.keepouts) {
        if (sx < k.x1 && sx + L > k.x0 && sy < k.y1 && sy + W > k.y0) {
            std::snprintf(b, sizeof b, "stock overlaps the %s (X%.1f..%.1f Y%.1f..%.1f on the bed)", k.name.c_str(), k.x0, k.x1, k.y0, k.y1);
            out.push_back(b);
        }
    }
    if (bracket_on)
        for (auto& k : bracket_keepouts(m.bracket)) {
            const double e = 1e-6;
            if (sx < k.x1 - e && sx + L > k.x0 + e && sy < k.y1 - e && sy + W > k.y0 + e) {
                std::snprintf(b, sizeof b, "stock overlaps the %s (X%.1f..%.1f Y%.1f..%.1f on the bed)", k.name.c_str(), k.x0, k.x1, k.y0, k.y1);
                out.push_back(b);
            }
        }
    return out;
}

std::vector<std::string> stock_overhang(const Machine& m, double L, double W, double sx, double sy) {
    std::vector<std::string> out;
    char b[200];
    auto side = [&](double over, const char* where) {
        if (over <= 0.05) return;
        std::snprintf(b, sizeof b, "the stock overhangs the bed plate's %s edge by %.1f mm (nothing beyond the plate was measured: check "
                      "it is clear)", where, over);
        out.push_back(b);
    };
    side(-sx, "left");
    side(-sy, "front");
    side(sx + L - m.bed_x, "right");
    side(sy + W - m.bed_y, "back");
    return out;
}

// ---- reach --------------------------------------------------------------------------------------------------
ReachRect machine_reach(const Machine& m) {
    const Bracket& b = m.bracket;
    const Reach& r = m.reach;
    ReachRect q;
    q.x0 = b.ix() + (r.x_min - b.anchor_mx);
    q.y0 = b.iy() + (r.y_min - b.anchor_my);
    q.x1 = b.ix() + (r.x_max - b.anchor_mx);
    q.y1 = b.iy() + (r.y_max - b.anchor_my);
    return q;
}

double reach_tol(const Machine& m, bool against_bracket) { return against_bracket ? 0.0 : m.reach.plate_tol; }

std::string reach_source_label(const Machine& m) {
    const Reach& r = m.reach;
    std::string s = r.calibrated.empty()
                        ? std::string("anchor 1 and soft limits from config.txt of the measured machine; bed plate tied to anchor 1 by the "
                                      "L-bracket's position (photo, UNVERIFIED)")
                        : r.calibrated;
    return s;
}

void anchor1_offset(const Machine& m, double px, double py, double& ox, double& oy) {
    const Bracket& b = m.bracket;
    ox = (px - b.ix()) + (b.anchor_mx - m.reach.cfg_anchor_mx);
    oy = (py - b.iy()) + (b.anchor_my - m.reach.cfg_anchor_my);
}

bool apply_reach_calibration(Machine& m, const ReachCalibration& c, std::string& err) {
    Bracket& b = m.bracket;
    double ax = NAN, ay = NAN;
    std::string how;
    if (c.use_piece) {
        if (!std::isfinite(c.origin_mx) || !std::isfinite(c.origin_my) || !std::isfinite(c.carve_x) || !std::isfinite(c.carve_y) ||
            !std::isfinite(c.dist_left) || !std::isfinite(c.dist_front) || !std::isfinite(c.board_x) || !std::isfinite(c.board_y)) {
            err = "test piece: fill in the origin's machine X/Y, the carving's edges in the file, both measured distances and where the "
                  "board sat";
            return false;
        }
        // the board's left edge in machine X = origin + carving edge in the file - measured distance; the plate's left edge is
        // board_x further left, and anchor 1 is the bracket's inside corner from there
        ax = c.origin_mx + c.carve_x - c.dist_left - c.board_x + b.ix();
        ay = c.origin_my + c.carve_y - c.dist_front - c.board_y + b.iy();
        how = "test piece";
    } else if (c.use_jog) {
        if (!std::isfinite(c.jog_mx) || !std::isfinite(c.jog_my)) {
            err = "enter the machine X and Y Makera's app shows over the bracket's inside corner";
            return false;
        }
        ax = c.jog_mx;
        ay = c.jog_my;
        how = "jog to anchor 1";
    } else {
        err = "nothing to calibrate";
        return false;
    }
    if (std::fabs(ax - m.reach.cfg_anchor_mx) > 10 || std::fabs(ay - m.reach.cfg_anchor_my) > 10) {
        char e[200];
        std::snprintf(e, sizeof e, "anchor 1 would move to machine X %.2f Y %.2f, more than 10 mm from the config (%.2f, %.2f): check the "
                      "numbers", ax, ay, m.reach.cfg_anchor_mx, m.reach.cfg_anchor_my);
        err = e;
        return false;
    }
    b.anchor_mx = ax;
    b.anchor_my = ay;
    b.anchor_measured = true;
    char s[200];
    std::snprintf(s, sizeof s, "measured %s (%s): anchor 1 at machine X %.2f Y %.2f", c.date.empty() ? "(no date)" : c.date.c_str(),
                  how.c_str(), ax, ay);
    b.anchor_source = s;
    m.reach.calibrated = s;
    // a test piece ties the plate to anchor 1 itself: only the board's placement and the caliper remain (+-0.3 mm)
    if (c.use_piece) m.reach.plate_tol = std::min(m.reach.plate_tol, 0.3);
    return true;
}

ReachCalibration reach_calibration_from_json(const Json& j) {
    ReachCalibration c;
    auto nb = [&](const char* k, double d) { return num(j, k, d); };
    const Json* u = j.get("use_jog");
    c.use_jog = u && u->t == Json::T::Bool && u->b;
    u = j.get("use_piece");
    c.use_piece = u && u->t == Json::T::Bool && u->b;
    c.jog_mx = nb("jog_mx", NAN); c.jog_my = nb("jog_my", NAN);
    c.origin_mx = nb("origin_mx", NAN); c.origin_my = nb("origin_my", NAN);
    c.carve_x = nb("carve_x", NAN); c.carve_y = nb("carve_y", NAN);
    c.dist_left = nb("dist_left", NAN); c.dist_front = nb("dist_front", NAN);
    c.board_x = nb("board_x", 0); c.board_y = nb("board_y", 0);
    c.date = str(j, "date", "");
    return c;
}

std::string reach_calibration_to_json(const ReachCalibration& c) {
    auto n = [](double v) {
        if (!std::isfinite(v)) return std::string("null");
        char b[40];
        std::snprintf(b, sizeof b, "%.3f", v);
        return std::string(b);
    };
    std::string s = "{\"use_jog\": " + std::string(c.use_jog ? "true" : "false") + ", \"jog_mx\": " + n(c.jog_mx) + ", \"jog_my\": " + n(c.jog_my) +
                    ", \"use_piece\": " + (c.use_piece ? "true" : "false") + ", \"origin_mx\": " + n(c.origin_mx) + ", \"origin_my\": " +
                    n(c.origin_my) + ", \"carve_x\": " + n(c.carve_x) + ", \"carve_y\": " + n(c.carve_y) + ", \"dist_left\": " + n(c.dist_left) +
                    ", \"dist_front\": " + n(c.dist_front) + ", \"board_x\": " + n(c.board_x) + ", \"board_y\": " + n(c.board_y) +
                    ", \"date\": \"" + c.date + "\"}";
    return s;
}

}  // namespace z1

namespace z1 {

std::vector<std::pair<std::string, std::string>> parse_config_txt(const std::string& text) {
    std::vector<std::pair<std::string, std::string>> out;
    size_t pos = 0;
    while (pos <= text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == std::string::npos) nl = text.size();
        std::string line = text.substr(pos, nl - pos);
        pos = nl + 1;
        const size_t hash = line.find('#');
        if (hash != std::string::npos) line.resize(hash);
        auto ws = [](char c) { return c == ' ' || c == '\t' || c == '\r'; };
        size_t a = 0;
        while (a < line.size() && ws(line[a])) ++a;
        size_t k = a;
        while (k < line.size() && !ws(line[k])) ++k;
        size_t v = k;
        while (v < line.size() && ws(line[v])) ++v;
        size_t e = line.size();
        while (e > v && ws(line[e - 1])) --e;
        if (k == a || v >= e) continue;  // blank, comment only, or a key without a value
        const std::string key = line.substr(a, k - a), val = line.substr(v, e - v);
        bool replaced = false;
        for (auto& kv : out)
            if (kv.first == key) { kv.second = val; replaced = true; }
        if (!replaced) out.emplace_back(key, val);
    }
    return out;
}

bool config_number(const std::vector<std::pair<std::string, std::string>>& cfg, const std::string& key, double& out) {
    for (auto& kv : cfg)
        if (kv.first == key) {
            char* end = nullptr;
            const double d = std::strtod(kv.second.c_str(), &end);
            if (end == kv.second.c_str()) return false;
            out = d;
            return true;
        }
    return false;
}

}  // namespace z1
