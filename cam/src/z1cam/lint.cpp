#include "z1cam/lint.hpp"

#include <cstdlib>
#include <regex>
#include <set>

namespace z1 {

const char* sev_name(Sev s) {
    switch (s) {
        case Sev::Error: return "error";
        case Sev::Warning: return "warning";
        case Sev::Info: return "info";
    }
    return "?";
}

std::vector<LintItem> lint_z1(const GCodeFile& g, LintKind kind) {
    const bool rotary = kind == LintKind::Rotary;
    std::vector<LintItem> out;
    auto add = [&](Sev s, int line, const char* rule, const std::string& msg) { out.push_back({s, line, rule, msg}); };

    // --- header records
    if (g.header.empty() || g.header.front().key != "BEGIN")
        add(Sev::Error, 0, "header.begin", "file does not start with ;@MKR|BEGIN");
    if (!g.first("END")) add(Sev::Error, 0, "header.end", "no ;@MKR|END record");
    for (const char* k : {"SCHEMA", "MACHINE", "STOCK", "ORIGIN", "CAM", "UNIT", "TIME"})
        if (!g.first(k)) add(Sev::Error, 0, "header.record", std::string("missing ;@MKR|") + k);
    if (auto* u = g.first("UNIT"))
        if (!u->kv.count("value") || u->kv.at("value") != "mm") add(Sev::Error, u->line, "header.unit", "UNIT is not mm");
    if (auto* o = g.first("ORIGIN")) {
        if (!o->kv.count("type_name") || !g.origin_known)
            add(Sev::Error, o->line, "header.origin", "ORIGIN type is not one of Makera's ten origin names");
        else if (o->kv.at("type_name") != "topFrontLeft")
            add(Sev::Warning, o->line, "header.origin", "ORIGIN " + o->kv.at("type_name") +
                                                            ": only topFrontLeft is seen in Makera's exports (record id UNVERIFIED)");
    }
    if (auto* m = g.first("MACHINE"))
        if (!m->kv.count("id") || m->kv.at("id") != "Z1") add(Sev::Error, m->line, "header.machine", "MACHINE id is not Z1");
    std::set<int> header_tools;
    for (auto* t : g.all("TOOL")) header_tools.insert(std::atoi(t->kv.count("number") ? t->kv.at("number").c_str() : "0"));

    // --- modes before first motion
    int g90_line = 0, g21_line = 0;
    for (auto& e : g.events) {
        if (!g90_line && std::regex_search(e.text, std::regex("\\bG0*90\\b", std::regex::icase))) g90_line = e.line;
        if (!g21_line && std::regex_search(e.text, std::regex("\\bG0*21\\b", std::regex::icase))) g21_line = e.line;
    }
    if (!g90_line || (g.first_motion_line && g90_line > g.first_motion_line))
        add(Sev::Error, 0, "mode.g90", "G90 (absolute) not set before the first move");
    if (!g21_line || (g.first_motion_line && g21_line > g.first_motion_line))
        add(Sev::Error, 0, "mode.g21", "G21 (mm) not set before the first move");
    if (!g.absolute) add(Sev::Error, 0, "mode.g91", "file switches to G91 (never seen in Makera output)");

    // --- whitelist of codes
    static const std::set<std::string> ok = {"G0", "G1", "G21", "G28", "G90", "M2", "M3", "M5", "M6", "M7", "M9"};
    // machine routines: firmware commands Makera only sends live, never writes into a file
    static const std::set<std::string> routine = {"M480.1", "M480.2", "M480.3", "M480.4", "M480.10", "M495", "M400", "G10"};
    for (auto& kv : g.codes) {
        const std::string& c = kv.first;
        if (c[0] == 'T') {
            int n = std::atoi(c.c_str() + 1);
            if (n == 0 || n == 9999) {
                add(Sev::Warning, 0, "routine.probe", c + " (the wired probe) x" + std::to_string(kv.second) +
                                                          ": manual change to the probe written into the file (UNVERIFIED)");
                continue;
            }
            if (!header_tools.count(n))
                add(Sev::Error, 0, "tool.header", c + " used but no ;@MKR|TOOL record for it");
            continue;
        }
        // air commands (Auto Blow mode, the spindle-fan switch): firmware G-codes Makera's app sends live; written only
        // when the job turns air on, UNVERIFIED in a file until tried on a machine
        static const std::set<std::string> air = {"M331.1", "M332.1", "M811", "M812"};
        if (air.count(c)) {
            add(Sev::Warning, 0, "air.code", c + " x" + std::to_string(kv.second) +
                                                 ": air command written into the file (UNVERIFIED in a file: run the air-test file first)");
            continue;
        }
        if (routine.count(c)) {
            add(Sev::Warning, 0, "routine.code", c + " x" + std::to_string(kv.second) +
                                                     ": machine routine written into the file (Makera sends it live; UNVERIFIED in a file)");
            continue;
        }
        if (!ok.count(c)) {
            add(Sev::Error, 0, "code.unseen", c + " x" + std::to_string(kv.second) +
                " is not used in any Makera sample (not checked on the machine)");
        }
    }
    if (!rotary && g.axis_a_line)
        add(Sev::Error, g.axis_a_line, "axis.a", "the file turns the 4th axis (A words): only a 4th-axis job's own check can judge it");
    for (char L : {'X', 'Y', 'Z', 'A'}) {
        auto it = g.max_decimals.find(L);
        if (it != g.max_decimals.end() && it->second > 2)
            add(Sev::Warning, 0, "number.decimals", std::string(1, L) + " uses " + std::to_string(it->second) +
                " decimals; Makera writes 2 (3+ unverified on the Z1)");
    }
    for (auto& u : g.unknown_lines)
        add(Sev::Error, u.line, "parse", "unparsed line: " + u.text.substr(0, 80));
    for (auto& r : g.routine_lines)
        if (r.text.size() > 63)
            add(Sev::Error, r.line, "line.length", "routine line longer than 63 characters (the firmware reads 64-byte lines)");

    // --- per-toolpath sequence: T M6 and M3 before the first G1
    {
        bool tool_loaded = false, spindle = false, probe_loaded = false;
        int tp = 0;
        size_t mi = 0;
        // walk events and moves in line order
        std::vector<std::pair<int, int>> order;  // (line, kind) kind 0=event idx,1=move idx
        size_t ei = 0;
        while (ei < g.events.size() || mi < g.moves.size()) {
            bool take_event = mi >= g.moves.size() || (ei < g.events.size() && g.events[ei].line <= g.moves[mi].line);
            if (take_event) {
                const std::string& t = g.events[ei].text;
                if (t.rfind(";@MKR|TOOLPATH_START", 0) == 0) { ++tp; spindle = false; }
                if (std::regex_search(t, std::regex("\\bM0*6\\b", std::regex::icase))) {
                    tool_loaded = true;
                    probe_loaded = std::regex_search(t, std::regex("\\bT0*(0|9999)\\b", std::regex::icase));
                    spindle = false;
                }
                if (std::regex_search(t, std::regex("\\bM49[5]|\\bM480", std::regex::icase))) {
                    if (std::regex_search(t, std::regex("\\bM495\\s*X", std::regex::icase))) probe_loaded = true;  // M495 loads the probe
                }
                if (std::regex_search(t, std::regex("\\bM0*[34]\\b", std::regex::icase))) {
                    spindle = true;
                    if (probe_loaded) add(Sev::Error, g.events[ei].line, "seq.probe_spindle", "spindle started with the probe loaded (the firmware halts)");
                }
                if (std::regex_search(t, std::regex("\\bM0*(5|2|30)\\b", std::regex::icase))) spindle = false;
                ++ei;
            } else {
                const Move& m = g.moves[mi];
                if (m.motion == 1 && !m.fw) {
                    if (probe_loaded) add(Sev::Error, m.line, "seq.probe_cut", "G1 with the probe loaded (no tool change back to a bit)");
                    if (!tool_loaded) { add(Sev::Error, m.line, "seq.tool", "G1 before any T<n> M6"); tool_loaded = true; }
                    if (!spindle) { add(Sev::Error, m.line, "seq.spindle", "G1 with spindle off (no M3 since start/M5)"); spindle = true; }
                }
                ++mi;
            }
        }
    }

    // --- two tool changes in a row to the same tool (e.g. a routine block's T1 M6 followed by the
    // toolpath's own T1 M6). Makera's exports never repeat a change; the second one makes the machine stop again.
    {
        static const std::regex tc(R"(^\s*T0*(\d+)\s*M0*6\b)", std::regex::icase);
        static const std::regex probe_load(R"(\bM495\s*X)", std::regex::icase);  // M495 loads the probe itself
        int last = -1, last_line = 0;
        for (auto& e : g.events) {
            std::smatch m;
            if (std::regex_search(e.text, probe_load)) { last = 0; continue; }
            if (!std::regex_search(e.text, m, tc)) continue;
            const int n = std::atoi(m[1].str().c_str());
            if (n == last)
                add(Sev::Error, e.line, "tool.repeat_change",
                    "T" + std::to_string(n) + " M6 again right after the change to T" + std::to_string(n) + " on line " + std::to_string(last_line) +
                        " (a second, needless tool change)");
            last = n;
            last_line = e.line;
        }
    }

    // --- footer: M5, G28, M2 in that order after the last move
    {
        int l5 = 0, l28 = 0, l2 = 0;
        for (auto& e : g.events) {
            if (e.line < (g.moves.empty() ? 0 : g.moves.back().line)) continue;
            if (std::regex_search(e.text, std::regex("\\bM0*5\\b", std::regex::icase)) && !l5) l5 = e.line;
            if (std::regex_search(e.text, std::regex("\\bG28\\b", std::regex::icase)) && !l28) l28 = e.line;
            if (std::regex_search(e.text, std::regex("\\bM0*2\\b", std::regex::icase)) && !l2) l2 = e.line;
        }
        if (!(l5 && l28 && l2 && l5 < l28 && l28 < l2))
            add(Sev::Error, 0, "footer", "end sequence M05 / G28 / M02 missing or out of order");
    }

    // --- feed cap from header
    if (auto* mf = g.first("MAXFEEDRATE")) {
        double cap = std::atof(mf->kv.count("value") ? mf->kv.at("value").c_str() : "0");
        double fmax = 0;
        int fl = 0;
        for (auto& m : g.moves)
            if (m.motion != 0 && !m.fw && m.feed > fmax) { fmax = m.feed; fl = m.line; }
        if (cap > 0 && fmax > cap)
            add(Sev::Error, fl, "feed.cap", "feed " + std::to_string((int)fmax) + " exceeds MAXFEEDRATE " + std::to_string((int)cap));
    }
    if (g.thumbnail_lines == 0)
        add(Sev::Info, 0, "thumbnail", "no thumbnail trailer (all Makera samples have one; need is OPEN)");
    return out;
}

}  // namespace z1
