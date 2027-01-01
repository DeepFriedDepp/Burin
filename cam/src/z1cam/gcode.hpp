// Z1 G-code reader: moves with modal state, ;@MKR| header records, word statistics.
//
// Coordinates: the file is written relative to its work origin (;@MKR|ORIGIN). The reader shifts
// every move into the *stock frame* (X0 Y0 = stock front-left, Z0 = stock top) so the guard and the
// simulator never depend on the origin choice; `origin_shift` converts back (file = stock - shift).
//
// Machine routines: lines with M480.x / M495 and tool changes (T<n> M6) are routine
// events, never moves. With ParseEnv::expand the reader also adds the firmware's own motion for each
// routine as synthetic moves (Move::fw), modelled from the Z1 firmware source, so routines are
// simulated and checked like any other move.
#pragma once
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "z1cam/geom.hpp"

namespace z1 {

struct Move {
    V3 a, b;          // start/end tool-tip position (mm, stock frame)
    int motion = 0;   // 0 = G0, 1 = G1 (arcs are recorded as 2/3 and linearised by the caller)
    double feed = 0;  // mm/min (modal), 0 if never set
    int tool = -1;    // active T number (after M6); -1 = none yet, 0 = the wired probe
    int toolpath = 0; // ;@MKR|TOOLPATH_START number (0 = before the first toolpath: routines)
    int line = 0;     // 1-based source line
    bool spindle = false;  // spindle running (M3/M4 seen, no M5 since)
    bool fw = false;       // synthetic: motion the firmware makes by itself during a routine
    unsigned char fwkind = 0;  // synthetic moves: 1 = tool-change trip to the sensor, 2 = probing / leveling, 3 = trace / go-to
    int routine = -1;      // index into GCodeFile::routines, -1 = ordinary program move
};

struct HeaderRecord {
    std::string key;
    std::map<std::string, std::string> kv;
    int line = 0;
};

struct Event {
    int line;
    std::string text;
};

// A machine routine in the file: a "; Burin routine: <title>" block, or a routine command outside such a
// block (tool change, M495, M480).
struct RoutineEvent {
    int line = 0;
    std::string kind;   // "origin_set", "probe_change", "tool_change", "sensor", "xy_probe", "z_probe", "leveling", "margin", "trace", "block"
    std::string title;
    bool unverified = false;   // the block's title says UNVERIFIED, or a routine command outside our blocks
    int tool = -1;             // tool after the routine (tool changes)
    size_t move_begin = 0, move_end = 0;  // moves [begin, end) belonging to it (synthetic and labelled)
};

// What the reader needs to model the firmware's own motion (expand = true).
struct ParseEnv {
    bool expand = false;
    double stock_x = 0, stock_y = 0;     // stock front-left corner on the bed
    double sensor_x = 181, sensor_y = 181, sensor_top = 0;  // tool-sensor measuring point (bed coords, top above the bed)
    double z_travel = 100;               // bed to the top of Z travel
    double clear_z = -3;                 // the firmware's clearance position, machine Z (config.txt coordinate.clearance_z)
    double probe_tip = 2;                // default stylus diameter when a routine line gives none
    // firmware rates (Z1 built-in config): probe fast / slow (mm/min), margin trace (mm/min)
    double probe_fast = 500, probe_slow = 100, margin_rate = 1000;
    // anchor 1 (the L-bracket's inside corner) in machine and bed coordinates: checks a G10 L2 P0 origin line
    bool anchor_known = false;
    double anchor_mx = 0, anchor_my = 0, anchor_bx = 0, anchor_by = 0;
};

struct GCodeFile {
    std::string path;
    int n_lines = 0;
    std::vector<HeaderRecord> header;      // all ;@MKR| records in order
    std::vector<Move> moves;
    std::map<std::string, int> codes;      // "G0","G1","M3","T2",... counts
    std::map<char, int> letters;           // word letter counts
    int axis_a_line = 0;  // first line that turns the 4th axis (0 = none); the leveling command's own A word (a size) is not one
    std::map<char, int> max_decimals;
    std::vector<Event> events;             // non-motion code lines (tool, spindle, modes, routines)
    std::vector<Event> unknown_lines;      // lines we could not parse
    int thumbnail_lines = 0;
    bool absolute = true;                  // last G90/G91 state
    bool metric = true;                    // last G21/G20 state
    bool saw_g90 = false, saw_g21 = false;
    int first_motion_line = 0;
    V3 origin_shift{};                     // origin position in the stock frame (file coord = stock - shift)
    std::string origin_type = "topFrontLeft";
    bool origin_known = false;             // ORIGIN record understood
    std::vector<RoutineEvent> routines;
    std::vector<Event> routine_lines;      // the routine command lines themselves (M480 / M495 / T0 M6 ...)
    std::vector<Event> routine_errors;     // routine problems found while reading (origin mismatch, probe misses a face, ...)
    bool expanded = false;
    double probe_tip = 2;                  // stylus diameter used by the routines (from the lines)

    const HeaderRecord* first(const std::string& key) const;
    std::vector<const HeaderRecord*> all(const std::string& key) const;
    V3 to_file(const V3& p) const { return {p.x - origin_shift.x, p.y - origin_shift.y, p.z - origin_shift.z}; }
};

// G0 time with the Z1 firmware's built-in limits: 2000 mm/min seek rate, X/Y 1200 mm/min, Z 600 mm/min
// (configZ1.default; the machine's own settings may differ).
inline double rapid_seconds(const V3& a, const V3& b) {
    if (std::isnan(a.x) || std::isnan(a.z) || std::isnan(b.x) || std::isnan(b.z)) return 0;
    const double dx = std::fabs(b.x - a.x), dy = std::fabs(b.y - a.y), dz = std::fabs(b.z - a.z);
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    double t = len / 2000.0;
    if (dx / 1200.0 > t) t = dx / 1200.0;
    if (dy / 1200.0 > t) t = dy / 1200.0;
    if (dz / 600.0 > t) t = dz / 600.0;
    return t * 60.0;
}

// G1 time as the firmware runs it: the feed, slowed so no axis goes faster than its max rate (config.txt of this
// machine: X / Y 1200, Z 600 mm/min). A plunge at F1000 takes as long as at F600.
inline double feed_seconds(const V3& a, const V3& b, double feed, double xr = 1200, double yr = 1200, double zr = 600) {
    if (std::isnan(a.x) || std::isnan(a.z) || std::isnan(b.x) || std::isnan(b.z) || !(feed > 0)) return 0;
    const double dx = std::fabs(b.x - a.x), dy = std::fabs(b.y - a.y), dz = std::fabs(b.z - a.z);
    double t = std::sqrt(dx * dx + dy * dy + dz * dz) / feed;
    if (dx / xr > t) t = dx / xr;
    if (dy / yr > t) t = dy / yr;
    if (dz / zr > t) t = dz / zr;
    return t * 60.0;
}

GCodeFile load_gcode(const std::string& path, const ParseEnv* env = nullptr);
GCodeFile parse_gcode(const std::string& text, const std::string& name = "<memory>", const ParseEnv* env = nullptr);

}  // namespace z1
