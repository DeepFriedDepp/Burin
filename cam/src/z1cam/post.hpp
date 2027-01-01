// Z1 post-processor: writes the G-code dialect the linter (lint.hpp) checks.
// Every emitted construct is one seen in Makera Studio's exports; nothing else.
#pragma once
#include <cmath>
#include <string>
#include <vector>

#include "z1cam/job.hpp"
#include "z1cam/toolpath.hpp"

namespace z1 {

void mkr_head(std::ostream& h);  // the first three records of every file
// ... and the material, stock, origin, program, unit and top-speed records of the files that are not made by post_z1
void mkr_stock(std::ostream& h, const Job& job, double diameter, double origin_x);

struct PostStats {
    double cut_seconds = 0;     // G1 length / feed
    double rapid_length = 0;    // mm of G0 travel (time needs a rapid rate, unknown)
    double rapid_seconds = 0;   // 0 if the job gives no rapid_feed_estimate
    long long lines = 0;
    std::vector<double> op_cut_seconds;  // per operation (G1 length / feed)
    double ex0 = 0, ey0 = 0, ex1 = 0, ey1 = 0;  // working area: X/Y extent of every toolpath + its tool radius (stock frame)
    double cx0 = 0, cy0 = 0, cx1 = 0, cy1 = 0;  // the path box, tool centre of every move (stock frame)
    long long z_capped = 0;                     // Z-only G1 moves written at the Z max rate instead of a faster feed
    int air_lines = 0;                          // air commands written (0 unless the job turns them on)
};

// partial, per-bit and resume files.
struct PostOptions {
    std::vector<std::string> top_comments;  // "; ..." lines right after the ;@MKR header (the Z-reference block)
    std::vector<int> op_numbers;            // the job's operation number of each entry of `ops` (RESTART comments); empty = 1..n
    bool no_routines = false;               // never write machine routines (a file after the first: no probing on cut stock)
    // resume: ops[0] starts at its restart mark `resume_mark` (index into ops[0].marks): G0 over it at safe Z, G0 down to
    // `resume_approach_z` (stock frame; NaN = start Z), G1 plunge at the plunge feed, then the pass from that mark on
    int resume_mark = -1;
    double resume_approach_z = NAN;
};

// Writes the job in the Z1 dialect. Internal coordinates are the stock frame; the file is written in the
// job's work-origin frame (job.origin). Machine routines (job.routines) go before the first toolpath.
// `plan` (optional) receives the routine plan that was written.
// Every restart mark of an operation is written as a comment line "; RESTART op N <kind> <number>" and the move after it
// carries all of X, Y, Z (and F for G1), so the file from that line on does not depend on the lines before it.
std::string post_z1(const Job& job, const std::vector<OpPath>& ops, PostStats* stats, RoutinePlan* plan = nullptr,
                    const PostOptions* po = nullptr);
// the toolpaths (each pass's box, the margin-scan box, both Auto Z points) against the reach for the job's placement,
// and, for a board placed by eye that is short, the header comments every file of it carries ("REACH WARNING ...").
ReachVerdict toolpath_reach(const Job& job, const std::vector<OpPath>& ops);
std::vector<std::string> reach_header_comments(const Job& job, const std::vector<OpPath>& ops);
// The routine plan for a job with the given X/Y extent (stock frame) - what post_z1 writes.
// (cx0..cy1: the path box, tool centre, stock frame; NaN = take ex0..ey1)
RoutinePlan job_routine_plan(const Job& job, const std::vector<OpPath>& ops, double ex0, double ey0, double ex1, double ey1,
                             double cx0 = NAN, double cy0 = NAN, double cx1 = NAN, double cy1 = NAN);
// the air-test file (spindle off, Z20 over the work origin, air on 5 s / off / on 5 s / off with the spindle-fan
// switch M811 / M812); `auto_mode` instead tests Auto Blow (M331.1 + a short spindle run at 20 mm, then M332.1). UNVERIFIED.
std::string air_test_gcode(bool auto_mode);
std::string fmt2(double v);  // 2 decimals, trailing zeros removed ("-1", "80.13")
// the restart marker line for this job's format: "; RESTART op 2 row 37" or ";R2.37"
std::string restart_marker_line(const GcodeFormat& f, int op, int kind, int number);
// the text a G-code FILE gets: CR LF line ends when the format says so (Makera's own files). The posted
// text stays LF in memory (the guard, the resume reader and the views read it); only the file on disk differs, by line ends.
std::string gcode_file_text(const std::string& gcode, const GcodeFormat& f);
// Reads either form; false if the line is no restart marker. kind: 0 row, 1 level, 2 rest, 3 start.
bool parse_restart_marker(const std::string& line, int& op, int& kind, int& number);

}  // namespace z1
