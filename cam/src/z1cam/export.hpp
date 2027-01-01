// choose which passes to export, one file per bit, and resume a pass from where it failed. Every file is made
// from the toolpaths the last calculation planned (PipelineResult::paths) and checked by the guard on the stock it really
// starts on (PipelineResult::chain, or the stock at the restart point). Nothing here talks to the machine.
#pragma once
#include <string>
#include <vector>

#include "z1cam/pipeline.hpp"

namespace z1 {

// An uncut spot at stock-top height for re-probing Z after a cut.
struct ProbeSpot {
    bool found = false;
    double need_r = 3.0;    // radius of flat, uncut stock top the probe needs (ASSUMED: 2 mm stylus + positioning)
    double x = 0, y = 0;    // stock frame (mm, X0 Y0 = the stock's front-left corner)
    double r = 0;           // radius of uncut stock top around it (mm)
    double fx = 0, fy = 0;  // the file's work coordinates
    double ox = 0, oy = 0;  // offset from the file's path minimum corner (the form Makera's "Path Origin" asks for; UNVERIFIED)
    bool have_offset = false;
};
// `gcode` (optional): the file whose path minimum corner the offset is measured from.
ProbeSpot find_probe_spot(const Job& job, const StockGrid& stock, const std::string& gcode = std::string(), double need_r = 3.0);
// The Z-reference block for a file that starts on cut stock: plain ASCII lines (file comments) or markdown (setup sheet).
std::vector<std::string> zref_lines(const ProbeSpot& p, bool markdown);

struct ExportPart {
    std::string name;                  // file base name ("JOB_T1_roughing")
    std::vector<int> paths;            // toolpaths in the file (0-based indices into PipelineResult::paths)
    std::string gcode, setup_sheet;
    std::string verdict;               // the guard's: PASS / UNCHECKED / FAIL; "REFUSED" = not made (refusal says why)
    std::string refusal;
    GuardReport guard;
    bool after_first = false;          // starts on stock that earlier passes cut: carries the Z-reference block
    ProbeSpot probe;
    double seconds = 0;                // estimated: G1 length / feed + G0 at the firmware's rapid limits
    std::vector<std::string> assumed_done;
    // resume only
    bool resume = false;
    int resume_path = -1, resume_mark = -1, failed_line = 0;
    std::string restart_comment;       // "RESTART op 2 row 35"
    std::string restart_line;          // that marker as the file writes it ("; RESTART op 2 row 35" or ";R2.35")
    std::string how;                   // where the failure point is and where it backs up to
    bool matches_full = false;         // the pass after the restart line reads exactly as in the full job file
    int matched_lines = 0;
    double entry_z = 0, restart_z = 0, restart_x = 0, restart_y = 0;  // stock frame
};

// The selected toolpaths (ascending, consecutive) as one file, checked on the stock the toolpaths before the first leave.
ExportPart export_selection(const Job& job, const PipelineResult& R, const std::vector<int>& paths, const std::string& name, int threads);
// One file per bit: consecutive toolpaths with the same bit, named JOB_T<n>_<type>.
std::vector<ExportPart> export_per_bit(const Job& job, const PipelineResult& R, const std::string& job_name, int threads);
// The groups export_per_bit makes (toolpath indices per file) and their names.
std::vector<std::pair<std::string, std::vector<int>>> per_bit_groups(const PipelineResult& R, const std::string& job_name);
// The exact text export_selection writes for these toolpaths (no guard run): to read line numbers of a file that was running.
std::string export_text(const Job& job, const PipelineResult& R, const std::vector<int>& paths, ProbeSpot* probe = nullptr);

struct ResumeRequest {
    enum class By { Line, Percent, Move };
    By by = By::Line;
    double value = 0;                  // line (1-based, of the running file), percent done (0..100, of its bytes) or move index (full file)
    std::string file_text;             // the file that was running; empty = the full job file (PipelineResult::gcode)
    std::vector<int> file_paths;       // the toolpaths it holds (indices into PipelineResult::paths); empty = all
    int back = -1;                     // restart points to back up by; -1 = 2 rows / 1 level
    bool later = true;                 // also the passes after it
};
ExportPart export_resume(const Job& job, const PipelineResult& R, const ResumeRequest& rq, const std::string& job_name, int threads);

// (rescue export): the guard run of an export file with these base options (R.guard_options, changed), the part
// setup sheet, and the time estimate of a file.
GuardReport guard_export(const PipelineResult& R, const GuardOptions& base, const std::string& text, const std::string& name,
                         const std::vector<int>& paths, std::shared_ptr<const StockGrid> initial, const std::string& note, int threads);
std::string part_sheet_text(const Job& job, const PipelineResult& R, const ExportPart& E);
double estimate_export_seconds(const std::string& gcode);

// The line (1-based) of `text` that `percent` of its bytes falls in (Makera's app counts bytes for its percent).
int line_at_percent(const std::string& text, double percent);
// A file's toolpath type word for file names: roughing, finishing, detail, contour ...
std::string path_type_word(const OpPath& P);

}  // namespace z1
