// Animated material-removal playback for the app: replays the G-code move by move on a height
// map (cutting part of each tool), so the stock can be shown at any point of the program.
//
// This is for looking at the job before sending it. The verified checks (collisions, rapids,
// gouges) stay with z1guard, whose 0.1 mm simulation runs separately.
#pragma once
#include <vector>

#include "z1cam/gcode.hpp"
#include "z1cam/stocksim.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

class StockPlayer {
public:
    // max_cells bounds the height map (cell size = max(0.1, sqrt(L*W/max_cells))). Rapids are timed with the
    // Z1 firmware's built-in limits (rapid_seconds), or at rapid_mm_min when it is > 0. Routine moves (the
    // firmware's own motion, Move::fw) are played and timed but never cut.
    StockPlayer(const GCodeFile& g, const std::vector<Tool>& tools, double L, double W, double H, double max_cells = 4e5,
                double rapid_mm_min = 0);

    size_t moves() const { return m_moves.size(); }
    double total_time() const { return m_moves.empty() ? 0 : m_end[m_moves.size() - 1]; }  // seconds
    // Show the stock at machining time t (seconds): whole moves before t, and the current move up to t.
    // Spends at most budget_ms (<= 0: no limit); returns true when t is reached.
    bool seek_time(double t, double budget_ms);
    double time() const { return m_t; }           // time reached so far
    size_t current() const { return m_cur; }      // index of the move at time()
    const Move& move(size_t i) const { return m_moves[i]; }
    size_t file_index(size_t i) const { return m_orig[i]; }  // index of move i in the G-code file's move list
    V3 tool_tip() const { return m_tip; }        // tool tip at time()
    int tool_number() const { return m_moves.empty() ? 0 : m_moves[std::min(m_cur, m_moves.size() - 1)].tool; }
    double time_of_move(size_t i) const { return i == 0 ? 0 : m_end[i - 1]; }
    // the height map as a SimResult (no collision data); changes when version() changes
    const SimResult& view() const { return m_view; }
    int version() const { return m_version; }

private:
    void reset();
    void stamp(const Move& m, double f0, double f1);
    std::vector<Move> m_moves;
    std::vector<double> m_end;   // machining time at the end of each move
    std::vector<size_t> m_orig;
    std::vector<Tool> m_tools;
    double m_H = 0;
    SimResult m_view;
    // checkpoints of the height map, every m_every moves (taken while playing forward)
    size_t m_every = 1000;
    struct Checkpoint {
        size_t move;
        std::vector<float> stock;
        std::vector<short> cut_tool;
    };
    std::vector<Checkpoint> m_checkpoints;
    size_t m_done = 0;     // moves fully applied
    double m_part = 0;     // fraction of move m_done already applied
    size_t m_cur = 0;
    double m_t = 0;
    V3 m_tip{0, 0, 15};
    int m_version = 0;
};

}  // namespace z1
