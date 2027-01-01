// internal threads with a thread mill. The mill goes down the middle of a hole that is already there, then climbs one
// pitch per turn against the wall, anticlockwise (a right-hand thread, climb milling with M3). That is right for a mill with one row of
// teeth and for one with many, so the number of teeth (not in Makera's library) does not matter. The planner is a branch of make_2d.
#pragma once
#include <string>
#include <vector>

#include "z1cam/gcode.hpp"
#include "z1cam/guard.hpp"
#include "z1cam/stocksim.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

std::string thread_name(const Tool& t);  // "M3 x 0.5"

// Every move of every thread mill in the file, on its own (nothing from the planner): straight down the middle of a hole that is open
// for it, one pitch per turn the right way round, out over the top, the right diameter, and enough wall left to cut the thread in.
std::vector<ThreadHole> check_threads(const GCodeFile& g, const std::vector<Tool>& tools, const StockGrid* initial, std::vector<Violation>& bad);

}  // namespace z1
