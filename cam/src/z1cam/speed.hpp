// Speed Mode: you pick how much accuracy to trade; the planner finds a faster job within
// that budget and within the tool's and the machine's limits. The guard is unchanged: Speed Mode never loosens a check.
//
// What it may change, safest first: lower lifts inside the in-process stock (guard-checked), a bigger finishing stepover
// up to the scallop budget per region (flat areas sparse, steep areas filled in), roughing stepdown / stepover / leave
// within the preset range, a capped feed increase. Never: spindle speed, the bit, reach, clipping / margin, any check.
#pragma once
#include <string>
#include <vector>

#include "z1cam/job.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

enum class SpeedLevel { Off = 0, Fast = 1, Turbo = 2 };

struct SpeedBudget {
    double scallop = 0;      // max scallop on finishing (mm)
    double extra = 0;        // max extra stock left on walls / floors (mm)
    double feed_mult = 1;    // feed cap: at most this times the material preset
    double rough_mult = 1;   // roughing stepdown / stepover: at most this times the preset (Makera publishes one value per material)
};

SpeedBudget speed_budget(SpeedLevel lv);
const char* speed_key(SpeedLevel lv);    // "off", "fast", "turbo"
const char* speed_name(SpeedLevel lv);   // "Off", "Fast", "Turbo"
SpeedLevel speed_from_key(const std::string& k);
// "SPEED MODE: Fast (scallop <= 0.10 mm, extra stock <= 0.15 mm, feed <= x1.25)"
std::string speed_banner(SpeedLevel lv);

// The level an operation runs at: its own (op.speed >= 0) or the job's.
inline SpeedLevel op_speed(const Job& job, const Operation& op) {
    return (SpeedLevel)(op.speed >= 0 ? op.speed : job.speed);
}

// why job.ops[i] (a roughing pass) stays at Normal under Speed Mode - a later relief finishing / detail bit whose
// cutting length is shorter than `relief_depth` ("roughing kept at Normal: T3 has a 4 mm flute") - or "" (Speed Mode applies).
std::string speed_rough_hold(const Job& job, size_t i, double relief_depth);

// The operation as Speed Mode plans it (Off: unchanged). `notes` says what changed and why. `max_feed` = the machine's cap.
Operation speed_adjust(const Operation& op, const Tool& t, SpeedLevel lv, double max_feed, std::vector<std::string>* notes);

}  // namespace z1
