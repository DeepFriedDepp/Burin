#include "z1cam/speed.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "z1cam/post.hpp"

namespace z1 {

SpeedBudget speed_budget(SpeedLevel lv) {
    SpeedBudget b;
    switch (lv) {
        case SpeedLevel::Fast: b.scallop = 0.10; b.extra = 0.15; b.feed_mult = 1.25; b.rough_mult = 1.25; break;
        case SpeedLevel::Turbo: b.scallop = 0.25; b.extra = 0.30; b.feed_mult = 1.5; b.rough_mult = 1.5; break;
        default: break;
    }
    return b;
}

const char* speed_key(SpeedLevel lv) {
    switch (lv) {
        case SpeedLevel::Fast: return "fast";
        case SpeedLevel::Turbo: return "turbo";
        default: return "off";
    }
}
const char* speed_name(SpeedLevel lv) {
    switch (lv) {
        case SpeedLevel::Fast: return "Fast";
        case SpeedLevel::Turbo: return "Turbo";
        default: return "Off";
    }
}
SpeedLevel speed_from_key(const std::string& k) {
    if (k == "fast" || k == "Fast") return SpeedLevel::Fast;
    if (k == "turbo" || k == "Turbo") return SpeedLevel::Turbo;
    return SpeedLevel::Off;
}

std::string speed_banner(SpeedLevel lv) {
    if (lv == SpeedLevel::Off) return "";
    const SpeedBudget b = speed_budget(lv);
    char s[200];
    std::snprintf(s, sizeof s, "SPEED MODE: %s (scallop <= %s mm, extra stock <= %s mm, feed <= x%s)", speed_name(lv), fmt2(b.scallop).c_str(),
                  fmt2(b.extra).c_str(), fmt2(b.feed_mult).c_str());
    return s;
}

std::string speed_rough_hold(const Job& job, size_t i, double relief_depth) {
    if (!job.speed_rough_hold || i >= job.ops.size() || job.ops[i].type != OpType::Roughing || !(relief_depth > 0)) return "";
    for (size_t k = i + 1; k < job.ops.size(); ++k) {
        const Operation& o = job.ops[k];
        if (!is_finish(o.type)) continue;
        Tool t;
        try { t = tool_from_library(job, o.tool_id, o.tool_number); } catch (...) { continue; }
        if (t.flute > 0 && t.flute < relief_depth - 1e-9) {
            char b[200];
            std::snprintf(b, sizeof b, "roughing kept at Normal: T%d has a %s mm flute (the relief is %s mm deep)", o.tool_number,
                          fmt2(t.flute).c_str(), fmt2(relief_depth).c_str());
            return b;
        }
    }
    return "";
}

Operation speed_adjust(const Operation& in, const Tool& t, SpeedLevel lv, double max_feed, std::vector<std::string>* notes) {
    Operation op = in;
    if (lv == SpeedLevel::Off) return op;
    const SpeedBudget b = speed_budget(lv);
    char s[240];
    auto note = [&](const std::string& n) { if (notes) notes->push_back(n); };
    // 5. feed, capped: <= feed_mult x the preset, <= the machine maximum, plunge never raised, none for bits under 2 mm
    const double cut_d = t.kind == ToolKind::VBit ? 2 * t.rt : 2 * t.R;
    if (cut_d < 2 - 1e-9) {
        // a V-bit is judged by its tip width, and says so
        if (t.kind == ToolKind::VBit)
            std::snprintf(s, sizeof s, "%s mm tip: feed kept at %s mm/min (tips under 2 mm keep their feed)", fmt2(cut_d).c_str(), fmt2(op.feed).c_str());
        else
            std::snprintf(s, sizeof s, "feed kept at %s mm/min: the %s mm bit is under 2 mm", fmt2(op.feed).c_str(), fmt2(cut_d).c_str());
        note(s);
    } else if (op.feed > 0 && op.feed < max_feed) {
        const double f = std::min(std::floor(op.feed * b.feed_mult), max_feed);
        if (f > op.feed) {
            std::snprintf(s, sizeof s, "feed %s -> %s mm/min (x%s cap %s, machine max %s); plunge %s unchanged", fmt2(op.feed).c_str(), fmt2(f).c_str(),
                          fmt2(f / op.feed).c_str(), fmt2(b.feed_mult).c_str(), fmt2(max_feed).c_str(), fmt2(op.plunge_feed).c_str());
            note(s);
            op.feed = f;
        }
    }
    if (op.type == OpType::Roughing) {
        // 4. a deeper stepdown and a bigger stepover within the preset range (preset x rough_mult; ASSUMED range: Makera gives one
        // value per material), capped by the bit (stepdown <= its diameter and flute - 0.5 mm, stepover <= 80 % of the diameter),
        // plus a larger leave-stock (finishing takes it off)
        const double D = 2 * t.R;
        const double sd = std::min({op.stepdown * b.rough_mult, D, t.flute - 0.5});
        const double so = std::min(op.stepover * b.rough_mult, 0.8 * D);
        if (sd > op.stepdown + 1e-9) {
            std::snprintf(s, sizeof s, "stepdown %s -> %s mm", fmt2(op.stepdown).c_str(), fmt2(sd).c_str());
            note(s);
            op.stepdown = std::floor(sd * 100) / 100;
        }
        if (so > op.stepover + 1e-9) {
            std::snprintf(s, sizeof s, "stepover %s -> %s mm", fmt2(op.stepover).c_str(), fmt2(so).c_str());
            note(s);
            op.stepover = std::floor(so * 100) / 100;
        }
        const double leave = op.stock_to_leave + 0.5 * b.extra;
        std::snprintf(s, sizeof s, "leave-stock %s -> %s mm", fmt2(op.stock_to_leave).c_str(), fmt2(leave).c_str());
        note(s);
        op.stock_to_leave = leave;
        op.low_lifts = true;  // 1. lifts just above the level already cut
        note("lifts stay low inside the level already cut (0.5 mm above it)");
    } else if (is_finish(op.type)) {
        // 2. per-region stepover from the scallop budget: flat areas get the wide spacing, steep areas are filled in
        if (t.kind == ToolKind::Ball || t.kind == ToolKind::VBit) {
            op.speed_scallop = b.scallop;
            // the budget is slope-aware (the plane ridge model): flat ground spaced for the budget, slopes held to
            // a ridge of max(budget, the quality's target), so a V-bit no longer gets fill-in rows a Normal job does not need
            if (op.slope_aware)
                std::snprintf(s, sizeof s, "rows spaced for a %s mm scallop on flat ground; slopes held to %s mm ridges (plane model)", fmt2(b.scallop).c_str(),
                              fmt2(std::max(b.scallop, op_ridge(op))).c_str());
            else
                std::snprintf(s, sizeof s, "rows spaced for a %s mm scallop on flat areas, filled in on steep areas", fmt2(b.scallop).c_str());
            note(s);
        }
        op.low_lifts = true;  // 1. lifts 1 mm above the stock top instead of start Z
        note(op.order_runs && op.chain ? "lifts 0.5 mm over the stock the passes above leave (as Normal: the run order already keeps them low)"
                                       : "lifts 1 mm above the stock top instead of start Z");
    }
    // 3. zig-zag: relief roughing and finishing already run zig-zag (no change). 6. rest pre-passes keep each bite within the
    // flute (a safety rule, not an accuracy one): never skipped.
    return op;
}

}  // namespace z1
