// Z1 dialect linter. The whitelist and structure come from files the machine is known to accept
// (every rule is backed by a Makera Studio sample).
#pragma once
#include <string>
#include <vector>

#include "z1cam/gcode.hpp"

namespace z1 {

enum class Sev { Error, Warning, Info };
const char* sev_name(Sev s);

struct LintItem {
    Sev sev;
    int line;  // 0 = whole file
    std::string rule, msg;
};

// Rotary: the file may turn the 4th axis (A words); anywhere else an A word is an error.
enum class LintKind { Mill, Rotary };
std::vector<LintItem> lint_z1(const GCodeFile& g, LintKind kind = LintKind::Mill);

}  // namespace z1
