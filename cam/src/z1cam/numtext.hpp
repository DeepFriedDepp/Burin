// a number as a person types it into a field. Accepts "140", "140.0", "140,5" (comma decimal), "140 mm", "140mm",
// spaces around it, one leading letter ("L 140", "X=5") and small arithmetic with + - * / ( ) ("155-15", "6*25.4"). No names, no
// functions. Everything else is refused with ok = false, so the field can say so instead of dropping the edit.
#pragma once
#include <string>

namespace z1 {

struct NumberText {
    bool ok = false;
    double value = 0;
};
// `unit` = the field's own unit, accepted after the number as well as the usual ones (mm, mm/min, rpm, deg, %)
NumberText parse_number(const std::string& text, const std::string& unit = std::string());

}  // namespace z1
