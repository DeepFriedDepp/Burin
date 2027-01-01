// the setup sheet as a page to print or to keep open on a tablet at the machine. Made from the finished setup sheet's own
// text (.setup.md), line by line and in its order: this file adds no fact, drops none and rewords none.
#pragma once
#include <string>

#include "z1cam/mark.hpp"

namespace z1 {

// Every page carries this, so the app can tell a page of its own from somebody else's file.
inline constexpr const char* kSheetPageSign = "<meta name=\"generator\" content=\"Burin setup sheet\">";

std::string sheet_html(const std::string& setup_md, const JobMark& mark = {});
// the words of a sheet without any markup, for comparing the two (tests)
std::string sheet_words_md(const std::string& setup_md);
std::string sheet_words_html(const std::string& html);

}  // namespace z1
