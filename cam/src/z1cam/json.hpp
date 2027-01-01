// Minimal JSON reader/writer helpers (our own; no external dependency).
#pragma once
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace z1 {

struct Json {
    enum class T { Null, Bool, Num, Str, Arr, Obj } t = T::Null;
    bool b = false;
    double num = 0;
    std::string str;
    std::vector<Json> arr;
    std::vector<std::pair<std::string, Json>> obj;

    const Json* get(const std::string& k) const;
    bool is_null() const { return t == T::Null; }
    double num_or(double d) const { return t == T::Num ? num : d; }
    std::string str_or(const std::string& d) const { return t == T::Str ? str : d; }
};

// Throws std::runtime_error with position on malformed input.
Json parse_json(const std::string& text);
Json load_json_file(const std::string& path);

// Escape a string for JSON output.
std::string json_escape(const std::string& s);

// Write JSON text: indent < 0 = one line; otherwise pretty-printed with `indent` spaces per level.
// Numbers use the shortest text that reads back to the same double.
std::string json_dump(const Json& j, int indent = 1);

// Small builders
Json json_num(double v);
Json json_str(const std::string& v);
Json json_bool(bool v);
Json* json_set(Json& obj, const std::string& key, Json value);  // add or replace a key (obj becomes an object)

}  // namespace z1
