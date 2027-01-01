#include "z1cam/json.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace z1 {

const Json* Json::get(const std::string& k) const {
    if (t != T::Obj) return nullptr;
    for (auto& kv : obj)
        if (kv.first == k) return &kv.second;
    return nullptr;
}

namespace {
struct P {
    const std::string& s;
    size_t i = 0;
    [[noreturn]] void fail(const char* m) {
        throw std::runtime_error(std::string("JSON: ") + m + " at offset " + std::to_string(i));
    }
    void ws() {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) ++i;
    }
    bool lit(const char* w) {
        size_t n = std::char_traits<char>::length(w);
        if (s.compare(i, n, w) == 0) { i += n; return true; }
        return false;
    }
    std::string string() {
        if (s[i] != '"') fail("expected string");
        ++i;
        std::string out;
        while (i < s.size() && s[i] != '"') {
            char c = s[i++];
            if (c == '\\') {
                if (i >= s.size()) fail("bad escape");
                char e = s[i++];
                switch (e) {
                    case '"': out += '"'; break;
                    case '\\': out += '\\'; break;
                    case '/': out += '/'; break;
                    case 'b': out += '\b'; break;
                    case 'f': out += '\f'; break;
                    case 'n': out += '\n'; break;
                    case 'r': out += '\r'; break;
                    case 't': out += '\t'; break;
                    case 'u': {
                        if (i + 4 > s.size()) fail("bad \\u");
                        unsigned cp = (unsigned)std::strtoul(s.substr(i, 4).c_str(), nullptr, 16);
                        i += 4;
                        if (cp < 0x80) out += (char)cp;
                        else if (cp < 0x800) { out += (char)(0xC0 | (cp >> 6)); out += (char)(0x80 | (cp & 0x3F)); }
                        else { out += (char)(0xE0 | (cp >> 12)); out += (char)(0x80 | ((cp >> 6) & 0x3F)); out += (char)(0x80 | (cp & 0x3F)); }
                        break;
                    }
                    default: fail("bad escape");
                }
            } else {
                out += c;
            }
        }
        if (i >= s.size()) fail("unterminated string");
        ++i;
        return out;
    }
    Json value() {
        ws();
        if (i >= s.size()) fail("unexpected end");
        Json v;
        char c = s[i];
        if (c == '{') {
            v.t = Json::T::Obj;
            ++i; ws();
            if (s[i] == '}') { ++i; return v; }
            for (;;) {
                ws();
                std::string k = string();
                ws();
                if (s[i] != ':') fail("expected ':'");
                ++i;
                v.obj.emplace_back(k, value());
                ws();
                if (s[i] == ',') { ++i; continue; }
                if (s[i] == '}') { ++i; break; }
                fail("expected ',' or '}'");
            }
        } else if (c == '[') {
            v.t = Json::T::Arr;
            ++i; ws();
            if (s[i] == ']') { ++i; return v; }
            for (;;) {
                v.arr.push_back(value());
                ws();
                if (s[i] == ',') { ++i; continue; }
                if (s[i] == ']') { ++i; break; }
                fail("expected ',' or ']'");
            }
        } else if (c == '"') {
            v.t = Json::T::Str;
            v.str = string();
        } else if (lit("true")) { v.t = Json::T::Bool; v.b = true; }
        else if (lit("false")) { v.t = Json::T::Bool; v.b = false; }
        else if (lit("null")) { v.t = Json::T::Null; }
        else {
            char* end = nullptr;
            v.num = std::strtod(s.c_str() + i, &end);
            if (end == s.c_str() + i) fail("bad value");
            v.t = Json::T::Num;
            i = (size_t)(end - s.c_str());
        }
        return v;
    }
};
}  // namespace

Json parse_json(const std::string& text) {
    P p{text};
    Json v = p.value();
    p.ws();
    if (p.i != text.size()) p.fail("trailing characters");
    return v;
}

Json load_json_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return parse_json(ss.str());
}

std::string json_escape(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 2);
    for (unsigned char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default:
                if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); o += b; }
                else o += (char)c;
        }
    }
    return o;
}

namespace {
void dump_to(const Json& j, int indent, int level, std::string& out) {
    auto nl = [&](int lv) {
        if (indent < 0) return;
        out += '\n';
        out.append((size_t)(indent * lv), ' ');
    };
    switch (j.t) {
        case Json::T::Null: out += "null"; break;
        case Json::T::Bool: out += j.b ? "true" : "false"; break;
        case Json::T::Num: {
            if (!std::isfinite(j.num)) { out += "null"; break; }
            char b[40];
            for (int prec = 15; prec <= 17; ++prec) {
                std::snprintf(b, sizeof b, "%.*g", prec, j.num);
                if (std::strtod(b, nullptr) == j.num) break;
            }
            out += b;
            break;
        }
        case Json::T::Str: out += '"' + json_escape(j.str) + '"'; break;
        case Json::T::Arr: {
            if (j.arr.empty()) { out += "[]"; break; }
            bool flat = true;  // arrays of scalars stay on one line
            for (auto& v : j.arr) flat &= v.t != Json::T::Arr && v.t != Json::T::Obj;
            out += '[';
            for (size_t i = 0; i < j.arr.size(); ++i) {
                if (i) out += (flat || indent < 0) ? ", " : ",";
                if (!flat) nl(level + 1);
                dump_to(j.arr[i], indent, level + 1, out);
            }
            if (!flat) nl(level);
            out += ']';
            break;
        }
        case Json::T::Obj: {
            if (j.obj.empty()) { out += "{}"; break; }
            out += '{';
            for (size_t i = 0; i < j.obj.size(); ++i) {
                if (i) out += indent < 0 ? ", " : ",";
                nl(level + 1);
                out += '"' + json_escape(j.obj[i].first) + "\": ";
                dump_to(j.obj[i].second, indent, level + 1, out);
            }
            nl(level);
            out += '}';
            break;
        }
    }
}
}  // namespace

std::string json_dump(const Json& j, int indent) {
    std::string out;
    dump_to(j, indent, 0, out);
    if (indent >= 0) out += '\n';
    return out;
}
Json json_num(double v) { Json j; j.t = Json::T::Num; j.num = v; return j; }
Json json_str(const std::string& v) { Json j; j.t = Json::T::Str; j.str = v; return j; }
Json json_bool(bool v) { Json j; j.t = Json::T::Bool; j.b = v; return j; }
Json* json_set(Json& obj, const std::string& key, Json value) {
    if (obj.t != Json::T::Obj) { obj = Json{}; obj.t = Json::T::Obj; }
    for (auto& kv : obj.obj)
        if (kv.first == key) { kv.second = std::move(value); return &kv.second; }
    obj.obj.push_back({key, std::move(value)});
    return &obj.obj.back().second;
}

}  // namespace z1
