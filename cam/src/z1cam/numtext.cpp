#include "z1cam/numtext.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>

namespace z1 {

namespace {

bool digit(char c) { return c >= '0' && c <= '9'; }

// expr = term {+|- term}; term = unary {*|/ unary}; unary = {+|-} primary; primary = number | ( expr )
struct Expr {
    const std::string& s;
    size_t i = 0;
    int depth = 0;
    bool bad = false;

    void ws() {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
    }
    bool take(char c) {
        ws();
        if (i < s.size() && s[i] == c) { ++i; return true; }
        return false;
    }
    double fail() { bad = true; return 0; }

    // digits with at most one decimal point or comma, and an optional exponent
    double number() {
        ws();
        std::string t;
        bool any = false, sep = false;
        while (i < s.size() && (digit(s[i]) || s[i] == '.' || s[i] == ',')) {
            if (digit(s[i])) { t += s[i]; any = true; }
            else if (sep) return fail();  // "1,234.5", "1.2.3": which one is the decimal is a guess
            else { t += '.'; sep = true; }
            ++i;
        }
        if (!any) return fail();
        if (i < s.size() && s[i] == 'e') {
            size_t k = i + 1;
            if (k < s.size() && (s[k] == '+' || s[k] == '-')) ++k;
            if (k < s.size() && digit(s[k])) {
                t.append(s, i, k - i);
                while (k < s.size() && digit(s[k])) t += s[k++];
                i = k;
            }
        }
        return std::strtod(t.c_str(), nullptr);
    }
    double primary() {
        if (++depth > 32) return fail();
        double v;
        if (take('(')) {
            v = sum();
            if (!take(')')) return fail();
        } else {
            v = number();
        }
        --depth;
        return v;
    }
    double unary() {
        bool neg = false;
        for (int n = 0;; ++n) {
            if (n > 32) return fail();
            if (take('-')) neg = !neg;
            else if (!take('+')) break;
        }
        const double v = primary();
        return neg ? -v : v;
    }
    double term() {
        double v = unary();
        while (!bad) {
            if (take('*')) v *= unary();
            else if (take('/')) {
                const double d = unary();
                if (d == 0) return fail();
                v /= d;
            } else break;
        }
        return v;
    }
    double sum() {
        double v = term();
        while (!bad) {
            if (take('+')) v += term();
            else if (take('-')) v -= term();
            else break;
        }
        return v;
    }
};

std::string trimmed(const std::string& t) {
    size_t a = 0, b = t.size();
    while (a < b && std::isspace((unsigned char)t[a])) ++a;
    while (b > a && std::isspace((unsigned char)t[b - 1])) --b;
    return t.substr(a, b - a);
}

void replace_all(std::string& s, const std::string& what, const std::string& with) {
    for (size_t p = 0; (p = s.find(what, p)) != std::string::npos; p += with.size()) s.replace(p, what.size(), with);
}

std::string normal(std::string s) {
    replace_all(s, "\xC2\xA0", " ");      // no-break space (pasted text)
    replace_all(s, "\xE2\x80\xAF", " ");  // narrow no-break space
    replace_all(s, "\xE2\x88\x92", "-");  // the typographic minus
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return trimmed(s);
}

}  // namespace

NumberText parse_number(const std::string& text, const std::string& unit) {
    NumberText r;
    if (text.size() > 200) return r;
    std::string s = normal(text);
    // the unit after the number (longest first: "mm/min" before "mm")
    const std::string own = normal(unit);
    for (const std::string& u : {own, std::string("mm/min"), std::string("mm"), std::string("rpm"), std::string("deg"), std::string("\xC2\xB0"),
                                 std::string("%")}) {
        if (u.empty() || s.size() <= u.size() || s.compare(s.size() - u.size(), u.size(), u) != 0) continue;
        s = trimmed(s.substr(0, s.size() - u.size()));
        break;
    }
    // one leading letter, as the field's own label: "L 140", "X=5"
    if (s.size() > 1 && s[0] >= 'a' && s[0] <= 'z') {
        size_t k = 1;
        while (k < s.size() && (s[k] == ' ' || s[k] == ':' || s[k] == '=')) ++k;
        if (k < s.size() && (digit(s[k]) || s[k] == '.' || s[k] == ',' || s[k] == '-' || s[k] == '+' || s[k] == '(')) s = s.substr(k);
    }
    if (s.empty()) return r;
    Expr e{s};
    const double v = e.sum();
    e.ws();
    if (e.bad || e.i != s.size() || !std::isfinite(v)) return r;
    r.ok = true;
    r.value = v == 0 ? 0.0 : v;  // never "-0"
    return r;
}

}  // namespace z1
