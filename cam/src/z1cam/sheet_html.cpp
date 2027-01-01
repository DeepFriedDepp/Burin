#include "z1cam/sheet_html.hpp"

#include <cctype>
#include <vector>

namespace z1 {
namespace {

std::string esc(const std::string& t) {
    std::string r;
    for (char c : t) r += c == '&' ? "&amp;" : c == '<' ? "&lt;" : c == '>' ? "&gt;" : c == '"' ? "&quot;" : std::string(1, c);
    return r;
}

bool word(char c) { return std::isalnum((unsigned char)c) || (unsigned char)c >= 128; }

// **bold**, *italic*, `code`: the only inline marks the sheets use. A lone star or backtick stays as it is.
std::string inl(const std::string& t) {
    std::string r;
    for (size_t i = 0; i < t.size();) {
        if (t.compare(i, 4, "<br>") == 0) { r += "<br>"; i += 4; continue; }  // the routines' table writes its lines like this
        if (t[i] == '`') {
            const size_t e = t.find('`', i + 1);
            if (e != std::string::npos) { r += "<code>" + esc(t.substr(i + 1, e - i - 1)) + "</code>"; i = e + 1; continue; }
        }
        if (t.compare(i, 2, "**") == 0) {
            const size_t e = t.find("**", i + 2);
            if (e != std::string::npos && e > i + 2) { r += "<strong>" + inl(t.substr(i + 2, e - i - 2)) + "</strong>"; i = e + 2; continue; }
        }
        if (t[i] == '*' && i + 1 < t.size() && t[i + 1] != ' ' && t[i + 1] != '*' && (i == 0 || !word(t[i - 1]))) {
            size_t e = i + 1;
            while ((e = t.find('*', e)) != std::string::npos && (t[e - 1] == ' ' || (e + 1 < t.size() && word(t[e + 1])))) ++e;
            if (e != std::string::npos) { r += "<em>" + inl(t.substr(i + 1, e - i - 1)) + "</em>"; i = e + 1; continue; }
        }
        r += esc(std::string(1, t[i++]));
    }
    return r;
}

std::vector<std::string> lines_of(const std::string& t) {
    std::vector<std::string> v;
    size_t a = 0;
    while (a < t.size()) {
        const size_t b = t.find('\n', a);
        std::string l = t.substr(a, b == std::string::npos ? std::string::npos : b - a);
        if (!l.empty() && l.back() == '\r') l.pop_back();
        v.push_back(l);
        if (b == std::string::npos) break;
        a = b + 1;
    }
    return v;
}

std::string trim(const std::string& s) {
    const size_t a = s.find_first_not_of(" \t"), b = s.find_last_not_of(" \t");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

std::vector<std::string> cells(const std::string& l) {
    std::vector<std::string> v;
    std::string c;
    for (size_t i = 1; i < l.size(); ++i) {
        if (l[i] == '|') { v.push_back(trim(c)); c.clear(); }
        else c += l[i];
    }
    if (!trim(c).empty()) v.push_back(trim(c));
    return v;
}
bool rule_row(const std::string& l) { return l.size() > 2 && l[0] == '|' && l.find_first_not_of("|-: ") == std::string::npos && l.find('-') != std::string::npos; }

const char* kCss = R"(
:root{--ink:#14223a;--second:#48586a;--line:#b9c7cb;--maple:#dcae72;--edge:#7d5228;--ground:#eef2f2;--warn:#6f4700}
*{box-sizing:border-box}
body{margin:0;background:#dbe5e7;color:var(--ink);font:18px/1.5 "IBM Plex Sans","Segoe UI",Roboto,system-ui,sans-serif;font-variant-numeric:tabular-nums}
main{max-width:60rem;margin:0 auto;background:#fff;padding:1.6rem clamp(1rem,4vw,3rem) 3rem}
header{display:flex;gap:1.4rem;align-items:center;border-bottom:3px solid var(--edge);padding-bottom:1rem;margin-bottom:1rem}
.mark{flex:none;color:var(--edge);max-width:96px;height:auto}
h1,h2,h3{font-family:"Zilla Slab",Rockwell,"Roboto Slab",Georgia,serif;font-weight:600;line-height:1.2}
h1{font-size:1.8rem;margin:0;overflow-wrap:anywhere}
h2{font-size:1.3rem;margin:2rem 0 .6rem;padding-bottom:.25rem;border-bottom:1px solid var(--line);break-after:avoid}
h3{font-size:1.1rem;margin:1.4rem 0 .4rem;break-after:avoid}
p{margin:.5rem 0}
p.step{margin:.3rem 0;padding-left:1.5rem;text-indent:-1.5rem}
ul{margin:.4rem 0;padding:0;list-style:none}
li{margin:.32rem 0;padding-left:1.1rem;position:relative;break-inside:avoid}
li::before{content:"";position:absolute;left:0;top:.62em;width:.42rem;height:.42rem;background:var(--maple);outline:1px solid var(--edge)}
li ul li::before{background:none}
li.box{padding-left:2.3rem;min-height:1.9rem}
li.box::before{content:none}
li.box input{appearance:none;position:absolute;left:0;top:.08em;width:1.5rem;height:1.5rem;margin:0;border:2px solid var(--edge);border-radius:7px;background:#fff}
li.box input:checked{background:var(--maple)}
li.box input:checked::after{content:"";position:absolute;left:.42rem;top:.1rem;width:.36rem;height:.78rem;border:solid var(--ink);border-width:0 3px 3px 0;transform:rotate(42deg)}
li.box input:focus-visible{outline:3px solid #4f86d8;outline-offset:2px}
li.box label{cursor:pointer}
code{font:.92em ui-monospace,Consolas,monospace;background:var(--ground);padding:.05em .3em;border-radius:2px;overflow-wrap:anywhere}
.wide{overflow-x:auto;margin:.6rem 0}
table{border-collapse:collapse;width:100%;font-size:.92em}
th{font-weight:600;text-align:left;color:var(--second);border-bottom:2px solid var(--edge)}
th,td{padding:.4rem .7rem .4rem 0;vertical-align:top}
td{border-bottom:1px solid var(--line)}
tr{break-inside:avoid}
@media print{body{background:#fff;font-size:10.5pt}main{max-width:none;padding:0}.wide{overflow:visible}@page{margin:14mm}}
)";
}  // namespace

std::string sheet_html(const std::string& md, const JobMark& mark) {
    const std::vector<std::string> L = lines_of(md);
    std::string title = "Setup sheet", body;
    int depth = 0;  // open lists
    bool para = false;
    auto close_para = [&] { if (para) { body += "</p>\n"; para = false; } };
    auto lists_to = [&](int d) {
        while (depth > d) { body += "</li></ul>\n"; --depth; }
    };
    bool h1_done = false;
    for (size_t i = 0; i < L.size(); ++i) {
        const std::string& l = L[i];
        const size_t ind = l.find_first_not_of(' ');
        if (ind == std::string::npos) { close_para(); lists_to(0); continue; }
        if (l[0] == '#') {
            close_para();
            lists_to(0);
            size_t n = 0;
            while (n < l.size() && l[n] == '#') ++n;
            const std::string t = trim(l.substr(n));
            if (n == 1 && !h1_done) {
                h1_done = true;
                title = t;
                body += "<header>" + mark_svg(mark, 96) + "<h1>" + inl(t) + "</h1></header>\n";
            } else {
                const std::string h = n <= 2 ? "h2" : "h3";
                body += "<" + h + ">" + inl(t) + "</" + h + ">\n";
            }
            continue;
        }
        if (l[0] == '|') {
            close_para();
            lists_to(0);
            const bool head = i + 1 < L.size() && rule_row(L[i + 1]);
            body += "<div class=\"wide\"><table>";
            for (size_t r = i; r < L.size() && !L[r].empty() && L[r][0] == '|'; i = r++) {
                if (rule_row(L[r])) continue;
                const bool h = head && r == i;
                body += "<tr>";
                for (auto& c : cells(L[r])) body += (h ? "<th>" : "<td>") + inl(c) + (h ? "</th>" : "</td>");
                body += "</tr>\n";
            }
            body += "</table></div>\n";
            continue;
        }
        if (l.compare(ind, 2, "- ") == 0) {
            close_para();
            const int d = ind >= 2 ? 2 : 1;
            std::string t = l.substr(ind + 2);
            if (d > depth) {
                while (depth < d) { body += "<ul>"; ++depth; if (depth < d) body += "<li>"; }
            } else {
                lists_to(d);
                body += "</li>\n";
            }
            if (t.compare(0, 4, "[ ] ") == 0 || t.compare(0, 4, "[x] ") == 0)
                body += "<li class=\"box\"><label><input type=\"checkbox\"" + std::string(t[1] == 'x' ? " checked" : "") + ">" + inl(trim(t.substr(4))) + "</label>";
            else body += "<li>" + inl(trim(t));
            continue;
        }
        if (depth > 0 && ind >= 2) { body += " " + inl(trim(l)); continue; }  // a list item carried on
        lists_to(0);
        size_t dg = ind;
        while (dg < l.size() && std::isdigit((unsigned char)l[dg])) ++dg;
        if (dg > ind && l.compare(dg, 2, ". ") == 0) {  // a numbered step: a line of its own, its number stays text
            close_para();
            body += "<p class=\"step\">" + inl(trim(l)) + "</p>\n";
            continue;
        }
        body += para ? " " : "<p>";
        para = true;
        body += inl(trim(l));
        if (l.size() > 2 && l.compare(l.size() - 2, 2, "  ") == 0) body += "<br>";
    }
    close_para();
    lists_to(0);
    std::string plain;  // the tab's title, without marks
    for (char c : title) if (c != '*' && c != '`') plain += c;
    return "<!DOCTYPE html>\n<html lang=\"en\"><head><meta charset=\"utf-8\">" + std::string(kSheetPageSign) + "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>" + esc(plain) +
           "</title><style>" + kCss + "</style></head><body><main>\n" + body + "</main></body></html>\n";
}

// ---- the words only: letters and digits of the text in order, everything else out (both sides lose the same signs)
static std::string words(const std::string& t) {
    std::string r;
    for (char c : t)
        if (word(c)) r += c;
    return r;
}
std::string sheet_words_md(const std::string& md) {
    std::string t;
    for (auto& l : lines_of(md)) {
        if (rule_row(l)) continue;
        std::string q = l;
        for (const char* box : {"- [x] ", "- [ ] "})
            if (const size_t p = q.find(box); p != std::string::npos && p == q.find_first_not_of(' ')) q = q.substr(p + 6);
        for (size_t p; (p = q.find("<br>")) != std::string::npos;) q.erase(p, 4);
        t += q + "\n";
    }
    return words(t);
}
std::string sheet_words_html(const std::string& html) {
    std::string t;
    const size_t a = html.find("<main>");
    for (size_t i = a == std::string::npos ? 0 : a; i < html.size(); ++i) {
        if (html[i] == '<') {
            const size_t e = html.find('>', i);
            if (e == std::string::npos) break;
            i = e;
            continue;
        }
        if (html[i] == '&') {
            const size_t e = html.find(';', i);
            if (e != std::string::npos && e - i < 7) { i = e; continue; }
        }
        t += html[i];
    }
    return words(t);
}

}  // namespace z1
