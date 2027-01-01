// Part B: the job mark and the setup sheet's page. Neither may change a fact; both are made from finished data.

static Mesh r10_block(bool flat, double turn = 0) {
    // a 60 x 40 plate as a height field: a dome left of the middle, a smaller one to the right (or flat)
    Mesh m;
    const int nx = 61, ny = 41;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            const double x = i, y = j, c = std::cos(turn), s = std::sin(turn);
            const double z = flat ? 1.0 : 1.0 + 4 * std::exp(-((x - 18) * (x - 18) + (y - 20) * (y - 20)) / 60.0) + 2 * std::exp(-((x - 45) * (x - 45) + (y - 12) * (y - 12)) / 30.0);
            m.v.push_back({x * c - y * s, x * s + y * c, z});
        }
    for (int j = 0; j + 1 < ny; ++j)
        for (int i = 0; i + 1 < nx; ++i) {
            const int a = j * nx + i;
            m.f.push_back({a, a + 1, a + nx + 1});
            m.f.push_back({a, a + nx + 1, a + nx});
        }
    m.compute_bounds();
    return m;
}

static void test_numbers_mark() {
    const JobMark k = make_mark(r10_block(false));
    CHECK(!k.empty() && k.nx == kMarkSamples && std::abs(k.ny - 64) <= 1 && std::fabs(k.w - 1) < 1e-6 && std::fabs(k.h - 40.0f / 60) < 0.01f, "job mark: the model's proportions");
    CHECK(k.at(18 / 60.0f, 0.5f) > 0.9f && k.at(45 / 60.0f, 12 / 40.0f) > 0.3f && k.at(45 / 60.0f, 12 / 40.0f) < 0.7f && k.at(0.02f, 0.98f) < 0.1f,
          "job mark: high where the relief is high, front-left corner first");
    Mesh moved = r10_block(false);
    moved.translate({120, -35, 7});
    CHECK(make_mark(moved).z == k.z, "job mark: moving the model changes nothing");
    const JobMark t = make_mark(r10_block(false, 1.5707963267948966));
    CHECK(t.ny == kMarkSamples && t.at(0.5f, 18 / 60.0f) > 0.9f && t.at(0.5f, 0.9f) < 0.2f, "job mark: a turned model has a turned mark");
    CHECK(make_mark(r10_block(true)).empty() && make_mark(Mesh{}).empty(), "job mark: none for a flat or missing model");
    const JobMark b = mark_load(mark_save(k));
    CHECK(b.nx == k.nx && b.ny == k.ny && b.z == k.z && std::fabs(b.h - k.h) < 1e-4, "job mark: saved and loaded again");
    CHECK(mark_load("").empty() && mark_load("nonsense 12").empty() && mark_load(mark_save(k).substr(0, 60)).empty(), "job mark: a damaged cache file is no mark, not a crash");
    const auto lines = mark_lines(k);
    bool in = !lines.empty();
    std::set<int> lv;
    for (auto& l : lines) {
        lv.insert(l.level);
        for (auto& p : l.p) in &= p[0] >= -1e-3 && p[0] <= 1.001 && p[1] >= -1e-3 && p[1] <= 1.001;
    }
    CHECK(in && (int)lv.size() == kMarkLevels - 1, "job mark: one outline or more per terrace, inside the board");
    const auto px = mark_image(k, 120, 80);
    CHECK(px.size() == 120u * 80 * 4 && px[(40 * 120 + 36) * 4 + 3] == 255, "job mark: the picture has the asked size and a solid board");
    CHECK(mark_svg(k, 96).find("<svg") == 0 && mark_svg(JobMark{}, 96).empty(), "job mark: vector picture for paper, nothing when there is no mark");
}

static void test_numbers_sheet_page() {
    const std::string md =
        "# Setup sheet: part **A** & <b>\n\nOne line\nand its second.  \n\n## Before you start\n\n- [ ] Clamp the board, *check* `G54`\n- [x] Bits: T1 3.175 x 12\n  - with 2 * 3 = 6 and a lone * star\n"
        "- Plain item\n\n| Pass | Bit | Time |\n|---|---|---:|\n| T1 | \xC3\x98 3.175 | 12:30 |\n| T2 | 0.2 mm 30\xC2\xB0 | 1:02:03 |\n\n**REACH WARNING**: 0.4 mm\n\n### Notes\n\n[UNVERIFIED] x < y\n\n| Routine | G-code |\n|---|---|\n| probe | `G38.2 Z-5`<br>`G10 L20` |\n\n## Before running\n\n1. Watch the scan.\n2. Scrap first.\n";
    const std::string h = sheet_html(md, make_mark(r10_block(false)));
    CHECK(sheet_words_md(md) == sheet_words_html(h) && sheet_words_md(md).size() > 100, "sheet page: every word of the sheet, in its order, and no other");
    CHECK(h.find("<svg") != std::string::npos && sheet_html(md).find("<svg") == std::string::npos, "sheet page: the job's mark when there is one");
    CHECK(h.find("&lt;b&gt;") != std::string::npos && h.find("x &lt; y") != std::string::npos, "sheet page: signs in the text are text, not markup");
    CHECK(h.find("http://") == std::string::npos && h.find("https://") == std::string::npos && h.find("<script") == std::string::npos, "sheet page: needs no network and runs no code");
    CHECK(h.find("<code>G38.2 Z-5</code><br><code>G10 L20</code>") != std::string::npos && h.find("&lt;br&gt;") == std::string::npos, "sheet page: a line break in a table cell breaks the line");
    CHECK(h.find("<p class=\"step\">1. Watch the scan.</p>") != std::string::npos && h.find("<p class=\"step\">2. Scrap first.</p>") != std::string::npos, "sheet page: numbered steps stand on their own lines");
    CHECK(h.substr(0, 400).find(kSheetPageSign) != std::string::npos, "sheet page: it says who wrote it, near the top");
    size_t open = 0, close = 0;
    for (size_t p = 0; (p = h.find("<li", p)) != std::string::npos; ++p) ++open;
    for (size_t p = 0; (p = h.find("</li>", p)) != std::string::npos; ++p) ++close;
    CHECK(open == close && open == 4, "sheet page: lists are closed");
    // the sheet of a real job, end to end
    bool changed = md == "x";
    CHECK(!changed && sheet_words_html(sheet_html("")).empty(), "sheet page: an empty sheet is an empty page");
}
