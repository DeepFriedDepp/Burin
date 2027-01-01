// checks: numbers as people type them, the rescue file's own time. Included from test_main.cpp.

static void test_numbers_numbers() {
    struct { const char* t; double v; } good[] = {
        {"140", 140}, {"140.0", 140}, {"140,5", 140.5}, {"140 mm", 140}, {"140mm", 140}, {"  140  ", 140}, {"L 140", 140}, {"l140", 140},
        {"L 155.0 mm", 155}, {"H 17.25 mm", 17.25}, {"X=5", 5}, {"z: -3", -3}, {"-0.5", -0.5}, {"+7", 7}, {".5", 0.5}, {"5.", 5},
        {"155-15", 140}, {"6*25.4", 152.4}, {"(155 - 15) / 2", 70}, {"2*(3+4)", 14}, {"-(3)", -3}, {"10--2", 12}, {"1e3", 1000},
        {"800 mm/min", 800}, {"12000 RPM", 12000}, {"45 deg", 45}, {"45\xC2\xB0", 45}, {"96.5 %", 96.5}, {"6*25,4mm", 152.4},
        {"\xE2\x88\x92" "4", -4}, {"140\xC2\xA0mm", 140}, {"-0", 0}};
    for (auto& g : good) {
        const NumberText r = parse_number(g.t);
        CHECK(r.ok, (std::string("number text accepted: ") + g.t).c_str());
        CHECK_NEAR(r.value, g.v, 1e-9, (std::string("number text value: ") + g.t).c_str());
    }
    for (const char* t : {"", "   ", "14o", "abc", "mm", "L", "1,234.5", "1.2.3", "5/0", "(3", "3)", "2**3", "3 4", "nan", "inf", "0x10", "LL 140", "5 in",
                          "1+", "sin(3)", "140 mm mm x"})
        CHECK(!parse_number(t).ok, (std::string("number text refused: '") + t + "'").c_str());
    CHECK(!parse_number(std::string(100, '(') + "1" + std::string(100, ')')).ok && !parse_number(std::string(60, '(') + "1" + std::string(60, ')')).ok,
          "number text: deep nesting is refused, not a crash");
    CHECK(parse_number("3 turns", "turns").ok && !parse_number("3 turns").ok, "number text: the field's own unit is accepted");
}

static void test_numbers_rescue_time() {
    // the file's TIME record is replaced by the given estimate; nothing else changes
    const std::string head = ";@MKR|UNIT|unit=mm\n;@MKR|TIME|seconds=1234.5\n;@MKR|END\n\nG0 X1\n";
    const std::string w = with_time_record(head, 98.7654);
    CHECK(w == ";@MKR|UNIT|unit=mm\n;@MKR|TIME|seconds=98.77\n;@MKR|END\n\nG0 X1\n", "rescue: the TIME record carries the rescue's own estimate");
    CHECK(with_time_record("G0 X1\n", 5) == "G0 X1\n", "rescue: a file without a TIME record is left alone");
}
