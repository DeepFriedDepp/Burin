// the golden vectors (data/vectors/*.json). Burin checks the keys it
// models. Included from test_main.cpp.

static Json golden_vectors(const char* name) {
    return load_json_file(std::string(Z1_SOURCE_DIR) + "/../data/vectors/" + name);
}


static void test_vectors_dollar_hash_vectors() {
    const Json v = golden_vectors("dollar_hash.json");
    const Json* list = v.get("vectors");
    CHECK(list && list->arr.size() >= 3, "$# vectors present");
    if (!list) return;
    for (const Json& t : list->arr) {
        const std::string name = t.get("name")->str;
        const MachineOrigin o = parse_dollar_hash(t.get("text")->str);
        CHECK(o.ok, ("$# parsed: " + name).c_str());
        for (const auto& kv : t.get("expect")->obj) {
            const std::string w = name + " / " + kv.first;
            const Json& x = kv.second;
            if (kv.first == "g54") for (size_t i = 0; i < x.arr.size(); ++i) CHECK_NEAR(o.g54[i], x.arr[i].num, 1e-4, w.c_str());
            else if (kv.first == "g92") for (size_t i = 0; i < x.arr.size(); ++i) CHECK_NEAR(o.g92[i], x.arr[i].num, 1e-4, w.c_str());
            else if (kv.first == "g92_nonzero") CHECK(o.g92_zero() == !x.b, w.c_str());
            else if (kv.first == "tlo") CHECK(!std::isnan(o.tlo) && std::fabs(o.tlo - x.num) < 1e-4, w.c_str());
            // wcs_count / prb / prb_ok: keys Burin does not read
        }
    }
}

static void test_vectors_config_vectors() {
    const Json v = golden_vectors("config_txt.json");
    const Json* list = v.get("vectors");
    CHECK(list && list->arr.size() >= 2, "config.txt vectors present");
    if (!list) return;
    for (const Json& t : list->arr) {
        const std::string name = t.get("name")->str;
        const auto cfg = parse_config_txt(t.get("text")->str);
        for (const auto& kv : t.get("expect")->obj) {
            const std::string w = name + " / " + kv.first;
            const Json& x = kv.second;
            const std::string* got = nullptr;
            for (auto& c : cfg)
                if (c.first == kv.first) got = &c.second;
            if (x.is_null()) CHECK(got == nullptr, w.c_str());
            else if (x.t == Json::T::Num) {
                double d = 0;
                CHECK(config_number(cfg, kv.first, d) && std::fabs(d - x.num) < 1e-9, w.c_str());
            } else CHECK(got && *got == x.str, w.c_str());
        }
    }
    // the first vector carries the same anchor and soft limits as data/machine_z1.json
    const auto cfg = parse_config_txt(list->arr[0].get("text")->str);
    const Machine m = load_machine(std::string(Z1_SOURCE_DIR) + "/../data/machine_z1.json");
    double ax = 0, ay = 0, xm = 0;
    CHECK(config_number(cfg, "coordinate.anchor1_x", ax) && config_number(cfg, "coordinate.anchor1_y", ay) &&
              std::fabs(ax - m.reach.cfg_anchor_mx) < 1e-9 && std::fabs(ay - m.reach.cfg_anchor_my) < 1e-9,
          "config vector: anchor 1 = the machine data's config anchor");
    CHECK(config_number(cfg, "soft_endstop.x_min", xm) && std::fabs(xm - m.reach.x_min) < 1e-9, "config vector: soft limit X min = machine data");
}
