#include "z1cam/origin.hpp"

#include <cstring>

namespace z1 {

V3 origin_in_stock(const WorkOrigin& o, double L, double W, double H) {
    V3 p;
    switch (o.corner) {
        case OriginCorner::FrontLeft: p = {0, 0, 0}; break;
        case OriginCorner::FrontRight: p = {L, 0, 0}; break;
        case OriginCorner::BackLeft: p = {0, W, 0}; break;
        case OriginCorner::BackRight: p = {L, W, 0}; break;
        case OriginCorner::Centre: p = {L / 2, W / 2, 0}; break;
    }
    p.z = o.z_bed ? -H : 0;
    return p;
}

namespace {
const char* kTypeNames[10] = {"topFrontLeft",    "topFrontRight",    "topCenter",    "topBackLeft",    "topBackRight",
                              "bottomFrontLeft", "bottomFrontRight", "bottomCenter", "bottomBackLeft", "bottomBackRight"};
int type_index(const WorkOrigin& o) {
    int k = 0;
    switch (o.corner) {
        case OriginCorner::FrontLeft: k = 0; break;
        case OriginCorner::FrontRight: k = 1; break;
        case OriginCorner::Centre: k = 2; break;
        case OriginCorner::BackLeft: k = 3; break;
        case OriginCorner::BackRight: k = 4; break;
    }
    return k + (o.z_bed ? 5 : 0);
}
}  // namespace

std::string origin_type_name(const WorkOrigin& o) { return kTypeNames[type_index(o)]; }
int origin_record_id(const WorkOrigin& o) { return type_index(o); }

bool origin_from_type_name(const std::string& name, WorkOrigin& o) {
    static const OriginCorner order[5] = {OriginCorner::FrontLeft, OriginCorner::FrontRight, OriginCorner::Centre, OriginCorner::BackLeft,
                                          OriginCorner::BackRight};
    for (int k = 0; k < 10; ++k)
        if (name == kTypeNames[k]) {
            o.corner = order[k % 5];
            o.z_bed = k >= 5;
            return true;
        }
    return false;
}

const char* corner_key(OriginCorner c) {
    switch (c) {
        case OriginCorner::FrontLeft: return "front_left";
        case OriginCorner::FrontRight: return "front_right";
        case OriginCorner::BackLeft: return "back_left";
        case OriginCorner::BackRight: return "back_right";
        case OriginCorner::Centre: return "centre";
    }
    return "front_left";
}

bool corner_from_key(const std::string& k, OriginCorner& c) {
    for (OriginCorner x : {OriginCorner::FrontLeft, OriginCorner::FrontRight, OriginCorner::BackLeft, OriginCorner::BackRight, OriginCorner::Centre})
        if (k == corner_key(x)) { c = x; return true; }
    if (k == "center") { c = OriginCorner::Centre; return true; }
    return false;
}

const char* corner_words(OriginCorner c) {
    switch (c) {
        case OriginCorner::FrontLeft: return "FRONT-LEFT corner";
        case OriginCorner::FrontRight: return "FRONT-RIGHT corner";
        case OriginCorner::BackLeft: return "BACK-LEFT corner";
        case OriginCorner::BackRight: return "BACK-RIGHT corner";
        case OriginCorner::Centre: return "CENTRE";
    }
    return "?";
}

std::string origin_sentence(const WorkOrigin& o) {
    std::string s = "Probe the ";
    s += corner_words(o.corner);
    s += " of the stock; Z0 = ";
    s += o.z_bed ? "the bed (spoilboard) under the stock." : "top of the stock.";
    return s;
}

int corner_probe_subcode(OriginCorner c) {
    switch (c) {
        case OriginCorner::BackLeft: return 1;
        case OriginCorner::BackRight: return 2;
        case OriginCorner::FrontRight: return 3;
        case OriginCorner::FrontLeft: return 4;
        case OriginCorner::Centre: return 10;
    }
    return 4;
}

}  // namespace z1
