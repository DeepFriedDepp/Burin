// Work origin: which point of the stock is X0 Y0 Z0 in the G-code.
//
// Every calculation in z1cam works in the *stock frame*: X0 Y0 = front-left corner of the stock,
// Z0 = stock top, the stock is [0,L] x [0,W] x [-H,0]. The post-processor shifts coordinates to the
// chosen origin when it writes the file; the G-code reader shifts them back using the file's
// ;@MKR|ORIGIN record, so the guard and the simulator always see the stock frame.
#pragma once
#include <string>

#include "z1cam/geom.hpp"

namespace z1 {

enum class OriginCorner { FrontLeft = 0, FrontRight, BackLeft, BackRight, Centre };

struct WorkOrigin {
    OriginCorner corner = OriginCorner::FrontLeft;
    bool z_bed = false;  // Z0 at the bed (spoilboard top) instead of the stock top
    bool operator==(const WorkOrigin& o) const { return corner == o.corner && z_bed == o.z_bed; }
    bool operator!=(const WorkOrigin& o) const { return !(*this == o); }
};

// The origin's position in the stock frame. A G-code point p_out is at p_out + shift in the stock frame.
V3 origin_in_stock(const WorkOrigin& o, double L, double W, double H);

// Makera's ORIGIN record names ("topFrontLeft", "bottomCenter", ...). Only id 0 = topFrontLeft is seen
// in Makera's exports; the other ids follow the order Makera lists the names (UNVERIFIED, D10).
std::string origin_type_name(const WorkOrigin& o);
int origin_record_id(const WorkOrigin& o);
bool origin_from_type_name(const std::string& name, WorkOrigin& o);

// Job-file keys: corner "front_left" | "front_right" | "back_left" | "back_right" | "centre"; z "top" | "bed".
const char* corner_key(OriginCorner c);
bool corner_from_key(const std::string& k, OriginCorner& c);

// "FRONT-LEFT corner", "CENTRE" (for sentences)
const char* corner_words(OriginCorner c);
// The plain sentence shown in the 3D view and on the setup sheet, e.g.
// "Probe the FRONT-LEFT corner of the stock; Z0 = top of the stock."
std::string origin_sentence(const WorkOrigin& o);

// Signs that point from the origin corner into the stock (+1 / -1; 0 for the centre).
inline int corner_sx(OriginCorner c) { return c == OriginCorner::FrontLeft || c == OriginCorner::BackLeft ? 1 : (c == OriginCorner::Centre ? 0 : -1); }
inline int corner_sy(OriginCorner c) { return c == OriginCorner::FrontLeft || c == OriginCorner::FrontRight ? 1 : (c == OriginCorner::Centre ? 0 : -1); }

// Firmware subcode of the outside-corner probe for this corner (M480.<n>): 1 back-left, 2 back-right,
// 3 front-right, 4 front-left (Z1 firmware + Carvera controller). 10 = boss centre (centre origin).
int corner_probe_subcode(OriginCorner c);

}  // namespace z1
