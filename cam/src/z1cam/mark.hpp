// the job mark. A small contour map cut from the relief's own heights, the same in the app, on the start screen and on
// the setup sheet, so the paper at the machine and the job on the screen can be matched at a glance. Nothing here touches a toolpath.
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "z1cam/stl.hpp"

namespace z1 {

struct JobMark {
    int nx = 0, ny = 0;            // samples (the longer side has kMarkSamples)
    float w = 1, h = 1;            // the model's X / Y size, the longer side = 1
    std::vector<uint8_t> z;        // heights 0 (lowest) .. 255 (highest), row 0 = the front (Y min)
    bool empty() const { return nx < 2 || ny < 2 || z.size() != (size_t)nx * ny; }
    float at(float u, float v) const;  // bilinear, u and v 0..1 from the front-left corner; 0..1
};
constexpr int kMarkSamples = 96, kMarkLevels = 6;

JobMark make_mark(const Mesh& placed);  // seen from above; empty for a flat or missing model
// the terraces' outlines: polylines in 0..1 of the model's box (y up), `level` = 1 .. kMarkLevels - 1
struct MarkLine { int level = 0; std::vector<std::array<float, 2>> p; };
std::vector<MarkLine> mark_lines(const JobMark& m, int levels = kMarkLevels);
// the mark as a carved block (terraces with their walls lit from the upper left), RGBA, row 0 = the top; transparent outside the board
struct MarkInk { std::array<uint8_t, 3> low{0xb8, 0x86, 0x50}, high{0xf2, 0xd9, 0xae}, wall{0x7d, 0x52, 0x28}; };
std::vector<uint8_t> mark_image(const JobMark& m, int w, int h, const MarkInk& ink = {});
std::string mark_svg(const JobMark& m, double size_px);  // black outlines for paper
std::string mark_save(const JobMark& m);                 // one line of text, for the cache
JobMark mark_load(const std::string& text);              // empty when the text is not a mark

}  // namespace z1
