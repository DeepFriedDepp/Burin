// 2D CNC toolpaths from a design (SVG / DXF): contour (outside / inside / on the line, with tabs
// and ramped entry), pocket (contour-parallel, inside out, ramped entry), drill (circles,
// optional pecking), engrave (on the line), chamfer (V-bit along an edge) and V-carve (V-bit,
// depth from the distance to the shape's edge). Every op also returns the areas it is allowed to
// cut and to what depth, which the guard checks the posted G-code against.
//
// Selected shapes are combined with the even-odd rule: a shape inside another selected shape is a
// hole in it (as nested loops are in CAD drawings).
#pragma once
#include "z1cam/design.hpp"
#include "z1cam/geom2d.hpp"
#include "z1cam/toolpath.hpp"

namespace z1 {

// Throws RefusedError (with the shapes listed) when the op cannot be done as asked, e.g. the tool
// does not fit inside a shape, a drill target is not a circle, or no shape is suitable.
OpPath make_2d(const Job& job, const Operation& op, const Tool& tool, const Design& d, std::vector<Allowed2D>* allowed);

// cut the placed model out of the stock along its own outline, through the whole stock, leaving tabs. RefusedError (with
// a fix) when no frame would stay around it, the bit cannot cut that deep, or there would be fewer than two tabs.
OpPath make_cutout(const Job& job, const Operation& op, const Tool& tool, const Mesh& placed_model, const MeshIndex& model_idx,
                   std::vector<Allowed2D>* allowed, double band = 0, double band_wanted = 0);  // the trench beside the outline: as cleared / as wanted

}  // namespace z1
