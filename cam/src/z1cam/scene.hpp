// The target surface shared by the CAM and the guard: the model placed on the stock, plus
// (by default) the uncut stock top over the part of the stock rectangle outside the model's
// footprint (outside the model the surface is uncut stock top).
#pragma once
#include <string>
#include <vector>

#include "z1cam/stl.hpp"

namespace z1 {

struct Scene {
    Mesh model;   // placed model only
    Mesh target;  // model + stock-top frame (or just the model in "floor" mode)
    double L = 0, W = 0, H = 0;
    double dx = 0, dy = 0, dz = 0;  // model bbox min corner in G-code coords
    double fx0 = 0, fy0 = 0, fx1 = 0, fy1 = 0;  // model XY footprint (bbox)
    bool frame = true;
    bool too_tall = false;           // model taller than the stock (only with allow_tall; the CAM refuses such a job)
    double silhouette_coverage = 1;  // fraction of the bbox covered by the model's XY projection
    bool silhouette_frame = false;   // stock top also added inside the bbox, outside the outline
    std::vector<std::string> notes;
    // jobs that cut the part out: a trench of this width around the model's outline, floor at band_z, so the bits can get
    // to the foot of a rounded edge (0 = none: the uncut stock top starts at the outline)
    double band = 0, band_z = 0;
};

struct EdgeBand {
    double width = 0, z = 0;
    bool openings = false;  // the floor also in the openings inside the outline (two-sided parts)
    bool on() const { return width > 0 && z < 0; }
};
// The target gets the trench: stock top from `width` beyond the model's outline, the floor in between (0.1 mm cells).
void apply_edge_band(Scene& s, const EdgeBand& b);

// How the model is turned and sized before it is placed (like a slicer's move / rotate / scale).
// Applied about the centre of the model's XY bounding box; Z is scaled about the model's top.
// Order: unit conversion, orientation (lay flat / turns about X and Y, about the bbox centre), mirror,
// X/Y and Z scale, rotation about Z, then placement.
struct ModelTransform {
    double unit = 1;      // unit conversion applied first: 1 = mm, 10 = cm, 25.4 = inch
    double orient[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // rotation matrix (row-major), applied about the bbox centre
    double rotate = 0;    // degrees about Z, counter-clockwise seen from above
    double scale = 1;     // X/Y scale
    double stretch_y = 1; // extra Y scale on top of `scale` (per-axis scaling: Y = scale * stretch_y)
    double scale_z = 1;   // Z (relief height) scale
    bool mirror = false;  // mirror in X (before scaling and rotating)
    double ox = 0, oy = 0;  // offset of the placed model from its centred position (mm; "top" / "makera" placement)
    bool oriented() const;
    bool identity() const {
        return unit == 1 && !oriented() && rotate == 0 && scale == 1 && stretch_y == 1 && scale_z == 1 && !mirror && ox == 0 && oy == 0;
    }
    std::string key() const;
};
void apply_model_transform(Mesh& m, const ModelTransform& t);  // unit / orient / rotate / scale / mirror only (no offset)

// --- orientation helpers (3x3 row-major matrices)
void mat3_mul(const double A[9], const double B[9], double out[9]);  // out = A * B (out may alias A or B)
void mat3_axis(int axis, double deg, double out[9]);                  // rotation about X (0), Y (1) or Z (2)
void mat3_to_down(const V3& n, double out[9]);                        // smallest rotation taking unit vector n to (0,0,-1)

// A flat face the model can rest on: a face of the model's convex hull, so a model on
// separate feet can rest on all of them. `area` = the supporting polygon (hull face), `contact` = the
// mesh triangles actually lying in that plane, `outline` = the hull face's corners (convex, in order).
// Largest `area` first.
struct FlatFace {
    V3 n;
    double area = 0;
    double contact = 0;
    std::vector<V3> outline;
    bool feet() const { return contact < 0.6 * area; }  // rests on separate feet / edges rather than one face
};
std::vector<FlatFace> flat_faces(const Mesh& m, int max_faces = 8);

// placement: "makera" (centred in X, Y and Z), "top" (centred in X/Y, model top at the stock
// top), "floor" (centred in X/Y, the model's lowest point on the stock floor: "drop to stock"),
// "none" (STL coordinates as is) or "dx,dy,dz" (bbox min corner). `preloaded`: the STL
// already loaded (untransformed), to skip reading the file again.
// A model taller than the stock is an error unless `allow_tall` (the app shows it sticking out, with a
// warning; the CAM never allows it).
Scene build_scene(const std::string& stl, double L, double W, double H, const std::string& placement, bool stock_top_frame,
                  const ModelTransform& t = {}, const Mesh* preloaded = nullptr, bool allow_tall = false);

}  // namespace z1
