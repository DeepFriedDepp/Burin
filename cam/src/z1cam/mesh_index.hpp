// Spatial index over a triangle mesh + exact drop-cutter for axisymmetric cutters.
//
// drop(x, y, tool) returns the highest tool-tip Z at which the tool's CUTTING profile
// touches the surface without penetrating it (classic drop-cutter). It is exact up to the
// 1e-9 tolerance of a 1-D search: for every triangle it evaluates
//   facet: the unconstrained contact point of the plane with the cutter (analytic),
//   edges: max over the edge of z(t) - h(r(t)); this is concave in t because r(t) is
//          convex and h is convex non-decreasing, so a golden-section search finds the
//          true maximum; vertices are the edge end points.
// Upper bounds (max Z of an element minus h at its nearest XY distance) prune elements
// that cannot raise the current answer.
#pragma once
#include <cstdint>
#include <vector>

#include "z1cam/stl.hpp"
#include "z1cam/tool.hpp"

namespace z1 {

class MeshIndex {
public:
    MeshIndex(const Mesh& m, double cell = 1.0);
    const Mesh& mesh() const { return m_; }

    struct Ctx {  // per-thread scratch
        std::vector<uint32_t> tstamp, estamp;
        uint32_t cur = 0;
        std::vector<int> elist, tlist;
    };
    Ctx make_ctx() const;

    // Highest tip Z for the cutting profile at (x,y); -inf if nothing within r_cut.
    double drop(double x, double y, const Tool& t, Ctx& c) const;

    // Is (x,y) covered by the mesh's XY projection (any non-vertical triangle)?
    bool covered(double x, double y, Ctx& c) const;

private:
    struct Tri {
        double a = 0, b = 0, c = 0;  // z = a x + b y + c
        bool flat_ok = false;        // non-vertical
        double maxz;
        double x0, y0, x1, y1;       // XY bbox
    };
    struct Edge {
        int p, q;
        double maxz;
    };
    const Mesh& m_;
    std::vector<Tri> tris_;
    std::vector<Edge> edges_;
    double cell_, gx0_, gy0_;
    int nx_, ny_;
    std::vector<int> tstart_, titems_, estart_, eitems_;  // CSR per cell

    void cell_range(double x0, double y0, double x1, double y1, int& i0, int& j0, int& i1, int& j1) const;
    bool in_tri(int ti, double x, double y) const;
    double edge_max(const Edge& e, double x, double y, const Tool& t) const;
};

}  // namespace z1
