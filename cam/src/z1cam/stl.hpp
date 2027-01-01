// STL loading (binary + ASCII) into a welded indexed mesh.
#pragma once
#include <array>
#include <string>
#include <vector>

#include "z1cam/geom.hpp"

namespace z1 {

struct Mesh {
    std::vector<V3> v;
    std::vector<std::array<int, 3>> f;
    V3 bmin, bmax;
    std::string header;
    void compute_bounds();
    void translate(V3 d);
};

// Loads an STL and welds bit-identical vertices. Throws on error.
Mesh load_stl(const std::string& path);

}  // namespace z1
