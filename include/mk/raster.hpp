// Independent software triangle rasteriser: visibility, depth and perspective
// correct barycentrics. Written from first principles (edge functions, fixed
// point snapping, top-left fill rule); see Pineda 1988 for the edge functions.
#pragma once
#include "math.hpp"
#include <cstdint>
#include <vector>

namespace mk {

struct RasterBuffer {
    int w = 0, h = 0;
    std::vector<int32_t> tri; // triangle index or -1
    std::vector<float> u, v;  // perspective correct weights of vertices 1 and 2
    std::vector<float> z;     // normalised device depth in [-1, 1], smaller is closer
    size_t index(int x, int y) const { return size_t(y) * size_t(w) + size_t(x); }
    bool covered(int x, int y) const { return tri[index(x, y)] >= 0; }
};

struct RasterOptions {
    bool cullBack = false;   // drop clockwise triangles (y up)
    bool flipY = true;       // true: row 0 is the top of the view (ndc y = +1)
    bool parallel = true;
};

// `clip` holds homogeneous clip coordinates (OpenGL convention, -w <= x,y,z <= w).
void rasterize(const V4* clip, size_t vertexCount, const uint32_t* idx, size_t triCount, int w, int h,
               RasterBuffer& out, const RasterOptions& opt = {});

// Interpolate a per-vertex attribute at a covered pixel.
template <class T>
inline T interpolate(const RasterBuffer& r, size_t i, const std::vector<T>& attr, const uint32_t* idx) {
    size_t t = size_t(r.tri[i]) * 3;
    float u = r.u[i], v = r.v[i];
    return attr[idx[t]] * (1 - u - v) + attr[idx[t + 1]] * u + attr[idx[t + 2]] * v;
}

} // namespace mk
