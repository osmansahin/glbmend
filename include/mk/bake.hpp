// Low-poly mesh, UV layout and texture baking from a high resolution surface.
#pragma once
#include "color.hpp"
#include "glb.hpp"
#include "mesh.hpp"

namespace mk {

struct SurfaceMaterial { // roughness and metallic for the one material whose colour is closest to `color`
    V3 color;            // linear
    float roughness = 0.8f, metallic = 0;
};

struct BakeOptions {
    size_t triangles = 150000;
    int texture = 2048;
    int samples = 2;        // supersampling per axis for the base colour, 1 to 16
    int padding = 4;        // texels between charts
    float roughness = 0.85f, metallic = 0.f;
    std::vector<SurfaceMaterial> materials;
    bool occlusion = true;  // store ambient occlusion in the red channel of the ORM texture
    double hardEdges = 0;   // above 0: shading breaks where triangles meet at more than this angle in degrees
    bool verbose = true;
};

struct BakeReport {
    size_t triangles = 0, vertices = 0;
    size_t charts = 0;
    float utilization = 0;
    Topology topology;                               // of the result
    double devMean = 0, devP99 = 0, devMax = 0;      // simplified vs. high surface, fraction of the longest side
    double seconds = 0;
};

// Unwraps with xatlas; vertices are split along chart borders. Topology is unchanged.
Mesh unwrap(const Mesh& m, int texture, int padding, size_t* charts = nullptr, float* utilization = nullptr);
// Per vertex tangents (xyz, handedness) from UVs and normals.
void computeTangents(Mesh& m);

// Transfers any function of the high surface to a texture of the low mesh.
Model bakeModel(const Mesh& high, const SurfaceColor* color, const BakeOptions& opt, BakeReport* report = nullptr);

// Fills uncovered texels from the nearest covered ones (mip safe).
void padTexture(Image& im, std::vector<uint8_t> covered);

} // namespace mk
