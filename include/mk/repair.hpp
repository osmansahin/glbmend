// Turns a fragmented triangle soup into one closed, manifold surface while
// staying on the input surface wherever that surface is trustworthy.
//
// Outline (see docs/ALGORITHMS.md for references):
//  1. exact intersections of the triangles with the edges of a regular grid,
//  2. distance ordered flooding from outside and from enclosed cavities, so the
//     two floods meet at the narrowest point of every hole,
//  3. removal of thin flakes and floaters, repair of ambiguous label patterns,
//  4. dual surface extraction, projection back onto the input, local fairing.
#pragma once
#include "mesh.hpp"
#include <string>

namespace mk {

struct RepairOptions {
    int resolution = 512;          // grid nodes along the longest side
    double holeRadius = 0.02;      // holes up to this radius that lead into a wider cavity are closed (fraction of the longest side)
    double patchRadius = 0.008;    // smallest rolling ball that places new patches flush in the hole mouths; wider holes use a wider ball
    double flakeThickness = 0.0085; // detached looking plates thinner than this are removed; 0 disables
    double vesselRadius = 0.13;    // openings up to this radius count as closed while looking for flakes, so thin vessel walls survive
    double minComponent = 0.004;   // drop solids below this share of the largest volume
    double soupComponent = 0.002;  // drop input components below this share of the total area first
    int fairIterations = 60;       // smoothing of newly created surface
    bool sharpEdges = true;        // vertices go to the edges and corners of the input instead of next to them
    double polish = 0.0;           // 0..1 strength of the feature preserving denoise
    double hardSurface = 0;        // above 0: planes and cylinders are found and the surface moves onto them by up to this fraction of the longest side (see shapes.hpp)
    bool verbose = true;
};

struct RepairReport {
    size_t inputComponents = 0, removedComponents = 0, removedInputTriangles = 0;
    size_t flakeVoxels = 0, flakeCount = 0, tunnelPatches = 0, ambiguousFixes = 0, removedSolids = 0, thinNodes = 0;
    double newSurfaceShare = 0; // share of vertices without an input surface underneath
    Topology before, after;
    // Distances as a fraction of the longest side of the input.
    double devMean = 0, devP95 = 0, devP99 = 0, devMax = 0;             // repaired -> input, vertices on input surface
    double covMean = 0, covP95 = 0, covP99 = 0;                          // visible input -> repaired
    double seconds = 0;
};

// `generated` (optional) receives 1 for vertices that do not lie on the input surface.
Mesh repairMesh(const Mesh& input, const RepairOptions& opt, RepairReport* report = nullptr, std::vector<uint8_t>* generated = nullptr);

// Bilateral normal filtering followed by vertex updates; displacement is capped.
void denoise(Mesh& m, int iterations, double sigmaNormal, double maxMove, const std::vector<uint8_t>* only = nullptr);

} // namespace mk
