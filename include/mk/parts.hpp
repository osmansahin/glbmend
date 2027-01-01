// For models that are good already, such as CAD files of products: fewer draw calls and triangles
// while every part keeps its name, place, material and sharp edges. Nothing is repaired, and what the
// file holds besides its triangles (animations, cameras, extras) comes out as it went in.
#pragma once
#include "mesh.hpp"
#include <string>
#include <vector>

namespace mk {

struct Look {
    std::string part;     // name of a part, `*` and `?` match anything
    std::string material; // one of lookNames()
    bool tinted = false;
    V3 color;             // linear, used when `tinted`
};
const std::vector<std::string>& lookNames();

struct PartsOptions {
    double maxError = 0.0001;  // how far the surface may move, as a fraction of the longest side; 0 only joins and sorts
    bool dropHidden = false;   // leaves out parts that cannot be seen from outside
    std::vector<Look> looks;   // later entries win
    bool verbose = true;
};

struct PartReport {
    std::string name;
    size_t trianglesBefore = 0, trianglesAfter = 0;
    double deviation = 0; // measured, as a fraction of the longest side of the whole model
    bool untouched = false; // the triangles are as they were
};
struct PartsReport {
    size_t drawsBefore = 0, drawsAfter = 0;         // per frame, repeated parts counted every time
    size_t trianglesBefore = 0, trianglesAfter = 0; // likewise
    size_t bytesBefore = 0, bytesAfter = 0;
    double longestSide = 0, deviation = 0;          // file units; fraction of the longest side
    std::vector<PartReport> parts;
    std::vector<std::string> hidden, notes;
};

PartsReport slimParts(const std::string& in, const std::string& out, const PartsOptions& opt);

// Distances from one surface to another, measured at its vertices, edge middles and triangle middles.
// Ask both ways round: a feature that only one of them has shows in only one direction, and there in
// `max` even when it is tiny. Not a strict bound, between the samples it can be a little further.
struct SurfaceGap {
    double mean = 0, p99 = 0, max = 0;
    size_t samples = 0;
};
SurfaceGap surfaceGap(const Mesh& from, const Mesh& to);

} // namespace mk
