// Technical objects are made of planes, cylinders, cones and balls. This finds them in a wavy, rounded surface and
// puts the surface back onto them, so that faces become flat and edges sharp again.
#pragma once
#include "mesh.hpp"

namespace mk {

struct ShapeOptions {
    double tolerance = 0.003; // how far the surface may move, as a fraction of the longest side
    double smallest = 0.001;  // faces with a smaller share of the surface stay as they are
    int most = 120;
    bool verbose = true;
};
struct ShapeReport {
    size_t planes = 0, cylinders = 0, cones = 0, balls = 0;
    double covered = 0;  // share of the surface that follows one of them
    double moved = 0;    // mean distance of these vertices to where they were, fraction of the longest side
};

// Moves vertices only, the triangles stay as they are. Normals are computed again.
ShapeReport fitShapes(Mesh& m, const ShapeOptions& opt);

} // namespace mk
