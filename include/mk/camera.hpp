// Recovers the perspective camera of a reference picture from the model silhouette
// and colour edges, then an optional smooth 2D correction for the remaining error.
#pragma once
#include "image.hpp"
#include "mesh.hpp"
#include "raster.hpp"
#include <string>

namespace mk {

struct FitCamera {
    double azimuth = 270, elevation = 0, roll = 0; // degrees
    double distance = 2;                           // model units, from the target
    double scale = 500;                            // pixels per unit at the target distance
    double cx = 0, cy = 0;                         // image position of the target
    D3 target;
    int w = 0, h = 0;
    Mat4 clipMatrix() const;            // to clip space of a w x h image
    D3 eye() const;
    V3 project(V3 p) const;             // pixel x, pixel y, depth along the view axis
    double fovDegrees() const;          // vertical field of view covering the image height
    FitCamera scaled(double s) const;   // same camera for a resized image
};

// Smooth displacement of image positions on a coarse grid: model pixel -> picture pixel.
struct Warp {
    int gw = 0, gh = 0, w = 0, h = 0;
    std::vector<V2> d;
    V2 at(float x, float y) const;
    bool empty() const { return d.empty(); }
};

struct FitOptions {
    double azimuth = 270, elevation = 0; // what is not a number is searched for: the azimuth on the whole circle, the elevation up to 75 degrees
    double azimuthTolerance = 15, elevationTolerance = 25; // degrees the fit may move freely
    bool edges = true;
    bool elastic = true;
    double maxWarp = 0.03; // largest local correction as a fraction of the picture size
    bool verbose = true;
};
struct FitReport {
    double iouBefore = 0, iouCamera = 0, iouAfter = 0;
    double edgeBefore = 0, edgeCamera = 0, edgeAfter = 0; // mean distance of colour edges to model edges, % of picture height
    double meanWarp = 0, maxWarp = 0;                      // pixels
    double outlineDistance = 0; // mean distance between the two outlines after the camera fit, % of the object's size in the picture
    bool doubtful = false;     // the silhouettes do not agree: probably a wrong direction or another object
    double betterAzimuth = -1; // when doubtful: a direction that fits clearly better, or -1
    double rivalAzimuth = -1;  // after a search: another direction that fits almost as well, or -1
    double rivalElevation = 1e9; // its elevation when that differs as well, else 1e9
    bool fromBelow = false;    // the elevation was searched for and the result looks up at the object
};

struct FitResult {
    FitCamera cam;
    Warp warp;
    FitReport report;
};

// Empty when the alpha channel of `ref` masks an object, else what is wrong with it.
std::string maskProblem(const Image& ref);
// Works for objects of any size. Throws when the picture has no usable mask.
FitResult fitCamera(const Mesh& mesh, const Image& ref, const FitOptions& opt);
// Debug picture: reference with model outlines (green silhouette, cyan inner edges).
Image fitOverlay(const Mesh& mesh, const Image& ref, const FitResult& fit);

// Quadric simplification that keeps the surface closed.
Mesh decimate(const Mesh& m, size_t targetTriangles, float* error = nullptr, bool manifold = false);

} // namespace mk
