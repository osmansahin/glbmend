// Cameras and a simple deferred view renderer built on the software rasteriser.
#pragma once
#include "glb.hpp"
#include "raster.hpp"

namespace mk {

struct ViewCamera {
    Mat4 view, proj;
    D3 eye;
    Mat4 viewProj() const { return proj * view; }
};

// Unit direction from the object towards a viewer. Azimuth is measured in the
// Z-up convention used by most 3D editors after importing glTF: 270 looks at
// the glTF front (+Z), 90 at the back, 0 from +X.
D3 directionFromAzimuth(double azimuthDeg, double elevationDeg);
ViewCamera orbitCamera(D3 target, double distance, double azimuthDeg, double elevationDeg, double fovyDeg, double aspect);

std::vector<V4> transformPoints(const Mat4& m, const std::vector<V3>& p);

enum class Shade { Lit, Albedo, Clay, Normal };
struct ViewOptions {
    int w = 640, h = 640, supersample = 2;
    Shade shade = Shade::Lit;
    V3 background{0.25f, 0.27f, 0.28f}; // linear
};
// Neutral inspection render: hemisphere ambient plus a soft camera-side key.
Image renderView(const Model& m, const ViewCamera& cam, const ViewOptions& opt);

// Close-up in the image plane of a full view: (u,v) in [0,1] from the top left of
// the object's bounds as seen from the azimuth, `span` as a fraction of its larger side.
ViewCamera inspectionCamera(const Bounds& b, double azimuthDeg, double elevationDeg, double u, double v, double span);

Image hstack(const std::vector<Image>& ims);
Image vstack(const std::vector<Image>& ims);

// Material and vertex colours at a point of a triangle. Every texture counts on its own.
struct SurfacePoint {
    V3 albedo, normal;
    float roughness, metallic, occlusion = 1;
};
SurfacePoint surfaceAt(const Mesh& m, const Material& mt, size_t tri, float u, float v);

} // namespace mk
