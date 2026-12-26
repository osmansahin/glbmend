// Transfers colour from one or more reference pictures to the surface and
// completes unseen areas from the same material region.
#pragma once
#include "camera.hpp"
#include "glb.hpp"
#include "image.hpp"
#include "mesh.hpp"
#include <array>

namespace mk {

using RegionId = uint16_t;
constexpr RegionId kNoRegion = 0xFFFF;
constexpr int kMaxClusters = 1024; // more colours than a person tells apart in one picture

struct ReferenceView {
    Image image;             // RGBA, sRGB encoded, alpha is the object mask
    double azimuth = 270;    // approximate
    double elevation = 0;
    double weight = 1;       // share against other views that see the same spot; 0 only fits the camera and ignores the colours
    // Set by addMirroredViews: this picture is view `mirrorOf` flipped, seen from the mirrored
    // direction. It is dropped when it does not fit.
    int mirrorOf = -1;
    double mirrorAzimuth = 90; // direction in the plane of symmetry
    // Optional, of the same shape as the picture: what is painted dark here colours the surface
    // where the picture shows it, but never spreads to unseen parts. Transparent counts as light.
    Image spread;
};

// Upright plane through the middle of the model that maps it best onto itself.
struct Symmetry {
    double azimuth = 90; // direction in the plane, 0..180: 90 when left and right are the +X and -X sides
    double gap = 1;      // mean distance of the mirrored surface to the surface, share of the longest side
    bool good() const { return gap < 0.012; }
};
Symmetry findSymmetry(const Mesh& m);
// Appends a flipped copy of every picture for the other half of a symmetric model, with a small
// weight, so that it only counts where no real picture looks. Returns false and changes nothing
// when the model is not symmetric.
bool addMirroredViews(std::vector<ReferenceView>& views, const Mesh& m, Symmetry* found = nullptr);

struct ColorOptions {
    int regions = 8;          // clusters before merging similar ones, 1..kMaxClusters
    double mergeDistance = 10; // CIELAB distance (reduced lightness weight) below which clusters merge
    double delight = 0.75;    // 0..1 strength of shading removal
    double detail = 1.0;      // strength of synthesised detail and colour clouds in unseen areas
    int aoRays = 48;
    // Optional linear colour of the unprocessed model at every vertex (see surfaceColors). It is
    // never copied; it helps to tell the materials apart where no picture looks.
    std::vector<V3> rawColor;
    FitOptions fit;
    bool verbose = true;
};

struct RegionInfo {
    V3 color;           // median linear albedo of the material
    int material = 0;   // parts with the same material share colour and fine detail
    bool shaded = false; // dark part attributed to a neighbouring material
    double imageShare = 0, surfaceShare = 0;
    double spreadCost = 1; // > 1 for materials that mostly sit in front of others
};

class SurfaceColor {
public:
    // `m` needs normals. Views are fitted here; reports are returned in view order.
    void build(const Mesh& m, const std::vector<ReferenceView>& views, const ColorOptions& opt, std::vector<FitResult>* fits = nullptr);

    // Final linear albedo at a surface point given by triangle and barycentrics.
    V3 evaluate(int tri, float u, float v) const;
    int materialCount() const { return materials_; }
    int detailSize(int material) const { return detail_[size_t(material)].n; } // pixels, 0: no pattern found
    RegionId regionAt(int tri, float u, float v) const;
    float occlusionAt(int tri, float u, float v) const;
    double seenShare() const { return seen_; }
    double rawColorTrust() const { return rawTrust_; } // 0..1, how well the raw colours tell the materials apart
    const std::vector<RegionInfo>& regions() const { return regions_; }
    // Per vertex result, for vertex coloured output and debugging.
    std::vector<V3> vertexColors() const;
    std::vector<V3> vertexRegions() const;

private:
    struct View {
        FitResult fit;
        Image lin;                 // linear colour, extended beyond the mask
        std::vector<RegionId> lab; // region per pixel
        std::vector<uint8_t> shade; // 1 where the pixel belongs to a dark, shadowed part
        std::vector<uint8_t> stay;  // 1 where the colour must not spread; may be empty
        bool stays(size_t pixel) const { return !stay.empty() && stay[pixel]; }
        std::array<float, 10> sh{}; // log shading: 9 harmonics (first unused) and occlusion
        std::vector<float> weight; // per vertex, 0..1: how well this view shows the vertex
        float share = 1;           // user weight against the other views
    };
    struct Detail {
        int n = 0;
        float scale = 1;           // tile pixels per model unit
        std::vector<V3> ratio;
    };
    float shading(const View& v, V3 n, float ao) const;
    V3 detailAt(const Detail& d, V3 p, V3 n) const;

    const Mesh* m_ = nullptr;
    ColorOptions opt_;
    std::vector<View> views_;
    std::vector<RegionId> label_;
    std::vector<V3> fill_;
    std::vector<float> ao_;
    std::vector<RegionInfo> regions_;
    std::vector<Detail> detail_;
    double seen_ = 0, rawTrust_ = 0;
    int materials_ = 1;
};

// Linear colour of `from` at the surface points closest to `at`. Empty when `from` has no colours.
std::vector<V3> surfaceColors(const Model& from, const std::vector<V3>& at);

// Cosine weighted ambient occlusion per vertex, 1 = fully open.
std::vector<float> vertexOcclusion(const Mesh& m, int rays, float maxDistance);

} // namespace mk
