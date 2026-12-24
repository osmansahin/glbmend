// Transfers colour from one or more reference pictures to the surface and
// completes unseen areas from the same material region.
#pragma once
#include "camera.hpp"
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
};

struct ColorOptions {
    int regions = 8;          // clusters before merging similar ones, 1..kMaxClusters
    double mergeDistance = 10; // CIELAB distance (reduced lightness weight) below which clusters merge
    double delight = 0.75;    // 0..1 strength of shading removal
    double detail = 1.0;      // strength of synthesised fine detail in unseen areas
    int aoRays = 48;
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
    double seen_ = 0;
    int materials_ = 1;
};

// Cosine weighted ambient occlusion per vertex, 1 = fully open.
std::vector<float> vertexOcclusion(const Mesh& m, int rays, float maxDistance);

} // namespace mk
