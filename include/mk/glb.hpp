// Binary glTF 2.0 input and output.
#pragma once
#include "image.hpp"
#include "mesh.hpp"
#include <string>

namespace mk {

struct Material {
    std::string name = "material";
    V3 baseColor{1, 1, 1};
    float roughness = 0.8f, metallic = 0.f;
    Image baseColorTex;         // sRGB encoded, empty if unused
    Image normalTex;            // tangent space, empty if unused
    Image metallicRoughnessTex; // G roughness, B metallic, empty if unused
    bool occlusionInOrm = false; // the red channel of metallicRoughnessTex holds ambient occlusion
    bool doubleSided = false;
};

// Conservative metadata-only routing guard for the legacy destructive single-mesh path.
// Eligibility is not a geometry, historical accuracy or artistic quality certificate.
struct FidelityProfile {
    size_t nodes = 0, activeNodes = 0, meshInstances = 0, primitives = 0,
           materials = 0, textures = 0, animations = 0, skins = 0, morphTargets = 0, triangles = 0;
    std::vector<std::string> reasons;
    bool eligible() const { return reasons.empty(); }
};
FidelityProfile inspectFidelity(const std::string& path);
// Raw accessor topology per primitive. Intentionally no position welding, material merging,
// node-instance transforms, or geometry repair. Attribute seams remain separate.
struct RawPrimitiveTopology {
    size_t mesh=0, primitive=0, vertices=0, used=0, triangles=0, degenerate=0,
           openEdges=0, nonmanifoldEdges=0, inconsistentEdges=0, disconnectedFans=0;
    bool indexed=false;
};
std::vector<RawPrimitiveTopology> inspectRawTopology(const std::string& path);


struct Model {
    Mesh mesh;
    Material material;
};

// Paths are UTF-8 on every system.
//
// One model per material (and set of vertex attributes) of the default scene, node transforms applied.
// Throws when the file needs decompression or another extension that changes the geometry.
// `notes` receives a sentence for everything that the file holds and the result does not.
std::vector<Model> loadGlbParts(const std::string& path, std::vector<std::string>* notes = nullptr);
// Joins the parts to one mesh. Several materials do not fit one Model, so with more than one part
// the base colours are sampled to vertex colours, and normals survive only when every part has them.
Model mergeParts(std::vector<Model> parts);
Model loadGlb(const std::string& path, std::vector<std::string>* notes = nullptr); // mergeParts(loadGlbParts(path))
void saveGlb(const std::string& path, const Model& model);

} // namespace mk
