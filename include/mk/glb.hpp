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
