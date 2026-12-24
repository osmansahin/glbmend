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

// Merges every triangle primitive of the default scene, node transforms applied.
Model loadGlb(const std::string& path);
void saveGlb(const std::string& path, const Model& model);

} // namespace mk
