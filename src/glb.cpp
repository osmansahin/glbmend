#include "mk/glb.hpp"
#include <cstdio>
#include <stdexcept>
#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

namespace mk {

static Image decodeView(const cgltf_texture* t) {
    if (!t || !t->image || !t->image->buffer_view) return {};
    const uint8_t* d = cgltf_buffer_view_data(t->image->buffer_view);
    return d ? decodeImage(d, t->image->buffer_view->size) : Image{};
}

static void addNode(const cgltf_node* n, Model& out) {
    if (n->mesh) {
        float w[16];
        cgltf_node_transform_world(n, w);
        auto point = [&](V3 p) {
            return V3{w[0] * p.x + w[4] * p.y + w[8] * p.z + w[12], w[1] * p.x + w[5] * p.y + w[9] * p.z + w[13], w[2] * p.x + w[6] * p.y + w[10] * p.z + w[14]};
        };
        V3 cx{w[0], w[1], w[2]}, cy{w[4], w[5], w[6]}, cz{w[8], w[9], w[10]};
        V3 rx = cross(cy, cz), ry = cross(cz, cx), rz = cross(cx, cy); // cofactors transform normals
        bool mirrored = dot(cx, rx) < 0;
        for (size_t pi = 0; pi < n->mesh->primitives_count; pi++) {
            const cgltf_primitive& pr = n->mesh->primitives[pi];
            if (pr.type != cgltf_primitive_type_triangles) continue;
            const cgltf_accessor *pos = nullptr, *nrm = nullptr, *uv = nullptr, *col = nullptr, *tan = nullptr;
            for (size_t a = 0; a < pr.attributes_count; a++) {
                const auto& at = pr.attributes[a];
                if (at.type == cgltf_attribute_type_position) pos = at.data;
                if (at.type == cgltf_attribute_type_normal) nrm = at.data;
                if (at.type == cgltf_attribute_type_tangent) tan = at.data;
                if (at.type == cgltf_attribute_type_texcoord && at.index == 0) uv = at.data;
                if (at.type == cgltf_attribute_type_color && at.index == 0) col = at.data;
            }
            if (!pos) continue;
            Mesh& m = out.mesh;
            size_t base = m.pos.size(), cnt = pos->count;
            m.pos.resize(base + cnt);
            for (size_t i = 0; i < cnt; i++) {
                float f[4]{};
                cgltf_accessor_read_float(pos, i, f, 3);
                m.pos[base + i] = point({f[0], f[1], f[2]});
            }
            if (nrm) {
                m.nrm.resize(base + cnt);
                for (size_t i = 0; i < cnt; i++) {
                    float f[4]{};
                    cgltf_accessor_read_float(nrm, i, f, 3);
                    m.nrm[base + i] = normalize(rx * f[0] + ry * f[1] + rz * f[2]) * (mirrored ? -1.f : 1.f);
                }
            }
            if (tan) {
                m.tan.resize(base + cnt);
                for (size_t i = 0; i < cnt; i++) {
                    float f[4]{};
                    cgltf_accessor_read_float(tan, i, f, 4);
                    m.tan[base + i] = V4(normalize(cx * f[0] + cy * f[1] + cz * f[2]), mirrored ? -f[3] : f[3]);
                }
            }
            if (uv) {
                m.uv.resize(base + cnt);
                for (size_t i = 0; i < cnt; i++) {
                    float f[4]{};
                    cgltf_accessor_read_float(uv, i, f, 2);
                    m.uv[base + i] = {f[0], f[1]};
                }
            }
            if (col) {
                m.col.resize(base + cnt, {1, 1, 1});
                for (size_t i = 0; i < cnt; i++) {
                    float f[4]{};
                    cgltf_accessor_read_float(col, i, f, 4);
                    m.col[base + i] = {f[0], f[1], f[2]};
                }
            }
            size_t ni = pr.indices ? pr.indices->count : cnt;
            for (size_t i = 0; i + 2 < ni; i += 3) {
                uint32_t q[3];
                for (size_t k = 0; k < 3; k++) q[k] = uint32_t(base + (pr.indices ? cgltf_accessor_read_index(pr.indices, i + k) : i + k));
                if (mirrored) std::swap(q[1], q[2]);
                m.idx.insert(m.idx.end(), q, q + 3);
            }
            if (pr.material) {
                Material& mt = out.material;
                if (pr.material->name) mt.name = pr.material->name;
                mt.doubleSided = pr.material->double_sided;
                if (pr.material->has_pbr_metallic_roughness) {
                    const auto& p = pr.material->pbr_metallic_roughness;
                    mt.baseColor = {p.base_color_factor[0], p.base_color_factor[1], p.base_color_factor[2]};
                    mt.roughness = p.roughness_factor;
                    mt.metallic = p.metallic_factor;
                    mt.baseColorTex = decodeView(p.base_color_texture.texture);
                    mt.metallicRoughnessTex = decodeView(p.metallic_roughness_texture.texture);
                }
                mt.normalTex = decodeView(pr.material->normal_texture.texture);
                mt.occlusionInOrm = pr.material->occlusion_texture.texture && pr.material->occlusion_texture.texture == pr.material->pbr_metallic_roughness.metallic_roughness_texture.texture;
            }
        }
    }
    for (size_t i = 0; i < n->children_count; i++) addNode(n->children[i], out);
}

Model loadGlb(const std::string& path) {
    cgltf_options opt{};
    cgltf_data* d = nullptr;
    if (cgltf_parse_file(&opt, path.c_str(), &d) != cgltf_result_success) throw std::runtime_error("cannot parse " + path);
    struct Guard { cgltf_data* d; ~Guard() { cgltf_free(d); } } guard{d};
    if (cgltf_load_buffers(&opt, d, path.c_str()) != cgltf_result_success) throw std::runtime_error("cannot load buffers of " + path);
    if (cgltf_validate(d) != cgltf_result_success) throw std::runtime_error("invalid glTF " + path);
    Model m;
    const cgltf_scene* sc = d->scene ? d->scene : (d->scenes_count ? d->scenes : nullptr);
    if (sc) for (size_t i = 0; i < sc->nodes_count; i++) addNode(sc->nodes[i], m);
    else for (size_t i = 0; i < d->nodes_count; i++) if (!d->nodes[i].parent) addNode(&d->nodes[i], m);
    // Keep optional attributes only when every primitive provided them.
    size_t n = m.mesh.pos.size();
    if (m.mesh.nrm.size() != n) m.mesh.nrm.clear();
    if (m.mesh.uv.size() != n) m.mesh.uv.clear();
    if (m.mesh.tan.size() != n) m.mesh.tan.clear();
    if (!m.mesh.col.empty()) m.mesh.col.resize(n, {1, 1, 1});
    if (m.mesh.idx.empty()) throw std::runtime_error("no triangles in " + path);
    return m;
}

static std::string num(float v) {
    char b[48];
    std::snprintf(b, sizeof b, "%.9g", double(v));
    return b;
}

void saveGlb(const std::string& path, const Model& model) {
    const Mesh& m = model.mesh;
    const Material& mt = model.material;
    std::vector<uint8_t> bin;
    std::string views, acc, attrs, images, textures;
    int nv = 0, na = 0, ni = 0;
    auto addView = [&](const void* p, size_t bytes, int target) {
        while (bin.size() % 4) bin.push_back(0);
        size_t off = bin.size();
        bin.insert(bin.end(), static_cast<const uint8_t*>(p), static_cast<const uint8_t*>(p) + bytes);
        views += std::string(nv ? "," : "") + "{\"buffer\":0,\"byteOffset\":" + std::to_string(off) + ",\"byteLength\":" + std::to_string(bytes) + (target ? ",\"target\":" + std::to_string(target) : "") + "}";
        return nv++;
    };
    auto addAcc = [&](int view, int comp, size_t count, const char* type, const std::string& extra) {
        acc += std::string(na ? "," : "") + "{\"bufferView\":" + std::to_string(view) + ",\"componentType\":" + std::to_string(comp) + ",\"count\":" + std::to_string(count) + ",\"type\":\"" + type + "\"" + extra + "}";
        return na++;
    };
    Bounds b = boundsOf(m);
    auto v3 = [&](V3 p) { return "[" + num(p.x) + "," + num(p.y) + "," + num(p.z) + "]"; };
    attrs += "\"POSITION\":" + std::to_string(addAcc(addView(m.pos.data(), m.pos.size() * 12, 34962), 5126, m.pos.size(), "VEC3", ",\"min\":" + v3(b.lo) + ",\"max\":" + v3(b.hi)));
    if (!m.nrm.empty()) attrs += ",\"NORMAL\":" + std::to_string(addAcc(addView(m.nrm.data(), m.nrm.size() * 12, 34962), 5126, m.nrm.size(), "VEC3", ""));
    if (!m.tan.empty()) attrs += ",\"TANGENT\":" + std::to_string(addAcc(addView(m.tan.data(), m.tan.size() * 16, 34962), 5126, m.tan.size(), "VEC4", ""));
    if (!m.uv.empty()) attrs += ",\"TEXCOORD_0\":" + std::to_string(addAcc(addView(m.uv.data(), m.uv.size() * 8, 34962), 5126, m.uv.size(), "VEC2", ""));
    if (!m.col.empty()) {
        std::vector<uint16_t> c(m.col.size() * 4, 65535);
        for (size_t i = 0; i < m.col.size(); i++)
            for (int k = 0; k < 3; k++) c[i * 4 + size_t(k)] = uint16_t(saturate(m.col[i][k]) * 65535.f + 0.5f);
        attrs += ",\"COLOR_0\":" + std::to_string(addAcc(addView(c.data(), c.size() * 2, 34962), 5123, m.col.size(), "VEC4", ",\"normalized\":true"));
    }
    int ia = addAcc(addView(m.idx.data(), m.idx.size() * 4, 34963), 5125, m.idx.size(), "SCALAR", "");
    auto addTex = [&](const Image& im) {
        auto png = encodePng(im);
        int v = addView(png.data(), png.size(), 0);
        images += std::string(ni ? "," : "") + "{\"bufferView\":" + std::to_string(v) + ",\"mimeType\":\"image/png\"}";
        textures += std::string(ni ? "," : "") + "{\"sampler\":0,\"source\":" + std::to_string(ni) + "}";
        return ni++;
    };
    std::string pbr = "\"baseColorFactor\":[" + num(mt.baseColor.x) + "," + num(mt.baseColor.y) + "," + num(mt.baseColor.z) + ",1],\"roughnessFactor\":" + num(mt.roughness) + ",\"metallicFactor\":" + num(mt.metallic);
    if (mt.baseColorTex.w) pbr += ",\"baseColorTexture\":{\"index\":" + std::to_string(addTex(mt.baseColorTex)) + "}";
    int ormTex = -1;
    if (mt.metallicRoughnessTex.w) {
        ormTex = addTex(mt.metallicRoughnessTex);
        pbr += ",\"metallicRoughnessTexture\":{\"index\":" + std::to_string(ormTex) + "}";
    }
    std::string mat = "{\"name\":\"" + mt.name + "\",\"pbrMetallicRoughness\":{" + pbr + "}";
    if (ormTex >= 0 && mt.occlusionInOrm) mat += ",\"occlusionTexture\":{\"index\":" + std::to_string(ormTex) + "}";
    if (mt.normalTex.w) mat += ",\"normalTexture\":{\"index\":" + std::to_string(addTex(mt.normalTex)) + "}";
    mat += std::string(mt.doubleSided ? ",\"doubleSided\":true" : "") + "}";
    while (bin.size() % 4) bin.push_back(0);
    std::string js = "{\"asset\":{\"version\":\"2.0\",\"generator\":\"" MK_PUBLIC_NAME " " MK_VERSION "\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}],"
                     "\"meshes\":[{\"primitives\":[{\"attributes\":{" + attrs + "},\"indices\":" + std::to_string(ia) + ",\"material\":0}]}],\"materials\":[" + mat + "],";
    if (ni) js += "\"samplers\":[{\"magFilter\":9729,\"minFilter\":9987,\"wrapS\":33071,\"wrapT\":33071}],\"images\":[" + images + "],\"textures\":[" + textures + "],";
    js += "\"accessors\":[" + acc + "],\"bufferViews\":[" + views + "],\"buffers\":[{\"byteLength\":" + std::to_string(bin.size()) + "}]}";
    while (js.size() % 4) js += ' ';
    size_t total = 12 + 8 + js.size() + 8 + bin.size();
    if (total > 0xffffffffull) throw std::runtime_error("GLB larger than 4 GiB");
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) throw std::runtime_error("cannot write " + path);
    uint32_t head[5] = {0x46546C67u, 2u, uint32_t(total), uint32_t(js.size()), 0x4E4F534Au};
    uint32_t bh[2] = {uint32_t(bin.size()), 0x004E4942u};
    bool ok = std::fwrite(head, 4, 5, f) == 5 && std::fwrite(js.data(), 1, js.size(), f) == js.size() && std::fwrite(bh, 4, 2, f) == 2 && std::fwrite(bin.data(), 1, bin.size(), f) == bin.size();
    ok = std::fclose(f) == 0 && ok;
    if (!ok) throw std::runtime_error("short write " + path);
}

} // namespace mk
