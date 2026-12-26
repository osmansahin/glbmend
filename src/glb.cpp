#include "mk/glb.hpp"
#include "mk/files.hpp"
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <tuple>

// Numbers in JSON use a decimal point; atof would follow the locale of the host program.
static double parseNumber(const char* s) {
    double v = 0;
    std::from_chars(s, s + std::strlen(s), v);
    return v;
}
#define CGLTF_ATOF(str) parseNumber(str)
#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

namespace mk {

static Image decodeView(const cgltf_texture* t) {
    if (!t || !t->image || !t->image->buffer_view) return {};
    const uint8_t* d = cgltf_buffer_view_data(t->image->buffer_view);
    return d ? decodeImage(d, t->image->buffer_view->size) : Image{};
}

static Material readMaterial(const cgltf_material* in) {
    Material mt;
    if (!in) return mt;
    if (in->name) mt.name = in->name;
    mt.doubleSided = in->double_sided;
    if (in->has_pbr_metallic_roughness) {
        const auto& p = in->pbr_metallic_roughness;
        mt.baseColor = {p.base_color_factor[0], p.base_color_factor[1], p.base_color_factor[2]};
        mt.roughness = p.roughness_factor;
        mt.metallic = p.metallic_factor;
        mt.baseColorTex = decodeView(p.base_color_texture.texture);
        mt.metallicRoughnessTex = decodeView(p.metallic_roughness_texture.texture);
    }
    mt.normalTex = decodeView(in->normal_texture.texture);
    mt.occlusionInOrm = in->occlusion_texture.texture && in->occlusion_texture.texture == in->pbr_metallic_roughness.metallic_roughness_texture.texture;
    return mt;
}

[[noreturn]] static void compressed() {
    throw std::runtime_error("the geometry is compressed (Draco or meshopt) and must be decompressed first, for example with gltf-transform");
}
// Reads a whole accessor as floats. cgltf reports missing data only through return values.
static std::vector<float> readFloats(const cgltf_accessor* a, size_t comps) {
    if (!a->is_sparse && (!a->buffer_view || !cgltf_buffer_view_data(a->buffer_view))) compressed();
    std::vector<float> v(a->count * comps, 0.f);
    for (size_t i = 0; i < a->count; i++)
        if (!cgltf_accessor_read_float(a, i, &v[i * comps], comps)) throw std::runtime_error("unreadable vertex data");
    return v;
}

struct Loader {
    struct Part {
        std::tuple<const cgltf_material*, bool, bool, bool, bool> key; // material, normals, UVs, tangents, colours
        Model model;
    };
    std::vector<Part> parts;
    size_t skipped = 0; // groups of points, lines, strips and fans

    void node(const cgltf_node* n) {
        if (n->mesh) {
            float w[16];
            cgltf_node_transform_world(n, w);
            for (size_t i = 0; i < n->mesh->primitives_count; i++) primitive(n->mesh->primitives[i], w);
        }
        for (size_t i = 0; i < n->children_count; i++) node(n->children[i]);
    }

    void primitive(const cgltf_primitive& pr, const float* w) {
        if (pr.type != cgltf_primitive_type_triangles) { skipped++; return; }
        const cgltf_accessor *pos = nullptr, *nrm = nullptr, *uv = nullptr, *col = nullptr, *tan = nullptr;
        for (size_t a = 0; a < pr.attributes_count; a++) {
            const auto& at = pr.attributes[a];
            if (at.type == cgltf_attribute_type_position) pos = at.data;
            if (at.type == cgltf_attribute_type_normal) nrm = at.data;
            if (at.type == cgltf_attribute_type_tangent) tan = at.data;
            if (at.type == cgltf_attribute_type_texcoord && at.index == 0) uv = at.data;
            if (at.type == cgltf_attribute_type_color && at.index == 0) col = at.data;
        }
        if (!pos) return;
        const size_t cnt = pos->count;
        for (const cgltf_accessor* a : {nrm, uv, col, tan}) if (a && a->count != cnt) throw std::runtime_error("vertex attributes of different length");
        auto key = std::make_tuple(pr.material, nrm != nullptr, uv != nullptr, tan != nullptr, col != nullptr);
        size_t k = 0;
        while (k < parts.size() && parts[k].key != key) k++;
        if (k == parts.size()) parts.push_back({key, Model{{}, readMaterial(pr.material)}});
        Mesh& m = parts[k].model.mesh;

        V3 cx{w[0], w[1], w[2]}, cy{w[4], w[5], w[6]}, cz{w[8], w[9], w[10]}, move{w[12], w[13], w[14]};
        V3 rx = cross(cy, cz), ry = cross(cz, cx), rz = cross(cx, cy); // cofactors transform normals
        bool mirrored = dot(cx, rx) < 0;
        const size_t base = m.pos.size();
        std::vector<float> f = readFloats(pos, 3);
        for (size_t i = 0; i < cnt; i++) m.pos.push_back(cx * f[i * 3] + cy * f[i * 3 + 1] + cz * f[i * 3 + 2] + move);
        if (nrm) {
            f = readFloats(nrm, 3);
            for (size_t i = 0; i < cnt; i++) m.nrm.push_back(normalize(rx * f[i * 3] + ry * f[i * 3 + 1] + rz * f[i * 3 + 2]) * (mirrored ? -1.f : 1.f));
        }
        if (tan) {
            f = readFloats(tan, 4);
            for (size_t i = 0; i < cnt; i++) m.tan.push_back(V4(normalize(cx * f[i * 4] + cy * f[i * 4 + 1] + cz * f[i * 4 + 2]), mirrored ? -f[i * 4 + 3] : f[i * 4 + 3]));
        }
        if (uv) {
            f = readFloats(uv, 2);
            for (size_t i = 0; i < cnt; i++) m.uv.push_back({f[i * 2], f[i * 2 + 1]});
        }
        if (col) {
            f = readFloats(col, 4); // the fourth value stays 0 for RGB colours
            for (size_t i = 0; i < cnt; i++) m.col.push_back({f[i * 4], f[i * 4 + 1], f[i * 4 + 2]});
        }
        if (pr.indices && !pr.indices->is_sparse && (!pr.indices->buffer_view || !cgltf_buffer_view_data(pr.indices->buffer_view))) compressed();
        size_t ni = pr.indices ? pr.indices->count : cnt;
        for (size_t i = 0; i + 2 < ni; i += 3) {
            uint32_t q[3];
            for (size_t c = 0; c < 3; c++) {
                size_t v = pr.indices ? cgltf_accessor_read_index(pr.indices, i + c) : i + c;
                if (v >= cnt) throw std::runtime_error("face index out of range");
                q[c] = uint32_t(base + v);
            }
            if (mirrored) std::swap(q[1], q[2]);
            m.idx.insert(m.idx.end(), q, q + 3);
        }
    }
};

static cgltf_result readForParser(const cgltf_memory_options*, const cgltf_file_options*, const char* path, cgltf_size* size, void** data) {
    try {
        auto b = readFile(path);
        *data = std::malloc(b.size() + 1);
        if (!*data) return cgltf_result_out_of_memory;
        std::memcpy(*data, b.data(), b.size());
        *size = b.size();
        return cgltf_result_success;
    } catch (const std::exception&) {
        return cgltf_result_file_not_found;
    }
}
static void releaseForParser(const cgltf_memory_options*, const cgltf_file_options*, void* data, cgltf_size) { std::free(data); }

std::vector<Model> loadGlbParts(const std::string& path, std::vector<std::string>* notes) {
    cgltf_options opt{};
    opt.file.read = readForParser;
    opt.file.release = releaseForParser;
    cgltf_data* d = nullptr;
    cgltf_result r = cgltf_parse_file(&opt, path.c_str(), &d);
    if (r == cgltf_result_file_not_found) throw std::runtime_error("cannot open " + path);
    if (r != cgltf_result_success) throw std::runtime_error("cannot parse " + path);
    struct Guard { cgltf_data* d; ~Guard() { cgltf_free(d); } } guard{d};
    // Extensions that only describe looks may be ignored, anything else would change the shape.
    for (size_t i = 0; i < d->extensions_required_count; i++) {
        std::string e = d->extensions_required[i];
        if (e.find("draco") != std::string::npos || e.find("meshopt") != std::string::npos) throw std::runtime_error(path + ": " + e + ": the geometry is compressed and must be decompressed first, for example with gltf-transform");
        bool looks = e == "KHR_mesh_quantization" || e.rfind("KHR_materials_", 0) == 0 || e.find("_texture_") != std::string::npos || e.rfind("KHR_lights_", 0) == 0;
        if (!looks) throw std::runtime_error(path + " needs the unsupported glTF extension " + e);
    }
    if (cgltf_load_buffers(&opt, d, path.c_str()) != cgltf_result_success) throw std::runtime_error("cannot load buffers of " + path);
    if (cgltf_validate(d) != cgltf_result_success) throw std::runtime_error("invalid glTF " + path);
    Loader l;
    try {
        const cgltf_scene* sc = d->scene ? d->scene : (d->scenes_count ? d->scenes : nullptr);
        if (sc) for (size_t i = 0; i < sc->nodes_count; i++) l.node(sc->nodes[i]);
        else for (size_t i = 0; i < d->nodes_count; i++) if (!d->nodes[i].parent) l.node(&d->nodes[i]);
    } catch (const std::runtime_error& e) {
        throw std::runtime_error(path + ": " + e.what());
    }
    std::vector<Model> parts;
    for (auto& p : l.parts) {
        dropNonFinite(p.model.mesh);
        for (V3 n : p.model.mesh.nrm) if (!(length2(n) < 2)) { p.model.mesh.nrm.clear(); break; } // NaN: computed again later
        if (!p.model.mesh.idx.empty()) parts.push_back(std::move(p.model));
    }
    if (parts.empty()) throw std::runtime_error("no triangles in " + path);
    if (notes) {
        if (l.skipped) notes->push_back("skipped " + std::to_string(l.skipped) + (l.skipped == 1 ? " group" : " groups") + " of points, lines or triangle strips");
        bool morph = false, outside = false;
        for (size_t i = 0; i < d->meshes_count; i++)
            for (size_t k = 0; k < d->meshes[i].primitives_count; k++) morph |= d->meshes[i].primitives[k].targets_count > 0;
        for (size_t i = 0; i < d->textures_count; i++) outside |= !d->textures[i].image || !d->textures[i].image->buffer_view;
        if (d->skins_count || d->animations_count || morph) notes->push_back("skeletons, animations and morph targets are not kept, only the shape at rest");
        if (outside) notes->push_back("some textures are not PNG or JPEG images inside the file and were not read");
    }
    return parts;
}

Model mergeParts(std::vector<Model> parts) {
    if (parts.empty()) return {};
    if (parts.size() == 1) return std::move(parts[0]);
    bool nrm = true;
    for (const Model& p : parts) nrm &= !p.mesh.nrm.empty();
    Model o;
    for (Model& p : parts) {
        Mesh& m = p.mesh;
        const Material& mt = p.material;
        uint32_t base = uint32_t(o.mesh.pos.size());
        for (size_t i = 0; i < m.pos.size(); i++) {
            V3 c = mt.baseColor * (m.col.empty() ? V3{1, 1, 1} : m.col[i]);
            if (mt.baseColorTex.w && !m.uv.empty()) {
                c = c * srgbToLinear(mt.baseColorTex.texture(m.uv[i]).xyz());
            }
            o.mesh.col.push_back(c);
        }
        o.mesh.pos.insert(o.mesh.pos.end(), m.pos.begin(), m.pos.end());
        if (nrm) o.mesh.nrm.insert(o.mesh.nrm.end(), m.nrm.begin(), m.nrm.end());
        for (uint32_t i : m.idx) o.mesh.idx.push_back(base + i);
    }
    return o;
}

Model loadGlb(const std::string& path, std::vector<std::string>* notes) { return mergeParts(loadGlbParts(path, notes)); }

static std::string num(float v) {
    char b[48]; // like printf("%.9g"), but independent of the locale
    return std::string(b, std::to_chars(b, b + sizeof b, v, std::chars_format::general, 9).ptr);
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
    uint32_t head[5] = {0x46546C67u, 2u, uint32_t(total), uint32_t(js.size()), 0x4E4F534Au};
    uint32_t bh[2] = {uint32_t(bin.size()), 0x004E4942u};
    writeFile(path, {{head, sizeof head}, {js.data(), js.size()}, {bh, sizeof bh}, {bin.data(), bin.size()}});
}

} // namespace mk
