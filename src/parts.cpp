#include "mk/parts.hpp"
#include "json.hpp"
#include "meshoptimizer.h"
#include "mk/bvh.hpp"
#include "mk/color.hpp"
#include "mk/files.hpp"
#include "mk/parallel.hpp"
#include <array>
#include <cstdio>
#include <cstring>
#include <map>
#include <set>

namespace mk {
namespace {

struct Preset { const char* name; V3 color; float metallic, roughness; bool keepsColor; }; // linear colours
const Preset kPresets[] = {
    {"chrome", {0.55f, 0.56f, 0.55f}, 1, 0.08f, false},     {"steel", {0.56f, 0.57f, 0.58f}, 1, 0.35f, false},
    {"cast-iron", {0.20f, 0.20f, 0.21f}, 1, 0.62f, false},  {"aluminium", {0.91f, 0.92f, 0.92f}, 1, 0.38f, false},
    {"brass", {0.91f, 0.78f, 0.42f}, 1, 0.25f, false},      {"bronze", {0.68f, 0.42f, 0.20f}, 1, 0.32f, false},
    {"copper", {0.93f, 0.62f, 0.52f}, 1, 0.25f, false},     {"rubber", {0.02f, 0.02f, 0.02f}, 0, 0.85f, false},
    {"paint", {0.5f, 0.5f, 0.5f}, 0, 0.35f, true},          {"powder-coat", {0.5f, 0.5f, 0.5f}, 0, 0.6f, true},
    {"plastic", {0.5f, 0.5f, 0.5f}, 0, 0.45f, true},
};

bool matches(std::string_view pattern, std::string_view s) {
    size_t p = 0, i = 0, star = std::string_view::npos, from = 0;
    while (i < s.size()) {
        if (p < pattern.size() && (pattern[p] == '?' || pattern[p] == s[i])) { p++; i++; }
        else if (p < pattern.size() && pattern[p] == '*') { star = p++; from = i; }
        else if (star != std::string_view::npos) { p = star + 1; i = ++from; }
        else return false;
    }
    while (p < pattern.size() && pattern[p] == '*') p++;
    return p == pattern.size();
}

size_t componentBytes(size_t type) {
    switch (type) {
        case 5120: case 5121: return 1;
        case 5122: case 5123: return 2;
        case 5125: case 5126: return 4;
    }
    throw std::runtime_error("unknown component type in an accessor");
}
size_t componentsOf(const std::string& type) {
    static const std::map<std::string, size_t> n{{"SCALAR", 1}, {"VEC2", 2}, {"VEC3", 3}, {"VEC4", 4}, {"MAT2", 4}, {"MAT3", 9}, {"MAT4", 16}};
    auto it = n.find(type);
    if (it == n.end()) throw std::runtime_error("unknown accessor type");
    return it->second;
}

struct Glb {
    Json doc;
    std::vector<uint8_t> bin;

    explicit Glb(const std::string& path) {
        const std::vector<unsigned char> b = readFile(path);
        uint32_t h[5] = {};
        if (b.size() < 20) throw std::runtime_error(path + " is not a GLB file");
        std::memcpy(h, b.data(), 20);
        if (h[0] != 0x46546C67u || h[1] != 2 || h[2] > b.size() || h[4] != 0x4E4F534Au || size_t(h[3]) + 20 > h[2]) throw std::runtime_error(path + " is not a GLB file of version 2");
        doc = Json::parse({reinterpret_cast<const char*>(b.data()) + 20, h[3]});
        size_t at = 20 + size_t(h[3]);
        while (at + 8 <= h[2]) {
            uint32_t c[2];
            std::memcpy(c, &b[at], 8);
            if (at + 8 + c[0] > h[2]) throw std::runtime_error(path + " is cut off");
            if (c[1] == 0x004E4942u) { bin.assign(b.begin() + std::ptrdiff_t(at) + 8, b.begin() + std::ptrdiff_t(at + 8 + c[0])); break; }
            at += 8 + size_t(c[0]);
        }
        const auto& buffers = doc.list("buffers");
        if (buffers.size() != 1 || buffers[0].find("uri")) throw std::runtime_error(path + ": the geometry must lie inside the GLB file, in one buffer");
        if (buffers[0].indexOr("byteLength", 0) > bin.size()) throw std::runtime_error(path + " is cut off");
    }
    const Json& accessor(size_t i) const {
        const auto& a = doc.list("accessors");
        if (i >= a.size()) throw std::runtime_error("accessor index out of range");
        return a[i];
    }
    static std::string typeOf(const Json& a) { const Json* t = a.find("type"); return t ? t->text : ""; }
    // The elements without gaps. Accessors without data of their own or with sparse changes are not for us.
    bool dense(const Json& a) const { return a.find("bufferView") && !a.find("sparse"); }
    std::vector<uint8_t> read(const Json& a, size_t& element) const {
        const auto& views = doc.list("bufferViews");
        const size_t vi = a.find("bufferView")->asIndex(), count = a.indexOr("count", 0);
        if (vi >= views.size()) throw std::runtime_error("buffer view index out of range");
        const Json& v = views[vi];
        element = componentBytes(a.indexOr("componentType", 0)) * componentsOf(typeOf(a));
        const size_t stride = v.indexOr("byteStride", element), start = v.indexOr("byteOffset", 0) + a.indexOr("byteOffset", 0), length = v.indexOr("byteLength", 0);
        if (stride < element || stride > 65536 || count > bin.size() || a.indexOr("byteOffset", 0) + (count ? (count - 1) * stride + element : 0) > length || v.indexOr("byteOffset", 0) + length > bin.size())
            throw std::runtime_error("an accessor reaches beyond its data");
        std::vector<uint8_t> o(count * element);
        for (size_t i = 0; i < count; i++) std::memcpy(&o[i * element], &bin[start + i * stride], element);
        return o;
    }
};

struct Stream { // one vertex attribute of a group
    std::string name, type;
    size_t component = 0, element = 0;
    bool normalized = false;
    std::vector<uint8_t> data;
    bool operator==(const Stream& o) const { return name == o.name && type == o.type && component == o.component && normalized == o.normalized; }
};
struct Group { // primitives of one mesh that can be drawn together
    Json primitive;           // the first one; attributes and indices are replaced at the end
    bool own = false;         // false: written as it came
    std::vector<Stream> streams;
    std::vector<uint32_t> idx;
    size_t vertices() const { return streams.empty() ? 0 : streams[0].data.size() / streams[0].element; }
    const Stream* stream(std::string_view n) const { for (auto& s : streams) if (s.name == n) return &s; return nullptr; }
};

using Matrix = std::array<double, 16>; // column major
Matrix multiply(const Matrix& a, const Matrix& b) {
    Matrix r{};
    for (size_t c = 0; c < 4; c++) for (size_t i = 0; i < 4; i++) for (size_t k = 0; k < 4; k++) r[c * 4 + i] += a[k * 4 + i] * b[c * 4 + k];
    return r;
}
Matrix nodeMatrix(const Json& n) {
    Matrix m{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    if (n.list("matrix").size() == 16) {
        for (size_t i = 0; i < 16; i++) m[i] = n.list("matrix")[i].asNumber();
        return m;
    }
    double t[3] = {0, 0, 0}, q[4] = {0, 0, 0, 1}, s[3] = {1, 1, 1};
    auto fill = [&](const char* key, double* v, size_t k) { auto& l = n.list(key); if (l.size() == k) for (size_t i = 0; i < k; i++) v[i] = l[i].asNumber(); };
    fill("translation", t, 3);
    fill("rotation", q, 4);
    fill("scale", s, 3);
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    const double r[9] = {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w), 2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w), 2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)};
    for (size_t c = 0; c < 3; c++) for (size_t i = 0; i < 3; i++) m[c * 4 + i] = r[c * 3 + i] * s[c];
    for (size_t i = 0; i < 3; i++) m[12 + i] = t[i];
    return m;
}

struct Instance { size_t node, mesh; Matrix world; };

Mesh positionsOf(const Group& g) {
    Mesh m;
    const Stream* p = g.stream("POSITION");
    m.pos.resize(g.vertices());
    std::memcpy(m.pos.data(), p->data.data(), m.pos.size() * sizeof(V3));
    m.idx = g.idx;
    return m;
}
void keepVertices(Group& g, const std::vector<uint32_t>& remap, size_t count) {
    for (Stream& s : g.streams) {
        std::vector<uint8_t> o(count * s.element);
        for (size_t i = 0; i < remap.size(); i++) if (remap[i] != ~0u) std::memcpy(&o[size_t(remap[i]) * s.element], &s.data[i * s.element], s.element);
        s.data = std::move(o);
    }
    for (uint32_t& i : g.idx) i = remap[i];
}
// Equal vertices become one, triangles without area in the index list go.
void weld(Group& g) {
    const size_t n = g.vertices();
    std::vector<meshopt_Stream> st;
    for (const Stream& s : g.streams) st.push_back({s.data.data(), s.element, s.element});
    std::vector<uint32_t> remap(n);
    size_t left = 0;
    if (st.size() <= 16) left = meshopt_generateVertexRemapMulti(remap.data(), g.idx.data(), g.idx.size(), n, st.data(), st.size());
    else return;
    keepVertices(g, remap, left);
    std::vector<uint32_t> keep;
    keep.reserve(g.idx.size());
    for (size_t t = 0; t < g.idx.size(); t += 3) {
        const uint32_t a = g.idx[t], b = g.idx[t + 1], c = g.idx[t + 2];
        if (a != b && b != c && a != c) keep.insert(keep.end(), {a, b, c});
    }
    if (!keep.empty()) g.idx = std::move(keep);
}
bool isFloat(const Stream* s, const char* type) { return s && s->component == 5126 && s->type == type; }

// Fewer triangles within `limit` (units of the mesh), checked by measurement. Returns the measured gap.
double simplify(Group& g, double limit, bool lockBorder) {
    const Stream *p = g.stream("POSITION"), *n = g.stream("NORMAL"), *uv = g.stream("TEXCOORD_0");
    const size_t nv = g.vertices();
    std::vector<float> at;
    std::vector<float> weights;
    const size_t width = (n ? 3u : 0u) + (uv ? 2u : 0u);
    if (width) {
        at.resize(nv * width);
        for (size_t i = 0; i < nv; i++) {
            if (n) std::memcpy(&at[i * width], &n->data[i * 12], 12);
            if (uv) std::memcpy(&at[i * width + (n ? 3 : 0)], &uv->data[i * 8], 8);
        }
        // The weight turns a change of the normal into a distance; a unit of it is the whole mesh.
        if (n) weights.insert(weights.end(), 3, 0.05f);
        if (uv) weights.insert(weights.end(), 2, 1.f);
    }
    const Mesh before = positionsOf(g);
    std::vector<uint32_t> o(g.idx.size());
    double ask = limit * 0.7;
    for (int it = 0; it < 6; it++, ask *= 0.5) {
        const size_t left = meshopt_simplifyWithAttributes(o.data(), g.idx.data(), g.idx.size(), reinterpret_cast<const float*>(p->data.data()), nv, 12, width ? at.data() : nullptr, width * 4, weights.data(), width, nullptr, 3,
                                                           float(ask), meshopt_SimplifyErrorAbsolute | (lockBorder ? meshopt_SimplifyLockBorder : 0u), nullptr);
        if (left < 3 || left >= g.idx.size()) return 0;
        Mesh after = before;
        after.idx.assign(o.begin(), o.begin() + std::ptrdiff_t(left));
        const double gap = std::max(surfaceGap(before, after).max, surfaceGap(after, before).max);
        if (gap > limit) continue;
        g.idx = after.idx;
        return gap;
    }
    return 0;
}
void sortForDrawing(Group& g) {
    std::vector<uint32_t> o(g.idx.size());
    meshopt_optimizeVertexCache(o.data(), g.idx.data(), g.idx.size(), g.vertices());
    g.idx.swap(o);
    std::vector<uint32_t> remap(g.vertices());
    const size_t left = meshopt_optimizeVertexFetchRemap(remap.data(), g.idx.data(), g.idx.size(), g.vertices());
    keepVertices(g, remap, left);
}

// Extensions that point to no accessor, mesh or buffer view beyond those handled here.
bool knownExtension(const std::string& e) {
    return e.rfind("KHR_materials_", 0) == 0 || e.rfind("KHR_lights_", 0) == 0 || e.rfind("KHR_texture_", 0) == 0 || e.rfind("EXT_texture_", 0) == 0 || e == "KHR_mesh_quantization" || e == "KHR_node_visibility";
}

Json lookMaterial(const Look& l, const Json* old, const std::string& name) {
    const Preset* p = nullptr;
    for (const Preset& q : kPresets) if (l.material == q.name) p = &q;
    if (!p) throw std::runtime_error("there is no look called " + l.material);
    V3 c = l.tinted ? l.color : p->color;
    if (!l.tinted && p->keepsColor && old)
        if (const Json* pbr = old->find("pbrMetallicRoughness")) if (pbr->list("baseColorFactor").size() >= 3)
            for (size_t k = 0; k < 3; k++) c[int(k)] = float(pbr->list("baseColorFactor")[k].asNumber());
    Json color = Json::array(), pbr = Json::object(), m = Json::object();
    for (int k = 0; k < 3; k++) color.items.push_back(Json::number(c[k]));
    color.items.push_back(Json::integer(1));
    pbr.set("baseColorFactor", color);
    pbr.set("metallicFactor", Json::number(p->metallic));
    pbr.set("roughnessFactor", Json::number(p->roughness));
    m.set("name", Json::string(name));
    m.set("pbrMetallicRoughness", pbr);
    if (old && old->find("doubleSided")) m.set("doubleSided", *old->find("doubleSided"));
    return m;
}

} // namespace

const std::vector<std::string>& lookNames() {
    static const std::vector<std::string> names = [] { std::vector<std::string> v; for (const Preset& p : kPresets) v.push_back(p.name); return v; }();
    return names;
}

SurfaceGap surfaceGap(const Mesh& from, const Mesh& to) {
    if (from.idx.empty() || to.idx.empty()) throw std::runtime_error("an empty surface cannot be measured");
    const Bvh bvh(to);
    std::vector<float> d(from.triangleCount() * 7);
    parallelFor(from.triangleCount(), 1024, [&](size_t s, size_t e, int) {
        for (size_t t = s; t < e; t++) {
            const V3 p = from.pos[from.idx[t * 3]], q = from.pos[from.idx[t * 3 + 1]], r = from.pos[from.idx[t * 3 + 2]];
            const V3 at[7] = {p, q, r, (p + q) * 0.5f, (q + r) * 0.5f, (r + p) * 0.5f, (p + q + r) / 3.f};
            for (size_t k = 0; k < 7; k++) d[t * 7 + k] = std::sqrt(bvh.closest(at[k]).dist2);
        }
    });
    SurfaceGap g;
    std::sort(d.begin(), d.end());
    for (float f : d) g.mean += double(f) / double(d.size());
    g.p99 = d[size_t(double(d.size() - 1) * 0.99)];
    g.max = d.back();
    g.samples = d.size();
    return g;
}

PartsReport slimParts(const std::string& in, const std::string& out, const PartsOptions& opt) {
    if (!(opt.maxError >= 0 && opt.maxError <= 0.1)) throw std::runtime_error("the largest error must be between 0 and 10 percent of the longest side");
    Glb f(in);
    PartsReport rep;
    Json& doc = f.doc;
    rep.bytesBefore = readFile(in).size();
    bool renumber = true;
    for (const Json& e : doc.list("extensionsUsed")) {
        const std::string name = e.utf8();
        if (name.find("draco") != std::string::npos || name.find("meshopt") != std::string::npos) throw std::runtime_error(in + ": " + name + ": the geometry is compressed and must be decompressed first, for example with gltf-transform");
        if (!knownExtension(name)) {
            renumber = false;
            rep.notes.push_back("the file uses " + name + ", so unused data stays in it");
        }
    }

    // --- which mesh is drawn where
    std::vector<Json> noNodes;
    std::vector<Json>& nodes = doc.find("nodes") ? doc.find("nodes")->items : noNodes;
    const auto& meshes = doc.list("meshes");
    if (renumber) // the same triangles listed several times, as some CAD exporters do for repeated parts
        for (Json& n : nodes)
            if (Json* m = n.find("mesh")) {
                const size_t i = m->asIndex();
                if (i >= meshes.size()) throw std::runtime_error("mesh index out of range");
                auto shape = [](Json j) { j.erase("name"); return j; };
                for (size_t k = 0; k < i; k++)
                    if (meshes[k].list("primitives") == meshes[i].list("primitives") && shape(meshes[k]) == shape(meshes[i])) {
                        const Json* name = meshes[i].find("name");
                        if (!n.find("name") && name) n.set("name", *name);
                        *m = Json::integer(k);
                        break;
                    }
            }
    std::vector<Instance> shown;
    {
        std::vector<std::pair<size_t, Matrix>> todo;
        const Matrix one{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        const auto& scenes = doc.list("scenes");
        if (!scenes.empty()) {
            const size_t s = doc.indexOr("scene", 0);
            if (s >= scenes.size()) throw std::runtime_error("scene index out of range");
            for (const Json& r : scenes[s].list("nodes")) todo.push_back({r.asIndex(), one});
        } else {
            std::set<size_t> child;
            for (const Json& n : nodes) for (const Json& c : n.list("children")) child.insert(c.asIndex());
            for (size_t i = 0; i < nodes.size(); i++) if (!child.count(i)) todo.push_back({i, one});
        }
        std::vector<uint8_t> seen(nodes.size(), 0);
        while (!todo.empty()) {
            auto [i, above] = todo.back();
            todo.pop_back();
            if (i >= nodes.size() || seen[i]) throw std::runtime_error("the node tree is damaged");
            seen[i] = 1;
            const Matrix w = multiply(above, nodeMatrix(nodes[i]));
            if (const Json* m = nodes[i].find("mesh")) {
                if (m->asIndex() >= meshes.size()) throw std::runtime_error("mesh index out of range");
                shown.push_back({i, m->asIndex(), w});
            }
            for (const Json& c : nodes[i].list("children")) todo.push_back({c.asIndex(), w});
        }
    }
    if (shown.empty()) throw std::runtime_error("no triangles in " + in);
    for (const Instance& s : shown) rep.drawsBefore += meshes[s.mesh].list("primitives").size();

    // --- read, one group per mesh, material and set of attributes
    std::vector<std::vector<Group>> groups(meshes.size());
    std::vector<size_t> trianglesOf(meshes.size(), 0);
    size_t passed = 0;
    for (size_t mi = 0; mi < meshes.size(); mi++) {
        for (const Json& pr : meshes[mi].list("primitives")) {
            const Json* attributes = pr.find("attributes");
            bool ours = attributes && attributes->find("POSITION") && pr.numberOr("mode", 4) == 4 && !pr.find("targets") && !pr.find("extensions");
            if (ours) for (const Json& a : attributes->items) ours &= f.dense(f.accessor(a.asIndex()));
            if (ours && pr.find("indices")) ours = f.dense(f.accessor(pr.find("indices")->asIndex()));
            Group g;
            g.primitive = pr;
            g.own = ours;
            if (!ours) {
                passed++;
                if (attributes && attributes->find("POSITION")) trianglesOf[mi] += f.accessor(pr.find("indices") ? pr.find("indices")->asIndex() : attributes->find("POSITION")->asIndex()).indexOr("count", 0) / 3;
                groups[mi].push_back(std::move(g));
                continue;
            }
            for (size_t i = 0; i < attributes->items.size(); i++) {
                const std::string& name = attributes->names[i];
                const Json& a = attributes->items[i];
                const Json& ac = f.accessor(a.asIndex());
                Stream s{name, Glb::typeOf(ac), ac.indexOr("componentType", 0), 0, ac.find("normalized") && ac.find("normalized")->text == "true", {}};
                s.data = f.read(ac, s.element);
                g.streams.push_back(std::move(s));
            }
            std::sort(g.streams.begin(), g.streams.end(), [](const Stream& a, const Stream& b) { return a.name < b.name; });
            const size_t nv = g.vertices();
            for (const Stream& s : g.streams) if (s.data.size() / s.element != nv) throw std::runtime_error("vertex attributes of different length");
            if (const Json* ij = pr.find("indices")) {
                const Json& ac = f.accessor(ij->asIndex());
                size_t el = 0;
                const auto raw = f.read(ac, el);
                if (Glb::typeOf(ac) != "SCALAR" || el == 0) throw std::runtime_error("unusable index list");
                g.idx.resize(raw.size() / el);
                for (size_t i = 0; i < g.idx.size(); i++) {
                    uint32_t v = 0;
                    std::memcpy(&v, &raw[i * el], el); // little endian, as the file
                    g.idx[i] = v;
                }
            } else for (size_t i = 0; i < nv; i++) g.idx.push_back(uint32_t(i));
            g.idx.resize(g.idx.size() / 3 * 3);
            for (uint32_t i : g.idx) if (i >= nv) throw std::runtime_error("face index out of range");
            trianglesOf[mi] += g.idx.size() / 3;
            if (g.idx.empty()) continue;
            // Join what differs in nothing but its triangles.
            auto rest = [](Json p) { p.erase("attributes"); p.erase("indices"); p.erase("mode"); return p; };
            Group* same = nullptr;
            for (Group& o : groups[mi]) if (o.own && o.streams == g.streams && rest(o.primitive) == rest(g.primitive)) { same = &o; break; }
            if (!same) { groups[mi].push_back(std::move(g)); continue; }
            const uint32_t base = uint32_t(same->vertices());
            for (size_t k = 0; k < g.streams.size(); k++) same->streams[k].data.insert(same->streams[k].data.end(), g.streams[k].data.begin(), g.streams[k].data.end());
            for (uint32_t i : g.idx) same->idx.push_back(base + i);
        }
    }
    for (const Instance& s : shown) rep.trianglesBefore += trianglesOf[s.mesh];
    if (passed) rep.notes.push_back(std::to_string(passed) + (passed == 1 ? " piece" : " pieces") + " with morph targets, lines or special data kept as they were");

    auto nameOf = [&](const Instance& s) {
        const Json *a = nodes[s.node].find("name"), *b = meshes[s.mesh].find("name");
        return a && !a->text.empty() ? a->utf8() : b && !b->text.empty() ? b->utf8() : "part " + std::to_string(s.node);
    };
    auto place = [](const Matrix& w, V3 p) {
        return V3{float(w[0] * p.x + w[4] * p.y + w[8] * p.z + w[12]), float(w[1] * p.x + w[5] * p.y + w[9] * p.z + w[13]), float(w[2] * p.x + w[6] * p.y + w[10] * p.z + w[14])};
    };
    Bounds box;
    std::vector<double> growth(meshes.size(), 0); // largest scale a mesh is drawn with
    for (const Instance& s : shown) {
        for (const Group& g : groups[s.mesh]) {
            if (!g.own || !isFloat(g.stream("POSITION"), "VEC3")) continue;
            const Mesh m = positionsOf(g);
            for (uint32_t i : m.idx) if (std::isfinite(m.pos[i].x) && std::isfinite(m.pos[i].y) && std::isfinite(m.pos[i].z)) box.add(place(s.world, m.pos[i]));
        }
        for (size_t c = 0; c < 3; c++) growth[s.mesh] = std::max(growth[s.mesh], std::sqrt(s.world[c * 4] * s.world[c * 4] + s.world[c * 4 + 1] * s.world[c * 4 + 1] + s.world[c * 4 + 2] * s.world[c * 4 + 2]));
    }
    if (!(box.hi.x >= box.lo.x)) throw std::runtime_error("no plain triangles in " + in);
    rep.longestSide = std::max({box.size().x, box.size().y, box.size().z});

    // --- parts that nobody can see from outside
    if (opt.dropHidden) {
        Mesh all;
        std::vector<std::array<size_t, 2>> range; // triangles of every instance
        for (const Instance& s : shown) {
            const size_t from = all.triangleCount();
            for (const Group& g : groups[s.mesh]) {
                if (!g.own || !isFloat(g.stream("POSITION"), "VEC3")) continue;
                const Mesh m = positionsOf(g);
                const uint32_t base = uint32_t(all.pos.size());
                for (V3 p : m.pos) all.pos.push_back(place(s.world, p));
                for (uint32_t i : m.idx) all.idx.push_back(base + i);
            }
            range.push_back({from, all.triangleCount()});
        }
        const Bvh bvh(all);
        const int rays = 64;
        const size_t samples = 600;
        std::vector<Instance> left;
        for (size_t k = 0; k < shown.size(); k++) {
            const size_t n = range[k][1] - range[k][0], take = std::min(samples, n * 3);
            std::atomic<size_t> free{0};
            parallelFor(take, 16, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    const size_t t = range[k][0] + (n * 3 <= samples ? i / 3 : i * n / take);
                    V3 p = all.pos[all.idx[t * 3]], q = all.pos[all.idx[t * 3 + 1]], r = all.pos[all.idx[t * 3 + 2]], nn = normalize(cross(q - p, r - p));
                    const float u = 0.1f + 0.35f * float(i % 3), v = 0.1f + 0.3f * float((i / 3) % 2), eps = float(rep.longestSide) * 2e-5f;
                    const V3 o = p * (1 - u - v) + q * u + r * v;
                    for (int j = 0; j < rays; j++) { // directions spread evenly over the sphere
                        const double z = 1 - (2 * j + 1.0) / rays, a = 2.399963 * j + double(i), w = std::sqrt(1 - z * z);
                        V3 d{float(w * std::cos(a)), float(w * std::sin(a)), float(z)};
                        const float side = dot(d, nn) < 0 ? -1.f : 1.f;
                        if (!bvh.occluded(o + nn * (eps * side), d, 0, 1e30f)) free++;
                    }
                }
            });
            // A handful of rays slip through the play between a shaft and its bearing.
            const bool visible = !n || free * 1000 > take * size_t(rays);
            if (visible) { left.push_back(shown[k]); continue; }
            rep.hidden.push_back(nameOf(shown[k]));
            nodes[shown[k].node].erase("mesh");
        }
        shown = std::move(left);
        if (shown.empty()) throw std::runtime_error("every part counts as hidden; leave --drop-hidden out");
    }

    // --- materials by name
    std::vector<Json> looks;
    std::vector<uint8_t> used(opt.looks.size(), 0);
    const size_t oldMaterials = doc.list("materials").size();
    for (size_t mi = 0; mi < meshes.size(); mi++) {
        const Look* l = nullptr;
        std::vector<std::string> names;
        if (const Json* n = meshes[mi].find("name")) names.push_back(n->utf8());
        for (const Instance& s : shown) if (s.mesh == mi) names.push_back(nameOf(s));
        for (size_t k = 0; k < opt.looks.size(); k++)
            for (const std::string& n : names) if (matches(opt.looks[k].part, n)) { l = &opt.looks[k]; used[k] = 1; break; }
        if (!l) continue;
        for (Group& g : groups[mi]) {
            const Json* mat = g.primitive.find("material");
            const Json* old = mat && mat->asIndex() < oldMaterials ? &doc.list("materials")[mat->asIndex()] : nullptr;
            const Json made = lookMaterial(*l, old, l->material);
            size_t at = 0;
            while (at < looks.size() && !(looks[at] == made)) at++;
            if (at == looks.size()) looks.push_back(made);
            g.primitive.set("material", Json::integer(oldMaterials + at));
        }
    }
    for (size_t k = 0; k < used.size(); k++) if (!used[k]) rep.notes.push_back("no part is called " + opt.looks[k].part);
    if (!looks.empty()) {
        if (!doc.find("materials")) doc.set("materials", Json::array());
        for (Json& j : looks) doc.find("materials")->items.push_back(std::move(j));
    }

    // --- the work itself
    std::vector<double> gap(meshes.size(), 0);
    std::vector<uint8_t> wanted(meshes.size(), 0), changed(meshes.size(), 0);
    for (const Instance& s : shown) wanted[s.mesh] = 1;
    for (size_t mi = 0; mi < meshes.size(); mi++) {
        if (!wanted[mi]) continue;
        // Groups of one mesh may share a border (one part in two colours): it must not move on one side only.
        const bool shared = groups[mi].size() > 1;
        const double limit = growth[mi] > 0 ? opt.maxError * rep.longestSide / growth[mi] : 0;
        for (Group& g : groups[mi]) {
            if (!g.own) continue;
            weld(g);
            bool plain = isFloat(g.stream("POSITION"), "VEC3");
            for (const Stream& s : g.streams) plain &= s.name == "POSITION" || (s.name == "NORMAL" && isFloat(&s, "VEC3")) || (s.name == "TEXCOORD_0" && isFloat(&s, "VEC2"));
            const size_t was = g.idx.size();
            if (plain && limit > 0) gap[mi] = std::max(gap[mi], simplify(g, limit, shared) * growth[mi] / rep.longestSide);
            changed[mi] |= g.idx.size() != was;
            sortForDrawing(g);
        }
    }
    for (const Instance& s : shown) {
        rep.parts.push_back({nameOf(s), trianglesOf[s.mesh], 0, gap[s.mesh], !changed[s.mesh]});
        size_t own = 0, foreign = 0;
        for (const Group& g : groups[s.mesh]) {
            if (g.own) own += g.idx.size() / 3;
            else if (const Json* a = g.primitive.find("attributes")) if (a->find("POSITION")) foreign += f.accessor(g.primitive.find("indices") ? g.primitive.find("indices")->asIndex() : a->find("POSITION")->asIndex()).indexOr("count", 0) / 3;
        }
        rep.parts.back().trianglesAfter = own + foreign;
        rep.trianglesAfter += own + foreign;
        rep.drawsAfter += groups[s.mesh].size();
        rep.deviation = std::max(rep.deviation, gap[s.mesh]);
    }

    // --- write: new data goes behind the old, then everything that nothing points to is left out
    std::vector<Json> accessors = doc.list("accessors"), views = doc.list("bufferViews");
    std::vector<std::vector<uint8_t>> fresh; // data of views from `oldViews` on
    const size_t oldViews = views.size();
    auto append = [&](std::vector<uint8_t> data, size_t target, size_t component, size_t count, const std::string& type, bool normalized) {
        Json v = Json::object(), a = Json::object();
        v.set("buffer", Json::integer(0));
        v.set("byteOffset", Json::integer(0)); // set below
        v.set("byteLength", Json::integer(data.size()));
        v.set("target", Json::integer(target));
        a.set("bufferView", Json::integer(views.size()));
        a.set("componentType", Json::integer(component));
        a.set("count", Json::integer(count));
        a.set("type", Json::string(type));
        if (normalized) a.set("normalized", Json::plain("true"));
        views.push_back(std::move(v));
        fresh.push_back(std::move(data));
        accessors.push_back(std::move(a));
        return accessors.size() - 1;
    };
    std::vector<Json>* meshList = &doc.find("meshes")->items;
    for (size_t mi = 0; mi < meshList->size(); mi++) {
        if (!wanted[mi]) continue;
        Json list = Json::array();
        for (Group& g : groups[mi]) {
            if (g.own) {
                Json at = Json::object();
                const size_t count = g.vertices();
                for (Stream& s : g.streams) {
                    Bounds b;
                    const bool measured = s.name == "POSITION" && isFloat(&s, "VEC3");
                    if (measured) for (size_t i = 0; i < count; i++) { V3 p; std::memcpy(&p, &s.data[i * 12], 12); b.add(p); }
                    if (s.element % 4) { // vertex data is aligned to four bytes
                        const size_t wide = (s.element + 3) / 4 * 4;
                        std::vector<uint8_t> o(count * wide, 0);
                        for (size_t i = 0; i < count; i++) std::memcpy(&o[i * wide], &s.data[i * s.element], s.element);
                        at.set(s.name, Json::integer(append(std::move(o), 34962, s.component, count, s.type, s.normalized)));
                        views.back().set("byteStride", Json::integer(wide));
                    } else at.set(s.name, Json::integer(append(std::move(s.data), 34962, s.component, count, s.type, s.normalized)));
                    Json lo = Json::array(), hi = Json::array();
                    if (measured) for (int k = 0; k < 3; k++) { lo.items.push_back(Json::number(b.lo[k])); hi.items.push_back(Json::number(b.hi[k])); }
                    else if (s.name == "POSITION") { // quantised: the old limits still hold
                        const Json& o = f.accessor(g.primitive.find("attributes")->find("POSITION")->asIndex());
                        if (!o.find("min") || !o.find("max")) throw std::runtime_error("an accessor lacks its limits");
                        lo = *o.find("min");
                        hi = *o.find("max");
                    }
                    if (s.name == "POSITION") { accessors.back().set("min", lo); accessors.back().set("max", hi); }
                }
                g.primitive.set("attributes", std::move(at));
                g.primitive.erase("mode");
                std::vector<uint8_t> ix;
                const bool narrow = count < 65535;
                ix.resize(g.idx.size() * (narrow ? 2 : 4));
                for (size_t i = 0; i < g.idx.size(); i++) {
                    const uint16_t s16 = uint16_t(g.idx[i]);
                    if (narrow) std::memcpy(&ix[i * 2], &s16, 2);
                    else std::memcpy(&ix[i * 4], &g.idx[i], 4);
                }
                g.primitive.set("indices", Json::integer(append(std::move(ix), 34963, narrow ? 5123 : 5125, g.idx.size(), "SCALAR", false)));
            }
            list.items.push_back(std::move(g.primitive));
        }
        (*meshList)[mi].set("primitives", std::move(list));
    }
    std::vector<uint8_t> keepA(accessors.size(), !renumber), keepV(views.size(), !renumber), keepM(meshList->size(), !renumber), keepT(doc.list("materials").size(), !renumber);
    auto references = [&](auto&& visit) { // every place that names an accessor
        for (size_t mi = 0; mi < meshList->size(); mi++) {
            if (renumber && !keepM[mi]) continue;
            for (Json& p : (*meshList)[mi].find("primitives")->items) {
                if (Json* a = p.find("attributes")) for (Json& m : a->items) visit(m);
                if (Json* i = p.find("indices")) visit(*i);
                if (Json* t = p.find("targets")) for (Json& o : t->items) for (Json& m : o.items) visit(m);
            }
        }
        if (Json* an = doc.find("animations")) for (Json& x : an->items) if (Json* s = x.find("samplers")) for (Json& q : s->items) for (const char* k : {"input", "output"}) if (Json* j = q.find(k)) visit(*j);
        if (Json* sk = doc.find("skins")) for (Json& x : sk->items) if (Json* j = x.find("inverseBindMatrices")) visit(*j);
    };
    if (renumber) {
        for (Json& n : nodes) if (Json* m = n.find("mesh")) keepM.at(m->asIndex()) = 1; // other scenes as well
        references([&](Json& j) { keepA.at(j.asIndex()) = 1; });
        for (size_t mi = 0; mi < meshList->size(); mi++) if (keepM[mi]) for (Json& p : (*meshList)[mi].find("primitives")->items) if (Json* t = p.find("material")) if (t->asIndex() < keepT.size()) keepT[t->asIndex()] = 1;
    }
    for (size_t i = 0; i < accessors.size(); i++) if (keepA[i]) {
        if (const Json* v = accessors[i].find("bufferView")) keepV.at(v->asIndex()) = 1;
        if (const Json* s = accessors[i].find("sparse")) for (const char* k : {"indices", "values"}) if (const Json* q = s->find(k)) keepV.at(q->find("bufferView")->asIndex()) = 1;
    }
    if (Json* im = doc.find("images")) for (Json& x : im->items) if (Json* v = x.find("bufferView")) keepV.at(v->asIndex()) = 1;
    auto pack = [](std::vector<Json>& list, const std::vector<uint8_t>& keep) {
        std::vector<size_t> at(list.size(), 0);
        std::vector<Json> o;
        for (size_t i = 0; i < list.size(); i++) if (keep[i]) { at[i] = o.size(); o.push_back(std::move(list[i])); }
        list = std::move(o);
        return at;
    };
    // Data in the order of the views.
    std::vector<uint8_t> bin;
    for (size_t i = 0; i < views.size(); i++) {
        if (!keepV[i]) continue;
        while (bin.size() % 8) bin.push_back(0);
        const size_t to = bin.size();
        if (i < oldViews) {
            const size_t from = views[i].indexOr("byteOffset", 0), n = views[i].indexOr("byteLength", 0);
            if (from + n > f.bin.size()) throw std::runtime_error("a buffer view reaches beyond the file");
            bin.insert(bin.end(), f.bin.begin() + std::ptrdiff_t(from), f.bin.begin() + std::ptrdiff_t(from + n));
        } else {
            auto& d = fresh[i - oldViews];
            bin.insert(bin.end(), d.begin(), d.end());
            std::vector<uint8_t>().swap(d);
        }
        views[i].set("byteOffset", Json::integer(to));
    }
    while (bin.size() % 4) bin.push_back(0);
    if (renumber) {
        const auto toA = pack(accessors, keepA), toV = pack(views, keepV);
        references([&](Json& j) { j = Json::integer(toA[j.asIndex()]); });
        auto view = [&](Json& j) { if (Json* v = j.find("bufferView")) *v = Json::integer(toV[v->asIndex()]); };
        for (Json& a : accessors) {
            view(a);
            if (Json* s = a.find("sparse")) for (const char* k : {"indices", "values"}) if (Json* q = s->find(k)) view(*q);
        }
        if (Json* im = doc.find("images")) for (Json& x : im->items) view(x);
        const auto toM = pack(*meshList, keepM);
        for (Json& n : nodes) if (Json* m = n.find("mesh")) *m = Json::integer(toM[m->asIndex()]);
        if (Json* t = doc.find("materials")) {
            const auto toT = pack(t->items, keepT);
            for (Json& m : *meshList) for (Json& p : m.find("primitives")->items) if (Json* q = p.find("material")) *q = Json::integer(toT.at(q->asIndex()));
            if (t->items.empty()) doc.erase("materials");
        }
    }
    Json av = Json::array(), vv = Json::array();
    av.items = std::move(accessors);
    vv.items = std::move(views);
    doc.set("accessors", std::move(av));
    doc.set("bufferViews", std::move(vv));
    doc.find("buffers")->items[0].set("byteLength", Json::integer(bin.size()));
    std::string js;
    doc.write(js);
    while (js.size() % 4) js += ' ';
    const size_t total = 28 + js.size() + bin.size();
    if (total > 0xffffffffull) throw std::runtime_error("GLB larger than 4 GiB");
    const uint32_t head[5] = {0x46546C67u, 2u, uint32_t(total), uint32_t(js.size()), 0x4E4F534Au}, bh[2] = {uint32_t(bin.size()), 0x004E4942u};
    writeFile(out, {{head, sizeof head}, {js.data(), js.size()}, {bh, sizeof bh}, {bin.data(), bin.size()}});
    rep.bytesAfter = total;
    return rep;
}

} // namespace mk
