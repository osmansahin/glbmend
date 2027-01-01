#include "mk/files.hpp"
#include "mk/image.hpp"
#include "mk/mesh.hpp"
#include "mk/parallel.hpp"
#include <chrono>
#include <cstring>
#include <functional>
#include <map>
#include <numeric>
#include <stdexcept>
#include <unordered_map>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_FAILURE_USERMSG
#include "stb_image.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

namespace mk {

// ---------------------------------------------------------------- threads
static std::atomic<int> g_threads{0};
int threadCount() {
    int n = g_threads;
    return n > 0 ? n : std::max(1, std::min(6, int(std::thread::hardware_concurrency())));
}
void setThreadCount(int n) { g_threads = std::max(1, n); }
bool& insideParallel() {
    thread_local bool inside = false;
    return inside;
}

// ---------------------------------------------------------------- files
std::filesystem::path toPath(const std::string& s) { return std::filesystem::path(std::u8string(s.begin(), s.end())); }
std::string fromPath(const std::filesystem::path& p) {
    std::u8string s = p.generic_u8string();
    return std::string(s.begin(), s.end());
}
std::FILE* openFile(const std::string& path, const char* mode) {
#ifdef _WIN32
    std::wstring m(mode, mode + std::strlen(mode));
    return _wfopen(toPath(path).c_str(), m.c_str());
#else
    return std::fopen(path.c_str(), mode);
#endif
}
std::vector<unsigned char> readFile(const std::string& path) {
    std::error_code ec;
    auto n = std::filesystem::file_size(toPath(path), ec);
    std::FILE* f = ec ? nullptr : openFile(path, "rb");
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<unsigned char> b(static_cast<size_t>(n));
    size_t got = b.empty() ? 0 : std::fread(b.data(), 1, b.size(), f);
    std::fclose(f);
    if (got != b.size()) throw std::runtime_error("cannot read " + path);
    return b;
}
void writeFile(const std::string& path, std::initializer_list<std::pair<const void*, size_t>> blocks) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path to = toPath(path);
    if (fs::is_symlink(to, ec)) { // the link stays, its target changes
        fs::path real = fs::weakly_canonical(to, ec);
        if (!ec) to = real;
    }
    const auto kind = fs::status(to, ec).type();
    const bool fresh = kind == fs::file_type::not_found, regular = kind == fs::file_type::regular; // else a device or a pipe
    if (regular) { // write protected, or in use by a program that does not share it
        std::FILE* f = openFile(fromPath(to), "r+b");
        if (!f) throw std::runtime_error("cannot write " + path);
        std::fclose(f);
    }
    fs::path tmp = to;
    if (fresh || regular) {
        static std::atomic<unsigned> count{0};
        tmp += "." + std::to_string(std::chrono::system_clock::now().time_since_epoch().count() % 1000000007) + "-" + std::to_string(count++) + ".part";
    }
    std::FILE* f = openFile(fromPath(tmp), "wb");
    if (!f) throw std::runtime_error("cannot write " + path);
    bool ok = true;
    for (auto& b : blocks) ok = ok && (!b.second || std::fwrite(b.first, 1, b.second, f) == b.second);
    ok = std::fclose(f) == 0 && ok;
    if (tmp == to) {
        if (!ok) throw std::runtime_error("short write " + path);
        return;
    }
    if (ok) {
        fs::rename(tmp, to, ec);
        // Windows: virus scanners and indexers hold new files for a moment.
        for (int k = 0; ec && k < 20; k++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            fs::rename(tmp, to, ec);
        }
        if (!ec) return;
    }
    std::error_code ignored;
    fs::remove(tmp, ignored);
    throw std::runtime_error(ok ? "cannot replace " + path + " (is it open in another program?)" : "short write " + path);
}
bool isFile(const std::string& path) {
    std::error_code ec;
    return std::filesystem::is_regular_file(toPath(path), ec);
}
bool sameFile(const std::string& a, const std::string& b) {
    std::error_code ec;
    return std::filesystem::equivalent(toPath(a), toPath(b), ec) && !ec;
}
void createParentFolder(const std::string& file) {
    std::filesystem::path dir = toPath(file).parent_path();
    std::error_code ec;
    if (!dir.empty() && !std::filesystem::is_directory(dir, ec)) std::filesystem::create_directories(dir, ec);
    if (!dir.empty() && !std::filesystem::is_directory(dir)) throw std::runtime_error("cannot create folder " + fromPath(dir));
}

// ---------------------------------------------------------------- images
V4 Image::sample(float x, float y) const {
    x -= 0.5f;
    y -= 0.5f;
    float fx = std::floor(x), fy = std::floor(y);
    int ix = int(fx), iy = int(fy);
    float tx = x - fx, ty = y - fy;
    return lerp(lerp(clamped(ix, iy), clamped(ix + 1, iy), tx), lerp(clamped(ix, iy + 1), clamped(ix + 1, iy + 1), tx), ty);
}

V4 Image::texture(V2 t) const {
    auto wrap = [](float v) { return v >= 0 && v <= 1 ? v : v - std::floor(v); };
    return sample(wrap(t.x) * float(w), wrap(t.y) * float(h));
}

static Image fromBytes(const uint8_t* d, int w, int h) {
    Image im(w, h);
    for (size_t i = 0; i < im.px.size(); i++)
        im.px[i] = {d[i * 4] / 255.f, d[i * 4 + 1] / 255.f, d[i * 4 + 2] / 255.f, d[i * 4 + 3] / 255.f};
    return im;
}
Image decodeImage(const uint8_t* data, size_t size) {
    int w, h, c;
    uint8_t* d = stbi_load_from_memory(data, int(size), &w, &h, &c, 4);
    if (!d) throw std::runtime_error(std::string("cannot decode image: ") + stbi_failure_reason());
    Image im = fromBytes(d, w, h);
    stbi_image_free(d);
    return im;
}
Image loadImage(const std::string& path) {
    std::vector<uint8_t> b = readFile(path);
    return decodeImage(b.data(), b.size());
}
static std::vector<uint8_t> toBytes(const Image& im, int comp) {
    std::vector<uint8_t> b(im.px.size() * size_t(comp));
    for (size_t i = 0; i < im.px.size(); i++) {
        const float* p = &im.px[i].x;
        for (int c = 0; c < comp; c++) b[i * size_t(comp) + size_t(c)] = uint8_t(saturate(p[c]) * 255.f + 0.5f);
    }
    return b;
}
std::vector<uint8_t> encodePng(const Image& im, bool alpha) {
    int comp = alpha ? 4 : 3;
    auto b = toBytes(im, comp);
    std::vector<uint8_t> out;
    auto sink = [](void* ctx, void* d, int n) {
        auto& o = *static_cast<std::vector<uint8_t>*>(ctx);
        o.insert(o.end(), static_cast<uint8_t*>(d), static_cast<uint8_t*>(d) + n);
    };
    if (!stbi_write_png_to_func(sink, &out, im.w, im.h, comp, b.data(), im.w * comp)) throw std::runtime_error("PNG encoding failed");
    return out;
}
void savePng(const std::string& path, const Image& im, bool alpha) {
    auto b = encodePng(im, alpha);
    writeFile(path, {{b.data(), b.size()}});
}
Image resizeBox(const Image& im, int k) {
    if (k <= 1) return im;
    Image o(im.w / k, im.h / k);
    parallelFor(size_t(o.h), 16, [&](size_t b, size_t e, int) {
        for (int y = int(b); y < int(e); y++)
            for (int x = 0; x < o.w; x++) {
                V4 s{0, 0, 0, 0};
                for (int j = 0; j < k; j++)
                    for (int i = 0; i < k; i++) s = s + im.at(x * k + i, y * k + j);
                o.at(x, y) = s * (1.f / float(k * k));
            }
    });
    return o;
}
Image resizeTo(const Image& im, int w, int h) {
    Image o(w, h);
    // Area average with a few bilinear taps per output pixel.
    float sx = float(im.w) / float(w), sy = float(im.h) / float(h);
    int nx = std::max(1, int(std::ceil(sx))), ny = std::max(1, int(std::ceil(sy)));
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            V4 s{0, 0, 0, 0};
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                    s = s + im.sample((float(x) + (float(i) + 0.5f) / float(nx)) * sx, (float(y) + (float(j) + 0.5f) / float(ny)) * sy);
            o.at(x, y) = s * (1.f / float(nx * ny));
        }
    return o;
}
V3 linearToLab(V3 c) {
    float X = (0.4124f * c.x + 0.3576f * c.y + 0.1805f * c.z) / 0.95047f;
    float Y = 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z;
    float Z = (0.0193f * c.x + 0.1192f * c.y + 0.9505f * c.z) / 1.08883f;
    auto f = [](float t) { return t > 0.008856f ? std::cbrt(t) : 7.787f * t + 16.f / 116.f; };
    float fx = f(X), fy = f(Y), fz = f(Z);
    return {116 * fy - 16, 500 * (fx - fy), 200 * (fy - fz)};
}

// ---------------------------------------------------------------- mesh
Bounds boundsOf(const Mesh& m) {
    Bounds b;
    for (V3 p : m.pos) b.add(p);
    return b;
}

Mesh weldPositions(const Mesh& m, std::vector<uint32_t>* newIndex) {
    struct Key {
        uint32_t a, b, c;
        bool operator==(const Key& o) const { return a == o.a && b == o.b && c == o.c; }
    };
    struct Hash {
        size_t operator()(const Key& k) const {
            uint64_t h = k.a * 0x9E3779B97F4A7C15ull;
            h = (h ^ (h >> 29) ^ k.b) * 0xBF58476D1CE4E5B9ull;
            h = (h ^ (h >> 32) ^ k.c) * 0x94D049BB133111EBull;
            return size_t(h ^ (h >> 31));
        }
    };
    std::unordered_map<Key, uint32_t, Hash> map;
    map.reserve(m.pos.size() * 2);
    std::vector<uint32_t> remap(m.pos.size());
    Mesh o;
    for (size_t i = 0; i < m.pos.size(); i++) {
        V3 p = m.pos[i] + V3{0, 0, 0}; // turns -0 into +0
        Key k;
        std::memcpy(&k, &p, 12);
        auto it = map.emplace(k, uint32_t(o.pos.size()));
        remap[i] = it.first->second;
        if (it.second) {
            o.pos.push_back(p);
            if (!m.nrm.empty()) o.nrm.push_back(m.nrm[i]);
            if (!m.col.empty()) o.col.push_back(m.col[i]);
        }
    }
    o.idx.reserve(m.idx.size());
    for (size_t t = 0; t + 2 < m.idx.size(); t += 3) {
        uint32_t a = remap[m.idx[t]], b = remap[m.idx[t + 1]], c = remap[m.idx[t + 2]];
        if (a == b || b == c || a == c) continue;
        o.idx.insert(o.idx.end(), {a, b, c});
    }
    if (newIndex) *newIndex = std::move(remap);
    return o;
}

size_t dropNonFinite(Mesh& m) {
    std::vector<uint8_t> bad(m.pos.size(), 0);
    bool any = false;
    for (size_t i = 0; i < m.pos.size(); i++)
        for (int k = 0; k < 3; k++)
            if (!(std::fabs(m.pos[i][k]) < 1e18f)) bad[i] = any = true; // squares must stay finite too
    if (!any) return 0;
    std::vector<uint32_t> keep;
    keep.reserve(m.idx.size());
    for (size_t t = 0; t + 2 < m.idx.size(); t += 3)
        if (!bad[m.idx[t]] && !bad[m.idx[t + 1]] && !bad[m.idx[t + 2]]) keep.insert(keep.end(), {m.idx[t], m.idx[t + 1], m.idx[t + 2]});
    size_t dropped = (m.idx.size() - keep.size()) / 3;
    m.idx = std::move(keep);
    compact(m);
    return dropped;
}

static uint32_t findRoot(std::vector<uint32_t>& p, uint32_t x) {
    while (p[x] != x) {
        p[x] = p[p[x]];
        x = p[x];
    }
    return x;
}

int triangleComponents(const Mesh& m, std::vector<int>& comp) {
    std::vector<uint32_t> p(m.pos.size());
    std::iota(p.begin(), p.end(), 0u);
    for (size_t t = 0; t < m.idx.size(); t += 3)
        for (int k = 1; k < 3; k++) {
            uint32_t a = findRoot(p, m.idx[t]), b = findRoot(p, m.idx[t + size_t(k)]);
            if (a != b) p[std::max(a, b)] = std::min(a, b);
        }
    std::vector<int> id(m.pos.size(), -1);
    int n = 0;
    comp.resize(m.triangleCount());
    for (size_t t = 0; t < comp.size(); t++) {
        uint32_t r = findRoot(p, m.idx[t * 3]);
        if (id[r] < 0) id[r] = n++;
        comp[t] = id[r];
    }
    return n;
}

void computeNormals(Mesh& m, bool weakSlivers) {
    std::vector<V3> n(m.pos.size());
    for (size_t t = 0; t < m.idx.size(); t += 3) {
        V3 p[3] = {m.pos[m.idx[t]], m.pos[m.idx[t + 1]], m.pos[m.idx[t + 2]]};
        V3 f = cross(p[1] - p[0], p[2] - p[0]);
        // The normal of a sliver that a vertex was pulled into is mostly rounding, while one of its angles is as wide as can be: it counts less.
        const float longest = std::max({length2(p[1] - p[0]), length2(p[2] - p[1]), length2(p[0] - p[2])}), area = length(f);
        f = normalize(f) * (weakSlivers && area < 0.05f * longest ? area / (0.05f * longest) : 1.f);
        for (int k = 0; k < 3; k++) {
            V3 a = normalize(p[(k + 1) % 3] - p[k]), b = normalize(p[(k + 2) % 3] - p[k]);
            n[m.idx[t + size_t(k)]] += f * std::acos(clampf(dot(a, b), -1, 1));
        }
    }
    for (V3& v : n) {
        v = normalize(v);
        if (length2(v) < 0.5f) v = {0, 1, 0};
    }
    m.nrm = std::move(n);
}

std::vector<V3> cornerNormals(const Mesh& in, double degrees) {
    std::vector<uint32_t> id; // corners meet where positions are equal
    const Mesh w = weldPositions(in, &id);
    std::vector<uint32_t> idx(in.idx.size());
    for (size_t i = 0; i < idx.size(); i++) idx[i] = id[in.idx[i]];
    const size_t nt = idx.size() / 3;
    std::vector<V3> face(nt);
    std::vector<float> weight(nt);
    std::vector<uint32_t> start(w.pos.size() + 1, 0), at(idx.size());
    for (uint32_t i : idx) start[i + 1]++;
    for (size_t i = 1; i < start.size(); i++) start[i] += start[i - 1];
    {
        std::vector<uint32_t> p(start.begin(), start.end() - 1);
        for (size_t i = 0; i < idx.size(); i++) at[p[idx[i]]++] = uint32_t(i);
    }
    auto P = [&](size_t t, size_t k) { return w.pos[idx[t * 3 + k % 3]]; };
    for (size_t t = 0; t < nt; t++) {
        const V3 f = cross(P(t, 1) - P(t, 0), P(t, 2) - P(t, 0));
        const float longest = std::max({length2(P(t, 1) - P(t, 0)), length2(P(t, 2) - P(t, 1)), length2(P(t, 0) - P(t, 2))}), area = length(f);
        face[t] = normalize(f);
        weight[t] = area < 0.05f * longest ? area / (0.05f * longest) : 1.f; // as in computeNormals
    }
    // A sliver has no direction of its own: it goes with what lies along its longest side.
    std::vector<V3> side(face);
    for (int round = 0; round < 2; round++) {
        const std::vector<V3> before(side);
        for (size_t t = 0; t < nt; t++) {
            if (weight[t] >= 1) continue;
            size_t k = 0;
            for (size_t j = 1; j < 3; j++) if (length2(P(t, j + 1) - P(t, j)) > length2(P(t, k + 1) - P(t, k))) k = j;
            const uint32_t a = idx[t * 3 + k], b = idx[t * 3 + (k + 1) % 3];
            for (uint32_t i = start[a]; i < start[a + 1]; i++) {
                const size_t o = at[i] / 3;
                if (o != t && (idx[o * 3] == b || idx[o * 3 + 1] == b || idx[o * 3 + 2] == b)) { side[t] = before[o]; break; }
            }
        }
    }
    const float limit = float(std::cos(degrees * kPi / 180));
    std::vector<V3> out(idx.size());
    for (size_t i = 0; i < idx.size(); i++) {
        const size_t t = i / 3;
        V3 n{0, 0, 0};
        for (uint32_t j = start[idx[i]]; j < start[idx[i] + 1]; j++) {
            const size_t o = at[j] / 3, k = at[j] % 3;
            if (o != t && dot(side[o], side[t]) < limit) continue;
            const V3 a = normalize(P(o, k + 1) - P(o, k)), b = normalize(P(o, k + 2) - P(o, k));
            n += face[o] * (weight[o] * std::acos(clampf(dot(a, b), -1, 1)));
        }
        n = normalize(n);
        out[i] = length2(n) > 0.5f ? n : side[t];
    }
    return out;
}

void splitHardEdges(Mesh& m, double degrees) {
    const std::vector<V3> n = cornerNormals(m, degrees);
    const Mesh in = std::move(m);
    m = {};
    std::vector<std::vector<uint32_t>> made(in.pos.size());
    m.idx.resize(in.idx.size());
    for (size_t i = 0; i < n.size(); i++) {
        const uint32_t v = in.idx[i];
        uint32_t to = UINT32_MAX;
        for (uint32_t o : made[v]) if (dot(m.nrm[o], n[i]) > 0.9999f) { to = o; break; }
        if (to == UINT32_MAX) {
            to = uint32_t(m.pos.size());
            made[v].push_back(to);
            m.pos.push_back(in.pos[v]);
            m.nrm.push_back(n[i]);
            if (!in.col.empty()) m.col.push_back(in.col[v]);
            if (!in.uv.empty()) m.uv.push_back(in.uv[v]);
            if (!in.tan.empty()) m.tan.push_back(in.tan[v]);
        }
        m.idx[i] = to;
    }
}

Adjacency buildAdjacency(const Mesh& m) {
    Adjacency a;
    std::vector<uint32_t> deg(m.pos.size() + 1, 0);
    for (uint32_t i : m.idx) deg[i + 1] += 2;
    for (size_t i = 1; i < deg.size(); i++) deg[i] += deg[i - 1];
    std::vector<uint32_t> tmp(m.idx.size() * 2), at(deg.begin(), deg.end() - 1);
    for (size_t t = 0; t < m.idx.size(); t += 3)
        for (int k = 0; k < 3; k++) {
            uint32_t v = m.idx[t + size_t(k)];
            tmp[at[v]++] = m.idx[t + size_t((k + 1) % 3)];
            tmp[at[v]++] = m.idx[t + size_t((k + 2) % 3)];
        }
    a.start.resize(m.pos.size() + 1);
    a.nbr.reserve(m.idx.size());
    for (size_t v = 0; v < m.pos.size(); v++) {
        a.start[v] = uint32_t(a.nbr.size());
        std::sort(tmp.begin() + deg[v], tmp.begin() + deg[v + 1]);
        for (uint32_t i = deg[v]; i < deg[v + 1]; i++)
            if (i == deg[v] || tmp[i] != tmp[i - 1]) a.nbr.push_back(tmp[i]);
    }
    a.start[m.pos.size()] = uint32_t(a.nbr.size());
    return a;
}

Adjacency weldedAdjacency(const Mesh& m) {
    Mesh p;
    p.pos = m.pos;
    p.idx = m.idx;
    std::vector<uint32_t> id;
    Mesh w = weldPositions(p, &id);
    if (w.pos.size() == m.pos.size()) return buildAdjacency(m);
    Adjacency a = buildAdjacency(w), o;
    std::vector<uint32_t> start(w.pos.size() + 1, 0), copies(m.pos.size());
    for (uint32_t i : id) start[i + 1]++;
    for (size_t i = 1; i < start.size(); i++) start[i] += start[i - 1];
    std::vector<uint32_t> at(start.begin(), start.end() - 1);
    for (size_t i = 0; i < id.size(); i++) copies[at[id[i]]++] = uint32_t(i);
    o.start.resize(m.pos.size() + 1);
    for (size_t v = 0; v < m.pos.size(); v++) {
        o.start[v] = uint32_t(o.nbr.size());
        uint32_t c = id[v];
        for (uint32_t k = start[c]; k < start[c + 1]; k++) if (copies[k] != v) o.nbr.push_back(copies[k]);
        for (uint32_t i = a.start[c]; i < a.start[c + 1]; i++)
            for (uint32_t k = start[a.nbr[i]]; k < start[a.nbr[i] + 1]; k++) o.nbr.push_back(copies[k]);
    }
    o.start[m.pos.size()] = uint32_t(o.nbr.size());
    return o;
}

void compact(Mesh& m) {
    std::vector<uint32_t> remap(m.pos.size(), ~0u);
    uint32_t n = 0;
    for (uint32_t& i : m.idx) {
        if (remap[i] == ~0u) remap[i] = n++;
        i = remap[i];
    }
    auto apply = [&](auto& v) {
        if (v.empty()) return;
        auto o = v;
        o.resize(n);
        for (size_t i = 0; i < remap.size(); i++)
            if (remap[i] != ~0u) o[remap[i]] = v[i];
        v = std::move(o);
    };
    apply(m.pos);
    apply(m.nrm);
    apply(m.col);
    apply(m.uv);
    apply(m.tan);
}

// Triangles around a vertex that hang together by edges form a fan. Calls f(vertex, triangles, fan of
// each, number of fans) for every vertex with more than one.
static void pinchedVertices(const Mesh& m, const std::function<void(size_t, const std::vector<uint32_t>&, const std::vector<int>&, int)>& f) {
    std::vector<uint32_t> start(m.pos.size() + 1, 0), inc(m.idx.size());
    for (uint32_t i : m.idx) start[i + 1]++;
    for (size_t i = 1; i < start.size(); i++) start[i] += start[i - 1];
    std::vector<uint32_t> at(start.begin(), start.end() - 1);
    for (size_t i = 0; i < m.idx.size(); i++) inc[at[m.idx[i]]++] = uint32_t(i / 3);
    std::vector<uint32_t> tris;
    std::vector<int> fan;
    std::vector<size_t> stack;
    for (size_t v = 0; v < m.pos.size(); v++) {
        const size_t n = start[v + 1] - start[v];
        if (n < 2) continue;
        tris.assign(inc.begin() + start[v], inc.begin() + start[v + 1]);
        fan.assign(n, -1);
        int fans = 0;
        for (size_t s = 0; s < n; s++) {
            if (fan[s] >= 0) continue;
            fan[s] = fans;
            stack.assign(1, s);
            while (!stack.empty()) {
                const uint32_t* ta = &m.idx[size_t(tris[stack.back()]) * 3];
                stack.pop_back();
                for (size_t b = 0; b < n; b++) {
                    if (fan[b] >= 0) continue;
                    const uint32_t* tb = &m.idx[size_t(tris[b]) * 3];
                    int shared = 0;
                    for (int i = 0; i < 3; i++)
                        for (int j = 0; j < 3; j++) shared += ta[i] == tb[j];
                    if (shared >= 2) { fan[b] = fans; stack.push_back(b); }
                }
            }
            fans++;
        }
        if (fans > 1) f(v, tris, fan, fans);
    }
}

size_t splitPinchedVertices(Mesh& in) {
    Mesh m = weldPositions(in);
    std::vector<std::pair<uint32_t, std::vector<uint32_t>>> loose; // vertex, triangles of one fan
    size_t found = 0;
    pinchedVertices(m, [&](size_t v, const std::vector<uint32_t>& tris, const std::vector<int>& fan, int fans) {
        std::vector<std::vector<uint32_t>> f(static_cast<size_t>(fans));
        for (size_t i = 0; i < tris.size(); i++) f[size_t(fan[i])].push_back(tris[i]);
        const size_t stays = size_t(std::max_element(f.begin(), f.end(), [](auto& a, auto& b) { return a.size() < b.size(); }) - f.begin());
        for (size_t k = 0; k < f.size(); k++) if (k != stays) loose.push_back({uint32_t(v), std::move(f[k])});
        found++;
    });
    if (!found) return 0;
    for (auto& [v, tris] : loose) {
        const uint32_t copy = uint32_t(m.pos.size());
        const V3 p = m.pos[v];
        V3 mid{0, 0, 0};
        for (uint32_t t : tris) for (size_t k = 0; k < 3; k++) mid += (m.pos[m.idx[size_t(t) * 3 + k]] - p) / float(tris.size() * 3);
        m.pos.push_back(p + mid * 0.05f);
        if (!m.nrm.empty()) m.nrm.push_back(V3(m.nrm[v]));
        if (!m.col.empty()) m.col.push_back(V3(m.col[v]));
        for (uint32_t t : tris) for (size_t k = 0; k < 3; k++) if (m.idx[size_t(t) * 3 + k] == v) m.idx[size_t(t) * 3 + k] = copy;
    }
    in = std::move(m);
    return found;
}

Topology analyzeTopology(const Mesh& in) {
    Mesh m = weldPositions(in);
    Topology r;
    std::vector<uint8_t> used(m.pos.size(), 0);
    for (uint32_t i : m.idx) used[i] = 1;
    for (uint8_t u : used) r.vertices += u;
    r.triangles = m.triangleCount();
    r.degenerateTriangles = in.triangleCount() - r.triangles;
    std::vector<int> comp;
    r.components = size_t(triangleComponents(m, comp));
    // Directed edges sorted by their undirected key.
    std::vector<uint64_t> e;
    e.reserve(m.idx.size());
    for (size_t t = 0; t < m.idx.size(); t += 3)
        for (int k = 0; k < 3; k++) {
            uint64_t a = m.idx[t + size_t(k)], b = m.idx[t + size_t((k + 1) % 3)];
            uint64_t key = a < b ? (a << 32 | b) : (b << 32 | a);
            e.push_back(key << 1 | (a < b ? 0 : 1)); // vertex ids stay far below 2^31
        }
    std::sort(e.begin(), e.end());
    size_t edges = 0;
    for (size_t i = 0; i < e.size();) {
        size_t j = i, fwd = 0;
        while (j < e.size() && (e[j] >> 1) == (e[i] >> 1)) fwd += (e[j++] & 1) == 0;
        size_t n = j - i;
        edges++;
        if (n == 1) r.boundaryEdges++;
        else if (n > 2) r.nonManifoldEdges++;
        else if (fwd != 1) r.misorientedEdges++;
        i = j;
    }
    r.euler = (long long)r.vertices - (long long)edges + (long long)r.triangles;
    pinchedVertices(m, [&](size_t, const std::vector<uint32_t>&, const std::vector<int>&, int) { r.nonManifoldVertices++; });
    for (size_t t = 0; t < m.idx.size(); t += 3) {
        D3 a(m.pos[m.idx[t]]), b(m.pos[m.idx[t + 1]]), c(m.pos[m.idx[t + 2]]);
        r.volume += dot(a, cross(b, c)) / 6;
        r.area += length(cross(b - a, c - a)) / 2;
    }
    return r;
}

std::string Topology::explain() const {
    if (watertight()) return "watertight";
    std::string s = "not watertight:";
    if (triangles == 0) s += " no triangles;";
    if (boundaryEdges) s += " " + std::to_string(boundaryEdges) + " open edges;";
    if (nonManifoldEdges) s += " " + std::to_string(nonManifoldEdges) + " edges shared by more than two triangles;";
    if (misorientedEdges) s += " " + std::to_string(misorientedEdges) + " edges with inconsistent orientation;";
    return s;
}

} // namespace mk
