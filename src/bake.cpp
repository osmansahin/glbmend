#include "mk/bake.hpp"
#include "mk/bvh.hpp"
#include "mk/parallel.hpp"
#include "mk/raster.hpp"
#include "xatlas.h"
#include <chrono>
#include <cstdio>
#include <stdexcept>

namespace mk {

Mesh unwrap(const Mesh& m, int texture, int padding, size_t* charts, float* util) {
    struct Guard { xatlas::Atlas* a = xatlas::Create(); ~Guard() { xatlas::Destroy(a); } } g;
    // xatlas skips triangles below a fixed area, so it gets the mesh at a scale where the average
    // triangle has an area of about one. A power of two keeps the shape exact.
    double area = 0;
    for (size_t t = 0; t < m.idx.size(); t += 3) area += length(cross(m.pos[m.idx[t + 1]] - m.pos[m.idx[t]], m.pos[m.idx[t + 2]] - m.pos[m.idx[t]])) * 0.5;
    if (!(area > 0)) throw std::runtime_error("cannot unwrap a mesh without surface area");
    const double unit = std::exp2(std::round(0.5 * std::log2(double(m.triangleCount()) / area)));
    std::vector<V3> pos(m.pos);
    for (V3& p : pos) p = p * float(unit);
    area *= unit * unit;
    xatlas::MeshDecl d;
    d.vertexCount = uint32_t(pos.size());
    d.vertexPositionData = pos.data();
    d.vertexPositionStride = sizeof(V3);
    if (!m.nrm.empty()) {
        d.vertexNormalData = m.nrm.data();
        d.vertexNormalStride = sizeof(V3);
    }
    d.indexCount = uint32_t(m.idx.size());
    d.indexData = m.idx.data();
    d.indexFormat = xatlas::IndexFormat::UInt32;
    auto err = xatlas::AddMesh(g.a, d, 1);
    if (err != xatlas::AddMeshError::Success) throw std::runtime_error(std::string("xatlas: ") + xatlas::StringForEnum(err));
    xatlas::ChartOptions co;
    co.maxCost = 3.f;        // larger charts, fewer seams
    co.normalDeviationWeight = 1.5f;
    co.maxIterations = 1;
    xatlas::PackOptions po;
    po.resolution = uint32_t(texture);
    po.padding = uint32_t(padding);
    po.bilinear = true;
    po.blockAlign = true;    // coarse placement steps, much faster packing
    xatlas::ComputeCharts(g.a, co);
    // One texture only: lower the density until everything fits a single page.
    float density = float(std::sqrt(texture * double(texture) * 0.72 / std::max(area, 1e-12)));
    auto fits = [&] {
        po.texelsPerUnit = density;
        xatlas::PackCharts(g.a, po);
        return g.a->atlasCount == 1 && g.a->width > 0 && g.a->width <= uint32_t(texture) && g.a->height <= uint32_t(texture);
    };
    bool ok = false;
    for (int it = 0; it < 14 && !ok; it++) {
        ok = fits();
        if (!ok) density *= 0.95f;
    }
    // Many charts on a small texture: shrink faster, then give up space between the charts.
    for (int it = 0; it < 24 && !ok; it++) {
        if (it % 6 == 5) {
            po.padding /= 2;
            po.blockAlign = false;
        } else density *= 0.8f;
        ok = fits();
    }
    if (!ok) throw std::runtime_error("a " + std::to_string(texture) + " pixel texture is too small for the " + std::to_string(g.a->chartCount) + " charts of " + std::to_string(m.triangleCount()) + " triangles: use a larger texture or fewer triangles");
    const xatlas::Mesh& x = g.a->meshes[0];
    Mesh o;
    o.pos.resize(x.vertexCount);
    o.uv.resize(x.vertexCount);
    if (!m.nrm.empty()) o.nrm.resize(x.vertexCount);
    float w = float(texture), h = float(texture);
    for (uint32_t i = 0; i < x.vertexCount; i++) {
        const xatlas::Vertex& v = x.vertexArray[i];
        o.pos[i] = m.pos[v.xref];
        o.uv[i] = {v.uv[0] / w, v.uv[1] / h};
        if (!m.nrm.empty()) o.nrm[i] = m.nrm[v.xref];
    }
    o.idx.assign(x.indexArray, x.indexArray + x.indexCount);
    if (charts) *charts = g.a->chartCount;
    if (util) *util = g.a->utilization ? g.a->utilization[0] : 0;
    return o;
}

void computeTangents(Mesh& m) {
    std::vector<V3> t(m.pos.size()), b(m.pos.size());
    for (size_t i = 0; i < m.idx.size(); i += 3) {
        const uint32_t* q = &m.idx[i];
        V3 e1 = m.pos[q[1]] - m.pos[q[0]], e2 = m.pos[q[2]] - m.pos[q[0]];
        V2 d1 = m.uv[q[1]] - m.uv[q[0]], d2 = m.uv[q[2]] - m.uv[q[0]];
        float det = d1.x * d2.y - d2.x * d1.y;
        if (std::fabs(det) < 1e-20f) continue;
        V3 tt = normalize((e1 * d2.y - e2 * d1.y) / det), bb = normalize((e2 * d1.x - e1 * d2.x) / det);
        float ar = length(cross(e1, e2));
        for (int k = 0; k < 3; k++) { t[q[k]] += tt * ar; b[q[k]] += bb * ar; }
    }
    m.tan.resize(m.pos.size());
    for (size_t i = 0; i < m.pos.size(); i++) {
        V3 n = m.nrm[i], x = t[i] - n * dot(n, t[i]);
        if (length2(x) < 1e-20f) x = std::fabs(n.x) < 0.9f ? cross(n, V3{1, 0, 0}) : cross(n, V3{0, 1, 0});
        x = normalize(x);
        // glTF: v grows downwards in the image, the normal map's green axis points to -v.
        // Tangent space here follows the stored UVs: bitangent = cross(n, t) * w = -dP/dv.
        float w = dot(cross(n, x), b[i]) < 0 ? 1.f : -1.f;
        m.tan[i] = V4(x, w);
    }
}

void padTexture(Image& im, std::vector<uint8_t> cov) {
    // Pull: average covered texels into a pyramid. Push: fill holes from the coarser level.
    struct Level { int w, h; std::vector<V4> c; };
    std::vector<Level> lv(1);
    lv[0].w = im.w;
    lv[0].h = im.h;
    lv[0].c.resize(im.px.size());
    for (size_t i = 0; i < im.px.size(); i++) lv[0].c[i] = cov[i] ? V4(im.px[i].xyz(), 1) : V4{0, 0, 0, 0};
    while (lv.back().w > 1 || lv.back().h > 1) {
        const Level& a = lv.back();
        Level b;
        b.w = std::max(1, (a.w + 1) / 2);
        b.h = std::max(1, (a.h + 1) / 2);
        b.c.assign(size_t(b.w) * size_t(b.h), {0, 0, 0, 0});
        for (int y = 0; y < a.h; y++)
            for (int x = 0; x < a.w; x++) {
                V4 c = a.c[size_t(y) * size_t(a.w) + size_t(x)];
                V4& d = b.c[size_t(y / 2) * size_t(b.w) + size_t(x / 2)];
                if (c.w > 0) d = d + V4(c.xyz(), 1);
            }
        for (V4& c : b.c) if (c.w > 0) c = V4(c.xyz() / c.w, 1);
        lv.push_back(std::move(b));
    }
    for (size_t l = lv.size() - 1; l-- > 0;) {
        Level& a = lv[l];
        const Level& b = lv[l + 1];
        for (int y = 0; y < a.h; y++)
            for (int x = 0; x < a.w; x++) {
                V4& c = a.c[size_t(y) * size_t(a.w) + size_t(x)];
                if (c.w == 0) c = b.c[size_t(y / 2) * size_t(b.w) + size_t(x / 2)];
            }
    }
    // The first texels around a chart copy their nearest neighbour instead, which is exact for bilinear taps.
    std::vector<V4> cur = lv[0].c;
    std::vector<uint8_t> c = cov;
    for (int it = 0; it < 4; it++) {
        std::vector<uint8_t> n = c;
        for (int y = 0; y < im.h; y++)
            for (int x = 0; x < im.w; x++) {
                size_t i = size_t(y) * size_t(im.w) + size_t(x);
                if (c[i]) continue;
                V3 s{0, 0, 0};
                int k = 0;
                for (int j = std::max(0, y - 1); j <= std::min(im.h - 1, y + 1); j++)
                    for (int q = std::max(0, x - 1); q <= std::min(im.w - 1, x + 1); q++) {
                        size_t o = size_t(j) * size_t(im.w) + size_t(q);
                        if (c[o]) { s += cur[o].xyz(); k++; }
                    }
                if (k) { cur[i] = V4(s / float(k), 1); n[i] = 1; }
            }
        c.swap(n);
    }
    for (size_t i = 0; i < im.px.size(); i++) if (!cov[i]) im.px[i] = V4(cur[i].xyz(), 1);
}

static size_t openEdges(const Mesh& m) {
    std::vector<uint64_t> e;
    e.reserve(m.idx.size());
    for (size_t t = 0; t < m.idx.size(); t += 3)
        for (size_t k = 0; k < 3; k++) {
            uint64_t a = m.idx[t + k], b = m.idx[t + (k + 1) % 3];
            e.push_back(a < b ? a << 32 | b : b << 32 | a);
        }
    std::sort(e.begin(), e.end());
    size_t open = 0;
    for (size_t i = 0; i < e.size();) {
        size_t j = i;
        while (j < e.size() && e[j] == e[i]) j++;
        open += j - i == 1;
        i = j;
    }
    return open;
}

Model bakeModel(const Mesh& high, const SurfaceColor* color, const BakeOptions& opt, BakeReport* rep) {
    auto t0 = std::chrono::steady_clock::now();
    auto say = [&](const char* s) {
        if (opt.verbose) std::printf("  [%.1f s] %s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), s);
    };
    if (opt.samples < 1 || opt.samples > 16) throw std::runtime_error("samples per texel must be between 1 and 16");
    if (opt.texture < 16 || opt.texture > 16384) throw std::runtime_error("the texture size must be between 16 and 16384");
    if (opt.triangles < 4 || !high.triangleCount()) throw std::runtime_error("nothing to bake: at least 4 triangles are needed");
    BakeReport r;
    Mesh low = high;
    low.col.clear();
    low.uv.clear();
    low.tan.clear();
    if (openEdges(low)) { // split vertices (UV seams, flat shading) would tear while simplifying
        Mesh w = weldPositions(low);
        if (openEdges(w) < openEdges(low)) low = std::move(w);
    }
    low = decimate(low, opt.triangles, nullptr, true);
    splitPinchedVertices(low); // the simplifier may let two parts touch in one point
    computeNormals(low);
    say("simplified");
    Bvh bvh(high);
    Bounds b = boundsOf(high);
    float side = std::max({b.size().x, b.size().y, b.size().z});
    {
        std::vector<float> dt(low.triangleCount());
        parallelFor(dt.size(), 4096, [&](size_t s, size_t e, int) {
            for (size_t t = s; t < e; t++) {
                V3 c = (low.pos[low.idx[t * 3]] + low.pos[low.idx[t * 3 + 1]] + low.pos[low.idx[t * 3 + 2]]) / 3.f;
                dt[t] = std::sqrt(bvh.closest(c).dist2) / side;
            }
        });
        std::sort(dt.begin(), dt.end());
        if (!dt.empty()) {
            for (float f : dt) r.devMean += f / double(dt.size());
            r.devP99 = dt[size_t(double(dt.size() - 1) * 0.99)];
            r.devMax = dt.back();
        }
    }
    low = unwrap(low, opt.texture, opt.padding, &r.charts, &r.utilization);
    if (opt.hardEdges > 0) splitHardEdges(low, opt.hardEdges);
    computeTangents(low);
    r.topology = analyzeTopology(low); // of what is saved
    r.triangles = low.triangleCount();
    r.vertices = low.pos.size();
    say("unwrapped");

    const int T = opt.texture;
    auto uvClip = [&](float ox, float oy) {
        std::vector<V4> c(low.uv.size());
        for (size_t i = 0; i < c.size(); i++) c[i] = {(low.uv[i].x + ox / float(T)) * 2 - 1, 1 - (low.uv[i].y + oy / float(T)) * 2, 0, 1};
        return c;
    };
    const std::vector<V3> sharp = opt.hardEdges > 0 ? cornerNormals(high, opt.hardEdges) : std::vector<V3>();
    Model out;
    Material& mt = out.material;
    mt.normalTex = Image(T, T, {0.5f, 0.5f, 1, 1});
    if (color) mt.baseColorTex = Image(T, T, {0, 0, 0, 1});
    bool orm = opt.occlusion || (color && !opt.materials.empty());
    if (orm) mt.metallicRoughnessTex = Image(T, T, {1, opt.roughness, opt.metallic, 1});
    mt.occlusionInOrm = orm && opt.occlusion && color;
    mt.roughness = orm ? 1.f : opt.roughness;
    mt.metallic = orm ? 1.f : opt.metallic;
    std::vector<V3> csum(size_t(T) * size_t(T), {0, 0, 0});
    std::vector<uint16_t> ccnt(csum.size(), 0); // up to 16 x 16 samples
    std::vector<uint8_t> ncov(csum.size(), 0);
    // Region -> material constants. Every entry goes to the one picture material with the closest
    // colour (all its regions); when two entries want the same one, the closer entry wins.
    std::vector<V2> rm;
    if (color) {
        auto& regs = color->regions();
        rm.assign(regs.size(), {opt.roughness, opt.metallic});
        std::vector<float> taken(regs.size(), 1e30f);
        for (auto& s : opt.materials) {
            float best = 1e30f;
            int material = -1;
            for (auto& reg : regs) {
                float d = length2(linearToLab(s.color) - linearToLab(reg.color));
                if (d < best) { best = d; material = reg.material; }
            }
            for (size_t i = 0; i < regs.size(); i++)
                if (regs[i].material == material && best < taken[i]) { taken[i] = best; rm[i] = {s.roughness, s.metallic}; }
        }
    }
    int S = color ? opt.samples : 1;
    for (int k = 0; k < S * S; k++) {
        float ox = 0.5f - (float(k % S) + 0.5f) / float(S), oy = 0.5f - (float(k / S) + 0.5f) / float(S);
        auto clip = uvClip(ox, oy);
        RasterBuffer rb;
        rasterize(clip.data(), clip.size(), low.idx.data(), low.triangleCount(), T, T, rb);
        bool main = k == (S / 2) * S + S / 2;
        parallelFor(size_t(T), 8, [&](size_t yb, size_t ye, int) {
            for (size_t i = yb * size_t(T); i < ye * size_t(T); i++) {
                if (rb.tri[i] < 0) continue;
                V3 p = interpolate(rb, i, low.pos, low.idx.data());
                V3 n = normalize(interpolate(rb, i, low.nrm, low.idx.data()));
                // Match along the normal first; closest point as fallback.
                float reach = side * 0.012f;
                RayHit a = bvh.raycast(p, n, 0, reach), c = bvh.raycast(p, -n, 0, reach);
                int tri = -1;
                float u = 0, v = 0, best = 1e30f;
                auto consider = [&](int t, float d, float uu, float vv) {
                    if (t < 0 || d >= best) return;
                    const uint32_t* q = &high.idx[size_t(t) * 3];
                    if (dot(cross(high.pos[q[1]] - high.pos[q[0]], high.pos[q[2]] - high.pos[q[0]]), n) <= 0) return;
                    best = d; tri = t; u = uu; v = vv;
                };
                consider(a.tri, a.t, a.u, a.v);
                consider(c.tri, c.t, c.u, c.v);
                // The closest point of a thin wall may lie on its other face: look again from a little outside.
                ClosestHit h = bvh.closest(p);
                const float away = std::sqrt(h.dist2);
                consider(h.tri, away * 2.5f, h.u, h.v);
                for (float k = 1; tri < 0 && k <= 8; k *= 2) {
                    ClosestHit o = bvh.closest(p + n * (k * std::max(away, side * 2e-4f)));
                    consider(o.tri, 1e29f, o.u, o.v);
                }
                if (tri < 0) { tri = h.tri; u = h.u; v = h.v; }
                if (tri < 0) continue;
                if (color) { csum[i] += color->evaluate(tri, u, v); ccnt[i]++; }
                if (!main) continue;
                ncov[i] = 1;
                const uint32_t* q = &high.idx[size_t(tri) * 3];
                const V3* c3 = sharp.empty() ? nullptr : &sharp[size_t(tri) * 3];
                V3 hn = c3 ? normalize(c3[0] * (1 - u - v) + c3[1] * u + c3[2] * v) : normalize(high.nrm[q[0]] * (1 - u - v) + high.nrm[q[1]] * u + high.nrm[q[2]] * v);
                V4 ta = interpolate(rb, i, low.tan, low.idx.data());
                V3 tx = ta.xyz(), bt = cross(n, tx) * low.tan[low.idx[size_t(rb.tri[i]) * 3]].w;
                // Solve hn = x*T + y*B + z*N for the unnormalised interpolated frame.
                V3 cx = cross(bt, n), cy = cross(n, tx), cz = cross(tx, bt);
                float det = dot(tx, cx);
                V3 ts = std::fabs(det) > 1e-8f ? V3{dot(hn, cx), dot(hn, cy), dot(hn, cz)} / det : V3{0, 0, 1};
                ts = normalize(ts);
                if (ts.z < 0.05f) { ts.z = 0.05f; ts = normalize(ts); }
                mt.normalTex.px[i] = {ts.x * 0.5f + 0.5f, ts.y * 0.5f + 0.5f, ts.z * 0.5f + 0.5f, 1};
                if (orm && color) {
                    V2 m2 = rm.empty() ? V2{opt.roughness, opt.metallic} : rm[color->regionAt(tri, u, v)];
                    mt.metallicRoughnessTex.px[i] = {opt.occlusion ? color->occlusionAt(tri, u, v) : 1.f, m2.x, m2.y, 1};
                }
            }
        });
    }
    if (color) {
        std::vector<uint8_t> cov(ccnt.size());
        for (size_t i = 0; i < cov.size(); i++) {
            cov[i] = ccnt[i] > 0;
            if (cov[i]) mt.baseColorTex.px[i] = V4(linearToSrgb(csum[i] / float(ccnt[i])), 1);
        }
        padTexture(mt.baseColorTex, cov);
    }
    padTexture(mt.normalTex, ncov);
    if (orm) padTexture(mt.metallicRoughnessTex, ncov);
    say("baked");
    out.mesh = std::move(low);
    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (rep) *rep = r;
    return out;
}

} // namespace mk
