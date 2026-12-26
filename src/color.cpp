#include "mk/color.hpp"
#include "mk/bvh.hpp"
#include "mk/parallel.hpp"
#include "mk/render.hpp"
#include <cstdio>
#include <functional>
#include <map>
#include <queue>
#include <stdexcept>

namespace mk {
namespace {

inline uint32_t hash(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}
inline float rnd(uint32_t a, uint32_t b) { return float(hash(a * 0x9E3779B1u + hash(b))) / 4294967296.f; }

void frame(V3 n, V3& t, V3& b) {
    // Duff et al. 2017, "Building an Orthonormal Basis, Revisited".
    float s = std::copysign(1.f, n.z), a = -1 / (s + n.z), c = n.x * n.y * a;
    t = {1 + s * n.x * n.x * a, s * c, -s * n.x};
    b = {c, s + n.y * n.y * a, -n.y};
}

std::array<float, 9> harmonics(V3 n) {
    return {1.f, n.y, n.z, n.x, n.x * n.y, n.y * n.z, 3 * n.z * n.z - 1, n.x * n.z, n.x * n.x - n.y * n.y};
}

V3 feature(V3 lin) {
    // Chroma divided by lightness is nearly constant between lit and shaded parts of a material.
    V3 l = linearToLab(lin);
    float k = 60.f / (std::max(l.x, 0.f) + 12.f);
    return {l.x * 0.33f, l.y * k, l.z * k};
}

// Distance that mostly ignores lightness: used to tell shading borders from material borders.
float materialDistance(V3 a, V3 b) {
    V3 d = a - b;
    d.x *= 0.45f;
    return length(d);
}

// Linear chromaticity: independent of how strongly a material is lit.
V2 chromaticity(V3 c) {
    float s = std::max(c.x + c.y + c.z, 1e-4f);
    return {c.x / s, c.y / s};
}
float chromaDistance(V3 a, V3 b) {
    V2 d = chromaticity(a) - chromaticity(b);
    return std::sqrt(dot(d, d));
}

// Small blur that ignores pixels outside the object; removes weave noise before clustering.
Image softened(const Image& im, int r) {
    Image a = im;
    for (int ax = 0; ax < 2; ax++) {
        Image o = a;
        parallelFor(size_t(im.h), 16, [&](size_t yb, size_t ye, int) {
            for (int y = int(yb); y < int(ye); y++)
                for (int x = 0; x < im.w; x++) {
                    if (im.at(x, y).w < 0.5f) continue;
                    V3 s{0, 0, 0};
                    int c = 0;
                    for (int k = -r; k <= r; k++) {
                        int u = ax ? x : x + k, v = ax ? y + k : y;
                        if (u < 0 || v < 0 || u >= im.w || v >= im.h || im.at(u, v).w < 0.5f) continue;
                        s += a.at(u, v).xyz();
                        c++;
                    }
                    o.at(x, y) = V4(s / float(std::max(1, c)), 1);
                }
        });
        a = std::move(o);
    }
    return a;
}

// Label map smoothing: every pixel takes the most frequent label of a window.
void modeFilter(std::vector<RegionId>& lab, int w, int h, int r, int nl) {
    std::vector<RegionId> o = lab;
    parallelFor(size_t(h), 16, [&](size_t yb, size_t ye, int) {
        std::vector<int> c(static_cast<size_t>(nl));
        for (int y = int(yb); y < int(ye); y++)
            for (int x = 0; x < w; x++) {
                size_t i = size_t(y) * size_t(w) + size_t(x);
                if (lab[i] == kNoRegion) continue;
                std::fill(c.begin(), c.end(), 0);
                for (int j = std::max(0, y - r); j <= std::min(h - 1, y + r); j++)
                    for (int k = std::max(0, x - r); k <= std::min(w - 1, x + r); k++) {
                        RegionId l = lab[size_t(j) * size_t(w) + size_t(k)];
                        if (l != kNoRegion) c[l]++;
                    }
                o[i] = RegionId(std::max_element(c.begin(), c.end()) - c.begin());
            }
    });
    lab.swap(o);
}

// Smooth random field in space with mean 0 and standard deviation 1; `p` in lattice units.
float cloud(V3 p, uint32_t seed) {
    const float f[3] = {std::floor(p.x), std::floor(p.y), std::floor(p.z)};
    float t[3] = {p.x - f[0], p.y - f[1], p.z - f[2]}, s = 0, w2 = 0;
    for (float& x : t) x = x * x * x * (x * (x * 6 - 15) + 10);
    for (uint32_t c = 0; c < 8; c++) {
        const float w = (c & 1 ? t[0] : 1 - t[0]) * (c & 2 ? t[1] : 1 - t[1]) * (c & 4 ? t[2] : 1 - t[2]);
        const uint32_t x = uint32_t(int32_t(f[0])) + (c & 1), y = uint32_t(int32_t(f[1])) + (c >> 1 & 1), z = uint32_t(int32_t(f[2])) + (c >> 2);
        s += w * (rnd(x * 73856093u ^ y * 19349663u ^ z * 83492791u, seed) * 2 - 1);
        w2 += w * w;
    }
    return s / std::sqrt(w2 / 3); // the same contrast on the lattice points and between them
}

// What the seen side of an object says about its hidden side. Most objects keep their material when
// they are turned: the foot of a pot is iron and its belly bronze all the way round, the cut face of
// a melon looks up and its rind looks down. Every seen vertex votes for its material at its height,
// slope and distance from the middle. Votes of one direction must predict what the others show,
// else (a head has a face on one side only) the profile keeps quiet.
struct Profile {
    static constexpr int kH = 64, kN = 10, kR = 12, kBins = kH * kN * kR, kSectors = 8;
    struct Place { float h, n, r; };
    int kinds = 0;
    std::vector<float> trust; // per kind, 0..1: how reliably the profile tells where it is not
    std::vector<float> votes; // per bin and kind
    std::vector<float> level; // per height and kind: its share of everything seen there
    float quiet = 0;          // fewer votes than this say nothing

    static void soften(std::vector<float>& v, int kinds) {
        const size_t K = size_t(kinds);
        const int size[3] = {kH, kN, kR}, step[3] = {kN * kR, kR, 1}, rounds[3] = {3, 2, 2};
        std::vector<float> o(v.size());
        for (int ax = 0; ax < 3; ax++)
            for (int it = 0; it < rounds[ax]; it++) {
                for (int i = 0; i < kBins; i++) {
                    const int at = i / step[ax] % size[ax], lo = at ? i - step[ax] : i, hi = at + 1 < size[ax] ? i + step[ax] : i;
                    for (size_t k = 0; k < K; k++) o[size_t(i) * K + k] = 0.25f * (v[size_t(lo) * K + k] + v[size_t(hi) * K + k]) + 0.5f * v[size_t(i) * K + k];
                }
                v.swap(o);
            }
    }
    static int bin(const Place& p) {
        auto cell = [](float x, int n) { return std::clamp(int(x * float(n)), 0, n - 1); };
        return (cell(p.h, kH) * kN + cell(p.n, kN)) * kR + cell(p.r, kR);
    }
    // Share of the votes for every kind at a place; false when hardly anything was seen like it.
    static bool ask(const std::vector<float>& v, int kinds, float quiet, const Place& p, float* share) {
        const float x[3] = {p.h * kH - 0.5f, p.n * kN - 0.5f, p.r * kR - 0.5f};
        const int size[3] = {kH, kN, kR};
        int lo[3], hi[3];
        float t[3], sum = 0;
        for (int a = 0; a < 3; a++) {
            const int f = int(std::floor(x[a]));
            t[a] = x[a] - float(f);
            lo[a] = std::clamp(f, 0, size[a] - 1);
            hi[a] = std::clamp(f + 1, 0, size[a] - 1);
        }
        std::fill(share, share + kinds, 0.f);
        for (int c = 0; c < 8; c++) {
            const float w = (c & 1 ? t[0] : 1 - t[0]) * (c & 2 ? t[1] : 1 - t[1]) * (c & 4 ? t[2] : 1 - t[2]);
            const float* q = &v[size_t((((c & 1 ? hi[0] : lo[0]) * kN + (c & 2 ? hi[1] : lo[1])) * kR + (c & 4 ? hi[2] : lo[2])) * kinds)];
            for (int k = 0; k < kinds; k++) share[k] += w * q[k];
        }
        for (int k = 0; k < kinds; k++) sum += share[k];
        if (!(sum > quiet)) return false;
        for (int k = 0; k < kinds; k++) share[k] /= sum;
        return true;
    }
    // 0: this kind may well be here, 1: clearly another one is. The last kind stands for surface
    // that must not be repeated: where it leads the votes, nobody knows what is there instead.
    static float against(const float* share, int kinds, int k) {
        const float* top = std::max_element(share, share + kinds);
        return top == share + kinds - 1 ? 0.f : std::clamp((*top - share[k] - 0.2f) / 0.6f, 0.f, 1.f);
    }
    // kind[i]: -1 where vertex i does not vote. sector: direction from the middle, 0..kSectors-1.
    void learn(const std::vector<Place>& at, const std::vector<int>& kind, const std::vector<uint8_t>& sector, const std::vector<float>& weight, int count) {
        kinds = count;
        trust.assign(size_t(count), 0.f);
        const size_t K = size_t(kinds), all = size_t(kBins) * K;
        std::vector<std::vector<float>> part(kSectors, std::vector<float>(all, 0.f));
        double total = 0;
        for (size_t i = 0; i < at.size(); i++)
            if (kind[i] >= 0) {
                part[sector[i]][size_t(bin(at[i])) * K + size_t(kind[i])] += weight[i];
                total += weight[i];
            }
        parallelFor(kSectors, 1, [&](size_t b, size_t e, int) { for (size_t s = b; s < e; s++) soften(part[s], kinds); });
        quiet = float(total * 2e-5);
        votes.assign(all, 0.f);
        for (auto& p : part) for (size_t i = 0; i < all; i++) votes[i] += p[i];
        level.assign(size_t(kH) * K, 0.f);
        for (int h = 0; h < kH; h++) {
            float* l = &level[size_t(h) * K], sum = 0;
            for (size_t i = 0; i < size_t(kN * kR); i++) for (size_t k = 0; k < K; k++) { const float v = votes[(size_t(h) * size_t(kN * kR) + i) * K + k]; l[k] += v; sum += v; }
            for (size_t k = 0; k < K; k++) l[k] /= std::max(sum, 1e-30f);
        }
        if (kinds < 2) return;
        // Ask only the votes of the directions that are not next to the one that is checked, and count
        // how often a kind is ruled out where it is (row = column) and where another one is.
        std::vector<double> ruledOut(K * K, 0), asked(K, 0);
        std::vector<float> share(K);
        for (int s = 0; s < kSectors; s++) {
            std::vector<float> rest(all, 0.f);
            for (int o = 0; o < kSectors; o++) {
                const int d = std::min((o - s + kSectors) % kSectors, (s - o + kSectors) % kSectors);
                if (d > 1) for (size_t i = 0; i < all; i++) rest[i] += part[size_t(o)][i];
            }
            for (size_t i = 0; i < at.size(); i++)
                if (kind[i] >= 0 && sector[i] == s && ask(rest, kinds, quiet, at[i], share.data())) {
                    asked[size_t(kind[i])] += weight[i];
                    for (size_t k = 0; k < K; k++) ruledOut[size_t(kind[i]) * K + k] += weight[i] * against(share.data(), kinds, int(k));
                }
        }
        for (size_t k = 0; k < K; k++) {
            if (asked[k] < 0.003 * total) continue;
            double wrong = ruledOut[k * K + k] / asked[k], right = 0;
            int others = 0;
            for (size_t j = 0; j < K; j++) if (j != k && asked[j] >= 0.003 * total) { right += ruledOut[j * K + k] / asked[j]; others++; }
            if (others) trust[k] = float(std::max(0.0, right / others - wrong));
        }
    }
};

} // namespace

std::vector<float> vertexOcclusion(const Mesh& m, int rays, float maxDist) {
    Mesh low = decimate(m, 250000);
    Bvh bvh(low);
    std::vector<float> ao(m.pos.size(), 1.f);
    Bounds b = boundsOf(m);
    float eps = length(b.size()) * 0.0025f;
    parallelFor(m.pos.size(), 2048, [&](size_t s, size_t e, int) {
        for (size_t v = s; v < e; v++) {
            V3 n = m.nrm[v], t, bt;
            frame(n, t, bt);
            V3 o = m.pos[v] + n * eps;
            int open = 0;
            float r1 = rnd(uint32_t(v), 1), r2 = rnd(uint32_t(v), 2);
            for (int i = 0; i < rays; i++) {
                float a = (float(i) + r1) / float(rays), c = std::fmod(float(i) * 0.61803399f + r2, 1.f) * float(2 * kPi);
                float rr = std::sqrt(a);
                V3 d = t * (rr * std::cos(c)) + bt * (rr * std::sin(c)) + n * std::sqrt(1 - a);
                open += !bvh.occluded(o, d, 0, maxDist);
            }
            ao[v] = float(open) / float(rays);
        }
    });
    return ao;
}

Symmetry findSymmetry(const Mesh& m) {
    Symmetry best;
    if (m.idx.empty()) return best;
    Bvh bvh(m);
    Bounds b = boundsOf(m);
    const float side = std::max({b.size().x, b.size().y, b.size().z});
    // Points spread evenly over the area, not over the vertices.
    std::vector<V3> pts;
    double area = 0, run = 0;
    auto corner = [&](size_t t, int k) { return m.pos[m.idx[t + size_t(k)]]; };
    auto twice = [&](size_t t) { return double(length(cross(corner(t, 1) - corner(t, 0), corner(t, 2) - corner(t, 0)))); };
    for (size_t t = 0; t < m.idx.size(); t += 3) area += twice(t);
    const double step = std::max(area / 3000, 1e-30);
    for (size_t t = 0; t < m.idx.size(); t += 3)
        for (run += twice(t); run > step; run -= step) pts.push_back((corner(t, 0) + corner(t, 1) + corner(t, 2)) / 3.f);
    if (pts.empty()) return best;
    double shift = 0;
    auto test = [&](double az, double off, size_t every) {
        const float r = float(az * kPi / 180);
        const V3 n{std::sin(r), 0, std::cos(r)}, mid = b.center() + n * float(off * side);
        std::vector<float> d((pts.size() + every - 1) / every);
        parallelFor(d.size(), 64, [&](size_t from, size_t to, int) {
            for (size_t i = from; i < to; i++) {
                V3 p = pts[i * every];
                p = p - n * (2 * dot(p - mid, n));
                d[i] = std::min(length(bvh.closest(p).point - p), 0.1f * side); // a raised arm must not decide alone
            }
        });
        double s = 0;
        for (float v : d) s += v;
        s /= double(d.size()) * side;
        if (s < best.gap) { best = {az, s}; shift = off; }
    };
    // The middle of the box is off when one side sticks out, and generated objects stand a little askew.
    for (int az = 0; az < 180; az += 10)
        for (int q = -3; q <= 3; q++) test(az, q * 0.02, 4);
    for (double w = 5, o = 0.01; w > 0.3; w /= 2, o /= 2) {
        const double az = best.azimuth, off = shift;
        best.gap = 1;
        for (int i = -1; i <= 1; i++)
            for (int q = -1; q <= 1; q++) test(az + i * w, off + q * o, 1);
    }
    best.azimuth -= 180 * std::floor(best.azimuth / 180);
    return best;
}

bool addMirroredViews(std::vector<ReferenceView>& views, const Mesh& m, Symmetry* found) {
    Symmetry s = findSymmetry(m);
    if (found) *found = s;
    if (!s.good()) return false;
    const size_t n = views.size();
    for (size_t k = 0; k < n; k++) {
        ReferenceView v = views[k];
        for (Image* im : {&v.image, &v.spread})
            for (int y = 0; y < im->h; y++) std::reverse(im->px.begin() + ptrdiff_t(y) * im->w, im->px.begin() + ptrdiff_t(y + 1) * im->w);
        v.weight *= 0.05;
        v.mirrorOf = int(k);
        v.mirrorAzimuth = s.azimuth;
        views.push_back(std::move(v));
    }
    return true;
}

std::vector<V3> surfaceColors(const Model& from, const std::vector<V3>& at) {
    const Mesh& m = from.mesh;
    const Image& tex = from.material.baseColorTex;
    const bool textured = tex.w && !m.uv.empty();
    if (m.idx.empty() || (m.col.empty() && !textured)) return {};
    Bvh bvh(m);
    std::vector<V3> o(at.size());
    parallelFor(at.size(), 4096, [&](size_t b, size_t e, int) {
        for (size_t i = b; i < e; i++) {
            ClosestHit h = bvh.closest(at[i]);
            V3 c = from.material.baseColor;
            if (h.tri >= 0) {
                const uint32_t* q = &m.idx[size_t(h.tri) * 3];
                const float w[3] = {1 - h.u - h.v, h.u, h.v};
                if (!m.col.empty()) c = c * (m.col[q[0]] * w[0] + m.col[q[1]] * w[1] + m.col[q[2]] * w[2]);
                if (textured) {
                    V2 t = m.uv[q[0]] * w[0] + m.uv[q[1]] * w[1] + m.uv[q[2]] * w[2];
                    c = c * srgbToLinear(tex.texture(t).xyz());
                }
            }
            o[i] = c;
        }
    });
    return o;
}

float SurfaceColor::shading(const View& v, V3 n, float ao) const {
    auto y = harmonics(n);
    float s = 0;
    for (size_t k = 1; k < 9; k++) s += v.sh[k] * y[k];
    s += v.sh[0] + v.sh[9] * std::log(std::max(ao, 0.08f));
    return clampf(std::exp(s * float(opt_.delight)), 0.45f, 1.9f);
}

V3 SurfaceColor::detailAt(const Detail& d, V3 p, V3 n) const {
    if (!d.n) return {1, 1, 1};
    // Triplanar lookup; inside a plane a triangular grid of randomly shifted copies hides
    // repetition (idea of Heitz and Neyret 2018, without the histogram transform).
    auto fetch = [&](float x, float y) {
        auto wrap = [&](float a) { // mirrored repetition keeps the tile continuous
            float q = std::fmod(std::fabs(a), float(2 * d.n));
            return q < float(d.n) ? q : float(2 * d.n) - q;
        };
        float fx = clampf(wrap(x), 0, float(d.n) - 1.001f), fy = clampf(wrap(y), 0, float(d.n) - 1.001f);
        int ix = int(fx), iy = int(fy);
        float tx = fx - float(ix), ty = fy - float(iy);
        const V3* q = &d.ratio[size_t(iy * d.n + ix)];
        return lerp(lerp(q[0], q[1], tx), lerp(q[d.n], q[d.n + 1], tx), ty);
    };
    auto plane = [&](float x, float y, uint32_t seed) {
        float cell = float(d.n) * 0.8f;
        float gx = x / cell, gy = y / cell, sk = (gx + gy) * 0.36602540f;
        float a = gx + sk, b = gy + sk;
        int ia = int(std::floor(a)), ib = int(std::floor(b));
        float fa = a - float(ia), fb = b - float(ib);
        int c[3][2];
        float w[3];
        c[0][0] = ia; c[0][1] = ib;
        c[1][0] = ia + 1; c[1][1] = ib + 1;
        if (fa > fb) { c[2][0] = ia + 1; c[2][1] = ib; w[0] = 1 - fa; w[1] = fb; w[2] = fa - fb; }
        else { c[2][0] = ia; c[2][1] = ib + 1; w[0] = 1 - fb; w[1] = fa; w[2] = fb - fa; }
        V3 s{0, 0, 0};
        float ws = 0, w2 = 0;
        for (int k = 0; k < 3; k++) {
            float q = std::pow(w[k], 4.f);
            uint32_t h = uint32_t(c[k][0]) * 73856093u ^ uint32_t(c[k][1]) * 19349663u ^ seed;
            V3 t = fetch(x + rnd(h, 11) * float(d.n) * 2, y + rnd(h, 12) * float(d.n) * 2) - V3{1, 1, 1};
            s += t * q;
            ws += q;
            w2 += q * q;
        }
        (void)ws;
        return s / std::sqrt(std::max(w2, 1e-20f)); // keeps the contrast of a single copy
    };
    V3 a{std::pow(std::fabs(n.x), 6.f), std::pow(std::fabs(n.y), 6.f), std::pow(std::fabs(n.z), 6.f)};
    float s = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    V3 q = p * d.scale, r{0, 0, 0};
    // Image rows run downwards; world y is up. Weave stays upright on all sides.
    if (a.x > 0.01f) r += plane(q.z, -q.y, 1u) * a.x;
    if (a.y > 0.01f) r += plane(q.x, q.z, 2u) * a.y;
    if (a.z > 0.01f) r += plane(q.x, -q.y, 3u) * a.z;
    r = r * (float(opt_.detail) / std::max(s, 1e-6f)) + V3{1, 1, 1};
    return {clampf(r.x, 0.4f, 1.9f), clampf(r.y, 0.4f, 1.9f), clampf(r.z, 0.4f, 1.9f)};
}

void SurfaceColor::build(const Mesh& m, const std::vector<ReferenceView>& refs, const ColorOptions& opt, std::vector<FitResult>* fits) {
    m_ = &m;
    opt_ = opt;
    views_.clear();
    if (opt.regions < 1 || opt.regions > kMaxClusters) throw std::runtime_error("regions must be between 1 and " + std::to_string(kMaxClusters));
    bool any = refs.empty();
    for (auto& r : refs) {
        if (!(r.weight >= 0 && r.weight < 1e30)) throw std::runtime_error("a view weight must be a finite number, 0 or more");
        any |= r.weight > 0;
    }
    if (!any) throw std::runtime_error("at least one view needs a weight above 0");
    views_.resize(refs.size());
    const size_t nv = m.pos.size();
    Bounds bounds = boundsOf(m);
    const float side = std::max({bounds.size().x, bounds.size().y, bounds.size().z});
    auto say = [&](const char* s) { if (opt.verbose) std::printf("  %s\n", s); };

    // ---- cameras and clean linear pictures
    for (size_t k = 0; k < refs.size(); k++) {
        View& vw = views_[k];
        vw.share = float(refs[k].weight);
        FitOptions fo = opt.fit;
        fo.azimuth = refs[k].azimuth;
        fo.elevation = refs[k].elevation;
        fo.verbose = false;
        const int twin = refs[k].mirrorOf;
        if (twin >= 0 && size_t(twin) < k) {
            const FitCamera& c = views_[size_t(twin)].fit.cam;
            fo.azimuth = 2 * refs[k].mirrorAzimuth - c.azimuth;
            fo.elevation = c.elevation;
            fo.elevationTolerance = std::min(fo.elevationTolerance, 10.0);
        }
        vw.fit = fitCamera(m, refs[k].image, fo);
        if (twin >= 0 && size_t(twin) < k) {
            // The guess must fit about as well as the picture it was made from.
            const double own = views_[size_t(twin)].fit.report.outlineDistance;
            if (vw.fit.report.outlineDistance > 1.5 * own + 0.5) vw.share = 0;
            vw.fit.report.doubtful = vw.share <= 0 && refs[k].weight > 0;
            vw.fit.report.betterAzimuth = -1;
        }
        if (fits) fits->push_back(vw.fit);
        const Image& im = refs[k].image;
        vw.lin = im;
        const Image& allow = refs[k].spread;
        if (!allow.px.empty()) {
            if (std::fabs(double(allow.w) * im.h / (double(allow.h) * im.w) - 1) > 0.02) throw std::runtime_error("a spread mask must have the shape of its picture");
            vw.stay.assign(im.px.size(), 0);
            size_t open = 0, all = 0;
            for (int y = 0; y < im.h; y++)
                for (int x = 0; x < im.w; x++) {
                    const size_t i = size_t(y) * size_t(im.w) + size_t(x);
                    const V4& q = allow.at(std::min(allow.w - 1, int((x + 0.5) * allow.w / im.w)), std::min(allow.h - 1, int((y + 0.5) * allow.h / im.h)));
                    vw.stay[i] = q.w > 0.5f && luminance(q.xyz()) < 0.5f;
                    if (im.px[i].w > 0.5f) { all++; open += !vw.stay[i]; }
                }
            if (double(open) < 0.01 * double(all)) throw std::runtime_error("the spread mask leaves nothing of the picture for the unseen parts");
        }
        std::vector<uint8_t> known(im.px.size());
        // Border pixels are blended with whatever was behind the object: peel two layers.
        // A view of weight 0 has no usable pixel at all, so neither its colours nor its regions spread.
        for (size_t i = 0; i < known.size(); i++) known[i] = vw.share > 0 && im.px[i].w > 0.97f;
        for (int it = 0; it < 2; it++) {
            std::vector<uint8_t> o = known;
            for (int y = 0; y < im.h; y++)
                for (int x = 0; x < im.w; x++) {
                    size_t i = size_t(y) * size_t(im.w) + size_t(x);
                    if (!known[i]) continue;
                    if ((x && !known[i - 1]) || (x + 1 < im.w && !known[i + 1]) || (y && !known[i - size_t(im.w)]) || (y + 1 < im.h && !known[i + size_t(im.w)])) o[i] = 0;
                }
            known.swap(o);
        }
        for (size_t i = 0; i < known.size(); i++) vw.lin.px[i] = known[i] ? V4(srgbToLinear(im.px[i].xyz()), 1) : V4{0, 0, 0, 0};
        // Grow colours outwards so that samples next to the silhouette stay valid.
        std::vector<size_t> front, next;
        for (int y = 0; y < im.h; y++)
            for (int x = 0; x < im.w; x++) if (!known[size_t(y) * size_t(im.w) + size_t(x)]) front.push_back(size_t(y) * size_t(im.w) + size_t(x));
        for (int it = 0; it < 40 && !front.empty(); it++) {
            std::vector<std::pair<size_t, V3>> add;
            next.clear();
            for (size_t i : front) {
                int x = int(i % size_t(im.w)), y = int(i / size_t(im.w));
                V3 s{0, 0, 0};
                int c = 0;
                for (int j = std::max(0, y - 1); j <= std::min(im.h - 1, y + 1); j++)
                    for (int q = std::max(0, x - 1); q <= std::min(im.w - 1, x + 1); q++) {
                        size_t o = size_t(j) * size_t(im.w) + size_t(q);
                        if (known[o]) { s += vw.lin.px[o].xyz(); c++; }
                    }
                if (c) add.push_back({i, s / float(c)});
                else next.push_back(i);
            }
            if (add.empty()) break;
            for (auto& a : add) { vw.lin.px[a.first] = V4(a.second, 0); known[a.first] = 1; }
            front.swap(next);
        }
    }
    say("cameras fitted");
    ao_ = vertexOcclusion(m, opt.aoRays, side * 0.35f);
    say("occlusion");

    // ---- material regions: k-means over all pictures, then merge look-alikes
    std::vector<V3> samples;
    std::vector<Image> soft;
    for (auto& vw : views_) {
        soft.push_back(softened(vw.lin, std::max(1, vw.lin.h / 420)));
        for (size_t i = 0; i < vw.lin.px.size(); i += 23) if (vw.lin.px[i].w > 0.5f) samples.push_back(feature(soft.back().px[i].xyz()));
    }
    std::vector<V3> cen;
    if (!samples.empty()) {
        V3 mean{0, 0, 0};
        for (V3 s : samples) mean += s / float(samples.size());
        cen.push_back(mean);
        std::vector<float> d(samples.size(), 1e30f);
        while (int(cen.size()) < std::max(1, opt.regions)) {
            // Farthest point seeding on a high quantile, which ignores a few odd pixels.
            for (size_t i = 0; i < samples.size(); i++) d[i] = std::min(d[i], length2(samples[i] - cen.back()));
            std::vector<size_t> o(samples.size());
            for (size_t i = 0; i < o.size(); i++) o[i] = i;
            size_t q = size_t(double(o.size() - 1) * 0.995);
            std::nth_element(o.begin(), o.begin() + ptrdiff_t(q), o.end(), [&](size_t a, size_t b) { return d[a] < d[b]; });
            cen.push_back(samples[o[q]]);
        }
        for (int it = 0; it < 30; it++) {
            std::vector<V3> s(cen.size());
            std::vector<int> c(cen.size(), 0);
            for (V3 p : samples) {
                size_t b = 0;
                for (size_t k = 1; k < cen.size(); k++) if (length2(p - cen[k]) < length2(p - cen[b])) b = k;
                s[b] += p;
                c[b]++;
            }
            for (size_t k = 0; k < cen.size(); k++) if (c[k]) cen[k] = s[k] / float(c[k]);
        }
    }
    const int nc = std::max<int>(1, int(cen.size()));
    // Connected picture areas become regions, so a belt and a beard of the same brown stay apart.
    regions_.clear();
    double total = 0;
    std::vector<V3> partSum, partAll;
    std::vector<double> partLit;
    for (size_t vi = 0; vi < views_.size(); vi++) {
        View& vw = views_[vi];
        const Image& sf = soft[vi];
        const int w = vw.lin.w, h = vw.lin.h;
        const size_t np = vw.lin.px.size(), W = size_t(w);
        std::vector<RegionId> cl(np, kNoRegion);
        parallelFor(np, 65536, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++) {
                if (vw.lin.px[i].w < 0.5f || cen.empty()) continue;
                V3 f = feature(sf.px[i].xyz());
                size_t q = 0;
                for (size_t k = 1; k < cen.size(); k++) if (length2(f - cen[k]) < length2(f - cen[q])) q = k;
                cl[i] = RegionId(q);
            }
        });
        for (int it = 0; it < 3; it++) modeFilter(cl, w, h, std::max(2, h / 300), nc);
        // Components of equal cluster.
        std::vector<int> comp(np, -1);
        std::vector<int> cc;
        std::vector<double> area;
        std::vector<V3> sum;
        std::vector<size_t> st;
        for (size_t i = 0; i < np; i++) {
            if (cl[i] == kNoRegion || comp[i] >= 0) continue;
            int id = int(cc.size());
            cc.push_back(cl[i]);
            area.push_back(0);
            sum.push_back({0, 0, 0});
            comp[i] = id;
            st.push_back(i);
            while (!st.empty()) {
                size_t q = st.back();
                st.pop_back();
                area[size_t(id)]++;
                sum[size_t(id)] += sf.px[q].xyz();
                size_t x = q % W, y = q / W;
                auto visit = [&](size_t o) { if (comp[o] < 0 && cl[o] == cl[i]) { comp[o] = id; st.push_back(o); } };
                if (x) visit(q - 1);
                if (x + 1 < W) visit(q + 1);
                if (y) visit(q - W);
                if (y + 1 < size_t(h)) visit(q + W);
            }
        }
        std::vector<int> par(cc.size());
        for (size_t i = 0; i < par.size(); i++) par[i] = int(i);
        std::function<int(int)> root = [&](int x) { while (par[size_t(x)] != x) x = par[size_t(x)] = par[size_t(par[size_t(x)])]; return x; };
        double all = 0;
        for (double q : area) all += q;
        // Merge specks into the neighbour with the longest border, and neighbours whose common
        // border is a gradual change (shading) rather than a step (another material).
        for (int round = 0; round < 12; round++) {
            struct Pair { double len = 0, diff = 0, soft = 0; };
            std::map<std::pair<int, int>, Pair> pairs;
            const int off = std::max(3, h / 250);
            for (int y = off; y + off + 1 < h; y++)
                for (int x = off; x + off + 1 < w; x++) {
                    size_t i = size_t(y) * W + size_t(x);
                    if (comp[i] < 0) continue;
                    for (int a = 0; a < 2; a++) {
                        size_t j = i + (a ? W : 1);
                        if (comp[j] < 0) continue;
                        int p = root(comp[i]), q = root(comp[j]);
                        if (p == q) continue;
                        size_t o0 = i - size_t(off - 1) * (a ? W : 1), o1 = j + size_t(off - 1) * (a ? W : 1);
                        Pair& t = pairs[{std::min(p, q), std::max(p, q)}];
                        t.len++;
                        if (vw.lin.px[o0].w > 0.5f && vw.lin.px[o1].w > 0.5f) {
                            double md = materialDistance(feature(sf.px[o0].xyz()), feature(sf.px[o1].xyz()));
                            t.diff += md;
                            t.soft += md < 0.5 * opt.mergeDistance;
                        }
                    }
                }
            int merged = 0;
            std::vector<uint8_t> touched(par.size(), 0);
            std::vector<std::pair<double, std::pair<int, int>>> order;
            for (auto& q : pairs) {
                double mean = q.second.diff / q.second.len;
                size_t ia = size_t(q.first.first), ib = size_t(q.first.second);
                double cd = chromaDistance(sum[ia] / float(area[ia]), sum[ib] / float(area[ib]));
                double small = std::min(area[size_t(q.first.first)], area[size_t(q.first.second)]) / all;
                if (small < 0.0012) order.push_back({-1e6 - q.second.len, q.first});
                else if (cd < 0.085 && q.second.len > 12 && (mean < 0.7 * opt.mergeDistance || q.second.soft > 0.35 * q.second.len)) order.push_back({mean, q.first});
            }
            std::sort(order.begin(), order.end());
            for (auto& q : order) {
                int p = q.second.first, r = q.second.second;
                if (touched[size_t(p)] || touched[size_t(r)]) continue;
                touched[size_t(p)] = touched[size_t(r)] = 1;
                if (area[size_t(p)] < area[size_t(r)]) std::swap(p, r);
                par[size_t(r)] = p;
                area[size_t(p)] += area[size_t(r)];
                sum[size_t(p)] += sum[size_t(r)];
                merged++;
            }
            if (!merged) break;
        }
        // Very dark areas are attributed to the most similar neighbour: they are its shadow.
        std::vector<uint8_t> dark(par.size(), 0);
        for (int round = 0; round < 6; round++) {
            std::map<int, std::map<int, double>> nb;
            for (size_t i = 0; i + W < np; i++) {
                if (comp[i] < 0) continue;
                for (size_t j : {i + 1, i + W}) {
                    if (comp[j] < 0) continue;
                    int p = root(comp[i]), q = root(comp[j]);
                    if (p != q) { nb[p][q]++; nb[q][p]++; }
                }
            }
            bool any = false;
            for (auto& q : nb) {
                int p = root(q.first);
                if (p != q.first) continue;
                V3 c = sum[size_t(p)] / float(area[size_t(p)]);
                if (luminance(c) > 0.03f) continue;
                int to = -1;
                double bestScore = 0, borderSum = 0;
                for (auto& o : q.second) if (root(o.first) != p) borderSum += o.second;
                std::map<int, double> share;
                for (auto& o : q.second) if (root(o.first) != p) share[root(o.first)] += o.second / borderSum;
                for (auto& o : q.second) {
                    int r = root(o.first);
                    if (r == p) continue;
                    V3 d = sum[size_t(r)] / float(area[size_t(r)]);
                    double cd = chromaDistance(c, d), sc = o.second * std::exp(-cd * cd / 0.005);
                    if (cd < 0.14 && luminance(d) > luminance(c) && sc > bestScore) { bestScore = sc; to = r; }
                }
                if (to < 0) continue;
                // Between two materials (a sleeve opening) the pixels belong to neither: never sampled.
                for (size_t i = 0; i < par.size(); i++) if (root(int(i)) == p) dark[i] = share[to] < 0.6 ? 2 : std::max<uint8_t>(dark[i], 1);
                par[size_t(p)] = to; // colour statistics of the lit part stay untouched
                area[size_t(to)] += 0;
                any = true;
            }
            if (!any) break;
        }
        std::vector<int> id(par.size(), -1);
        vw.lab.assign(np, kNoRegion);
        vw.shade.assign(np, 0);
        for (size_t i = 0; i < np; i++) {
            if (comp[i] < 0) continue;
            int r = root(comp[i]);
            if (id[size_t(r)] < 0) {
                if (area[size_t(r)] < 0.0004 * all) { id[size_t(r)] = kNoRegion; } // isolated speck
                else {
                    if (regions_.size() >= kNoRegion) throw std::runtime_error("the pictures have too many separate areas; use fewer or calmer pictures");
                    id[size_t(r)] = int(regions_.size());
                    regions_.push_back({});
                    partSum.push_back({0, 0, 0});
                    partAll.push_back({0, 0, 0});
                    partLit.push_back(0);
                }
            }
            vw.lab[i] = RegionId(id[size_t(r)]);
            vw.shade[i] = dark[size_t(comp[i])];
            if (vw.lab[i] != kNoRegion) {
                partAll[vw.lab[i]] += sf.px[i].xyz();
                if (!vw.shade[i]) { partSum[vw.lab[i]] += sf.px[i].xyz(); partLit[vw.lab[i]]++; }
            }
        }
        for (RegionId l : vw.lab)
            if (l != kNoRegion) { total++; regions_[l].imageShare++; }
    }
    if (regions_.empty()) { regions_.push_back({}); partSum.push_back({1, 1, 1}); partAll.push_back({1, 1, 1}); partLit.push_back(1); }
    const int nl = int(regions_.size());
    // Borders between the final regions: how much of them is a gradual change of tone. A coat that
    // turns from light to dark brown that way is one material, however different the two ends are.
    struct Border { double len = 0, soft = 0; };
    std::map<std::pair<int, int>, Border> borders;
    for (size_t vi = 0; vi < views_.size(); vi++) {
        const View& vw = views_[vi];
        const Image& sf = soft[vi];
        const int w = vw.lin.w, h = vw.lin.h, off = std::max(3, h / 250);
        for (int y = off; y + off + 1 < h; y++)
            for (int x = off; x + off + 1 < w; x++) {
                size_t i = size_t(y) * size_t(w) + size_t(x);
                if (vw.lab[i] == kNoRegion) continue;
                for (size_t st : {size_t(1), size_t(w)}) {
                    size_t j = i + st, o0 = i - size_t(off - 1) * st, o1 = j + size_t(off - 1) * st;
                    if (vw.lab[j] == kNoRegion || vw.lab[j] == vw.lab[i]) continue;
                    Border& t = borders[{std::min(vw.lab[i], vw.lab[j]), std::max(vw.lab[i], vw.lab[j])}];
                    t.len++;
                    if (vw.lin.px[o0].w < 0.5f || vw.lin.px[o1].w < 0.5f) continue;
                    V3 p = sf.px[o0].xyz(), q = sf.px[o1].xyz();
                    t.soft += materialDistance(feature(p), feature(q)) < 0.7 * opt.mergeDistance && std::fabs(std::log((luminance(p) + 0.01f) / (luminance(q) + 0.01f))) < 0.3f;
                }
            }
    }
    for (RegionInfo& r : regions_) r.imageShare /= std::max(1.0, total);
    // Separate pieces of one material (two sleeves, two hands) share colour and detail.
    materials_ = 0;
    std::vector<int> big(static_cast<size_t>(nl));
    for (int l = 0; l < nl; l++) big[size_t(l)] = l;
    std::sort(big.begin(), big.end(), [&](int a, int b) { return regions_[size_t(a)].imageShare > regions_[size_t(b)].imageShare; });
    // A highlight adds the white of the lamp to the colour of the material: bright = a * dark + b.
    auto glossOf = [](V3 bright, V3 dark) {
        if (luminance(bright) < luminance(dark)) std::swap(bright, dark);
        float mb = (bright.x + bright.y + bright.z) / 3, md = (dark.x + dark.y + dark.z) / 3;
        V3 u = bright - V3{mb, mb, mb}, v = dark - V3{md, md, md};
        float vv = dot(v, v), a = vv > 1e-9f ? dot(u, v) / vv : 0, b = mb - a * md;
        return a > 0.4f && a < 3 && b > 0 && length(u - v * a) < 0.06f * mb && length(v) > 0.15f * md;
    };
    auto ratio = [](V3 p, V3 q) { float a = luminance(p), b = luminance(q); return std::max(a, b) / std::max(std::min(a, b), 1e-6f); };
    std::vector<V3> partColor(static_cast<size_t>(nl));
    std::vector<int> group(static_cast<size_t>(nl)); // regions joined by gradual borders
    for (int l = 0; l < nl; l++) {
        RegionInfo& r = regions_[size_t(l)];
        r.shaded = !(partLit[size_t(l)] > 0.05 * r.imageShare * total);
        partColor[size_t(l)] = r.shaded ? partAll[size_t(l)] / std::max(1.f, float(r.imageShare * total)) : partSum[size_t(l)] / float(partLit[size_t(l)]);
        group[size_t(l)] = l;
    }
    auto leader = [&](int l) { while (group[size_t(l)] != l) l = group[size_t(l)] = group[size_t(group[size_t(l)])]; return l; };
    for (auto& q : borders) {
        size_t a = size_t(q.first.first), b = size_t(q.first.second);
        if (regions_[a].shaded || regions_[b].shaded || q.second.len <= 12 || q.second.soft <= 0.4 * q.second.len || ratio(partColor[a], partColor[b]) >= 6) continue;
        if (chromaDistance(partColor[a], partColor[b]) < 0.08f || glossOf(partColor[a], partColor[b])) group[size_t(leader(int(a)))] = leader(int(b));
    }
    std::vector<std::vector<V3>> tones; // per material: the colours of its lit and darker areas
    std::vector<int> groupMaterial(static_cast<size_t>(nl), -1);
    for (int l : big) {
        const V3 c = partColor[size_t(l)];
        const bool lit = !regions_[size_t(l)].shaded, counts = regions_[size_t(l)].imageShare > 0.003;
        int& found = groupMaterial[size_t(leader(l))];
        if (counts)
            for (size_t k = 0; k < tones.size() && found < 0; k++)
                for (V3 t : tones[k])
                    if (chromaDistance(c, t) < (lit ? 0.08f : 0.12f) && (!lit || ratio(c, t) < 2.2f)) { found = int(k); break; }
        if (found < 0) { found = materials_++; tones.push_back({c}); }
        else if (lit && counts) tones[size_t(found)].push_back(c);
        regions_[size_t(l)].material = found;
    }
    // How each part and material borders on the outline and on other materials.
    std::vector<double> pSil(static_cast<size_t>(nl), 0), pBor(static_cast<size_t>(nl), 0), pOwn(static_cast<size_t>(nl), 0), mSil(static_cast<size_t>(materials_), 0), mBor(static_cast<size_t>(materials_), 0);
    std::vector<std::vector<double>> pMat(static_cast<size_t>(nl), std::vector<double>(static_cast<size_t>(materials_), 0));
    for (auto& vw : views_) {
        const size_t W = size_t(vw.lin.w);
        for (size_t i = W; i + W < vw.lab.size(); i++) {
            RegionId l = vw.lab[i];
            if (l == kNoRegion) continue;
            int ml = regions_[l].material;
            for (size_t j : {i - 1, i + 1, i - W, i + W}) {
                RegionId o = vw.lab[j];
                if (o == kNoRegion) { pSil[l]++; mSil[size_t(ml)]++; }
                else if (regions_[o].material != ml) { pBor[l]++; mBor[size_t(ml)]++; pMat[l][size_t(regions_[o].material)]++; }
                else if (o != l) pOwn[l]++;
            }
        }
    }
    std::vector<uint8_t> marking(static_cast<size_t>(nl), 0);
    for (int l = 0; l < nl; l++) {
        RegionInfo& r = regions_[size_t(l)];
        size_t ml = size_t(r.material);
        // Materials that rarely reach the silhouette sit in front of others: let them spread less.
        auto cost = [](double sil, double bor) { return std::clamp(0.45 / std::max(sil / std::max(1.0, sil + bor), 0.01), 1.0, 6.0); };
        r.spreadCost = std::max(cost(pSil[size_t(l)], pBor[size_t(l)]), cost(mSil[ml], mBor[ml]));
        if (cost(mSil[ml], mBor[ml]) <= 1.0) r.spreadCost = 1;
        // A beard or a print is surrounded by one material and has no crease of its own. The bright
        // middle of a belly is not: most of its border is with darker parts of its own material.
        double per = pSil[size_t(l)] + pBor[size_t(l)] + pOwn[size_t(l)], top = *std::max_element(pMat[size_t(l)].begin(), pMat[size_t(l)].end());
        marking[size_t(l)] = per > 0 && (top / per > 0.75 || (r.imageShare < 0.004 && pBor[size_t(l)] > 0));
        if (marking[size_t(l)]) r.spreadCost = 12;
    }
    auto major = [&](RegionId l) { return l != kNoRegion && !marking[l]; };
    auto mat = [&](RegionId l) { return regions_[l].material; };
    auto differ = [&](RegionId a, RegionId b) { return major(a) && major(b) && mat(a) != mat(b); };

    // ---- visibility and confidence per view
    std::vector<RegionId> seed(nv, kNoRegion);      // region seen by the best view
    std::vector<float> best(nv, 0);
    std::vector<RegionId> hint(nv, kNoRegion);      // same, also where the picture is less certain
    std::vector<uint8_t> inShade(nv, 0);
    std::vector<uint8_t> stays(nv, 0);              // seen, but its colour must not reach the hidden side
    std::vector<uint8_t> bestView(nv, 0);
    std::vector<int32_t> behind;             // materials expected on the hidden side
    std::vector<std::vector<RegionId>> pixelLabel(views_.size());
    for (size_t k = 0; k < views_.size(); k++) {
        View& vw = views_[k];
        const FitCamera& c = vw.fit.cam;
        auto clip = transformPoints(c.clipMatrix(), m.pos);
        RasterBuffer rb;
        rasterize(clip.data(), nv, m.idx.data(), m.triangleCount(), c.w, c.h, rb);
        const int W = c.w, H = c.h;
        std::vector<float> depth(rb.tri.size(), 1e30f);
        parallelFor(depth.size(), 65536, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++)
                if (rb.tri[i] >= 0) {
                    const uint32_t* q = &m.idx[size_t(rb.tri[i]) * 3];
                    depth[i] = clip[q[0]].w * (1 - rb.u[i] - rb.v[i]) + clip[q[1]].w * rb.u[i] + clip[q[2]].w * rb.v[i];
                }
        });
        // Pixels next to a nearer surface may show that surface instead: distance to such steps.
        const int band = std::max(3, H / 110);
        std::vector<uint8_t> risk(depth.size(), 0);
        float step = float(6 / c.scale);
        parallelFor(size_t(H), 8, [&](size_t yb, size_t ye, int) {
            for (int y = int(yb); y < int(ye); y++)
                for (int x = 0; x < W; x++) {
                    size_t i = size_t(y) * size_t(W) + size_t(x);
                    if (rb.tri[i] < 0) continue;
                    int near2 = (band + 1) * (band + 1);
                    for (int j = std::max(0, y - band); j <= std::min(H - 1, y + band); j++)
                        for (int q = std::max(0, x - band); q <= std::min(W - 1, x + band); q++)
                            if (depth[size_t(j) * size_t(W) + size_t(q)] < depth[i] - step * float(band)) near2 = std::min(near2, (j - y) * (j - y) + (q - x) * (q - x));
                    risk[i] = uint8_t(255.f * (1 - smoothstep(0.35f, 1.f, std::sqrt(float(near2)) / float(band + 1))));
                }
        });
        // Distance of every picture pixel to a border between two major regions.
        vw.weight.assign(nv, 0);
        pixelLabel[k].assign(nv, kNoRegion);
        const int lb = std::max(3, H / 75);
        std::vector<uint8_t> nearBorder(vw.lab.size(), 0), borderDist(vw.lab.size(), 255);
        parallelFor(size_t(H), 8, [&](size_t yb, size_t ye, int) {
            for (int y = int(yb); y < int(ye); y++)
                for (int x = 0; x < W; x++) {
                    size_t i = size_t(y) * size_t(W) + size_t(x);
                    RegionId l = vw.lab[i];
                    if (!major(l)) continue;
                    int d2 = lb * lb + 1;
                    for (int j = std::max(0, y - lb); j <= std::min(H - 1, y + lb); j++)
                        for (int q = std::max(0, x - lb); q <= std::min(W - 1, x + lb); q++) {
                            RegionId o = vw.lab[size_t(j) * size_t(W) + size_t(q)];
                            if (o != l && differ(o, l)) d2 = std::min(d2, (j - y) * (j - y) + (q - x) * (q - x));
                        }
                    if (d2 > lb * lb) continue;
                    nearBorder[i] = 1;
                    borderDist[i] = uint8_t(std::min(254.f, 4 * std::sqrt(float(d2)))); // quarter pixels
                }
        });
        // Strips narrower than the band (cloth between fingers) keep their centre line as a seed.
        parallelFor(size_t(H), 8, [&](size_t yb, size_t ye, int) {
            const int r = std::max(2, lb / 2);
            for (int y = int(yb); y < int(ye); y++)
                for (int x = 0; x < W; x++) {
                    size_t i = size_t(y) * size_t(W) + size_t(x);
                    if (!nearBorder[i] || borderDist[i] < 12) continue;
                    int top = 0;
                    for (int j = std::max(0, y - r); j <= std::min(H - 1, y + r); j++)
                        for (int q = std::max(0, x - r); q <= std::min(W - 1, x + r); q++) {
                            size_t o = size_t(j) * size_t(W) + size_t(q);
                            if (vw.lab[o] != kNoRegion && mat(vw.lab[o]) == mat(vw.lab[i])) top = std::max<int>(top, borderDist[o]);
                        }
                    if (borderDist[i] * 5 >= top * 4) nearBorder[i] = 2;
                }
        });
        // Pixels right at a material border are mixtures: trust grows over a few pixels inwards.
        const int eb = std::max(2, H / 260);
        std::vector<float> trust(vw.lab.size(), 1.f);
        parallelFor(size_t(H), 8, [&](size_t yb, size_t ye, int) {
            for (int y = int(yb); y < int(ye); y++)
                for (int x = 0; x < W; x++) {
                    size_t i = size_t(y) * size_t(W) + size_t(x);
                    if (!nearBorder[i]) continue;
                    int d2 = (eb + 1) * (eb + 1);
                    for (int j = std::max(0, y - eb); j <= std::min(H - 1, y + eb); j++)
                        for (int q = std::max(0, x - eb); q <= std::min(W - 1, x + eb); q++) {
                            RegionId o = vw.lab[size_t(j) * size_t(W) + size_t(q)];
                            if (differ(o, vw.lab[i])) d2 = std::min(d2, (j - y) * (j - y) + (q - x) * (q - x));
                        }
                    trust[i] = smoothstep(0.3f, 1.f, std::sqrt(float(d2)) / float(eb + 1));
                }
        });
        // What reaches the outline at some height most likely continues behind the object there.
        const int inset = std::max(3, H / 150);
        std::vector<int32_t> ends(vw.lab.size(), -1); // materials at both ends of the row's run
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W;) {
                size_t i = size_t(y) * size_t(W) + size_t(x);
                if (vw.lab[i] == kNoRegion) { x++; continue; }
                int e2 = x;
                while (e2 + 1 < W && vw.lab[i + size_t(e2 + 1 - x)] != kNoRegion) e2++;
                size_t a = i + size_t(std::min(inset, (e2 - x) / 2)), b = i + size_t(e2 - x - std::min(inset, (e2 - x) / 2));
                while (a < b && vw.stays(a)) a++;
                while (b > a && vw.stays(b)) b--;
                if (!vw.stays(a))
                    for (int q = x; q <= e2; q++) ends[i + size_t(q - x)] = mat(vw.lab[a]) | mat(vw.lab[b]) << 16;
                x = e2 + 1;
            }
        if (behind.empty()) behind.assign(nv, -1);
        D3 eye = c.eye();
        parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++) {
                V3 q = c.project(m.pos[i]);
                int x = int(std::floor(q.x)), y = int(std::floor(q.y));
                if (x < 1 || y < 1 || x + 1 >= W || y + 1 >= H) continue;
                if (behind[i] < 0) {
                    V2 wd = vw.fit.warp.at(q.x, q.y);
                    int ux = std::clamp(int(q.x + wd.x), 0, W - 1), uy = std::clamp(int(q.y + wd.y), 0, H - 1);
                    behind[i] = ends[size_t(uy) * size_t(W) + size_t(ux)];
                }
                float zmax = -1e30f;
                for (int j = -1; j <= 1; j++)
                    for (int o = -1; o <= 1; o++) {
                        float z = depth[size_t(y + j) * size_t(W) + size_t(x + o)];
                        if (z < 1e29f) zmax = std::max(zmax, z);
                    }
                float bias = float(2.0 / c.scale);
                float zc = depth[size_t(y) * size_t(W) + size_t(x)];
                if (q.z > std::max(zc, std::min(zmax, zc + bias * 2)) + bias) continue;
                V3 vd = normalize(V3(eye) - m.pos[i]);
                float nd = dot(m.nrm[i], vd);
                float w = smoothstep(0.12f, 0.5f, nd) * (1 - float(risk[size_t(y) * size_t(W) + size_t(x)]) / 255.f);
                V2 d = vw.fit.warp.at(q.x, q.y);
                int px = int(std::floor(q.x + d.x)), py = int(std::floor(q.y + d.y));
                if (px < 0 || py < 0 || px >= W || py >= H) continue;
                size_t pi = size_t(py) * size_t(W) + size_t(px);
                if (vw.lab[pi] == kNoRegion) w *= 0.15f; // outside the mask: extended colour only
                vw.weight[i] = vw.share > 0 ? w * trust[pi] : 0.f;
                pixelLabel[k][i] = vw.stays(pi) ? kNoRegion : vw.lab[pi]; // what must not spread only shows
                if (vw.shade[pi] == 2) vw.weight[i] = 0;
                if (w > best[i] && vw.lab[pi] != kNoRegion) {
                    best[i] = w;
                    bestView[i] = uint8_t(std::min<size_t>(k, 255));
                    hint[i] = vw.lab[pi];
                    stays[i] = vw.stays(pi);
                    inShade[i] = vw.shade[pi];
                    seed[i] = nearBorder[pi] == 1 || w < 0.35f || vw.shade[pi] == 2 ? kNoRegion : vw.lab[pi];
                }
            }
        });
    }
    say("visibility");

    // ---- spread regions over the surface; concave creases are expensive to cross
    Adjacency adj = weldedAdjacency(m);
    std::vector<V3> sn = m.nrm; // slightly smoothed normals describe creases rather than noise
    for (int it = 0; it < 6; it++) {
        std::vector<V3> o(nv);
        parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++) {
                V3 s = sn[i];
                for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) s += sn[adj.nbr[a]];
                o[i] = normalize(s);
            }
        });
        sn.swap(o);
    }
    // The raw model often knows which material the hidden sides have, even when its colours are
    // washed out. Learn how each material looks in the raw colours where a picture shows it, and
    // how often that look leads back to the right material; useless colours get no say.
    std::vector<V3> raw, rawLook(size_t(std::max(1, materials_)), V3{1e9f, 0, 0});
    rawTrust_ = 0;
    if (opt.rawColor.size() == nv && materials_ > 1) {
        raw.resize(nv);
        parallelFor(nv, 16384, [&](size_t b, size_t e, int) { for (size_t i = b; i < e; i++) raw[i] = feature(opt.rawColor[i]); });
        std::vector<std::vector<uint32_t>> of(rawLook.size());
        size_t all = 0;
        for (size_t i = 0; i < nv; i++) if (seed[i] != kNoRegion) { of[size_t(mat(seed[i]))].push_back(uint32_t(i)); all++; }
        for (size_t k = 0; k < of.size(); k++) {
            if (of[k].size() < 20 || double(of[k].size()) < 0.003 * double(all)) continue;
            std::vector<float> v(of[k].size());
            for (int c = 0; c < 3; c++) {
                for (size_t i = 0; i < v.size(); i++) v[i] = raw[of[k][i]][c];
                std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
                rawLook[k][c] = v[v.size() / 2];
            }
        }
        double right = 0;
        int kinds = 0;
        for (size_t k = 0; k < of.size(); k++) {
            if (rawLook[k].x > 1e8f) continue;
            size_t ok = 0;
            for (uint32_t i : of[k]) {
                bool nearest = true;
                for (size_t q = 0; q < rawLook.size() && nearest; q++) nearest = q == k || materialDistance(raw[i], rawLook[k]) < materialDistance(raw[i], rawLook[q]);
                ok += nearest;
            }
            right += double(ok) / double(of[k].size());
            kinds++;
        }
        if (kinds > 1) rawTrust_ = std::max(0.0, (right / kinds - 1.0 / kinds) / (1 - 1.0 / kinds));
        if (rawTrust_ < 0.6) raw.clear(); // half right is worse than following the surface
    }
    // 0: the raw colour at vertex i speaks for material k, 1: clearly for another one.
    auto rawAgainst = [&](size_t i, int k) {
        float own = materialDistance(raw[i], rawLook[size_t(k)]), other = own;
        if (own > 1e8f) return 0.f;
        for (const V3& q : rawLook) other = std::min(other, materialDistance(raw[i], q));
        return std::clamp((own - other) / 8, 0.f, 1.f);
    };
    // The outline is next to the hidden side: what faces the viewer (a face, a label) counts less there.
    std::vector<V3> eyes;
    for (const View& vw : views_) eyes.push_back(V3(vw.fit.cam.eye()));
    auto sideways = [&](size_t i) {
        const V3 v = eyes[bestView[i]] - m.pos[i];
        const float front = std::max((v.x * sn[i].x + v.z * sn[i].z) / std::max(std::sqrt(v.x * v.x + v.z * v.z), 1e-20f), 0.f);
        return 1 - 0.85f * front * front;
    };
    // What the seen side says about the hidden one.
    Profile profile;
    std::vector<int> kindOf(size_t(std::max(1, materials_)), -1);
    std::vector<uint8_t> unlike; // per vertex and kind, 0..255: how clearly the profile names another material
    {
        std::vector<double> share(kindOf.size(), 0);
        for (int l = 0; l < nl; l++) if (!marking[size_t(l)]) share[size_t(mat(RegionId(l)))] += regions_[size_t(l)].imageShare;
        std::vector<int> order;
        for (int k = 0; k < materials_; k++) if (share[size_t(k)] > 0.005) order.push_back(k);
        std::sort(order.begin(), order.end(), [&](int a, int b) { return share[size_t(a)] > share[size_t(b)]; });
        if (order.size() > 16) order.resize(16);
        for (size_t k = 0; k < order.size(); k++) kindOf[size_t(order[k])] = int(k);
        const size_t K = order.size() + 1; // the last one: see Profile::against
        if (order.size() > 1 && raw.empty()) { // raw colours that can be trusted know more: they show the hidden side
            const V3 mid = bounds.center(), half = vmax(bounds.size() * 0.5f, V3{1e-6f, 1e-6f, 1e-6f} * side);
            std::vector<Profile::Place> at(nv);
            std::vector<int> kind(nv, -1);
            std::vector<uint8_t> sector(nv, 0);
            std::vector<float> weight(nv, 0);
            for (size_t t = 0; t < m.idx.size(); t += 3) {
                const V3 a = m.pos[m.idx[t]];
                const float w = length(cross(m.pos[m.idx[t + 1]] - a, m.pos[m.idx[t + 2]] - a));
                for (size_t c = 0; c < 3; c++) weight[m.idx[t + c]] += w;
            }
            parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    const V3 p = m.pos[i] - mid;
                    const float x = p.x / half.x, z = p.z / half.z;
                    at[i] = {(m.pos[i].y - bounds.lo.y) / (2 * half.y), 0.5f + 0.5f * sn[i].y, std::sqrt(x * x + z * z) / 1.2f};
                    sector[i] = uint8_t(std::min(Profile::kSectors - 1, int((std::atan2(z, x) / float(2 * kPi) + 0.5f) * Profile::kSectors)));
                    if (seed[i] == kNoRegion || inShade[i] || marking[seed[i]]) continue;
                    kind[i] = stays[i] ? int(K) - 1 : kindOf[size_t(mat(seed[i]))];
                    weight[i] *= sideways(i);
                }
            });
            profile.learn(at, kind, sector, weight, int(K));
            if (*std::max_element(profile.trust.begin(), profile.trust.end()) > 0.4f) {
                unlike.assign(nv * K, 0);
                parallelFor(nv, 8192, [&](size_t b, size_t e, int) {
                    std::vector<float> p(K);
                    for (size_t i = b; i < e; i++) {
                        if (best[i] > 0.05f || !Profile::ask(profile.votes, profile.kinds, profile.quiet, at[i], p.data())) continue;
                        for (size_t k = 0; k < K; k++) {
                            // A material that shows at the same height anywhere else may well go on here.
                            const float here = profile.level[size_t(std::clamp(int(at[i].h * Profile::kH), 0, Profile::kH - 1)) * K + k];
                            unlike[i * K + k] = uint8_t(255 * Profile::against(p.data(), profile.kinds, int(k)) * smoothstep(0.35f, 0.65f, profile.trust[k]) * std::clamp((0.1f - here) / 0.04f, 0.f, 1.f));
                        }
                    }
                });
            }
        }
    }
    auto unlikeAt = [&](size_t i, RegionId l) {
        const int k = kindOf[size_t(mat(l))];
        return k < 0 ? 0.f : float(unlike[i * size_t(profile.kinds) + size_t(k)]) / 255;
    };
    {
        struct Q { float d; uint32_t v; RegionId l; bool held; bool operator<(const Q& o) const { return d > o.d; } };
        std::vector<uint8_t> heed; // where the profile has a say
        std::vector<uint8_t> held; // label of a part that must not leave the seen side
        auto spreadSeeds = [&] {
            label_.assign(nv, kNoRegion);
            std::priority_queue<Q> pq;
            std::vector<float> dist(nv, 1e30f);
            held.assign(nv, 0);
            for (size_t i = 0; i < nv; i++)
                if (seed[i] != kNoRegion) { dist[i] = 0; pq.push({0, uint32_t(i), seed[i], stays[i] != 0}); }
            while (!pq.empty()) {
                Q q = pq.top();
                pq.pop();
                if (label_[q.v] != kNoRegion) continue;
                label_[q.v] = q.l;
                held[q.v] = q.held;
                float unseenCost = float(regions_[q.l].spreadCost);
                for (uint32_t a = adj.start[q.v]; a < adj.start[q.v + 1]; a++) {
                    uint32_t o = adj.nbr[a];
                    if (label_[o] != kNoRegion || (q.held && best[o] <= 0.05f)) continue;
                    V3 e = m.pos[o] - m.pos[q.v];
                    float len = length(e);
                    V3 dn = sn[o] - sn[q.v];
                    float bend = dot(dn, e) / std::max(len * len, 1e-30f) * side; // curvature, negative in valleys
                    float valley = std::max(0.f, -bend - 4.f), ridge = std::max(0.f, bend - 40.f);
                    // Where a reference sees the surface only creases matter, elsewhere the material counts too.
                    float spread = 1.f;
                    if (best[o] <= 0.05f) {
                        spread = unseenCost;
                        if (unseenCost > 1.2f && !behind.empty() && behind[o] >= 0 && (behind[o] & 0xffff) != mat(q.l) && (behind[o] >> 16) != mat(q.l)) spread *= 3;
                    }
                    float disagree = hint[o] != kNoRegion && differ(hint[o], q.l) ? 5.f : 1.f;
                    if (!raw.empty() && best[o] <= 0.05f) disagree *= 1 + 12 * float(rawTrust_) * rawAgainst(o, mat(q.l));
                    if (!heed.empty() && heed[o]) disagree *= 1 + 40 * unlikeAt(o, q.l);
                    float c = len * spread * disagree * (1 + 3.f * valley + 0.05f * ridge);
                    if (q.d + c < dist[o]) { dist[o] = q.d + c; pq.push({dist[o], o, q.l, q.held}); }
                }
            }
        };
        spreadSeeds();
        if (!unlike.empty()) {
            // The profile may overrule the paths in wide areas only. A narrow band is more likely a
            // part with a story of its own, like the legs of a chair at the height of its seat.
            heed.assign(nv, 0);
            std::vector<float> depth(nv, 1e30f); // distance to where the two agree
            std::priority_queue<Q> pq;
            for (size_t i = 0; i < nv; i++)
                if (label_[i] == kNoRegion || unlikeAt(i, label_[i]) < 0.5f) { depth[i] = 0; pq.push({0, uint32_t(i), 0, false}); }
            while (!pq.empty()) {
                Q q = pq.top();
                pq.pop();
                if (q.d > depth[q.v]) continue;
                for (uint32_t a = adj.start[q.v]; a < adj.start[q.v + 1]; a++) {
                    const uint32_t o = adj.nbr[a];
                    const float d = q.d + length(m.pos[o] - m.pos[q.v]);
                    if (d < depth[o]) { depth[o] = d; pq.push({d, o, 0, false}); }
                }
            }
            std::vector<uint32_t> patch;
            std::vector<uint8_t> done(nv, 0);
            bool any = false;
            for (size_t i = 0; i < nv; i++) {
                if (done[i] || depth[i] <= 0) continue;
                patch.assign(1, uint32_t(i));
                done[i] = 1;
                float deep = 0;
                for (size_t q = 0; q < patch.size(); q++) {
                    deep = std::max(deep, depth[patch[q]]);
                    for (uint32_t a = adj.start[patch[q]]; a < adj.start[patch[q] + 1]; a++)
                        if (const uint32_t o = adj.nbr[a]; !done[o] && depth[o] > 0) { done[o] = 1; patch.push_back(o); }
                }
                if (deep < 0.04f * side) continue;
                any = true;
                for (uint32_t v : patch) heed[v] = 1;
            }
            if (any) spreadSeeds();
        }
        // Solids that no path reaches continue the nearest labelled surface.
        if (std::find(label_.begin(), label_.end(), RegionId(kNoRegion)) != label_.end()) {
            Mesh known;
            known.pos = m.pos;
            auto usable = [&](uint32_t v) { return label_[v] != kNoRegion && !held[v]; };
            for (size_t t = 0; t < m.idx.size(); t += 3)
                if (usable(m.idx[t]) && usable(m.idx[t + 1]) && usable(m.idx[t + 2])) known.idx.insert(known.idx.end(), {m.idx[t], m.idx[t + 1], m.idx[t + 2]});
            Bvh near(known);
            std::vector<RegionId> o = label_;
            parallelFor(nv, 4096, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    if (label_[i] != kNoRegion) continue;
                    ClosestHit h = near.closest(m.pos[i]);
                    o[i] = h.tri < 0 ? RegionId(0) : label_[known.idx[size_t(h.tri) * 3 + (h.u > 0.5f ? 1 : h.v > 0.5f ? 2 : 0)]];
                }
            });
            label_.swap(o);
        }
        // Straighten ragged borders by a few rounds of majority voting.
        for (int it = 0; it < 25; it++) {
            std::vector<RegionId> o = label_;
            parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    RegionId c[16];
                    int cnt[16], n = 0;
                    for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) {
                        RegionId l = label_[adj.nbr[a]];
                        int k = 0;
                        while (k < n && c[k] != l) k++;
                        if (k == n) { if (n == 16) continue; c[n] = l; cnt[n++] = 0; }
                        cnt[k]++;
                    }
                    int own = 1, bk = -1;
                    for (int k = 0; k < n; k++) {
                        if (c[k] == label_[i]) own += cnt[k];
                        else if (bk < 0 || cnt[k] > cnt[bk]) bk = k;
                    }
                    if (bk >= 0 && cnt[bk] > own) o[i] = c[bk];
                }
            });
            label_.swap(o);
        }
    }
    // Seen vertices whose picture region disagrees with the crease-aligned region are repainted.
    for (size_t k = 0; k < views_.size(); k++)
        parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++) {
                RegionId p = pixelLabel[k][i];
                if (p != kNoRegion && differ(p, label_[i])) views_[k].weight[i] = 0;
            }
        });
    // Soften the weights so that seams become gradients.
    for (auto& vw : views_)
        for (int it = 0; it < 6; it++) {
            std::vector<float> o(nv);
            parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    float s = 0;
                    uint32_t n = adj.start[i + 1] - adj.start[i];
                    for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) s += vw.weight[adj.nbr[a]];
                    o[i] = std::min(vw.weight[i], n ? 0.5f * vw.weight[i] + 0.5f * s / float(n) : 0.f);
                }
            });
            vw.weight.swap(o);
        }
    say("regions spread");

    // ---- shading: log luminance = log albedo(region) + harmonics(normal) + c * log(occlusion)
    for (size_t k = 0; k < views_.size(); k++) {
        View& vw = views_[k];
        const int nu = nl + 9;
        std::vector<double> x(size_t(nu), 0);
        std::vector<size_t> pick;
        for (size_t i = 0; i < nv; i += 7) if (vw.weight[i] > 0.5f && pixelLabel[k][i] != kNoRegion) pick.push_back(i);
        if (pick.size() < size_t(nu) * 20) continue;
        std::vector<float> lum(pick.size());
        for (size_t s = 0; s < pick.size(); s++) {
            V3 q = vw.fit.cam.project(m.pos[pick[s]]);
            V2 d = vw.fit.warp.at(q.x, q.y);
            lum[s] = std::log(std::max(0.002f, luminance(vw.lin.sample(q.x + d.x, q.y + d.y).xyz())));
        }
        auto row = [&](size_t s, double* r) {
            size_t i = pick[s];
            std::fill(r, r + nu, 0.0);
            r[pixelLabel[k][i]] = 1;
            auto y = harmonics(m.nrm[i]);
            for (int h = 1; h < 9; h++) r[nl + h - 1] = y[size_t(h)];
            r[nl + 8] = std::log(std::max(ao_[i], 0.08f));
        };
        std::vector<double> r(static_cast<size_t>(nu));
        for (int it = 0; it < 6; it++) {
            std::vector<double> A(size_t(nu * nu), 0), b(size_t(nu), 0);
            for (size_t s = 0; s < pick.size(); s++) {
                row(s, r.data());
                double e = lum[s];
                for (int a = 0; a < nu; a++) e -= r[size_t(a)] * x[size_t(a)];
                double w = it ? 1 / (1 + e * e / 0.06) : 1; // Cauchy weights against prints, eyes, holes
                for (int a = 0; a < nu; a++) {
                    if (r[size_t(a)] == 0) continue;
                    b[size_t(a)] += w * r[size_t(a)] * lum[s];
                    for (int c = 0; c < nu; c++) A[size_t(a * nu + c)] += w * r[size_t(a)] * r[size_t(c)];
                }
            }
            for (int a = 0; a < nu; a++) A[size_t(a * nu + a)] += (a < nl ? 1e-6 : 0.01) * double(pick.size());
            if (!solveSPD(A, b, nu)) break;
            x = b;
        }
        for (int h = 1; h < 9; h++) vw.sh[size_t(h)] = float(x[size_t(nl + h - 1)]);
        vw.sh[9] = clampf(float(x[size_t(nl + 8)]), 0, 1);
        // Centre so that the average seen surface keeps its brightness.
        double mean = 0;
        for (size_t s = 0; s < pick.size(); s++) {
            auto y = harmonics(m.nrm[pick[s]]);
            for (size_t h = 1; h < 9; h++) mean += vw.sh[h] * y[h];
            mean += vw.sh[9] * std::log(std::max(ao_[pick[s]], 0.08f));
        }
        vw.sh[0] = float(-mean / double(pick.size()));
    }
    say("shading estimated");

    // ---- low frequency albedo per region and fine detail tiles
    std::vector<Image> low(views_.size());
    for (size_t k = 0; k < views_.size(); k++) {
        View& vw = views_[k];
        int w = vw.lin.w, h = vw.lin.h, R = std::max(3, h / 110);
        low[k] = Image(w, h, {0, 0, 0, 0});
        // Region aware separable-ish blur: three box passes restricted to equal labels.
        Image cur = vw.lin;
        for (int pass = 0; pass < 2; pass++)
            for (int ax = 0; ax < 2; ax++) {
                Image nx = cur;
                parallelFor(size_t(h), 8, [&](size_t yb, size_t ye, int) {
                    for (int y = int(yb); y < int(ye); y++)
                        for (int x = 0; x < w; x++) {
                            size_t i = size_t(y) * size_t(w) + size_t(x);
                            RegionId l = vw.lab[i];
                            if (l == kNoRegion) continue;
                            V3 s{0, 0, 0};
                            int c = 0;
                            for (int q = -R; q <= R; q++) {
                                int a = ax ? x : x + q, b = ax ? y + q : y;
                                if (a < 0 || b < 0 || a >= w || b >= h) continue;
                                size_t o = size_t(b) * size_t(w) + size_t(a);
                                if (vw.lab[o] == kNoRegion || mat(vw.lab[o]) != mat(l)) continue;
                                s += cur.px[o].xyz();
                                c++;
                            }
                            nx.px[i] = V4(s / float(c), 1);
                        }
                });
                cur = std::move(nx);
            }
        low[k] = std::move(cur);
    }
    detail_.assign(static_cast<size_t>(materials_), {});
    for (int l = 0; l < materials_; l++) {
        // Largest square fully inside the region, by the classic dynamic programme.
        int bs = 0, bx = 0, by = 0;
        size_t bk = 0;
        double bestVar = 1e30;
        for (size_t k = 0; k < views_.size(); k++) {
            const View& vw = views_[k];
            int w = vw.lin.w, h = vw.lin.h;
            std::vector<int> dp(vw.lab.size(), 0);
            for (int y = 1; y < h; y++)
                for (int x = 1; x < w; x++) {
                    size_t i = size_t(y) * size_t(w) + size_t(x);
                    if (vw.lab[i] != kNoRegion && !vw.shade[i] && !vw.stays(i) && mat(vw.lab[i]) == l) dp[i] = 1 + std::min({dp[i - 1], dp[i - size_t(w)], dp[i - size_t(w) - 1]});
                }
            int top = *std::max_element(dp.begin(), dp.end());
            if (std::min(top, h / 14) < h / 60) continue;
            // Only every fourth pixel is looked at; a corner at most 3 pixels off still has this size.
            int mx = std::max(1, std::min(top - 3, h / 14));
            // Among squares of that size prefer even lighting (small variation of the low pass).
            for (int y = 0; y < h; y += 4)
                for (int x = 0; x < w; x += 4) {
                    size_t i = size_t(y) * size_t(w) + size_t(x);
                    if (dp[i] < mx) continue;
                    double s = 0, s2 = 0;
                    int c = 0;
                    for (int q = 0; q < mx; q += 4)
                        for (int p = 0; p < mx; p += 4) {
                            double v = std::log(0.002 + luminance(low[k].at(x - p, y - q).xyz()));
                            double hf = std::log(0.002 + luminance(vw.lin.at(x - p, y - q).xyz())) - v;
                            s += v; s2 += v * v + 1.5 * hf * hf; c++;
                        }
                    double var = s2 / c - (s / c) * (s / c);
                    if (mx > bs || (mx == bs && var < bestVar)) { bs = mx; bx = x - mx + 1; by = y - mx + 1; bk = k; bestVar = var; }
                }
        }
        if (!bs) continue;
        Detail& d = detail_[size_t(l)];
        d.n = bs;
        d.scale = float(views_[bk].fit.cam.scale);
        d.ratio.resize(size_t(bs * bs));
        for (int y = 0; y < bs; y++)
            for (int x = 0; x < bs; x++) {
                V3 a = views_[bk].lin.at(bx + x, by + y).xyz(), b = low[bk].at(bx + x, by + y).xyz();
                float r = clampf((luminance(a) + 0.002f) / (luminance(b) + 0.002f), 0.6f, 1.5f);
                d.ratio[size_t(y * bs + x)] = V3{r, r, r};
            }
        // A weave or a grain varies within a few pixels everywhere. A tile with one crease, vein
        // or lock of hair in it has most of its contrast in a few wide spots, and repeating those
        // looks like a skin disease: such tiles are weakened.
        const int rb = std::max(1, bs / 10);
        std::vector<float> wide(d.ratio.size());
        double v0 = 0, v1 = 0;
        for (int y = 0; y < bs; y++)
            for (int x = 0; x < bs; x++) {
                float s = 0;
                int c = 0;
                for (int q = std::max(0, y - rb); q <= std::min(bs - 1, y + rb); q++)
                    for (int p = std::max(0, x - rb); p <= std::min(bs - 1, x + rb); p++) { s += d.ratio[size_t(q * bs + p)].x - 1; c++; }
                float f = d.ratio[size_t(y * bs + x)].x - 1;
                v0 += f * f;
                v1 += double(s / float(c)) * double(s / float(c));
            }
        double share = v0 > 0 ? v1 / v0 : 0;
        // Measured: linen, straw and wood 0.03 to 0.19, skin 0.29, hair and hooves 0.5 to 0.9.
        const float keep = clampf(float(0.30 - share) / 0.10f, 0, 1);
        for (V3& r : d.ratio) r = V3{1, 1, 1} + (r - V3{1, 1, 1}) * keep;
    }

    // ---- albedo of unseen vertices: screened diffusion inside each region
    {
        std::vector<std::vector<V4>> pool(static_cast<size_t>(materials_)); // colours and their weights
        std::vector<std::vector<V4>> partPool(static_cast<size_t>(nl));
        auto median = [](std::vector<V4>& p) {
            V3 c;
            double all = 0;
            for (const V4& q : p) all += q.w;
            for (int a = 0; a < 3; a++) {
                std::sort(p.begin(), p.end(), [a](const V4& x, const V4& y) { return x.xyz()[a] < y.xyz()[a]; });
                double sum = 0;
                for (const V4& q : p) if ((sum += q.w) >= all / 2) { c[a] = q.xyz()[a]; break; }
            }
            return c;
        };
        std::vector<V3> tgt(nv, {0, 0, 0});
        std::vector<float> conf(nv, 0), sum(nv, 0); // visibility, and the same with the user's weights
        for (size_t k = 0; k < views_.size(); k++) {
            const View& vw = views_[k];
            parallelFor(nv, 8192, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    if (vw.weight[i] <= 0.05f || pixelLabel[k][i] == kNoRegion || inShade[i] || mat(pixelLabel[k][i]) != mat(label_[i])) continue;
                    V3 q = vw.fit.cam.project(m.pos[i]);
                    V2 d = vw.fit.warp.at(q.x, q.y);
                    V3 c = low[k].sample(q.x + d.x, q.y + d.y).xyz() / shading(vw, m.nrm[i], ao_[i]);
                    tgt[i] += c * (vw.weight[i] * vw.share);
                    sum[i] += vw.weight[i] * vw.share;
                    conf[i] += vw.weight[i];
                }
            });
        }
        size_t seen = 0;
        for (size_t i = 0; i < nv; i++) {
            if (sum[i] > 0) tgt[i] = tgt[i] / sum[i];
            { float w = 0; for (auto& vw : views_) w += vw.weight[i]; seen += w > 0.3f; }
            if (conf[i] > 0.5f && i % 5 == 0) {
                const V4 sample(tgt[i], views_.empty() ? 1.f : sideways(i));
                pool[size_t(mat(label_[i]))].push_back(sample);
                partPool[label_[i]].push_back(sample);
            }
            regions_[label_[i]].surfaceShare += 1.0 / double(nv);
        }
        seen_ = double(seen) / double(nv);
        for (int l = 0; l < materials_; l++) {
            auto& p = pool[size_t(l)];
            V3 c{0.5f, 0.5f, 0.5f};
            if (p.size() > 20) c = median(p);
            else {
                // Hardly seen region: average of its pixels.
                V3 s{0, 0, 0};
                size_t n = 0;
                for (auto& vw : views_) for (size_t i = 0; i < vw.lab.size(); i++) if (vw.lab[i] != kNoRegion && mat(vw.lab[i]) == l) { s += vw.lin.px[i].xyz(); n++; }
                if (n) c = s / float(n);
            }
            for (RegionInfo& r : regions_) if (r.material == l) r.color = c;
        }
        std::vector<V3> pullTo(static_cast<size_t>(nl));
        for (int l = 0; l < nl; l++) {
            auto& p = partPool[size_t(l)];
            V3 c = regions_[size_t(l)].color;
            if (p.size() > 400) c = lerp(c, median(p), 0.7f);
            pullTo[size_t(l)] = c;
        }
        // How far a colour reaches must not depend on how fine the mesh is: solve on small cells of the
        // surface first (one per material), then smooth the cells away on the vertices.
        const float cell = side / 80, reach = 0.045f * side;
        double edgeSum = 0;
        for (size_t i = 0; i < nv; i += 7) for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) edgeSum += length(m.pos[adj.nbr[a]] - m.pos[i]) / double(adj.start[i + 1] - adj.start[i]);
        const float step = std::max(float(edgeSum / double((nv + 6) / 7)), 1e-12f * side);
        std::vector<uint32_t> cellOf(nv);
        size_t cells = 0;
        {
            std::vector<std::pair<uint64_t, uint32_t>> key(nv);
            for (size_t i = 0; i < nv; i++) {
                const V3 q = (m.pos[i] - bounds.lo) / cell;
                key[i] = {uint64_t(std::max(q.x, 0.f)) << 48 | uint64_t(std::max(q.y, 0.f)) << 32 | uint64_t(std::max(q.z, 0.f)) << 16 | uint64_t(mat(label_[i])), uint32_t(i)};
            }
            std::sort(key.begin(), key.end());
            for (size_t i = 0; i < nv; i++) {
                if (i && key[i].first != key[i - 1].first) cells++;
                cellOf[key[i].second] = uint32_t(cells);
            }
            cells += nv > 0;
        }
        std::vector<V3> rhs(cells, V3{0, 0, 0});
        std::vector<float> own(cells, 0);
        std::vector<std::pair<uint64_t, float>> links;
        const float area = 0.87f * step * step, flow = 0.25f * step / cell; // every edge is met from both ends
        for (size_t i = 0; i < nv; i++) {
            const size_t c = cellOf[i];
            const float data = 20 * conf[i], pull = area / (reach * reach);
            rhs[c] += tgt[i] * data + pullTo[label_[i]] * pull;
            own[c] += data + pull;
            for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) {
                const uint32_t q = adj.nbr[a];
                if (cellOf[q] != c && mat(label_[q]) == mat(label_[i])) { links.push_back({uint64_t(c) << 32 | cellOf[q], flow}); links.push_back({uint64_t(cellOf[q]) << 32 | c, flow}); }
            }
        }
        std::sort(links.begin(), links.end(), [](auto& a, auto& b) { return a.first < b.first; });
        size_t kept = 0;
        for (size_t i = 0; i < links.size(); i++) {
            if (kept && links[kept - 1].first == links[i].first) links[kept - 1].second += links[i].second;
            else links[kept++] = links[i];
        }
        links.resize(kept);
        std::vector<size_t> first(cells + 1, 0);
        for (auto& l : links) first[size_t(l.first >> 32) + 1]++;
        for (size_t c = 0; c < cells; c++) first[c + 1] += first[c];
        std::vector<V3> tone(cells), next(cells);
        for (size_t c = 0; c < cells; c++) tone[c] = rhs[c] / std::max(own[c], 1e-30f);
        for (int it = 0; it < 600; it++) {
            parallelFor(cells, 4096, [&](size_t b, size_t e, int) {
                for (size_t c = b; c < e; c++) {
                    V3 sum = rhs[c];
                    float w = own[c];
                    for (size_t l = first[c]; l < first[c + 1]; l++) { sum += tone[size_t(links[l].first & 0xffffffffu)] * links[l].second; w += links[l].second; }
                    next[c] = sum / std::max(w, 1e-30f);
                }
            });
            tone.swap(next);
        }
        fill_.resize(nv);
        for (size_t i = 0; i < nv; i++) fill_[i] = conf[i] > 0.3f ? tgt[i] : tone[cellOf[i]];
        std::vector<V3> o(nv);
        const int rounds = int(std::clamp(1.5f * cell * cell / (step * step), 20.f, 220.f));
        for (int it = 0; it < rounds; it++) {
            parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    V3 s = tgt[i] * (conf[i] * 20);
                    float c = conf[i] * 20;
                    for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) {
                        uint32_t q = adj.nbr[a];
                        if (mat(label_[q]) == mat(label_[i])) { s += fill_[q]; c += 1; }
                    }
                    o[i] = c > 0 ? s / c : fill_[i];
                }
            });
            fill_.swap(o);
        }
        // Bone, patina and rind are not of one colour but clouded, wider than a detail tile shows. Measure
        // how much the hue of the seen surface wanders at two sizes, and how lightness goes along with
        // it, and let the hidden side do the same. Changes of lightness alone are folds and shadows.
        {
            struct Tone { V3 v; float w; }; // log ratios red : green, blue : green and lightness
            std::vector<Tone> base(cells, Tone{{0, 0, 0}, 0});
            for (size_t i = 0; i < nv; i++) {
                if (conf[i] < 0.5f) continue;
                const V3 c = vmax(tgt[i], V3{0.002f, 0.002f, 0.002f});
                Tone& t = base[cellOf[i]];
                t.v += V3{std::log(c.x / c.y), std::log(c.z / c.y), std::log(luminance(c))};
                t.w++;
            }
            for (Tone& t : base) if (t.w > 0) { t.v = t.v / t.w; t.w = 1; }
            auto blurred = [&](std::vector<Tone> a, int rounds) {
                std::vector<Tone> b(a.size());
                for (int it = 0; it < rounds; it++) {
                    parallelFor(cells, 4096, [&](size_t from, size_t to, int) {
                        for (size_t c = from; c < to; c++) {
                            b[c] = a[c];
                            if (base[c].w <= 0) continue;
                            V3 sum = a[c].v;
                            float w = 1;
                            for (size_t l = first[c]; l < first[c + 1]; l++) {
                                const size_t q = size_t(links[l].first & 0xffffffffu);
                                if (base[q].w > 0) { sum += a[q].v; w++; }
                            }
                            b[c].v = sum / w;
                        }
                    });
                    a.swap(b);
                }
                return a;
            };
            const std::vector<Tone> fine = blurred(base, 3), wide = blurred(fine, 14);
            std::vector<int> kind(cells, 0);
            for (size_t i = 0; i < nv; i++) kind[cellOf[i]] = mat(label_[i]);
            const float grid[2] = {0.03f * side, 0.07f * side};
            std::vector<std::array<V3, 2>> swing(static_cast<size_t>(materials_)); // log change of the colour per unit of noise
            for (int k = 0; k < materials_; k++)
                for (size_t band = 0; band < 2; band++) {
                    std::vector<V3> d;
                    for (size_t c = 0; c < cells; c++) if (kind[c] == k && base[c].w > 0) d.push_back(band ? fine[c].v - wide[c].v : base[c].v - fine[c].v);
                    if (d.size() < 150) continue;
                    // Main direction of the hue, twice the angle formula for 2 x 2.
                    double xx = 0, xy = 0, yy = 0;
                    for (V3 q : d) { xx += q.x * q.x; xy += q.x * q.y; yy += q.y * q.y; }
                    const double turn = 0.5 * std::atan2(2 * xy, xx - yy);
                    const float ax = float(std::cos(turn)), ay = float(std::sin(turn));
                    std::vector<float> size;
                    for (V3 q : d) size.push_back(std::fabs(q.x * ax + q.y * ay));
                    std::nth_element(size.begin(), size.begin() + ptrdiff_t(size.size() / 2), size.end());
                    const float sigma = 1.4826f * size[size.size() / 2]; // eyes and letters do not count
                    double al = 0, aa = 1e-12;
                    for (V3 q : d) { const float a = q.x * ax + q.y * ay; if (std::fabs(a) < 3 * sigma) { al += a * q.z; aa += a * a; } }
                    const float along = clampf(float(al / aa), -2.5f, 2.5f);
                    // Back to log red, green and blue with the wanted change of lightness.
                    const V3 hue{ax, 0, ay};
                    const float light = 0.2126f * hue.x + 0.0722f * hue.z;
                    swing[size_t(k)][band] = (hue + V3{1, 1, 1} * (along - light)) * std::min(sigma, 0.12f);
                }
            parallelFor(nv, 8192, [&](size_t b, size_t e, int) {
                for (size_t i = b; i < e; i++) {
                    const float hidden = float(opt.detail) * (1 - smoothstep(0.f, 0.4f, conf[i]));
                    if (hidden <= 0) continue;
                    V3 g{0, 0, 0};
                    for (size_t band = 0; band < 2; band++) g += swing[size_t(mat(label_[i]))][band] * (hidden * clampf(cloud((m.pos[i] - bounds.lo) / grid[band], uint32_t(31 + band)), -2.f, 2.f));
                    fill_[i] = fill_[i] * V3{std::exp(g.x), std::exp(g.y), std::exp(g.z)};
                }
            });
        }
        // Borders between materials follow mesh edges; a two ring blend hides the teeth.
        std::vector<uint8_t> edge(nv, 0);
        for (size_t i = 0; i < nv; i++)
            for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) if (mat(label_[adj.nbr[a]]) != mat(label_[i])) edge[i] = 1;
        for (int it = 0; it < 2; it++) {
            for (size_t i = 0; i < nv; i++) {
                o[i] = fill_[i];
                bool e = edge[i] != 0;
                for (uint32_t a = adj.start[i]; a < adj.start[i + 1] && !e; a++) e = edge[adj.nbr[a]] != 0;
                if (!e) continue;
                V3 s = fill_[i] * 2.f;
                for (uint32_t a = adj.start[i]; a < adj.start[i + 1]; a++) s += fill_[adj.nbr[a]];
                o[i] = s / float(adj.start[i + 1] - adj.start[i] + 2);
            }
            fill_.swap(o);
        }
    }
    say("unseen areas filled");
}

V3 SurfaceColor::evaluate(int tri, float u, float v) const {
    const uint32_t* q = &m_->idx[size_t(tri) * 3];
    const float w[3] = {1 - u - v, u, v};
    V3 p{0, 0, 0}, n{0, 0, 0}, f{0, 0, 0};
    float ao = 0;
    int bestk = 0;
    for (int k = 0; k < 3; k++) {
        p += m_->pos[q[k]] * w[k];
        n += m_->nrm[q[k]] * w[k];
        f += fill_[q[k]] * w[k];
        ao += ao_[q[k]] * w[k];
        if (w[k] > w[bestk]) bestk = k;
    }
    n = normalize(n);
    V3 c{0, 0, 0};
    float tot = 0, sum = 0;
    for (const View& vw : views_) {
        float s = vw.weight[q[0]] * w[0] + vw.weight[q[1]] * w[1] + vw.weight[q[2]] * w[2];
        if (s <= 0.002f) continue;
        V3 r = vw.fit.cam.project(p);
        V2 d = vw.fit.warp.at(r.x, r.y);
        c += vw.lin.sample(r.x + d.x, r.y + d.y).xyz() / shading(vw, n, ao) * (s * vw.share);
        tot += s;
        sum += s * vw.share;
    }
    float a = smoothstep(0.05f, 0.55f, tot);
    if (sum > 0) c = c / sum;
    if (a < 0.999f) {
        V3 g = f * detailAt(detail_[size_t(regions_[label_[q[bestk]]].material)], p, n);
        c = lerp(g, c, a);
    }
    return {saturate(c.x), saturate(c.y), saturate(c.z)};
}
RegionId SurfaceColor::regionAt(int tri, float u, float v) const {
    const uint32_t* q = &m_->idx[size_t(tri) * 3];
    float w0 = 1 - u - v;
    return label_[w0 >= u && w0 >= v ? q[0] : u >= v ? q[1] : q[2]];
}
float SurfaceColor::occlusionAt(int tri, float u, float v) const {
    const uint32_t* q = &m_->idx[size_t(tri) * 3];
    return ao_[q[0]] * (1 - u - v) + ao_[q[1]] * u + ao_[q[2]] * v;
}
std::vector<V3> SurfaceColor::vertexColors() const {
    std::vector<V3> c(m_->pos.size());
    std::vector<uint8_t> done(c.size(), 0);
    for (size_t t = 0; t < m_->idx.size(); t += 3) {
        const float bu[3] = {0, 1, 0}, bv[3] = {0, 0, 1};
        for (int k = 0; k < 3; k++) {
            uint32_t v = m_->idx[t + size_t(k)];
            if (done[v]) continue;
            done[v] = 1;
            c[v] = evaluate(int(t / 3), bu[k], bv[k]);
        }
    }
    return c;
}
std::vector<V3> SurfaceColor::vertexRegions() const {
    auto pal = [](uint32_t k) { return srgbToLinear(V3{0.15f + 0.85f * rnd(k, 5), 0.15f + 0.85f * rnd(k, 6), 0.15f + 0.85f * rnd(k, 7)}); };
    std::vector<V3> c(label_.size());
    for (size_t i = 0; i < c.size(); i++) c[i] = pal(label_[i]);
    return c;
}

} // namespace mk
