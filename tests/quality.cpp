// Measures how well a model matches the one it was made from, where it can be seen from outside.
// usage: mk_quality truth.glb result.glb [samples]
// Points are spread evenly over the truth. Reported are the distance to the result (% of the longest
// side) and the angle between the two surfaces, for all points and for those next to a sharp edge, and
// where both have colours the share of points whose hue is clearly another one (CIELAB a*b* more than 15 off at the same brightness).
#include "mk/bvh.hpp"
#include "mk/glb.hpp"
#include "mk/parallel.hpp"
#include "mk/render.hpp"
#include <cstdio>
#include <cstdlib>
#include <random>

using namespace mk;

static void line(const char* name, std::vector<float> d, std::vector<float> a) {
    if (d.empty()) { std::printf("%-12s no points\n", name); return; }
    std::sort(d.begin(), d.end());
    std::sort(a.begin(), a.end());
    double md = 0, ma = 0;
    for (float f : d) md += double(f) / double(d.size());
    for (float f : a) ma += double(f) / double(a.size());
    auto q = [](const std::vector<float>& v, double p) { return double(v[size_t(double(v.size() - 1) * p)]); };
    std::printf("%-12s %7zu points  distance %% mean %.4f p95 %.4f p99 %.4f max %.4f  angle mean %.2f p95 %.2f\n", name, d.size(), md, q(d, .95), q(d, .99), d.back(), ma, q(a, .95));
}

int main(int argc, char** argv) try {
    if (argc < 3) { std::printf("usage: mk_quality truth.glb result.glb [samples]\n"); return 2; }
    const Model tm = loadGlb(argv[1]), rm = loadGlb(argv[2]);
    const Mesh &t = tm.mesh, &r = rm.mesh;
    const bool coloured = (!t.col.empty() || tm.material.baseColorTex.w) && (!r.col.empty() || rm.material.baseColorTex.w);
    const size_t n = argc > 3 ? size_t(std::atoll(argv[3])) : 200000;
    const Bounds b = boundsOf(t);
    const float side = std::max({b.size().x, b.size().y, b.size().z});
    std::vector<double> sum{0};
    std::vector<V3> fn;
    for (size_t i = 0; i < t.idx.size(); i += 3) {
        const V3 c = cross(t.pos[t.idx[i + 1]] - t.pos[t.idx[i]], t.pos[t.idx[i + 2]] - t.pos[t.idx[i]]);
        sum.push_back(sum.back() + length(c));
        fn.push_back(normalize(c));
    }
    std::vector<uint32_t> weld;
    {
        Mesh p;
        p.pos = t.pos;
        weldPositions(p, &weld);
    }
    std::vector<V3> spot(t.pos.size());
    for (size_t i = 0; i < weld.size(); i++) spot[weld[i]] = t.pos[i];
    // Triangles along edges sharper than 30 degrees.
    Mesh edges;
    {
        std::vector<std::pair<uint64_t, uint32_t>> e;
        for (size_t i = 0; i < t.idx.size(); i++) {
            const uint64_t p = weld[t.idx[i]], q = weld[t.idx[i / 3 * 3 + (i + 1) % 3]];
            e.push_back({p < q ? p << 32 | q : q << 32 | p, uint32_t(i / 3)});
        }
        std::sort(e.begin(), e.end());
        for (size_t i = 0; i + 1 < e.size(); i++)
            if (e[i].first == e[i + 1].first && dot(fn[e[i].second], fn[e[i + 1].second]) < 0.866f) {
                const uint32_t o = uint32_t(edges.pos.size());
                edges.pos.push_back(spot[size_t(e[i].first >> 32)]);
                edges.pos.push_back(spot[size_t(e[i].first & 0xffffffffu)]);
                edges.idx.insert(edges.idx.end(), {o, o + 1, o + 1});
            }
    }
    const Bvh bt(t), br(r), be = edges.idx.empty() ? Bvh() : Bvh(edges);
    std::vector<float> dist(n, -1), angle(n), edge(n, 1e30f), hue(n, 0);
    parallelFor(n, 512, [&](size_t s, size_t e, int) {
        for (size_t i = s; i < e; i++) {
            std::mt19937 rng(uint32_t(i * 7919 + 1));
            std::uniform_real_distribution<double> u(0, 1);
            const size_t k = std::min(fn.size() - 1, size_t(std::upper_bound(sum.begin(), sum.end(), (double(i) + u(rng)) / double(n) * sum.back()) - sum.begin()) - 1);
            float x = float(u(rng)), y = float(u(rng));
            if (x + y > 1) { x = 1 - x; y = 1 - y; }
            const V3 p = t.pos[t.idx[k * 3]] * (1 - x - y) + t.pos[t.idx[k * 3 + 1]] * x + t.pos[t.idx[k * 3 + 2]] * y;
            int open = 0;
            for (int j = 0; j < 24; j++) {
                V3 d{float(u(rng) * 2 - 1), float(u(rng) * 2 - 1), float(u(rng) * 2 - 1)};
                if (length2(d) > 1 || length2(d) < 0.01f) continue;
                if (dot(d, fn[k]) < 0) d = -d;
                open += !bt.occluded(p + fn[k] * (side * 1e-5f), normalize(d), 0, 1e30f);
            }
            if (open < 2) continue;
            const ClosestHit h = br.closest(p);
            const uint32_t* q = &r.idx[size_t(h.tri) * 3];
            const V3 m = normalize(cross(r.pos[q[1]] - r.pos[q[0]], r.pos[q[2]] - r.pos[q[0]]));
            dist[i] = std::sqrt(h.dist2) / side * 100;
            angle[i] = std::acos(std::min(1.f, std::max(-1.f, dot(m, fn[k])))) * 57.29578f;
            if (coloured) {
                // At the same brightness: light and shadow that stayed in the colour are another matter.
                auto even = [](V3 c) { return linearToLab(c * (0.2f / std::max(1e-4f, luminance(c)))); };
                const V3 x1 = even(surfaceAt(t, tm.material, k, x, y).albedo), x2 = even(surfaceAt(r, rm.material, size_t(h.tri), h.u, h.v).albedo);
                hue[i] = std::hypot(x1.y - x2.y, x1.z - x2.z);
            }
            if (!be.empty()) edge[i] = std::sqrt(be.closest(p).dist2) / side;
        }
    });
    std::vector<float> d, a, de, ae;
    for (size_t i = 0; i < n; i++) if (dist[i] >= 0) {
        d.push_back(dist[i]);
        a.push_back(angle[i]);
        if (edge[i] < 0.003f) { de.push_back(dist[i]); ae.push_back(angle[i]); }
    }
    line("visible", d, a);
    line("near edges", de, ae);
    if (coloured) {
        size_t wrong = 0;
        for (size_t i = 0; i < n; i++) wrong += dist[i] >= 0 && hue[i] > 15;
        std::printf("colour       %.1f %% of the visible surface has another hue\n", 100.0 * double(wrong) / double(d.size()));
    }
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
}
