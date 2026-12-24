#include "mk/bvh.hpp"
#include "mk/parallel.hpp"
#include <algorithm>
#include <atomic>
#include <functional>

namespace mk {

// Barycentric region walk after Ericson, "Real-Time Collision Detection" (2005), section 5.1.5.
V3 closestPointOnTriangle(V3 p, V3 a, V3 b, V3 c, float& u, float& v) {
    V3 ab = b - a, ac = c - a, ap = p - a;
    float d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) { u = 0; v = 0; return a; }
    V3 bp = p - b;
    float d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) { u = 1; v = 0; return b; }
    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { u = d1 / (d1 - d3); v = 0; return a + ab * u; }
    V3 cp = p - c;
    float d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) { u = 0; v = 1; return c; }
    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) { u = 0; v = d2 / (d2 - d6); return a + ac * v; }
    float va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
        v = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        u = 1 - v;
        return b + (c - b) * v;
    }
    float s = va + vb + vc;
    if (s == 0) { u = v = 0; return a; }
    u = vb / s;
    v = vc / s;
    return a + ab * u + ac * v;
}

void Bvh::build(const Mesh& m) {
    size_t n = m.triangleCount();
    tris_.assign(n, {});
    nodes_.assign(std::max<size_t>(1, 2 * n), {});
    depth_ = 0;
    if (!n) return;
    struct Ref { V3 lo, hi, c; uint32_t id; };
    std::vector<Ref> refs(n);
    parallelFor(n, 65536, [&](size_t b, size_t e, int) {
        for (size_t t = b; t < e; t++) {
            V3 a = m.pos[m.idx[t * 3]], p = m.pos[m.idx[t * 3 + 1]], c = m.pos[m.idx[t * 3 + 2]];
            refs[t].lo = vmin(a, vmin(p, c));
            refs[t].hi = vmax(a, vmax(p, c));
            refs[t].c = (refs[t].lo + refs[t].hi) * 0.5f;
            refs[t].id = uint32_t(t);
        }
    });
    struct Job { uint32_t node, b, e; int depth; };
    // The cheapest cut may peel off a few triangles per level. From this depth on ranges are halved,
    // which needs at most 30 more levels for 2^32 triangles in leaves of four.
    constexpr int kHalveFrom = kMaxDepth - 32;
    std::atomic<int> deepest{0};
    // Splits one range; returns false when it became a leaf. Layout: left child follows its
    // parent, right child starts after 2*leftCount-1 slots, so subtrees never collide.
    auto split = [&](Job j, Job& l, Job& r) {
        Node& nd = nodes_[j.node];
        for (int d = deepest; d < j.depth && !deepest.compare_exchange_weak(d, j.depth);) {}
        V3 lo{1e30f, 1e30f, 1e30f}, hi = -lo, cl = lo, ch = hi;
        for (uint32_t i = j.b; i < j.e; i++) {
            lo = vmin(lo, refs[i].lo); hi = vmax(hi, refs[i].hi);
            cl = vmin(cl, refs[i].c); ch = vmax(ch, refs[i].c);
        }
        nd.lo = lo; nd.hi = hi;
        uint32_t cnt = j.e - j.b;
        V3 ext = ch - cl;
        int ax = ext.x > ext.y ? (ext.x > ext.z ? 0 : 2) : (ext.y > ext.z ? 1 : 2);
        if (cnt <= 4) { nd.a = j.b; nd.n = cnt; return false; }
        uint32_t mid = j.b + cnt / 2;
        if (j.depth >= kHalveFrom) {
            std::nth_element(refs.begin() + j.b, refs.begin() + mid, refs.begin() + j.e, [&](const Ref& p, const Ref& q) { return p.c[ax] != q.c[ax] ? p.c[ax] < q.c[ax] : p.id < q.id; });
        } else if (ext[ax] > 0) {
            constexpr int B = 16;
            struct Bin { V3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f}; uint32_t n = 0; } bin[B];
            float s = B / ext[ax] * 0.9999f;
            auto binOf = [&](const Ref& q) { return std::clamp(int((q.c[ax] - cl[ax]) * s), 0, B - 1); };
            for (uint32_t i = j.b; i < j.e; i++) {
                Bin& q = bin[binOf(refs[i])];
                q.lo = vmin(q.lo, refs[i].lo); q.hi = vmax(q.hi, refs[i].hi); q.n++;
            }
            auto area = [](V3 a, V3 b) { V3 d = b - a; return d.x * d.y + d.y * d.z + d.z * d.x; };
            float ra[B]; uint32_t rn[B];
            Bin acc;
            for (int i = B - 1; i > 0; i--) {
                acc.lo = vmin(acc.lo, bin[i].lo); acc.hi = vmax(acc.hi, bin[i].hi); acc.n += bin[i].n;
                ra[i] = acc.n ? area(acc.lo, acc.hi) : 0; rn[i] = acc.n;
            }
            acc = Bin();
            float best = 1e38f; int bi = -1;
            for (int i = 0; i + 1 < B; i++) {
                acc.lo = vmin(acc.lo, bin[i].lo); acc.hi = vmax(acc.hi, bin[i].hi); acc.n += bin[i].n;
                if (!acc.n || !rn[i + 1]) continue;
                float c = area(acc.lo, acc.hi) * float(acc.n) + ra[i + 1] * float(rn[i + 1]);
                if (c < best) { best = c; bi = i; }
            }
            if (bi >= 0) {
                auto it = std::partition(refs.begin() + j.b, refs.begin() + j.e, [&](const Ref& q) { return binOf(q) <= bi; });
                mid = uint32_t(it - refs.begin());
            }
            if (mid == j.b || mid == j.e) mid = j.b + cnt / 2;
        }
        uint32_t right = j.node + 2 * (mid - j.b);
        nd.n = 0; nd.a = right;
        l = {j.node + 1, j.b, mid, j.depth + 1};
        r = {right, mid, j.e, j.depth + 1};
        return true;
    };
    std::vector<Job> jobs{{0, 0, uint32_t(n), 1}};
    while (!jobs.empty() && jobs.size() < 64) {
        size_t big = 0;
        for (size_t i = 1; i < jobs.size(); i++)
            if (jobs[i].e - jobs[i].b > jobs[big].e - jobs[big].b) big = i;
        Job j = jobs[big], l, r;
        jobs[big] = jobs.back();
        jobs.pop_back();
        if (split(j, l, r)) { jobs.push_back(l); jobs.push_back(r); }
        else if (jobs.empty()) break;
    }
    parallelFor(jobs.size(), 1, [&](size_t b, size_t e, int) {
        for (size_t i = b; i < e; i++) {
            std::vector<Job> st{jobs[i]};
            while (!st.empty()) {
                Job j = st.back(), l, r;
                st.pop_back();
                if (split(j, l, r)) { st.push_back(r); st.push_back(l); }
            }
        }
    });
    depth_ = deepest;
    parallelFor(n, 65536, [&](size_t b, size_t e, int) {
        for (size_t i = b; i < e; i++) {
            uint32_t t = refs[i].id;
            V3 a = m.pos[m.idx[size_t(t) * 3]];
            tris_[i] = {a, m.pos[m.idx[size_t(t) * 3 + 1]] - a, m.pos[m.idx[size_t(t) * 3 + 2]] - a, int(t)};
        }
    });
}

static inline float boxDist2(V3 p, V3 lo, V3 hi) {
    float dx = std::max(std::max(lo.x - p.x, 0.f), p.x - hi.x);
    float dy = std::max(std::max(lo.y - p.y, 0.f), p.y - hi.y);
    float dz = std::max(std::max(lo.z - p.z, 0.f), p.z - hi.z);
    return dx * dx + dy * dy + dz * dz;
}

ClosestHit Bvh::closest(V3 p, float maxDist) const {
    ClosestHit h;
    if (tris_.empty()) return h;
    h.dist2 = maxDist * maxDist;
    struct E { uint32_t n; float d; } st[kMaxDepth + 1]; // one waiting sibling per level
    int sp = 0;
    st[sp++] = {0, boxDist2(p, nodes_[0].lo, nodes_[0].hi)};
    while (sp) {
        E e = st[--sp];
        if (e.d >= h.dist2) continue;
        const Node& nd = nodes_[e.n];
        if (nd.n) {
            for (uint32_t i = nd.a; i < nd.a + nd.n; i++) {
                const Tri& t = tris_[i];
                float u, v;
                V3 q = closestPointOnTriangle(p, t.a, t.a + t.e1, t.a + t.e2, u, v);
                float d = length2(p - q);
                if (d < h.dist2) { h.dist2 = d; h.tri = t.id; h.u = u; h.v = v; h.point = q; }
            }
            continue;
        }
        uint32_t l = e.n + 1, r = nd.a;
        float dl = boxDist2(p, nodes_[l].lo, nodes_[l].hi), dr = boxDist2(p, nodes_[r].lo, nodes_[r].hi);
        if (dl > dr) { std::swap(l, r); std::swap(dl, dr); }
        if (dr < h.dist2) st[sp++] = {r, dr};
        if (dl < h.dist2) st[sp++] = {l, dl};
    }
    return h;
}

static inline bool boxHit(V3 o, V3 inv, V3 lo, V3 hi, float tmin, float tmax, float& tn) {
    float a = (lo.x - o.x) * inv.x, b = (hi.x - o.x) * inv.x;
    float t0 = std::min(a, b), t1 = std::max(a, b);
    a = (lo.y - o.y) * inv.y; b = (hi.y - o.y) * inv.y;
    t0 = std::max(t0, std::min(a, b)); t1 = std::min(t1, std::max(a, b));
    a = (lo.z - o.z) * inv.z; b = (hi.z - o.z) * inv.z;
    t0 = std::max(t0, std::min(a, b)); t1 = std::min(t1, std::max(a, b));
    tn = t0;
    return t1 * 1.0000004f >= std::max(t0, tmin) && t0 < tmax;
}
static inline V3 safeInv(V3 d) {
    auto f = [](float x) { return 1.f / (std::fabs(x) < 1e-12f ? (x < 0 ? -1e-12f : 1e-12f) : x); };
    return {f(d.x), f(d.y), f(d.z)};
}

template <bool Any, class Nodes, class Tris>
static bool trace(const Nodes& nodes, const Tris& tris, V3 o, V3 d, float tmin, RayHit& h) {
    if (tris.empty()) return false;
    V3 inv = safeInv(d);
    uint32_t st[Bvh::kMaxDepth + 1];
    int sp = 0;
    st[sp++] = 0;
    bool hit = false;
    float tn;
    while (sp) {
        const auto& nd = nodes[st[--sp]];
        if (!boxHit(o, inv, nd.lo, nd.hi, tmin, h.t, tn)) continue;
        if (nd.n) {
            for (uint32_t i = nd.a; i < nd.a + nd.n; i++) {
                // Moeller-Trumbore intersection (1997).
                const auto& t = tris[i];
                V3 pv = cross(d, t.e2);
                float det = dot(t.e1, pv);
                if (det == 0) continue;
                float id = 1 / det;
                V3 tv = o - t.a;
                float u = dot(tv, pv) * id;
                if (u < 0 || u > 1) continue;
                V3 qv = cross(tv, t.e1);
                float v = dot(d, qv) * id;
                if (v < 0 || u + v > 1) continue;
                float tt = dot(t.e2, qv) * id;
                if (tt > tmin && tt < h.t) {
                    h = {t.id, tt, u, v};
                    hit = true;
                    if (Any) return true;
                }
            }
            continue;
        }
        uint32_t l = uint32_t(&nd - nodes.data()) + 1, r = nd.a;
        float tl, tr;
        bool hl = boxHit(o, inv, nodes[l].lo, nodes[l].hi, tmin, h.t, tl), hr = boxHit(o, inv, nodes[r].lo, nodes[r].hi, tmin, h.t, tr);
        if (hl && hr) {
            if (tl > tr) std::swap(l, r);
            st[sp++] = r;
            st[sp++] = l;
        } else if (hl) st[sp++] = l;
        else if (hr) st[sp++] = r;
    }
    return hit;
}

RayHit Bvh::raycast(V3 o, V3 d, float tmin, float tmax) const {
    RayHit h;
    h.t = tmax;
    trace<false>(nodes_, tris_, o, d, tmin, h);
    return h;
}
bool Bvh::occluded(V3 o, V3 d, float tmin, float tmax) const {
    RayHit h;
    h.t = tmax;
    return trace<true>(nodes_, tris_, o, d, tmin, h);
}

} // namespace mk
