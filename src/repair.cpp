#include "mk/repair.hpp"
#include "grid.hpp"
#include "mk/bvh.hpp"
#include "mk/parallel.hpp"
#include "mk/shapes.hpp"
#include <chrono>
#include <cstdio>
#include <numeric>
#include <stdexcept>
#include <unordered_map>

namespace mk {
namespace {

using Bytes = std::vector<uint8_t>;

// For every grid edge (lower node, axis) the first and last intersection, 0 = none,
// otherwise 1 + 254 * position along the edge.
struct Crossings {
    Bytes lo[3], hi[3];
};

void intersectGrid(const Mesh& m, const Grid& g, Crossings& c) {
    for (int a = 0; a < 3; a++) {
        c.lo[a].assign(g.size(), 0);
        c.hi[a].assign(g.size(), 0);
    }
    const int slab = 8;
    int slabs = (g.nz + slab - 1) / slab;
    std::vector<std::vector<uint32_t>> bins(static_cast<size_t>(slabs));
    for (size_t t = 0; t < m.triangleCount(); t++) {
        float z0 = 1e30f, z1 = -1e30f;
        for (int k = 0; k < 3; k++) {
            float z = (m.pos[m.idx[t * 3 + size_t(k)]].z - g.org.z) / g.h;
            z0 = std::min(z0, z);
            z1 = std::max(z1, z);
        }
        int s0 = std::clamp((int(std::floor(z0)) - 1) / slab, 0, slabs - 1), s1 = std::clamp((int(std::floor(z1)) + 1) / slab, 0, slabs - 1);
        for (int s = s0; s <= s1; s++) bins[size_t(s)].push_back(uint32_t(t));
    }
    // Vertices are snapped to odd multiples of 1/2048 voxel, grid lines sit on even ones,
    // so a vertex never lies on a line; shared edges are resolved by a fill rule.
    constexpr int64_t S = 2048;
    auto snap = [&](float v) { return int64_t(std::floor(double(v) * double(S) / 2)) * 2 + 1; };
    parallelFor(size_t(slabs), 1, [&](size_t b, size_t e, int) {
        for (size_t s = b; s < e; s++) {
            int zb = int(s) * slab, ze = std::min(g.nz, zb + slab);
            for (uint32_t t : bins[s]) {
                int64_t q[3][3];
                double f[3][3];
                for (int k = 0; k < 3; k++) {
                    V3 p = (m.pos[m.idx[size_t(t) * 3 + size_t(k)]] - g.org) / g.h;
                    for (int a = 0; a < 3; a++) {
                        q[k][a] = snap(p[a]);
                        f[k][a] = double(q[k][a]) / double(S);
                    }
                }
                for (int a = 0; a < 3; a++) {
                    int u = (a + 1) % 3, v = (a + 2) % 3;
                    int i0 = 0, i1 = 1, i2 = 2;
                    int64_t area = (q[1][u] - q[0][u]) * (q[2][v] - q[0][v]) - (q[2][u] - q[0][u]) * (q[1][v] - q[0][v]);
                    if (area == 0) continue;
                    if (area < 0) { std::swap(i1, i2); area = -area; }
                    const int64_t* P[3] = {q[i0], q[i1], q[i2]};
                    const double* F[3] = {f[i0], f[i1], f[i2]};
                    auto lineLo = [&](int ax) { return int(std::floor(double(std::min({P[0][ax], P[1][ax], P[2][ax]})) / double(S))) + 1; };
                    auto lineHi = [&](int ax) { return int(std::floor(double(std::max({P[0][ax], P[1][ax], P[2][ax]})) / double(S))); };
                    int u0 = std::max(0, lineLo(u)), u1 = std::min(g.dim(u) - 1, lineHi(u));
                    int v0 = std::max(0, lineLo(v)), v1 = std::min(g.dim(v) - 1, lineHi(v));
                    if (u == 2) { u0 = std::max(u0, zb); u1 = std::min(u1, ze - 1); }
                    if (v == 2) { v0 = std::max(v0, zb); v1 = std::min(v1, ze - 1); }
                    for (int iv = v0; iv <= v1; iv++)
                        for (int iu = u0; iu <= u1; iu++) {
                            int64_t w[3];
                            bool in = true;
                            for (int k = 0; k < 3 && in; k++) {
                                const int64_t *A = P[(k + 1) % 3], *B = P[(k + 2) % 3];
                                int64_t du = B[u] - A[u], dv = B[v] - A[v];
                                w[k] = du * (int64_t(iv) * S - A[v]) - dv * (int64_t(iu) * S - A[u]);
                                in = w[k] > 0 || (w[k] == 0 && (dv < 0 || (dv == 0 && du > 0)));
                            }
                            if (!in) continue;
                            double pos = (double(w[0]) * F[0][a] + double(w[1]) * F[1][a] + double(w[2]) * F[2][a]) / double(area);
                            int n = int(std::floor(pos));
                            if (n < 0 || n >= g.dim(a) - 1) continue;
                            int c3[3];
                            c3[a] = n; c3[u] = iu; c3[v] = iv;
                            if (c3[2] < zb || c3[2] >= ze) continue;
                            uint8_t code = uint8_t(1 + std::min(254, int((pos - n) * 254 + 0.5)));
                            size_t id = g.at(c3[0], c3[1], c3[2]);
                            uint8_t &l = c.lo[a][id], &h = c.hi[a][id];
                            if (!l || code < l) l = code;
                            if (code > h) h = code;
                        }
                }
            }
        }
    });
}

// Calls f(neighbour, crossed) for the six neighbours of a node.
template <class F> inline void forNeighbors(const Grid& g, size_t n, F f) {
    size_t sx = 1, sy = size_t(g.nx), sz = sy * size_t(g.ny);
    size_t x = n % sy, y = n / sy % size_t(g.ny), z = n / sz;
    if (x > 0) f(n - sx, n - sx, 0);
    if (x + 1 < size_t(g.nx)) f(n + sx, n, 0);
    if (y > 0) f(n - sy, n - sy, 1);
    if (y + 1 < size_t(g.ny)) f(n + sy, n, 1);
    if (z > 0) f(n - sz, n - sz, 2);
    if (z + 1 < size_t(g.nz)) f(n + sz, n, 2);
}

inline bool onBorder(const Grid& g, size_t n) {
    size_t sy = size_t(g.nx), sz = sy * size_t(g.ny);
    size_t x = n % sy, y = n / sy % size_t(g.ny), z = n / sz;
    return x == 0 || y == 0 || z == 0 || x + 1 == size_t(g.nx) || y + 1 == size_t(g.ny) || z + 1 == size_t(g.nz);
}

// Labels 6-connected components of nodes with in(i); returns sizes, ids start at 1.
template <class In> std::vector<size_t> components(const Grid& g, In in, std::vector<uint32_t>& id) {
    id.assign(g.size(), 0);
    std::vector<size_t> sizes{0};
    std::vector<size_t> st;
    for (size_t i = 0; i < g.size(); i++) {
        if (id[i] || !in(i)) continue;
        uint32_t c = uint32_t(sizes.size());
        size_t cnt = 0;
        id[i] = c;
        st.push_back(i);
        while (!st.empty()) {
            size_t n = st.back();
            st.pop_back();
            cnt++;
            forNeighbors(g, n, [&](size_t q, size_t, int) {
                if (!id[q] && in(q)) {
                    id[q] = c;
                    st.push_back(q);
                }
            });
        }
        sizes.push_back(cnt);
    }
    return sizes;
}

// Marks everything outside that cannot be reached from the border as inside.
void fillPockets(const Grid& g, Bytes& inside) {
    Bytes seen(g.size(), 0);
    std::vector<size_t> st{0};
    seen[0] = 1;
    while (!st.empty()) {
        size_t n = st.back();
        st.pop_back();
        forNeighbors(g, n, [&](size_t q, size_t, int) {
            if (!seen[q] && !inside[q]) { seen[q] = 1; st.push_back(q); }
        });
    }
    parallelFor(g.size(), 1 << 20, [&](size_t b, size_t e, int) {
        for (size_t i = b; i < e; i++) inside[i] = !seen[i];
    });
}

// Flips outside nodes until no 2x2 face or 2x2x2 block touches itself only diagonally
// ("well-composed" sets, Latecki et al. 1995): the dual surface is then a 2-manifold.
// With `near` only blocks that hold one of its nodes change, and the new nodes join it.
size_t makeWellComposed(const Grid& g, Bytes& in, Bytes* near = nullptr) {
    size_t total = 0;
    for (int pass = 0; pass < 64; pass++) {
        constexpr size_t kSlab = 4;
        std::vector<std::vector<size_t>> bad(size_t(g.nz) / kSlab + 1); // per slab: the thread count may change at any time
        size_t sy = size_t(g.nx), sz = sy * size_t(g.ny);
        parallelFor(size_t(g.nz - 1), kSlab, [&](size_t b, size_t e, int) {
            for (size_t z = b; z < e; z++)
                for (size_t y = 0; y + 1 < size_t(g.ny); y++) {
                    size_t r = z * sz + y * sy;
                    for (size_t x = 0; x + 1 < size_t(g.nx); x++) {
                        size_t n = r + x;
                        uint32_t m = in[n] | in[n + 1] << 1 | in[n + sy] << 2 | in[n + sy + 1] << 3 | in[n + sz] << 4 | in[n + sz + 1] << 5 | in[n + sz + sy] << 6 | in[n + sz + sy + 1] << 7;
                        if (m == 0 || m == 255) continue;
                        if (near) {
                            const Bytes& q = *near;
                            if (!(q[n] | q[n + 1] | q[n + sy] | q[n + sy + 1] | q[n + sz] | q[n + sz + 1] | q[n + sz + sy] | q[n + sz + sy + 1])) continue;
                        }
                        bool amb = false;
                        static const int face[6][4] = {{0, 1, 2, 3}, {4, 5, 6, 7}, {0, 1, 4, 5}, {2, 3, 6, 7}, {0, 2, 4, 6}, {1, 3, 5, 7}};
                        for (auto& f : face) {
                            int a = m >> f[0] & 1, c = m >> f[1] & 1, d = m >> f[2] & 1, h = m >> f[3] & 1;
                            amb |= a == h && c == d && a != c;
                        }
                        for (int k = 0; k < 4; k++) {
                            uint32_t pair = 1u << k | 1u << (7 - k);
                            amb |= m == pair || m == (255u ^ pair);
                        }
                        if (amb) bad[b / kSlab].push_back(n);
                    }
                }
        });
        // Every flip influences the next choice, so the order must not depend on the threads.
        std::vector<size_t> order;
        for (auto& v : bad) order.insert(order.end(), v.begin(), v.end());
        std::sort(order.begin(), order.end());
        size_t fixed = 0;
        for (size_t n : order) {
            size_t best = ~size_t(0);
            int bs = -1;
            for (int k = 0; k < 8; k++) {
                size_t q = n + (k & 1) + (k >> 1 & 1) * sy + (k >> 2 & 1) * sz;
                if (in[q]) continue;
                int s = 0;
                forNeighbors(g, q, [&](size_t o, size_t, int) { s += in[o]; });
                if (s > bs) { bs = s; best = q; }
            }
            if (best != ~size_t(0)) {
                in[best] = 1;
                if (near) (*near)[best] = 1;
                fixed++;
            }
        }
        total += fixed;
        if (!fixed) break;
    }
    return total;
}

// Input faces may be wound the wrong way round, all of them or some patches. Patches of
// consistently wound triangles are turned when open space lies right behind most of their area.
// `bvh` holds the same triangles in any winding.
void orientOutwards(Mesh& m, const Bvh& bvh, const Grid& g, const Bytes& inside) {
    const size_t nt = m.triangleCount();
    std::vector<int8_t> vote(nt, 0); // 1: faces outwards, -1: turned
    auto at = [&](V3 p) { // 1 inside, 0 outside
        V3 o = (p - g.org) / g.h;
        int x = int(o.x + 0.5f), y = int(o.y + 0.5f), z = int(o.z + 0.5f);
        return x >= 0 && y >= 0 && z >= 0 && x < g.nx && y < g.ny && z < g.nz && inside[g.at(x, y, z)];
    };
    auto corner = [&](size_t t, int k) { return m.pos[m.idx[t * 3 + size_t(k)]]; };
    parallelFor(nt, 4096, [&](size_t b, size_t e, int) {
        for (size_t t = b; t < e; t++) {
            V3 p = corner(t, 0), q = corner(t, 1), r = corner(t, 2), c = (p + q + r) / 3.f;
            V3 n = normalize(cross(q - p, r - p)) * (1.5f * g.h);
            bool front = at(c + n), back = at(c - n);
            if (front != back) vote[t] = front ? -1 : 1;
        }
    });
    if (std::find(vote.begin(), vote.end(), int8_t(-1)) == vote.end()) return;
    // Patches: triangles joined by edges that exactly two of them share in opposite directions.
    std::vector<std::pair<uint64_t, uint32_t>> edges;
    edges.reserve(nt * 3);
    for (size_t t = 0; t < nt; t++)
        for (size_t k = 0; k < 3; k++) {
            uint64_t a = m.idx[t * 3 + k], b = m.idx[t * 3 + (k + 1) % 3];
            edges.push_back({(a < b ? a << 32 | b : b << 32 | a), uint32_t(t * 2 + (a < b))});
        }
    std::sort(edges.begin(), edges.end());
    std::vector<uint32_t> up(nt);
    std::iota(up.begin(), up.end(), 0u);
    auto root = [&](uint32_t t) {
        while (up[t] != t) t = up[t] = up[up[t]];
        return t;
    };
    for (size_t i = 0; i < edges.size();) {
        size_t j = i;
        while (j < edges.size() && edges[j].first == edges[i].first) j++;
        if (j - i == 2 && (edges[i].second & 1) != (edges[i + 1].second & 1)) up[root(edges[i].second / 2)] = root(edges[i + 1].second / 2);
        i = j;
    }
    // The inner side of a thin wall looks turned as well, but another patch lies between it and
    // the open space: only patches that are themselves next to that space count.
    parallelFor(nt, 1024, [&](size_t b, size_t e, int) {
        for (size_t t = b; t < e; t++) {
            if (vote[t] >= 0) continue;
            V3 p = corner(t, 0), q = corner(t, 1), r = corner(t, 2), c = (p + q + r) / 3.f;
            int s = bvh.closest(c - normalize(cross(q - p, r - p)) * (1.5f * g.h)).tri;
            uint32_t a = uint32_t(t), o = uint32_t(std::max(s, 0));
            while (up[a] != a) a = up[a]; // read only while the threads run
            while (up[o] != o) o = up[o];
            if (s < 0 || a != o) vote[t] = 0;
        }
    });
    std::vector<double> sum(nt, 0);
    for (size_t t = 0; t < nt; t++)
        if (vote[t]) sum[root(uint32_t(t))] += double(vote[t]) * length(cross(corner(t, 1) - corner(t, 0), corner(t, 2) - corner(t, 0)));
    for (size_t t = 0; t < nt; t++) if (sum[root(uint32_t(t))] < 0) std::swap(m.idx[t * 3 + 1], m.idx[t * 3 + 2]);
}

// Eigenvectors of a symmetric 3x3 matrix (Jacobi rotations).
void eigen3(double a[3][3], double v[3][3]) {
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) v[i][j] = i == j;
    for (int sweep = 0; sweep < 12; sweep++)
        for (int p = 0; p < 2; p++)
            for (int q = p + 1; q < 3; q++) {
                if (std::fabs(a[p][q]) < 1e-15) continue;
                const double th = (a[q][q] - a[p][p]) / (2 * a[p][q]), t = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1)), c = 1 / std::sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < 3; k++) { const double x = a[k][p], y = a[k][q]; a[k][p] = c * x - s * y; a[k][q] = s * x + c * y; }
                for (int k = 0; k < 3; k++) { const double x = a[p][k], y = a[q][k]; a[p][k] = c * x - s * y; a[q][k] = s * x + c * y; }
                for (int k = 0; k < 3; k++) { const double x = v[k][p], y = v[k][q]; v[k][p] = c * x - s * y; v[k][q] = s * x + c * y; }
            }
}

// Edge or corner of the input inside one cell: the point closest to the tangent planes at the places
// where the cell's edges cross the surface (Ju et al. 2002). Coordinates are in cells, `at` are the crossings.
// Returns false when the surface is flat or round there, or when the point would not lie on the input.
bool cellFeature(const Mesh& src, const Bvh& bvh, V3 corner, float h, const V3* at, int n, V3& out) {
    V3 mid{0, 0, 0};
    for (int i = 0; i < n; i++) mid += at[i] / float(n);
    V3 nrm[12];
    for (int i = 0; i < n; i++) {
        const ClosestHit c = bvh.closest(corner + at[i] * h, h * 0.25f);
        if (c.tri < 0) return false;
        const uint32_t* q = &src.idx[size_t(c.tri) * 3];
        nrm[i] = normalize(cross(src.pos[q[1]] - src.pos[q[0]], src.pos[q[2]] - src.pos[q[0]]));
        if (i) continue;
        bool flat = true; // the other crossings on the plane of the first one: nothing more to look up
        for (int k = 1; k < n; k++) flat &= std::fabs(dot(nrm[0], at[k] - at[0])) < 0.01f;
        if (flat) return false;
    }
    float least = 1;
    for (int i = 0; i < n; i++) for (int j = 0; j < i; j++) least = std::min(least, std::fabs(dot(nrm[i], nrm[j])));
    if (least > 0.87f) return false; // less than 30 degrees
    double a[3][3] = {}, v[3][3], b[3] = {};
    for (int i = 0; i < n; i++) {
        const double d = dot(nrm[i], at[i] - mid);
        for (int j = 0; j < 3; j++) {
            b[j] += double(nrm[i][j]) * d;
            for (int k = 0; k < 3; k++) a[j][k] += double(nrm[i][j]) * double(nrm[i][k]);
        }
    }
    eigen3(a, v);
    const double top = std::max({a[0][0], a[1][1], a[2][2]});
    V3 x = mid;
    for (int k = 0; k < 3; k++) {
        if (a[k][k] < 0.08 * top) continue; // along an edge: stay in the middle
        const double w = (v[0][k] * b[0] + v[1][k] * b[1] + v[2][k] * b[2]) / a[k][k];
        for (int j = 0; j < 3; j++) x[j] += float(w * v[j][k]);
    }
    for (int k = 0; k < 3; k++) if (!(x[k] > -0.25f && x[k] < 1.25f)) return false; // belongs to a neighbour
    if (!(bvh.closest(corner + x * h, h * 0.1f).dist2 < h * h * 0.0025f)) return false; // rounded: nothing is there
    out = x;
    return true;
}

double seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

} // namespace

void denoise(Mesh& m, int iterations, double sigmaN, double maxMove, const std::vector<uint8_t>* only) {
    // Normal filtering + vertex update in the spirit of Zheng et al. 2011 / Sun et al. 2007.
    size_t nt = m.triangleCount(), nv = m.pos.size();
    std::vector<uint32_t> start(nv + 1, 0), inc(m.idx.size());
    for (uint32_t i : m.idx) start[i + 1]++;
    for (size_t i = 1; i <= nv; i++) start[i] += start[i - 1];
    {
        std::vector<uint32_t> at(start.begin(), start.end() - 1);
        for (size_t i = 0; i < m.idx.size(); i++) inc[at[m.idx[i]]++] = uint32_t(i / 3);
    }
    std::vector<V3> ref = m.pos, fn(nt), fc(nt), gn(nt);
    std::vector<float> fa(nt);
    float is2 = float(1 / (2 * sigmaN * sigmaN));
    for (int it = 0; it < iterations; it++) {
        parallelFor(nt, 16384, [&](size_t b, size_t e, int) {
            for (size_t t = b; t < e; t++) {
                V3 p = m.pos[m.idx[t * 3]], q = m.pos[m.idx[t * 3 + 1]], r = m.pos[m.idx[t * 3 + 2]];
                V3 n = cross(q - p, r - p);
                fa[t] = length(n);
                fn[t] = normalize(n);
                fc[t] = (p + q + r) / 3.f;
            }
        });
        for (int k = 0; k < 3; k++) {
            parallelFor(nt, 8192, [&](size_t b, size_t e, int) {
                for (size_t t = b; t < e; t++) {
                    V3 s = fn[t] * fa[t];
                    for (int c = 0; c < 3; c++) {
                        uint32_t v = m.idx[t * 3 + size_t(c)];
                        for (uint32_t i = start[v]; i < start[v + 1]; i++) {
                            uint32_t o = inc[i];
                            V3 d = fn[o] - fn[t];
                            s += fn[o] * (fa[o] * std::exp(-dot(d, d) * is2));
                        }
                    }
                    gn[t] = normalize(s);
                }
            });
            fn.swap(gn);
        }
        for (int k = 0; k < 4; k++) {
            std::vector<V3> np(nv);
            parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
                for (size_t v = b; v < e; v++) {
                    np[v] = m.pos[v];
                    if ((only && !(*only)[v]) || start[v] == start[v + 1]) continue;
                    V3 d{0, 0, 0};
                    for (uint32_t i = start[v]; i < start[v + 1]; i++) {
                        uint32_t t = inc[i];
                        V3 c = (m.pos[m.idx[size_t(t) * 3]] + m.pos[m.idx[size_t(t) * 3 + 1]] + m.pos[m.idx[size_t(t) * 3 + 2]]) / 3.f;
                        d += fn[t] * dot(fn[t], c - m.pos[v]);
                    }
                    V3 p = m.pos[v] + d / float(start[v + 1] - start[v]);
                    V3 mv = p - ref[v];
                    float l = length(mv);
                    if (l > float(maxMove)) p = ref[v] + mv * (float(maxMove) / l);
                    np[v] = p;
                }
            });
            m.pos.swap(np);
        }
    }
}

Mesh repairMesh(const Mesh& input, const RepairOptions& opt, RepairReport* reportOut, std::vector<uint8_t>* generated) {
    double t0 = seconds();
    RepairReport rep;
    auto log = [&](const char* what) {
        if (opt.verbose) std::printf("  [%.1f s] %s\n", seconds() - t0, what);
    };
    auto share = [](double v) { return v >= 0 && v <= 0.5; };
    if (opt.resolution < 16 || opt.resolution > 4096) throw std::runtime_error("the grid resolution must be between 16 and 4096");
    if (!share(opt.holeRadius) || !share(opt.patchRadius) || !share(opt.vesselRadius) || !share(opt.flakeThickness)) throw std::runtime_error("hole, patch, vessel and flake sizes are fractions of the longest side between 0 and 0.5");
    Mesh src = weldPositions(input);
    rep.removedInputTriangles = dropNonFinite(src);
    if (src.idx.empty()) throw std::runtime_error("the input has no usable triangles");
    rep.before = analyzeTopology(input);
    Bounds bb = boundsOf(src);
    float side = std::max({bb.size().x, bb.size().y, bb.size().z});

    // --- drop tiny disconnected shells of the input
    {
        std::vector<int> comp;
        int nc = triangleComponents(src, comp);
        rep.inputComponents = size_t(nc);
        std::vector<double> area(static_cast<size_t>(nc), 0.0);
        std::vector<Bounds> cb(static_cast<size_t>(nc));
        double total = 0;
        for (size_t t = 0; t < comp.size(); t++) {
            V3 a = src.pos[src.idx[t * 3]], b = src.pos[src.idx[t * 3 + 1]], c = src.pos[src.idx[t * 3 + 2]];
            double ar = length(cross(b - a, c - a)) * 0.5;
            area[size_t(comp[t])] += ar;
            total += ar;
            cb[size_t(comp[t])].add(a);
            cb[size_t(comp[t])].add(b);
            cb[size_t(comp[t])].add(c);
        }
        std::vector<uint32_t> keep;
        std::vector<uint8_t> drop(static_cast<size_t>(nc), 0);
        if (!(total > 0)) throw std::runtime_error("the input has no surface area");
        // Crumbs are few. When the small pieces together make up a real part of the surface
        // (chain mail, leaves) they belong to the model, and the limit goes down.
        double limit = opt.soupComponent * total;
        for (int k = 0; k < 40; k++, limit /= 2) {
            double lost = 0;
            for (double a : area) if (a < limit) lost += a;
            if (lost <= 0.05 * total) break;
        }
        for (size_t i = 0; i < drop.size(); i++) drop[i] = area[i] < limit;
        for (uint8_t d : drop) rep.removedComponents += d;
        for (size_t t = 0; t < comp.size(); t++) {
            if (drop[size_t(comp[t])]) { rep.removedInputTriangles++; continue; }
            keep.insert(keep.end(), {src.idx[t * 3], src.idx[t * 3 + 1], src.idx[t * 3 + 2]});
        }
        src.idx = std::move(keep);
        compact(src);
        src.nrm.clear();
    }

    // --- grid
    Bounds sb = boundsOf(src);
    Grid g;
    g.h = side / float(opt.resolution);
    int R = std::max(2, int(std::lround(opt.holeRadius * opt.resolution)));
    int pad = R + 4;
    g.org = sb.lo - V3{1, 1, 1} * (g.h * float(pad)) + V3{0.137f, 0.211f, 0.173f} * g.h;
    auto dim = [&](float s) { return int(std::ceil(s / g.h)) + 2 * pad + 1; };
    g.nx = dim(sb.size().x);
    g.ny = dim(sb.size().y);
    g.nz = dim(sb.size().z);
    if (opt.verbose) std::printf("  grid %d x %d x %d, hole radius %d voxels\n", g.nx, g.ny, g.nz, R);
    Crossings cr;
    intersectGrid(src, g, cr);
    log("grid intersections");

    const size_t N = g.size();
    const size_t strideY = g.stride(1), strideZ = g.stride(2);
    auto touches = [&](size_t i) {
        if (cr.lo[0][i] || cr.lo[1][i] || cr.lo[2][i]) return true;
        return (i >= 1 && cr.lo[0][i - 1]) || (i >= strideY && cr.lo[1][i - strideY]) || (i >= strideZ && cr.lo[2][i - strideZ]);
    };

    // --- distance ordered flooding (Meyer 1994 style watershed on the distance to the surface)
    // Labels: 0 unreached, 1 open space, 2 enclosed cavity, 3 outside but narrower than the radius.
    auto flood = [&](int radius, Bytes& label) {
        label.assign(N, 0);
        auto d2 = distance2(g, radius, touches);
        const uint32_t core = uint32_t(radius * radius);
        std::vector<size_t> st{0};
        label[0] = 1; // the grid border is always further than `radius` away from the surface or treated as open
        while (!st.empty()) {
            size_t n = st.back();
            st.pop_back();
            forNeighbors(g, n, [&](size_t q, size_t, int) {
                if (!label[q] && (d2[q] >= core || onBorder(g, q))) { label[q] = 1; st.push_back(q); }
            });
        }
        std::vector<std::vector<size_t>> bucket(size_t(core) + 1);
        for (size_t i = 0; i < N; i++) {
            if (d2[i] >= core && !label[i]) label[i] = 2;
            if (!label[i]) continue;
            bool rim = false;
            forNeighbors(g, i, [&](size_t q, size_t, int) { rim |= d2[q] < core; });
            if (rim) bucket[core].push_back(i);
        }
        for (int lv = int(core); lv >= 0; lv--) {
            auto& b = bucket[size_t(lv)];
            for (size_t k = 0; k < b.size(); k++) { // grows while iterating
                size_t n = b[k];
                uint8_t l = label[n] == 2 ? 2 : 3;
                forNeighbors(g, n, [&](size_t q, size_t en, int a) {
                    if (label[q] || cr.lo[a][en]) return;
                    label[q] = l;
                    size_t to = size_t(std::min<int>(lv, int(d2[q])));
                    if (to == size_t(lv)) b.push_back(q);
                    else bucket[to].push_back(q);
                });
            }
            std::vector<size_t>().swap(b);
        }
    };
    Bytes label;
    flood(R, label);
    log("flooding");
    // --- slide the closing membranes from the middle of the tunnels to their outer mouth:
    // the cavity grows through nodes that an outside ball cannot touch. The ball is a little
    // wider than the tunnel in question, so ordinary crevices nearby keep their depth.
    {
        const int rs = std::clamp(int(std::lround(opt.patchRadius * opt.resolution)), 1, R);
        const int steps = std::max(2 * rs, int(std::ceil(0.02 * opt.resolution)));
        std::vector<size_t> rim; // outside nodes facing a cavity through an open grid edge
        std::unordered_map<size_t, int> comp;
        for (size_t i = 0; i < N; i++) {
            if (label[i] != 3) continue;
            bool f = false;
            forNeighbors(g, i, [&](size_t q, size_t en, int a) { f |= label[q] == 2 && !cr.lo[a][en]; });
            if (f) { rim.push_back(i); comp.emplace(i, -1); }
        }
        std::vector<int> size;
        for (size_t s0 : rim) {
            if (comp[s0] >= 0) continue;
            int id = int(size.size());
            size.push_back(0);
            std::vector<size_t> st{s0};
            comp[s0] = id;
            while (!st.empty()) {
                size_t n = st.back();
                st.pop_back();
                size[size_t(id)]++;
                for (int dz = -1; dz <= 1; dz++)
                    for (int dy = -1; dy <= 1; dy++)
                        for (int dx = -1; dx <= 1; dx++) {
                            size_t q = size_t(ptrdiff_t(n) + dx + dy * ptrdiff_t(strideY) + dz * ptrdiff_t(strideZ));
                            auto it = comp.find(q);
                            if (it != comp.end() && it->second < 0) { it->second = id; st.push_back(q); }
                        }
            }
        }
        std::vector<int> radii{rs};
        if (R > rs + 1) radii.push_back((rs + R + 1) / 2);
        if (R > rs) radii.push_back(R);
        auto levelOf = [&](int id) {
            double want = 1.3 * std::sqrt(size[size_t(id)] / kPi) + 0.7;
            size_t k = 0;
            while (k + 1 < radii.size() && radii[k] < want) k++;
            return k;
        };
        for (size_t k = 0; k < radii.size(); k++) {
            const int r = radii[k];
            std::vector<size_t> front, next;
            for (size_t i : rim) if (levelOf(comp[i]) == k) front.push_back(i);
            if (front.empty()) continue;
            const uint32_t cover = uint32_t(r * r);
            auto ds = distance2(g, r, touches);
            auto dc = distance2(g, r, [&](size_t i) { return (label[i] == 1 || label[i] == 3) && ds[i] >= cover; });
            auto claim = [&](size_t q) {
                if (label[q] != 3 || dc[q] <= cover) return false;
                label[q] = 2;
                return true;
            };
            for (size_t i : front) if (claim(i)) next.push_back(i);
            front.swap(next);
            for (int step = 0; step < steps && !front.empty(); step++) {
                next.clear();
                for (size_t n : front)
                    forNeighbors(g, n, [&](size_t q, size_t en, int a) { if (!cr.lo[a][en] && claim(q)) next.push_back(q); });
                front.swap(next);
            }
        }
        log("membranes");
    }
    Bytes inside(N);
    parallelFor(N, 1 << 20, [&](size_t b, size_t e, int) {
        for (size_t i = b; i < e; i++) inside[i] = label[i] == 0 || label[i] == 2;
    });
    Bytes().swap(label);

    // --- walls thinner than a cell can pass between two nodes: the edge crosses the surface twice
    // and both of its ends lie outside. The end closer to the wall joins it, or the wall gets holes. Such a wall is one node thick at most places.
    Bytes thin(N, 0);
    {
        std::vector<std::vector<size_t>> found(size_t(g.nz));
        parallelFor(size_t(g.nz), 4, [&](size_t b, size_t e, int) {
            for (size_t z = b; z < e; z++)
                for (size_t i = z * strideZ; i < (z + 1) * strideZ; i++) {
                    if (inside[i]) { // a wall of a single node
                        for (int a = 0; a < 3; a++) {
                            const size_t st = g.stride(a);
                            if (inside[i - st] || inside[i + st] || !cr.lo[a][i - st] || !cr.lo[a][i]) continue;
                            found[z].push_back(i);
                            break;
                        }
                        continue;
                    }
                    for (int a = 0; a < 3; a++) {
                        const int lo = cr.lo[a][i], hi = cr.hi[a][i];
                        if (lo == hi || inside[i + g.stride(a)]) continue; // one crossing: a sheet without a back
                        found[z].push_back(lo + hi <= 256 ? i : i + g.stride(a));
                    }
                }
        });
        for (auto& f : found)
            for (size_t i : f) {
                rep.thinNodes += !thin[i];
                inside[i] = thin[i] = 1;
            }
        // One layer of nodes hangs together only diagonally where it changes its row. Joined up now, it
        // does not fall apart into crumbs that the next steps would sweep away.
        if (rep.thinNodes) makeWellComposed(g, inside, &thin);
    }

    // --- flakes: parts that vanish under an opening with a small ball and stick out far
    if (opt.flakeThickness > 0) {
        double ro = opt.flakeThickness * opt.resolution / 2;
        // Vessels are judged as if they were full, otherwise their walls would look like flakes.
        Bytes solid;
        int R2 = std::max(R, int(std::lround(opt.vesselRadius * opt.resolution)));
        flood(R2, solid);
        parallelFor(N, 1 << 20, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++) solid[i] = inside[i] || solid[i] == 2;
        });
        auto di = distance2(g, int(std::ceil(ro)) + 1, [&](size_t i) { return !solid[i]; });
        std::vector<uint32_t> id;
        auto sz = components(g, [&](size_t i) { return solid[i] && di[i] > ro * ro; }, id);
        size_t largest = *std::max_element(sz.begin(), sz.end());
        const int cap = int(std::ceil(ro)) + 5;
        auto dcore = distance2(g, cap, [&](size_t i) { return id[i] && double(sz[id[i]]) >= opt.minComponent * double(largest); });
        double open2 = (ro + 0.8) * (ro + 0.8), stick2 = (ro + 3.5) * (ro + 3.5);
        std::vector<uint32_t> did;
        auto ds = components(g, [&](size_t i) { return solid[i] && dcore[i] > open2; }, did);
        std::vector<uint8_t> flake(ds.size(), 0);
        for (size_t i = 0; i < N; i++)
            if (did[i] && dcore[i] >= stick2) flake[did[i]] = 1;
        // The big flakes of real models float free or hang on by a few voxels. What is held along
        // most of its outline is a thin wall, what is large is a real sheet, and what grows out of
        // the body or bridges a gap (a leaf, the ring of a lantern) is a thin part: all of them stay.
        std::vector<size_t> contact(ds.size(), 0);
        std::vector<std::vector<size_t>> held(ds.size());
        for (size_t i = 0; i < N; i++) {
            if (!did[i] || !flake[did[i]]) continue;
            size_t n = 0;
            forNeighbors(g, i, [&](size_t q, size_t, int) { n += solid[q] && did[q] != did[i]; });
            contact[did[i]] += n;
            if (n) held[did[i]].push_back(i);
        }
        auto cell = [&](size_t i) { return V3{float(i % strideY), float(i % strideZ / strideY), float(i / strideZ)}; };
        // Largest distance between two separate places where the part is held, in voxels.
        auto span = [&](const std::vector<size_t>& v) {
            std::vector<uint8_t> near(v.size(), 0);
            std::vector<size_t> st{0};
            near[0] = 1;
            while (!st.empty()) {
                V3 p = cell(v[st.back()]);
                st.pop_back();
                for (size_t b = 0; b < v.size(); b++) if (!near[b] && length(p - cell(v[b])) < 3.5f) { near[b] = 1; st.push_back(b); }
            }
            float far = 0;
            for (size_t a = 0; a < v.size(); a++) if (near[a]) for (size_t b = 0; b < v.size(); b++) if (!near[b]) far = std::max(far, length(cell(v[a]) - cell(v[b])));
            return far;
        };
        double plate = 2 * ro, maxVoxels = std::pow(0.06 * opt.resolution, 2) * plate;
        for (size_t c = 1; c < flake.size(); c++) {
            if (!flake[c]) continue;
            double outline = 2 * std::sqrt(kPi * double(ds[c]) / plate) * plate;
            const double size = double(ds[c]), hold = double(contact[c]);
            if (size > maxVoxels || hold > 0.45 * outline || (size > 0.1 * maxVoxels && hold > plate * plate)) flake[c] = 0;
            else if (size > 0.05 * maxVoxels && held[c].size() > 1 && held[c].size() < 4000 && span(held[c]) > 3 * plate) flake[c] = 0;
            rep.flakeCount += flake[c];
        }
        for (size_t i = 0; i < N; i++)
            if (did[i] && flake[did[i]] && inside[i]) { inside[i] = 0; rep.flakeVoxels++; }
        log("flakes");
    }
    // --- keep the large solids only
    {
        std::vector<uint32_t> id;
        auto sz = components(g, [&](size_t i) { return inside[i] != 0; }, id);
        size_t largest = *std::max_element(sz.begin(), sz.end());
        for (size_t c = 1; c < sz.size(); c++) rep.removedSolids += double(sz[c]) < opt.minComponent * double(largest);
        parallelFor(N, 1 << 20, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++)
                if (id[i] && double(sz[id[i]]) < opt.minComponent * double(largest)) inside[i] = 0;
        });
    }
    fillPockets(g, inside);
    for (int k = 0; k < 8; k++) {
        size_t f = makeWellComposed(g, inside);
        rep.ambiguousFixes += f;
        if (!f) break;
        fillPockets(g, inside);
    }
    if (std::find(inside.begin(), inside.end(), uint8_t(1)) == inside.end()) throw std::runtime_error("the input encloses no volume at this resolution (an open sheet, or parts thinner than the flake limit)");
    log("clean labels");

    // --- dual surface extraction, one vertex per mixed cell (Gibson 1998 surface nets)
    Mesh out;
    const Bvh bvh(src);
    std::vector<uint8_t> sharp; // 1 for vertices that sit on an edge or corner of the input
    std::vector<V3> middle;     // where those vertices would be otherwise
    std::vector<uint8_t> loose; // 1 when most of the cell's crossings have no input surface
    {
        std::vector<uint32_t> cell(N, ~0u);
        std::vector<uint32_t> count(size_t(g.nz) + 1, 0);
        auto mask = [&](size_t n) {
            uint32_t m = 0;
            for (int k = 0; k < 8; k++) m |= uint32_t(inside[n + size_t(k & 1) + size_t(k >> 1 & 1) * strideY + size_t(k >> 2) * strideZ]) << k;
            return m;
        };
        for (int phase = 0; phase < 2; phase++) {
            parallelFor(size_t(g.nz - 1), 4, [&](size_t b, size_t e, int) {
                for (size_t z = b; z < e; z++) {
                    uint32_t c = phase ? count[z] : 0;
                    for (int y = 0; y + 1 < g.ny; y++)
                        for (int x = 0; x + 1 < g.nx; x++) {
                            size_t n = g.at(x, y, int(z));
                            uint32_t m = mask(n);
                            if (m == 0 || m == 255) continue;
                            if (phase) {
                                V3 s{0, 0, 0}, at[12];
                                int cnt = 0, miss = 0;
                                for (int a = 0; a < 3; a++)
                                    for (int k = 0; k < 8; k++) {
                                        if (k >> a & 1) continue;
                                        int in0 = m >> k & 1, in1 = m >> (k | 1 << a) & 1;
                                        if (in0 == in1) continue;
                                        size_t en = n + size_t(k & 1) + size_t(k >> 1 & 1) * strideY + size_t(k >> 2) * strideZ;
                                        // Nearest intersection seen from the outside end of the edge.
                                        uint8_t code = in0 ? cr.hi[a][en] : cr.lo[a][en];
                                        float t = code ? float(code - 1) / 254.f : 0.5f;
                                        miss += code == 0 && !thin[en] && !thin[en + g.stride(a)]; // the other face of a thin wall is close by
                                        V3 p{float(k & 1), float(k >> 1 & 1), float(k >> 2)};
                                        p[a] = t;
                                        s += p;
                                        at[cnt++] = p;
                                    }
                                const V3 corner = g.org + V3{float(x), float(y), float(z)} * g.h;
                                V3 edge;
                                sharp[c] = opt.sharpEdges && !miss && cellFeature(src, bvh, corner, g.h, at, cnt, edge);
                                if (opt.sharpEdges) middle[c] = corner + s / float(cnt) * g.h;
                                out.pos[c] = corner + (sharp[c] ? edge : s / float(cnt)) * g.h;
                                loose[c] = miss * 2 >= cnt;
                                cell[n] = c;
                            }
                            c++;
                        }
                    if (!phase) count[z + 1] = c;
                }
            });
            if (!phase) {
                for (size_t z = 1; z < count.size(); z++) count[z] += count[z - 1];
                out.pos.resize(count.back());
                loose.resize(count.back());
                sharp.resize(count.back());
                middle.resize(opt.sharpEdges ? count.back() : 0);
            }
        }
        std::vector<std::vector<uint32_t>> quads(size_t(g.nz));
        parallelFor(size_t(g.nz - 1), 4, [&](size_t b, size_t e, int) {
            for (size_t z = b; z < e; z++)
                for (int y = 0; y + 1 < g.ny; y++)
                    for (int x = 0; x + 1 < g.nx; x++) {
                        size_t n = g.at(x, y, int(z));
                        for (int a = 0; a < 3; a++) {
                            if (inside[n] == inside[n + g.stride(a)]) continue;
                            size_t su = g.stride((a + 1) % 3), sv = g.stride((a + 2) % 3);
                            uint32_t q[4] = {cell[n], cell[n - su], cell[n - su - sv], cell[n - sv]};
                            if (!inside[n]) std::swap(q[1], q[3]);
                            quads[z].insert(quads[z].end(), q, q + 4);
                        }
                    }
        });
        std::vector<uint32_t>().swap(cell);
        size_t nq = 0;
        for (auto& q : quads) nq += q.size() / 4;
        out.idx.reserve(nq * 6);
        for (auto& q : quads) {
            for (size_t i = 0; i < q.size(); i += 4) {
                const uint32_t* v = &q[i];
                V3 p[4] = {out.pos[v[0]], out.pos[v[1]], out.pos[v[2]], out.pos[v[3]]};
                auto nrm = [&](int i0, int i1, int i2) { return normalize(cross(p[i1] - p[i0], p[i2] - p[i0])); };
                float d02 = dot(nrm(0, 1, 2), nrm(0, 2, 3)), d13 = dot(nrm(0, 1, 3), nrm(1, 2, 3));
                if (std::fabs(d02 - d13) < 0.01f) d02 -= length2(p[0] - p[2]) / (g.h * g.h) * 0.01f, d13 -= length2(p[1] - p[3]) / (g.h * g.h) * 0.01f;
                // An edge of the input runs along the line between its vertices, never across it.
                const int e02 = sharp[v[0]] + sharp[v[2]], e13 = sharp[v[1]] + sharp[v[3]];
                if (e02 == 2 && e13 < 2) d02 = 3;
                if (e13 == 2 && e02 < 2) d13 = 3;
                if (d02 >= d13) out.idx.insert(out.idx.end(), {v[0], v[1], v[2], v[0], v[2], v[3]});
                else out.idx.insert(out.idx.end(), {v[0], v[1], v[3], v[1], v[2], v[3]});
            }
            std::vector<uint32_t>().swap(q);
        }
        log("surface extraction");
    }
    for (int a = 0; a < 3; a++) { Bytes().swap(cr.lo[a]); Bytes().swap(cr.hi[a]); }
    Bytes().swap(thin);

    // --- put vertices back onto the input surface, fair what has no input underneath
    orientOutwards(src, bvh, g, inside);
    Adjacency adj = buildAdjacency(out);
    size_t nv = out.pos.size();
    auto blunt = [&](const std::vector<uint8_t>& undo) {
        size_t n = 0;
        for (size_t v = 0; v < nv; v++) if (undo[v] && sharp[v]) { sharp[v] = 0; out.pos[v] = middle[v]; n++; }
        return n;
    };
    if (opt.sharpEdges) { // an edge is a line of such vertices, a few alone sit on noise
        std::vector<uint8_t> undo(nv, 0), seen(nv, 0);
        std::vector<uint32_t> line;
        for (size_t v = 0; v < nv; v++) {
            if (!sharp[v] || seen[v]) continue;
            line.assign(1, uint32_t(v));
            seen[v] = 1;
            for (size_t k = 0; k < line.size(); k++)
                for (uint32_t i = adj.start[line[k]]; i < adj.start[line[k] + 1]; i++)
                    if (sharp[adj.nbr[i]] && !seen[adj.nbr[i]]) { seen[adj.nbr[i]] = 1; line.push_back(adj.nbr[i]); }
            if (line.size() < 6) for (uint32_t u : line) undo[u] = 1;
        }
        blunt(undo);
    }
    auto smoothStep = [&](const std::vector<uint8_t>* only, float k) {
        std::vector<V3> np = out.pos;
        parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
            for (size_t v = b; v < e; v++) {
                if ((only && !(*only)[v]) || sharp[v]) continue;
                V3 s{0, 0, 0};
                uint32_t n0 = adj.start[v], n1 = adj.start[v + 1];
                for (uint32_t i = n0; i < n1; i++) s += out.pos[adj.nbr[i]];
                if (n1 > n0) np[v] = lerp(out.pos[v], s / float(n1 - n0), k);
            }
        });
        out.pos.swap(np);
    };
    smoothStep(nullptr, 0.5f);
    computeNormals(out, true);
    std::vector<uint8_t> gen(nv, 0);
    auto project = [&](bool classify) {
        parallelFor(nv, 4096, [&](size_t b, size_t e, int) {
            for (size_t v = b; v < e; v++) {
                if ((!classify && gen[v]) || sharp[v]) continue;
                ClosestHit h = bvh.closest(out.pos[v], g.h * 1.6f);
                bool ok = h.tri >= 0;
                if (ok) {
                    const uint32_t* q = &src.idx[size_t(h.tri) * 3];
                    V3 n = cross(src.pos[q[1]] - src.pos[q[0]], src.pos[q[2]] - src.pos[q[0]]);
                    ok = dot(normalize(n), out.nrm[v]) > 0.1f;
                }
                if (classify) gen[v] = !ok || (loose[v] && h.dist2 > g.h * g.h * 0.5f);
                if (ok && !(classify && gen[v])) out.pos[v] = h.point;
            }
        });
    };
    project(true);
    // Widen the generated areas a little so that curled rims of holes are faired too.
    for (int ring = 0; ring < 2; ring++) {
        std::vector<uint8_t> o = gen;
        parallelFor(nv, 16384, [&](size_t b, size_t e, int) {
            for (size_t v = b; v < e; v++)
                for (uint32_t i = adj.start[v]; i < adj.start[v + 1] && !o[v]; i++) o[v] |= gen[adj.nbr[i]];
        });
        gen.swap(o);
    }
    for (int k = 0; k < opt.fairIterations; k++) smoothStep(&gen, 0.7f);
    {
        // Thin plate relaxation removes the crease at the patch border.
        std::vector<uint32_t> act;
        std::vector<uint8_t> near(nv, 0);
        for (size_t v = 0; v < nv; v++)
            if (gen[v]) {
                act.push_back(uint32_t(v));
                near[v] = 1;
                for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) near[adj.nbr[i]] = 1;
            }
        std::vector<uint32_t> nl;
        for (size_t v = 0; v < nv; v++) if (near[v]) nl.push_back(uint32_t(v));
        std::vector<V3> lap(nv), np(act.size());
        auto umbrella = [&](const std::vector<V3>& f, uint32_t v) {
            V3 s{0, 0, 0};
            for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) s += f[adj.nbr[i]];
            return s / float(adj.start[v + 1] - adj.start[v]) - f[v];
        };
        for (int k = 0; k < opt.fairIterations * 3; k++) {
            parallelFor(nl.size(), 8192, [&](size_t b, size_t e, int) { for (size_t i = b; i < e; i++) lap[nl[i]] = umbrella(out.pos, nl[i]); });
            parallelFor(act.size(), 8192, [&](size_t b, size_t e, int) { for (size_t i = b; i < e; i++) np[i] = out.pos[act[i]] - umbrella(lap, act[i]) * 0.55f; });
            for (size_t i = 0; i < act.size(); i++) out.pos[act[i]] = np[i];
        }
    }
    // Even out the triangles on the input surface: tangential relaxation, then reproject.
    for (int k = 0; k < 2; k++) {
        std::vector<uint8_t> fixedMask(nv);
        for (size_t v = 0; v < nv; v++) fixedMask[v] = !gen[v];
        smoothStep(&fixedMask, 0.35f);
        computeNormals(out, true);
        project(false);
    }
    for (int pass = 0; opt.sharpEdges && pass < 4; pass++) { // where the surface folds back on itself, the point was not meant for this vertex
        std::vector<std::pair<uint64_t, uint32_t>> edges;
        for (size_t t = 0; t < out.idx.size(); t += 3) {
            if (!sharp[out.idx[t]] && !sharp[out.idx[t + 1]] && !sharp[out.idx[t + 2]]) continue;
            for (size_t k = 0; k < 3; k++) {
                const uint64_t a = out.idx[t + k], b = out.idx[t + (k + 1) % 3];
                edges.push_back({a < b ? a << 32 | b : b << 32 | a, uint32_t(t)});
            }
        }
        std::sort(edges.begin(), edges.end());
        auto face = [&](size_t t) { // three vertices in a line along an edge say nothing
            const V3 n = cross(out.pos[out.idx[t + 1]] - out.pos[out.idx[t]], out.pos[out.idx[t + 2]] - out.pos[out.idx[t]]);
            return length(n) < 0.06f * g.h * g.h ? V3{0, 0, 0} : normalize(n);
        };
        std::vector<uint8_t> undo(nv, 0);
        for (size_t i = 0; i + 1 < edges.size(); i++)
            if (edges[i].first == edges[i + 1].first && dot(face(edges[i].second), face(edges[i + 1].second)) < -0.7f)
                for (uint32_t t : {edges[i].second, edges[i + 1].second}) for (size_t k = 0; k < 3; k++) undo[out.idx[t + k]] = 1;
        if (!blunt(undo)) break;
        for (size_t v = 0; v < nv; v++) if (undo[v] && !gen[v]) { // as the others: onto the surface
            const ClosestHit h = bvh.closest(out.pos[v], g.h * 1.6f);
            if (h.tri >= 0) out.pos[v] = h.point;
        }
    }
    log("projection and fairing");
    if (opt.polish > 0) {
        denoise(out, 3, 0.35, opt.polish * g.h);
        log("denoise");
    }
    if (opt.hardSurface > 0) {
        ShapeOptions so;
        so.tolerance = opt.hardSurface;
        so.verbose = opt.verbose;
        fitShapes(out, so);
        log("flat and round faces");
    }
    computeNormals(out, true);

    // --- report
    rep.after = analyzeTopology(out);
    {
        std::vector<float> d;
        std::vector<float> all(nv);
        parallelFor(nv, 4096, [&](size_t b, size_t e, int) { for (size_t v = b; v < e; v++) all[v] = std::sqrt(bvh.closest(out.pos[v]).dist2) / side; });
        size_t ng = 0;
        for (size_t v = 0; v < nv; v++) {
            if (gen[v]) ng++;
            else d.push_back(all[v]);
        }
        rep.newSurfaceShare = double(ng) / double(std::max<size_t>(1, nv));
        auto stats = [](std::vector<float>& x, double& mean, double& p95, double& p99, double* mx) {
            if (x.empty()) return;
            std::sort(x.begin(), x.end());
            double s = 0;
            for (float f : x) s += f;
            mean = s / double(x.size());
            p95 = x[size_t(double(x.size() - 1) * 0.95)];
            p99 = x[size_t(double(x.size() - 1) * 0.99)];
            if (mx) *mx = x.back();
        };
        stats(d, rep.devMean, rep.devP95, rep.devP99, &rep.devMax);
        // Input triangles bordering open space must be represented in the output.
        Bvh ob(out);
        std::vector<float> cov(src.triangleCount(), -1.f);
        parallelFor(cov.size(), 4096, [&](size_t b, size_t e, int) {
            for (size_t t = b; t < e; t++) {
                V3 p = src.pos[src.idx[t * 3]], q = src.pos[src.idx[t * 3 + 1]], r = src.pos[src.idx[t * 3 + 2]];
                V3 c = (p + q + r) / 3.f, n = normalize(cross(q - p, r - p));
                V3 o = (c + n * (1.5f * g.h) - g.org) / g.h;
                int x = int(o.x + 0.5f), y = int(o.y + 0.5f), z = int(o.z + 0.5f);
                if (x < 0 || y < 0 || z < 0 || x >= g.nx || y >= g.ny || z >= g.nz || inside[g.at(x, y, z)]) continue;
                cov[t] = std::sqrt(ob.closest(c).dist2) / side;
            }
        });
        std::vector<float> cv;
        for (float f : cov) if (f >= 0) cv.push_back(f);
        stats(cv, rep.covMean, rep.covP95, rep.covP99, nullptr);
        // Count separate generated patches.
        std::vector<uint8_t> seen(nv, 0);
        std::vector<uint32_t> st;
        for (size_t v = 0; v < nv; v++) {
            if (!gen[v] || seen[v]) continue;
            rep.tunnelPatches++;
            seen[v] = 1;
            st.push_back(uint32_t(v));
            while (!st.empty()) {
                uint32_t u = st.back();
                st.pop_back();
                for (uint32_t i = adj.start[u]; i < adj.start[u + 1]; i++) {
                    uint32_t w = adj.nbr[i];
                    if (gen[w] && !seen[w]) { seen[w] = 1; st.push_back(w); }
                }
            }
        }
    }
    log("report");
    rep.seconds = seconds() - t0;
    if (generated) *generated = gen;
    if (reportOut) *reportOut = rep;
    return out;
}

} // namespace mk
