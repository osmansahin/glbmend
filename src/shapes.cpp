#include "mk/shapes.hpp"
#include "mk/bvh.hpp"
#include "mk/parallel.hpp"
#include <array>
#include <cstdio>
#include <random>
#include <unordered_map>

namespace mk {
namespace {

struct Shape {
    enum Kind { Plane, Cylinder, Cone, Ball } kind = Plane;
    D3 point, axis{0, 1, 0}; // plane: a point and the normal; cylinder and cone: a point of the axis and its direction; ball: the centre
    double radius = 0;       // of a cone: at `point`
    double slope = 0;        // of a cone: how fast the radius grows along the axis
    size_t size = 0;         // vertices that belong to it
    bool turned() const { return kind == Cylinder || kind == Cone; }
    // A plane explains more with less, so the others have to be clearly better.
    double worth() const { return kind == Plane ? 1 : kind == Cylinder ? 0.92 : kind == Ball ? 0.9 : 0.86; }
    double distance(V3 p) const { // signed for a plane, positive outside for the others
        const D3 d = D3(p) - point;
        if (kind == Plane) return dot(d, axis);
        if (kind == Ball) return length(d) - radius;
        const double z = dot(d, axis);
        return (length(d - axis * z) - radius - slope * z) / std::sqrt(1 + slope * slope);
    }
    V3 normal(V3 p) const { // direction in which `distance` grows
        if (kind == Plane) return V3(axis);
        const D3 d = D3(p) - point, r = kind == Ball ? d : d - axis * dot(d, axis);
        const double l = length(r);
        if (l < 1e-12) return {1, 0, 0};
        return V3((r * (1 / l) - axis * slope) * (1 / std::sqrt(1 + slope * slope)));
    }
};
struct Sample { V3 p, n; };
constexpr double kHonest = 0.16; // of the tolerance: how much steady change of the distance a face may show
using Homes = std::unordered_map<uint64_t, std::vector<int>>; // which shapes live in a cell

uint64_t cellKey(V3 p, float h) {
    auto k = [&](float v) { return uint64_t(int64_t(std::floor(v / h)) + (1 << 20)) & 0x1fffff; };
    return k(p.x) | k(p.y) << 21 | k(p.z) << 42;
}
template <class F> void aroundCell(V3 p, float h, F f) {
    for (int z = -1; z <= 1; z++) for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) f(cellKey(p + V3{float(x), float(y), float(z)} * h, h));
}

// Smallest eigenvector of a symmetric matrix by inverse iteration is fragile here; Jacobi is not.
void eigen(double a[3][3], double v[3][3]) {
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) v[i][j] = i == j;
    for (int sweep = 0; sweep < 20; sweep++)
        for (int p = 0; p < 2; p++)
            for (int q = p + 1; q < 3; q++) {
                if (std::fabs(a[p][q]) < 1e-18) continue;
                const double th = (a[q][q] - a[p][p]) / (2 * a[p][q]), t = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1)), c = 1 / std::sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < 3; k++) { const double x = a[k][p], y = a[k][q]; a[k][p] = c * x - s * y; a[k][q] = s * x + c * y; }
                for (int k = 0; k < 3; k++) { const double x = a[p][k], y = a[q][k]; a[p][k] = c * x - s * y; a[q][k] = s * x + c * y; }
                for (int k = 0; k < 3; k++) { const double x = v[k][p], y = v[k][q]; v[k][p] = c * x - s * y; v[k][q] = s * x + c * y; }
            }
}

void frame(D3 axis, D3& u, D3& v) {
    u = normalize(cross(axis, std::fabs(axis.x) < 0.8 ? D3{1, 0, 0} : D3{0, 1, 0}));
    v = cross(axis, u);
}

// Circle through points of the plane across the axis, least squares (Kasa 1976).
bool fitCircle(const std::vector<Sample>& s, const std::vector<uint32_t>& in, D3 axis, D3 about, Shape& o) {
    D3 u, v;
    frame(axis, u, v);
    double m[3][4] = {};
    for (uint32_t i : in) {
        const D3 d = D3(s[i].p) - about;
        const double x = dot(d, u), y = dot(d, v), r[4] = {x, y, 1, x * x + y * y};
        for (int a = 0; a < 3; a++) for (int b = 0; b < 4; b++) m[a][b] += r[a] * r[b];
    }
    for (int i = 0; i < 3; i++) {
        int p = i;
        for (int r = i + 1; r < 3; r++) if (std::fabs(m[r][i]) > std::fabs(m[p][i])) p = r;
        if (std::fabs(m[p][i]) < 1e-14) return false;
        for (int c = 0; c < 4; c++) std::swap(m[i][c], m[p][c]);
        for (int r = 0; r < 3; r++) if (r != i) { const double f = m[r][i] / m[i][i]; for (int c = i; c < 4; c++) m[r][c] -= f * m[i][c]; }
    }
    const double cx = m[0][3] / m[0][0] / 2, cy = m[1][3] / m[1][1] / 2, k = m[2][3] / m[2][2] + cx * cx + cy * cy;
    if (!(k > 0)) return false;
    o.axis = axis;
    o.point = about + u * cx + v * cy;
    o.radius = std::sqrt(k);
    return true;
}

// Least squares for the distances, by Gauss-Newton: where the axis runs, the radius, for a cone also how it
// grows, and unless `keepAxis` is set the direction.
bool fitTurned(const std::vector<Sample>& s, const std::vector<uint32_t>& in, D3 mid, Shape& o, bool keepAxis) {
    double reach = 1e-12;
    for (uint32_t i : in) reach = std::max(reach, length(D3(s[i].p) - mid));
    // Count heights from the middle of the samples.
    const double z0 = dot(mid - o.point, o.axis);
    o.point = o.point + o.axis * z0;
    o.radius += o.slope * z0;
    const int n = (o.kind == Shape::Cone ? 4 : 3) + (keepAxis ? 0 : 2);
    for (int round = 0; round < 6; round++) {
        D3 u, w;
        frame(o.axis, u, w);
        std::vector<double> a(size_t(n * n), 0), b(size_t(n), 0);
        const double f = 1 / std::sqrt(1 + o.slope * o.slope);
        for (uint32_t i : in) {
            const D3 d = D3(s[i].p) - o.point;
            const double z = dot(d, o.axis);
            const D3 r = d - o.axis * z;
            const double len = length(r);
            if (len < 1e-12) continue;
            const double e = (len - o.radius - o.slope * z) * f, ru = dot(r, u) / len, rw = dot(r, w) / len;
            double j[6];
            int k = 0;
            j[k++] = -ru * f;
            j[k++] = -rw * f;
            j[k++] = -f;
            if (o.kind == Shape::Cone) j[k++] = -z / reach * f;
            if (!keepAxis) { // turning the axis also changes the height a little
                j[k++] = (-ru * z - o.slope * dot(d, u)) / reach * f;
                j[k++] = (-rw * z - o.slope * dot(d, w)) / reach * f;
            }
            for (int x = 0; x < n; x++) { b[size_t(x)] -= j[x] * e; for (int y = 0; y < n; y++) a[size_t(x * n + y)] += j[x] * j[y]; }
        }
        for (int x = 0; x < n; x++) a[size_t(x * n + x)] *= 1 + 1e-7;
        if (!solveSPD(a, b, n)) return false;
        int k = 0;
        const double cu = b[size_t(k++)], cw = b[size_t(k++)];
        o.radius += b[size_t(k++)];
        if (o.kind == Shape::Cone) o.slope += b[size_t(k++)] / reach;
        o.point = o.point + u * cu + w * cw;
        if (!keepAxis) {
            const double x = b[size_t(k)] / reach, y = b[size_t(k + 1)] / reach;
            if (!(std::hypot(x, y) < 0.5)) return false;
            o.axis = normalize(o.axis + u * x + w * y);
        }
        if (!std::isfinite(o.radius) || !std::isfinite(o.slope)) return false;
    }
    return o.radius > 0 && std::fabs(o.slope) < 6;
}

bool fitBall(const std::vector<Sample>& s, const std::vector<uint32_t>& in, D3 mid, Shape& o) {
    std::vector<double> a(16, 0), b(4, 0);
    double reach = 1e-12;
    for (uint32_t i : in) reach = std::max(reach, length(D3(s[i].p) - mid));
    for (uint32_t i : in) { // |p|^2 = 2 c.p + k
        const D3 d = (D3(s[i].p) - mid) * (1 / reach);
        const double r[4] = {d.x, d.y, d.z, 1}, q = dot(d, d);
        for (int x = 0; x < 4; x++) { b[size_t(x)] += r[x] * q; for (int y = 0; y < 4; y++) a[size_t(x * 4 + y)] += r[x] * r[y]; }
    }
    for (int x = 0; x < 4; x++) a[size_t(x * 5)] *= 1 + 1e-9;
    if (!solveSPD(a, b, 4)) return false;
    const D3 c{b[0] / 2, b[1] / 2, b[2] / 2};
    const double k = b[3] + dot(c, c);
    if (!(k > 0)) return false;
    o.point = mid + c * reach;
    o.radius = std::sqrt(k) * reach;
    return true;
}

bool refine(const std::vector<Sample>& s, const std::vector<uint32_t>& in, Shape& o, bool keepAxis) {
    if (in.size() < 8) return false;
    D3 mid{0, 0, 0};
    for (uint32_t i : in) mid = mid + D3(s[i].p) * (1.0 / double(in.size()));
    auto least = [&](bool ofNormals, D3& n) { // the direction that the points, or the normals, spread least in
        double c[3][3] = {}, v[3][3];
        D3 mean{0, 0, 0};
        if (o.kind == Shape::Cone) for (uint32_t i : in) mean = mean + D3(s[i].n) * ((dot(o.normal(s[i].p), s[i].n) < 0 ? -1.0 : 1.0) / double(in.size()));
        for (uint32_t i : in) {
            const D3 d = ofNormals ? D3(s[i].n) * (dot(o.normal(s[i].p), s[i].n) < 0 ? -1.0 : 1.0) - mean : D3(s[i].p) - mid;
            const double q[3] = {d.x, d.y, d.z};
            for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) c[a][b] += q[a] * q[b];
        }
        eigen(c, v);
        int k = 0;
        for (int i = 1; i < 3; i++) if (c[i][i] < c[k][k]) k = i;
        const D3 was = n;
        n = normalize(D3{v[0][k], v[1][k], v[2][k]});
        if (dot(n, was) < 0) n = n * -1.0;
    };
    if (o.kind == Shape::Plane) {
        if (!keepAxis) least(false, o.axis);
        o.point = mid;
        return true;
    }
    if (o.kind == Shape::Ball) return fitBall(s, in, mid, o);
    if (o.kind == Shape::Cylinder) {
        if (!keepAxis) least(true, o.axis);
        if (!fitCircle(s, in, o.axis, mid, o)) return false;
    }
    return fitTurned(s, in, mid, o, keepAxis);
}

// What a fit of `n` terms to the values explains, root mean square.
double explained(std::vector<std::array<double, 7>>& rows, int n) {
    double m[6][7] = {}, k[7] = {};
    for (auto& r : rows) for (int a = 0; a < n; a++) for (int b = 0; b <= n; b++) m[a][b] += r[size_t(a)] * r[size_t(b == n ? 6 : b)];
    for (int i = 0; i < n; i++) {
        int p = i;
        for (int r = i + 1; r < n; r++) if (std::fabs(m[r][i]) > std::fabs(m[p][i])) p = r;
        if (std::fabs(m[p][i]) < 1e-9 * double(rows.size())) return 0;
        for (int c = 0; c <= n; c++) std::swap(m[i][c], m[p][c]);
        for (int r = 0; r < n; r++) if (r != i) { const double f = m[r][i] / m[i][i]; for (int c = i; c <= n; c++) m[r][c] -= f * m[i][c]; }
    }
    for (int i = 0; i < n; i++) k[i] = m[i][n] / m[i][i];
    double e = 0;
    for (auto& r : rows) { double v = 0; for (int a = 0; a < n; a++) v += k[a] * r[size_t(a)]; e += v * v; }
    return std::sqrt(e / double(std::max<size_t>(1, rows.size())));
}

// Any curved surface is flat within the tolerance if the patch is small enough, and a cone is a cylinder.
// It shows in the distances, which then change steadily from the middle outwards or from one end to the other.
bool honest(const std::vector<Sample>& s, const std::vector<uint32_t>& in, const Shape& q, double limit) {
    if (in.size() < 12) return false;
    D3 mid{0, 0, 0}, mean{0, 0, 0}, along = q.axis, u, v;
    std::vector<double> far;
    double lean = 0, wide = 0;
    for (uint32_t i : in) {
        const V3 r = q.normal(s[i].p);
        mid = mid + D3(s[i].p) * (1.0 / double(in.size()));
        mean = mean + D3(r) * (1.0 / double(in.size()));
        lean += dot(V3(q.axis), s[i].n * (dot(r, s[i].n) < 0 ? -1.f : 1.f) - r) / double(in.size());
        wide += (q.radius + q.slope * dot(D3(s[i].p) - q.point, q.axis)) / double(in.size());
        far.push_back(q.distance(s[i].p));
    }
    if (q.kind == Shape::Ball) along = length(mean) > 1e-3 ? normalize(mean) : D3{0, 1, 0};
    frame(along, u, v);
    std::nth_element(far.begin(), far.begin() + std::ptrdiff_t(far.size() / 2), far.end());
    const double middle = far[far.size() / 2];
    double reach = 1e-12, bottom = 0, top = 0;
    for (uint32_t i : in) reach = std::max(reach, length(D3(s[i].p) - mid));
    std::vector<std::array<double, 7>> rows;
    for (uint32_t i : in) {
        const D3 d = (D3(s[i].p) - mid) * (1 / reach);
        const double e = q.distance(s[i].p) - middle, z = dot(d, along), x = dot(d, u), y = dot(d, v);
        bottom = std::min(bottom, z * reach);
        top = std::max(top, z * reach);
        if (std::fabs(e) > limit * 2.2) continue; // rims are rounded, they say nothing about the face
        if (q.turned()) rows.push_back({1, z, z * z, 0, 0, 0, e});
        else rows.push_back({1, x, y, x * x, x * y, y * y, e});
    }
    if (rows.size() * 2 < in.size() || explained(rows, q.turned() ? 3 : 6) > limit) return false;
    if (q.kind == Shape::Plane) return true;
    if (q.kind == Shape::Ball) return length(mean) < 0.8; // at least a cap of 50 degrees to every side
    // At least some 50 degrees of the round, and a short piece shows more of it: a ball is round every way.
    const double arc = length(mean - q.axis * dot(mean, q.axis)) * std::sqrt(1 + q.slope * q.slope);
    return std::fabs(lean) < 0.1 && arc < (top - bottom > 2 * wide ? 0.97 : q.kind == Shape::Cone ? 0.5 : 0.6);
}

std::vector<V3> calmNormals(const Mesh& m, const Adjacency& adj, int rounds) {
    std::vector<V3> n = m.nrm, o(n.size());
    for (int it = 0; it < rounds; it++) {
        parallelFor(n.size(), 16384, [&](size_t b, size_t e, int) {
            for (size_t v = b; v < e; v++) {
                V3 s = n[v];
                for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) s += n[adj.nbr[i]];
                o[v] = normalize(s);
            }
        });
        n.swap(o);
    }
    return n;
}

// Adds to `found` what it finds on the vertices that have no shape yet.
void findShapes(const Mesh& m, const std::vector<V3>& smooth, const std::vector<int>& label, const ShapeOptions& opt, float side, float homeCell, double limit, std::vector<Shape>& found, Homes& homes) {
    // --- samples, spread evenly
    std::vector<double> sum{0};
    double whole = 0;
    for (size_t t = 0; t < m.idx.size(); t += 3) {
        const double a = length(cross(m.pos[m.idx[t + 1]] - m.pos[m.idx[t]], m.pos[m.idx[t + 2]] - m.pos[m.idx[t]]));
        whole += a;
        sum.push_back(sum.back() + (label[m.idx[t]] < 0 && label[m.idx[t + 1]] < 0 && label[m.idx[t + 2]] < 0 ? a : 0));
    }
    if (!(sum.back() > 2 * opt.smallest * whole)) return;
    const size_t n = 80000;
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> uni(0, 1);
    std::vector<Sample> s(n);
    for (size_t i = 0; i < n; i++) {
        const size_t t = std::min(m.triangleCount() - 1, size_t(std::upper_bound(sum.begin(), sum.end(), (double(i) + uni(rng)) / double(n) * sum.back()) - sum.begin()) - 1);
        float u = float(uni(rng)), v = float(uni(rng));
        if (u + v > 1) { u = 1 - u; v = 1 - v; }
        const uint32_t* q = &m.idx[t * 3];
        s[i] = {m.pos[q[0]] * (1 - u - v) + m.pos[q[1]] * u + m.pos[q[2]] * v, normalize(smooth[q[0]] * (1 - u - v) + smooth[q[1]] * u + smooth[q[2]] * v)};
    }
    std::shuffle(s.begin(), s.end(), rng);
    const float spacing = std::sqrt(float(sum.back() / 2 / double(n))); // area per sample
    const float cell = spacing * 2.2f;
    std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
    for (uint32_t i = 0; i < n; i++) grid[cellKey(s[i].p, cell)].push_back(i);

    // --- RANSAC (Schnabel et al. 2007): guess from a few samples, keep what most samples agree with
    const float eps = float(opt.tolerance) * side, turn = std::cos(0.30f);
    std::vector<uint8_t> taken(n, 0);
    std::vector<uint32_t> free(n);
    for (uint32_t i = 0; i < n; i++) free[i] = i;
    auto fits = [&](const Shape& q, const Sample& p, float e) { return std::fabs(q.distance(p.p)) < e && std::fabs(dot(q.normal(p.p), p.n)) > turn; };
    // The samples that fit and hang together, seen from the most crowded place.
    auto support = [&](const Shape& q, float e) {
        std::vector<uint32_t> in;
        for (uint32_t i : free) if (fits(q, s[i], e)) in.push_back(i);
        std::unordered_map<uint32_t, int> group;
        for (uint32_t i : in) group[i] = -1;
        std::vector<uint32_t> best, now;
        for (uint32_t i : in) {
            if (group[i] >= 0) continue;
            now.assign(1, i);
            group[i] = 1;
            for (size_t k = 0; k < now.size(); k++)
                aroundCell(s[now[k]].p, cell, [&](uint64_t c) {
                    auto it = grid.find(c);
                    if (it == grid.end()) return;
                    for (uint32_t j : it->second) { auto g = group.find(j); if (g != group.end() && g->second < 0) { g->second = 1; now.push_back(j); } }
                });
            if (now.size() > best.size()) best = now;
        }
        return best;
    };
    // Without the rim, which is usually rounded.
    std::vector<uint8_t> mark(n, 0);
    auto inner = [&](const std::vector<uint32_t>& in) {
        for (uint32_t i : in) mark[i] = 1;
        std::vector<uint32_t> o;
        for (uint32_t i : in) {
            int out = 0, all = 0;
            aroundCell(s[i].p, cell, [&](uint64_t c) {
                auto it = grid.find(c);
                if (it == grid.end()) return;
                for (uint32_t j : it->second) if (length2(s[j].p - s[i].p) < cell * cell && dot(s[j].n, s[i].n) > 0) { all++; out += !mark[j]; }
            });
            if (out * 12 <= all) o.push_back(i);
        }
        for (uint32_t i : in) mark[i] = 0;
        return o;
    };
    const size_t least = std::max<size_t>(40, size_t(opt.smallest * whole / sum.back() * double(n)));
    int misses = 0;
    while (int(found.size()) < opt.most && free.size() > least && misses < 6) {
        const size_t tries = 3000;
        struct Guess { Shape q; size_t votes = 0; uint32_t seed = 0; };
        std::vector<Guess> g(tries);
        const size_t seed = rng();
        const size_t quick = std::min<size_t>(free.size(), 3000);
        parallelFor(tries, 16, [&](size_t b, size_t e, int) {
            for (size_t t = b; t < e; t++) {
                std::mt19937 r(uint32_t(seed + t * 2654435761u));
                auto pick = [&](size_t k) { return size_t(r() % k); };
                const uint32_t start = free[pick(free.size())];
                const Sample& p = s[start];
                Shape q;
                q.point = D3(p.p);
                q.axis = D3(p.n);
                if (t % 2) { // other samples, near by or farther away
                    const Sample* o[2] = {};
                    for (int k = 0; k < 2; k++) {
                        if (r() % 2) {
                            const float away = cell * float(1 + r() % 3);
                            auto it = grid.find(cellKey(p.p + V3{float(r() % 7) - 3, float(r() % 7) - 3, float(r() % 7) - 3} * away, cell));
                            if (it != grid.end()) o[k] = &s[it->second[pick(it->second.size())]];
                        } else {
                            const float away = side * 0.02f * float(1u << r() % 5);
                            for (int a = 0; a < 40 && !o[k]; a++) { const Sample& c = s[free[pick(free.size())]]; if (length2(c.p - p.p) < away * away) o[k] = &c; }
                        }
                    }
                    if (!o[0]) continue;
                    const int kind = int(t / 2 % 4);
                    if (kind < 2) {
                        const D3 a = cross(D3(p.n), D3(o[0]->n));
                        if (length(a) < 0.17) continue; // 10 degrees
                        q.kind = Shape::Cylinder;
                        q.axis = normalize(a);
                        // The two normals, seen along the axis, meet in its middle.
                        D3 u, v;
                        frame(q.axis, u, v);
                        const D3 d = D3(o[0]->p) - D3(p.p);
                        const double ax = dot(D3(p.n), u), ay = dot(D3(p.n), v), bx = dot(D3(o[0]->n), u), by = dot(D3(o[0]->n), v), dx = dot(d, u), dy = dot(d, v), det = ax * -by + bx * ay;
                        if (std::fabs(det) < 1e-6) continue;
                        const double k = (dx * -by + bx * dy) / det;
                        q.point = D3(p.p) + (u * ax + v * ay) * k;
                        q.radius = std::fabs(k);
                    } else if (kind == 2) { // the two normals meet in the centre
                        const D3 d = D3(o[0]->p) - D3(p.p), a = D3(p.n), b = D3(o[0]->n);
                        const double ab = dot(a, b), det = 1 - ab * ab;
                        if (det < 0.03) continue;
                        const double x = (dot(d, a) - ab * dot(d, b)) / det, y = (ab * dot(d, a) - dot(d, b)) / det;
                        if (x * y < 0 || std::fabs(x - y) > 0.3 * std::fabs(x)) continue;
                        q.kind = Shape::Ball;
                        q.point = (D3(p.p) + a * x + D3(o[0]->p) + b * y) * 0.5;
                        q.radius = (std::fabs(x) + std::fabs(y)) / 2;
                    } else { // three tangent planes meet in the tip, and their normals lean the same way
                        if (!o[1]) continue;
                        const D3 a = D3(p.n), b = D3(o[0]->n), c = D3(o[1]->n), x = cross(b - a, c - a);
                        const double det = dot(a, cross(b, c));
                        if (length(x) < 0.02 || std::fabs(det) < 0.003) continue;
                        q.kind = Shape::Cone;
                        q.axis = normalize(x);
                        q.point = (cross(b, c) * dot(a, D3(p.p)) + cross(c, a) * dot(b, D3(o[0]->p)) + cross(a, b) * dot(c, D3(o[1]->p))) * (1 / det);
                        const double lean = std::fabs(dot(a, q.axis)), h = dot(D3(p.p) - q.point, q.axis);
                        if (lean < 0.03 || lean > 0.97) continue;
                        q.slope = lean / std::sqrt(1 - lean * lean) * (h < 0 ? -1 : 1);
                    }
                    if (q.kind != Shape::Cone && (q.radius > 3 * side || q.radius < 1.5 * spacing)) continue;
                }
                size_t votes = 0;
                for (size_t i = 0; i < quick; i++) votes += fits(q, s[free[i]], eps * 0.6f);
                g[t] = {q, votes, start};
            }
        });
        std::stable_sort(g.begin(), g.end(), [](const Guess& a, const Guess& b) { return a.votes > b.votes; });
        std::vector<uint8_t> seen(n, 0); // other guesses for a place that was just refused are no better
        Shape best;
        std::vector<uint32_t> in;
        for (size_t k = 0, looked = 0; k < tries && looked < (in.empty() ? 80u : 12u); k++) {
            if (!g[k].votes) break;
            if (seen[g[k].seed] >> g[k].q.kind & 1) continue;
            looked++;
            Shape q = g[k].q;
            std::vector<uint32_t> i = support(q, eps);
            for (int round = 0; round < 3 && i.size() >= least / 2; round++) {
                if (!refine(s, i, q, false)) break;
                i = support(q, eps * 0.7f);
            }
            if (i.size() < least || !(q.radius < 3 * side)) continue;
            if (double(i.size()) * q.worth() <= double(in.size()) * best.worth()) continue;
            if (!honest(s, inner(i), q, limit * eps)) { for (uint32_t v : i) seen[v] |= uint8_t(1 << q.kind); continue; }
            in = std::move(i);
            best = q;
        }
        if (in.size() < least) { misses++; continue; }
        misses = 0;
        for (uint32_t i : in) {
            auto& h = homes[cellKey(s[i].p, homeCell)];
            if (std::find(h.begin(), h.end(), int(found.size())) == h.end()) h.push_back(int(found.size()));
        }
        found.push_back(best);
        for (uint32_t i : in) taken[i] = 1;
        // What lies just beside it belongs to its rounded rim and should not become a shape of its own.
        for (uint32_t i : free) if (!taken[i] && fits(best, s[i], eps)) taken[i] = 1;
        free.erase(std::remove_if(free.begin(), free.end(), [&](uint32_t i) { return taken[i] != 0; }), free.end());
    }
}

double meanDistance(const Shape& q, const std::vector<Sample>& s) {
    double d = 0;
    for (const Sample& p : s) d += std::fabs(q.distance(p.p));
    return d / double(std::max<size_t>(1, s.size()));
}

// Every vertex gets the shape that it follows best, or -1. Neighbours like to agree.
void assign(const Mesh& m, const std::vector<V3>& nrm, const Adjacency& adj, const std::vector<Shape>& shapes, const Homes& homes, float homeCell, float eps, std::vector<int>& label) {
    struct Choice { int k[5]; float cost[5]; };
    std::vector<Choice> ch(m.pos.size());
    parallelFor(m.pos.size(), 2048, [&](size_t b, size_t e, int) {
        for (size_t v = b; v < e; v++) {
            Choice& c = ch[v];
            for (int i = 0; i < 5; i++) { c.k[i] = -1; c.cost[i] = 1e9f; }
            int last = -1;
            aroundCell(m.pos[v], homeCell, [&](uint64_t key) {
                auto it = homes.find(key);
                if (it == homes.end()) return;
                for (int k : it->second) {
                    if (k == last) continue;
                    bool known = false;
                    for (int i = 0; i < 5; i++) known |= c.k[i] == k;
                    if (known) continue;
                    last = k;
                    const float d = float(std::fabs(shapes[size_t(k)].distance(m.pos[v]))) / eps, a = std::fabs(dot(shapes[size_t(k)].normal(m.pos[v]), nrm[v]));
                    if (d >= 1 || a < 0.5f) continue;
                    const float cost = d + 1.5f * (1 - a);
                    for (int i = 0; i < 5; i++)
                        if (cost < c.cost[i]) {
                            for (int j = 4; j > i; j--) { c.k[j] = c.k[j - 1]; c.cost[j] = c.cost[j - 1]; }
                            c.k[i] = k; c.cost[i] = cost;
                            break;
                        }
                }
            });
            label[v] = c.k[0];
        }
    });
    std::vector<int> next(label.size());
    for (int it = 0; it < 12; it++) {
        parallelFor(m.pos.size(), 4096, [&](size_t b, size_t e, int) {
            for (size_t v = b; v < e; v++) {
                const float each = 1.6f / float(std::max<uint32_t>(1, adj.start[v + 1] - adj.start[v]));
                float free = 1.1f, best = 1e9f;
                float cost[5];
                for (int i = 0; i < 5; i++) cost[i] = ch[v].cost[i];
                for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) {
                    const int l = label[adj.nbr[i]];
                    if (l < 0) free -= each;
                    else for (int j = 0; j < 5; j++) if (ch[v].k[j] == l) cost[j] -= each;
                }
                int k = -1;
                best = free;
                for (int i = 0; i < 5; i++) if (ch[v].k[i] >= 0 && cost[i] < best) { best = cost[i]; k = ch[v].k[i]; }
                next[v] = k;
            }
        });
        label.swap(next);
    }
}

// Patches too small to mean anything join what is around them.
void dropPatches(const Mesh& m, const Adjacency& adj, const std::vector<Shape>& shapes, float eps, size_t least, std::vector<int>& label) {
    std::vector<uint8_t> seen(label.size(), 0);
    std::vector<uint32_t> patch;
    for (uint32_t s = 0; s < label.size(); s++) {
        if (seen[s]) continue;
        patch.assign(1, s);
        seen[s] = 1;
        std::unordered_map<int, size_t> around;
        for (size_t k = 0; k < patch.size(); k++)
            for (uint32_t i = adj.start[patch[k]]; i < adj.start[patch[k] + 1]; i++) {
                const uint32_t o = adj.nbr[i];
                if (label[o] != label[s]) around[label[o]]++;
                else if (!seen[o]) { seen[o] = 1; patch.push_back(o); }
            }
        if (patch.size() >= least) continue;
        int to = -1;
        size_t most = 0;
        for (const auto& [l, c] : around) if (c > most || (c == most && l > to)) { most = c; to = l; }
        for (uint32_t v : patch) {
            const int was = label[v];
            label[v] = to >= 0 && std::fabs(shapes[size_t(to)].distance(m.pos[v])) < 1.5f * eps ? to : was < 0 ? -1 : (to < 0 ? -1 : was);
            seen[v] = 1;
        }
    }
}

} // namespace

ShapeReport fitShapes(Mesh& m, const ShapeOptions& opt) {
    if (!(opt.tolerance > 0 && opt.tolerance <= 0.05)) throw std::runtime_error("the tolerance for flat and round faces must be above 0 and at most 5 % of the longest side");
    ShapeReport rep;
    const V3 size = boundsOf(m).size();
    const float side = std::max({size.x, size.y, size.z}), eps = float(opt.tolerance) * side, cell = std::max(eps * 2, side * 0.01f);
    const Adjacency adj = buildAdjacency(m);
    computeNormals(m, true);
    Homes homes;
    std::vector<Shape> shapes;
    std::vector<int> label(m.pos.size(), -1);
    const std::vector<V3> calm = calmNormals(m, adj, 6);
    findShapes(m, calm, label, opt, side, cell, kHonest, shapes, homes);
    if (shapes.empty()) return rep;
    const std::vector<V3> nrm = calmNormals(m, adj, 3);
    const size_t least = std::max<size_t>(30, size_t(opt.smallest * 0.25 * double(m.pos.size())));
    // --- who owns what; fit to what is owned; merge what turned out to be the same
    for (int round = 0; round < 5; round++) {
        assign(m, nrm, adj, shapes, homes, cell, eps, label);
        dropPatches(m, adj, shapes, eps, least, label);
        for (Shape& q : shapes) q.size = 0;
        for (int l : label) if (l >= 0) shapes[size_t(l)].size++;
        if (round == 4) break;
        std::vector<std::vector<Sample>> own(shapes.size());
        for (size_t v = 0; v < label.size(); v++) { // rims are round, so only what lies well inside counts
            const int l = label[v];
            if (l < 0) continue;
            if (shapes[size_t(l)].size > 20000 && v % (shapes[size_t(l)].size / 10000)) continue;
            if (std::fabs(dot(shapes[size_t(l)].normal(m.pos[v]), nrm[v])) < 0.97f) continue;
            bool inside = true;
            for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) inside &= label[adj.nbr[i]] == l;
            if (inside) own[size_t(l)].push_back({m.pos[v], nrm[v]});
        }
        std::vector<size_t> order(shapes.size());
        for (size_t i = 0; i < order.size(); i++) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return shapes[a].size > shapes[b].size; });
        auto all = [&](size_t k) { std::vector<uint32_t> in(own[k].size()); for (size_t i = 0; i < in.size(); i++) in[i] = uint32_t(i); return in; };
        std::vector<D3> main{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        std::vector<size_t> kept;
        std::vector<std::pair<size_t, size_t>> joined; // two faces at the same height are one plane, and both stay
        for (size_t k : order) {
            Shape& q = shapes[k];
            if (q.size < least || own[k].size() < 20) { q.size = 0; continue; }
            bool same = false;
            for (size_t o : kept) {
                size_t c = 0;
                for (const Sample& p : own[k]) c += std::fabs(shapes[o].distance(p.p)) < eps * 0.9 && std::fabs(dot(shapes[o].normal(p.p), p.n)) > 0.94f;
                if (c > own[k].size() * 8 / 10) { same = true; joined.push_back({k, o}); break; }
            }
            if (same) { q.size = 0; continue; }
            if (!refine(own[k], all(k), q, false) || !honest(own[k], all(k), q, kHonest * double(eps))) { q.size = 0; continue; }
            // Directions that are almost the same become the same, and almost upright becomes upright.
            const double off = meanDistance(q, own[k]);
            bool known = q.kind == Shape::Ball;
            for (const D3& d : main) {
                if (known) break;
                const double c = dot(d, q.axis);
                if (std::fabs(c) < std::cos(2.5 * kPi / 180)) continue;
                Shape t = q;
                t.axis = c < 0 ? d * -1.0 : d;
                if (!refine(own[k], all(k), t, true) || meanDistance(t, own[k]) > std::max(off * 1.3, 0.12 * double(eps))) continue;
                q = t;
                known = true;
                break;
            }
            if (!known) main.push_back(q.axis);
            if (q.turned()) // turned parts share one axis
                for (size_t o : kept) {
                    if (!shapes[o].turned() || std::fabs(dot(shapes[o].axis, q.axis)) < 1 - 1e-9) continue;
                    const D3 d = shapes[o].point - q.point, across = d - q.axis * dot(d, q.axis);
                    if (length(across) > 0.5 * double(eps)) continue;
                    Shape t = q;
                    t.point = q.point + across;
                    double r = 0;
                    for (const Sample& p : own[k]) r += t.distance(p.p);
                    t.radius += r / double(own[k].size()) * std::sqrt(1 + t.slope * t.slope);
                    if (meanDistance(t, own[k]) > std::max(off * 1.3, 0.15 * double(eps))) continue;
                    q = t;
                    break;
                }
            kept.push_back(k);
        }
        std::vector<Shape> left;
        homes.clear();
        std::vector<int> now(shapes.size(), -1);
        for (size_t k : kept) { now[k] = int(left.size()); left.push_back(shapes[k]); }
        for (const auto& [k, o] : joined) now[k] = now[o];
        for (size_t v = 0; v < label.size(); v++) {
            const int k = label[v] < 0 ? -1 : now[size_t(label[v])];
            if (k < 0) continue;
            auto& h = homes[cellKey(m.pos[v], cell)];
            if (std::find(h.begin(), h.end(), k) == h.end()) h.push_back(k);
        }
        shapes.swap(left);
        if (round == 1) findShapes(m, calm, label, opt, side, cell, kHonest / 2, shapes, homes); // the small faces, now that the large ones are known
        if (shapes.empty()) return rep;
    }
    // --- to which shapes a vertex goes: its own, and where two meet, the vertices on one side go to both
    const std::vector<V3> from = m.pos;
    std::vector<std::array<int, 4>> to(m.pos.size(), {-1, -1, -1, -1});
    std::vector<uint8_t> soft(m.pos.size(), 0); // places without an edge, where one surface should run into the next
    const double edge = std::cos(20 * kPi / 180);
    for (size_t v = 0; v < label.size(); v++) {
        if (label[v] < 0) continue;
        int c = 0;
        to[v][size_t(c++)] = label[v];
        for (uint32_t i = adj.start[v]; i < adj.start[v + 1] && c < 4; i++) {
            const int l = label[adj.nbr[i]];
            if (l == label[v]) continue;
            if (l < 0 || std::fabs(dot(shapes[size_t(l)].normal(from[v]), shapes[size_t(label[v])].normal(from[v]))) > edge) { soft[v] = 1; continue; }
            if (l > label[v]) continue;
            bool known = false;
            for (int k = 0; k < c; k++) known |= to[v][size_t(k)] == l;
            if (!known) to[v][size_t(c++)] = l;
        }
    }
    auto land = [&](V3 p, const std::array<int, 4>& t) { // the shortest way to where all of them meet
        for (int round = 0; round < (t[1] >= 0 ? 5 : 1); round++) {
            double a[3][3] = {}, w[3][3], r[3] = {};
            for (int l : t) {
                if (l < 0) break;
                const V3 n = shapes[size_t(l)].normal(p);
                const double d = shapes[size_t(l)].distance(p);
                for (int j = 0; j < 3; j++) { r[j] -= double(n[j]) * d; for (int i = 0; i < 3; i++) a[j][i] += double(n[j]) * double(n[i]); }
            }
            eigen(a, w);
            const double top = std::max({a[0][0], a[1][1], a[2][2]});
            for (int i = 0; i < 3; i++) {
                if (a[i][i] < 0.04 * top) continue; // almost the same direction: a smooth transition, no edge
                const double f = (w[0][i] * r[0] + w[1][i] * r[1] + w[2][i] * r[2]) / a[i][i];
                for (int j = 0; j < 3; j++) p[j] += float(f * w[j][i]);
            }
        }
        return p;
    };
    parallelFor(m.pos.size(), 2048, [&](size_t b, size_t e, int) {
        for (size_t v = b; v < e; v++) {
            if (to[v][0] < 0) continue;
            V3 p = land(from[v], to[v]);
            float mesh = 0; // on a coarse mesh the next vertex may be farther from the corner than the tolerance
            for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) mesh = std::max(mesh, length(from[adj.nbr[i]] - from[v]));
            if (length(p - from[v]) > std::max(3 * eps, 2 * mesh)) { to[v] = {label[v], -1, -1, -1}; p = land(from[v], to[v]); soft[v] = 1; }
            m.pos[v] = p;
        }
    });
    // --- two sides of a thin wall or a narrow gap must not pass through each other
    {
        Mesh before;
        before.pos = from;
        before.idx = m.idx;
        const Bvh bvh(before);
        parallelFor(m.pos.size(), 2048, [&](size_t b, size_t e, int) {
            for (size_t v = b; v < e; v++) {
                const V3 d = m.pos[v] - from[v];
                const float way = length(d);
                if (way < 1e-4f * eps) continue;
                const V3 n = m.nrm[v] * (dot(m.nrm[v], d) < 0 ? -1.f : 1.f); // straight in or out
                const float out = dot(n, d);
                const RayHit hit = bvh.raycast(from[v] + n * (0.02f * eps), n, 0, out * 2.5f + 0.05f * eps);
                if (hit.tri < 0) continue;
                const uint32_t* q = &m.idx[size_t(hit.tri) * 3];
                if (q[0] == v || q[1] == v || q[2] == v || dot(m.nrm[q[0]], m.nrm[v]) > 0) continue;
                m.pos[v] = from[v] + d * std::min(1.f, 0.4f * hit.t / std::max(out, 1e-12f));
                soft[v] = 1;
                to[v] = {label[v], -1, -1, -1};
            }
        });
    }
    // --- steps are spread over a band, and what belongs to no shape follows its neighbours, less and less
    std::vector<uint8_t> band(soft);
    {
        const int rings = 8;
        for (int it = 0; it < rings; it++) {
            std::vector<uint8_t> grow(band);
            parallelFor(band.size(), 8192, [&](size_t b, size_t e, int) {
                for (size_t v = b; v < e; v++)
                    if (!band[v] && to[v][1] < 0) for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) if (band[adj.nbr[i]]) { grow[v] = 1; break; }
            });
            band.swap(grow);
        }
        // Only the height over the old surface is passed on; vertices on edges also moved sideways and are left out.
        std::vector<float> way(m.pos.size()), o(m.pos.size());
        for (size_t v = 0; v < way.size(); v++) way[v] = dot(m.pos[v] - from[v], nrm[v]);
        for (int it = 0; it < 40; it++) {
            parallelFor(way.size(), 8192, [&](size_t b, size_t e, int) {
                for (size_t v = b; v < e; v++) {
                    o[v] = way[v];
                    if (!band[v]) continue;
                    float s = 0, c = 0;
                    for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) if (to[adj.nbr[i]][1] < 0) { s += way[adj.nbr[i]]; c++; }
                    if (c > 0) o[v] = s / c;
                }
            });
            way.swap(o);
        }
        for (size_t v = 0; v < way.size(); v++) if (band[v]) m.pos[v] = from[v] + nrm[v] * way[v];
    }
    // --- spread the vertices near the edges evenly within their face or along their edge, so that nothing folds
    {
        std::vector<uint8_t> near(m.pos.size(), 0), grow;
        for (size_t v = 0; v < near.size(); v++) near[v] = to[v][1] >= 0;
        for (int it = 0; it < 6; it++) {
            grow = near;
            for (size_t v = 0; v < near.size(); v++) if (!near[v]) for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) if (near[adj.nbr[i]]) { grow[v] = 1; break; }
            near.swap(grow);
        }
        std::vector<uint32_t> list;
        for (uint32_t v = 0; v < near.size(); v++) if (near[v] && label[v] >= 0 && !band[v]) list.push_back(v);
        std::vector<V3> o(list.size());
        for (int it = 0; it < 30; it++) {
            parallelFor(list.size(), 1024, [&](size_t b, size_t e, int) {
                for (size_t k = b; k < e; k++) {
                    const uint32_t v = list[k];
                    V3 s{0, 0, 0};
                    float c = 0;
                    for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) {
                        const uint32_t n = adj.nbr[i];
                        if (to[v][1] >= 0) { // along the edge: only what lies on all the same shapes
                            bool on = true;
                            for (int l : to[v]) if (l >= 0) { bool has = false; for (int q : to[n]) has |= q == l; on &= has; }
                            if (!on) continue;
                        }
                        s += m.pos[n];
                        c++;
                    }
                    o[k] = m.pos[v];
                    if (to[v][1] >= 0 && c != 2) continue; // corners and ends stay
                    if (c < 2) continue;
                    const V3 p = land(lerp(m.pos[v], s * (1 / c), 0.5f), to[v]);
                    if (length(p - from[v]) < 4 * eps) o[k] = p;
                }
            });
            for (size_t k = 0; k < list.size(); k++) m.pos[list[k]] = o[k];
        }
    }
    // --- where several vertices ended in the same corner, only one stays exactly there
    for (int round = 0; round < 4; round++) {
        std::vector<uint32_t> id;
        const size_t left = weldPositions(m, &id).pos.size();
        if (left == m.pos.size()) break;
        std::vector<uint8_t> used(left, 0);
        for (size_t v = 0; v < id.size(); v++) {
            if (!used[id[v]]) { used[id[v]] = 1; continue; }
            V3 s{0, 0, 0};
            for (uint32_t i = adj.start[v]; i < adj.start[v + 1]; i++) s += m.pos[adj.nbr[i]];
            m.pos[v] = lerp(m.pos[v], s * (1.f / float(std::max<uint32_t>(1, adj.start[v + 1] - adj.start[v]))), 0.03f * float(round + 1));
        }
    }
    computeNormals(m, true);
    size_t k = 0;
    for (size_t v = 0; v < label.size(); v++) if (label[v] >= 0) { k++; rep.moved += length(m.pos[v] - from[v]) / side; }
    rep.covered = double(k) / double(label.size());
    rep.moved /= double(std::max<size_t>(1, k));
    for (const Shape& q : shapes) if (q.size) (q.kind == Shape::Plane ? rep.planes : q.kind == Shape::Cylinder ? rep.cylinders : q.kind == Shape::Cone ? rep.cones : rep.balls)++;
    if (opt.verbose) std::printf("  flat and round faces: %zu planes, %zu cylinders, %zu cones and %zu balls hold %.0f %% of the surface, moved by %.3f %% on average\n", rep.planes, rep.cylinders, rep.cones, rep.balls, rep.covered * 100, rep.moved * 100);
    return rep;
}

} // namespace mk
