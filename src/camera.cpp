#include "mk/camera.hpp"
#include "mk/parallel.hpp"
#include "mk/render.hpp"
#include "meshoptimizer.h"
#include <array>
#include <cstdio>
#include <functional>
#include <stdexcept>

namespace mk {

// ---------------------------------------------------------------- camera model
static void basis(const FitCamera& c, D3& right, D3& up, D3& dir) {
    dir = directionFromAzimuth(c.azimuth, c.elevation);
    right = normalize(cross(D3{0, 1, 0}, dir));
    up = cross(dir, right);
    double r = c.roll * kPi / 180;
    D3 a = right * std::cos(r) + up * std::sin(r), b = up * std::cos(r) - right * std::sin(r);
    right = a;
    up = b;
}
Mat4 FitCamera::clipMatrix() const {
    D3 r, u, d;
    basis(*this, r, u, d);
    double f = scale * distance;
    // depth z = distance - dot(p - target, d)
    double zn = distance * 0.05, zf = distance * 4;
    Mat4 m;
    double zc = distance + dot(target, d);
    double ax = 2 * cx / w - 1, ay = 1 - 2 * cy / h;
    double A = (zf + zn) / (zf - zn), B = -2 * zf * zn / (zf - zn);
    for (int i = 0; i < 3; i++) {
        m.at(0, i) = 2 * f / w * r[i] - ax * d[i];
        m.at(1, i) = 2 * f / h * u[i] - ay * d[i];
        m.at(2, i) = -A * d[i];
        m.at(3, i) = -d[i];
    }
    m.at(0, 3) = -2 * f / w * dot(r, target) + ax * zc;
    m.at(1, 3) = -2 * f / h * dot(u, target) + ay * zc;
    m.at(2, 3) = A * zc + B;
    m.at(3, 3) = zc;
    return m;
}
D3 FitCamera::eye() const {
    D3 r, u, d;
    basis(*this, r, u, d);
    return target + d * distance;
}
V3 FitCamera::project(V3 p) const {
    D3 r, u, d;
    basis(*this, r, u, d);
    D3 q = D3(p) - target;
    double z = distance - dot(q, d), f = scale * distance;
    return {float(cx + f * dot(q, r) / z), float(cy - f * dot(q, u) / z), float(z)};
}
double FitCamera::fovDegrees() const { return 2 * std::atan(h / 2.0 / (scale * distance)) * 180 / kPi; }
FitCamera FitCamera::scaled(double s) const {
    FitCamera c = *this;
    c.scale *= s;
    c.cx *= s;
    c.cy *= s;
    c.w = int(std::lround(w * s));
    c.h = int(std::lround(h * s));
    return c;
}

V2 Warp::at(float x, float y) const {
    if (d.empty()) return {0, 0};
    float fx = clampf(x / float(w) * float(gw - 1), 0, float(gw - 1) - 1e-3f), fy = clampf(y / float(h) * float(gh - 1), 0, float(gh - 1) - 1e-3f);
    int ix = int(fx), iy = int(fy);
    float tx = fx - float(ix), ty = fy - float(iy);
    // Quadratic easing would leave plateaus; plain bilinear on a fine enough grid is smooth in practice.
    const V2 *a = &d[size_t(iy * gw + ix)], *b = a + gw;
    return (a[0] * (1 - tx) + a[1] * tx) * (1 - ty) + (b[0] * (1 - tx) + b[1] * tx) * ty;
}

// ---------------------------------------------------------------- simplification
// One reduction with retries. `rounds` and `grow` say how hard it tries to avoid pinched edges;
// *pinched tells whether some are left.
static Mesh reduceOnce(const Mesh& in, size_t target, float* error, bool manifold, int rounds, int grow, bool* pinched) {
    // The library is a quadric simplifier (Garland and Heckbert 1997). It can pinch thin parts so
    // that an edge gets four triangles; those spots are locked and the run repeated.
    std::vector<uint8_t> lock(in.pos.size(), 0);
    Mesh o;
    *pinched = false;
    for (int round = 0; round < rounds; round++) {
        std::vector<uint32_t> idx(in.idx.size());
        float err = 0;
        size_t n = meshopt_simplifyWithAttributes(idx.data(), in.idx.data(), in.idx.size(), &in.pos[0].x, in.pos.size(), sizeof(V3), nullptr, 0, nullptr, 0, lock.data(), target * 3, 1.0f, 0, &err);
        idx.resize(n);
        if (error) *error = err;
        std::vector<uint64_t> e;
        e.reserve(n);
        for (size_t i = 0; i < n; i += 3)
            for (size_t k = 0; k < 3; k++) {
                uint64_t a = idx[i + k], b = idx[i + (k + 1) % 3];
                e.push_back(a < b ? a << 32 | b : b << 32 | a);
            }
        std::sort(e.begin(), e.end());
        std::vector<uint32_t> bad;
        for (size_t i = 0; i + 2 < e.size(); i++)
            if (e[i] == e[i + 2]) { bad.push_back(uint32_t(e[i] >> 32)); bad.push_back(uint32_t(e[i])); }
        o = in;
        o.idx = std::move(idx);
        *pinched = !bad.empty();
        if (bad.empty() || !manifold || round + 1 == rounds) break;
        // Lock a small neighbourhood of the original mesh around every offending edge.
        std::vector<uint8_t> mark(in.pos.size(), 0);
        for (uint32_t v : bad) mark[v] = 1;
        for (int ring = 0; ring < 3 + round * grow; ring++) {
            std::vector<uint8_t> m2 = mark;
            for (size_t i = 0; i < in.idx.size(); i += 3)
                if (mark[in.idx[i]] || mark[in.idx[i + 1]] || mark[in.idx[i + 2]]) m2[in.idx[i]] = m2[in.idx[i + 1]] = m2[in.idx[i + 2]] = 1;
            mark.swap(m2);
        }
        for (size_t v = 0; v < mark.size(); v++) lock[v] |= mark[v];
    }
    compact(o);
    return o;
}

Mesh decimate(const Mesh& in, size_t target, float* error, bool manifold) {
    if (in.triangleCount() <= target) return in;
    bool pinched = false;
    Mesh o = reduceOnce(in, target, error, manifold, 8, 0, &pinched);
    if (!manifold || (!pinched && o.triangleCount() <= target + target / 4)) return o;
    const Mesh first = pinched ? in : o; // clean, but perhaps far too large
    // Wicker and openwork pinch in many places, and locking them all in the dense mesh keeps far
    // too many triangles. From a clean mesh of a few times the wanted size the locks are cheap.
    Mesh step = in;
    if (in.triangleCount() > 4 * target) step = decimate(in, 3 * target, nullptr, true);
    // Hundreds of openings may need more triangles than asked for: keep the smallest clean result.
    // (With everything locked the mesh comes back clean but whole, so the first one is not enough.)
    Mesh best = first.triangleCount() < step.triangleCount() ? first : step;
    for (size_t t = target; t < best.triangleCount(); t += t / 2)
        for (int grow : {0, 1}) {
            float e = 0;
            o = reduceOnce(step, t, &e, true, 24, grow, &pinched);
            if (pinched || o.triangleCount() >= best.triangleCount()) continue;
            best = std::move(o);
            if (error) *error = e;
            if (best.triangleCount() <= t + t / 4) return best;
        }
    return best;
}

// ---------------------------------------------------------------- edge maps
namespace {

struct Map2 {
    int w = 0, h = 0;
    std::vector<float> v;
    Map2() = default;
    Map2(int a, int b, float f = 0) : w(a), h(b), v(size_t(a) * size_t(b), f) {}
    float& at(int x, int y) { return v[size_t(y) * size_t(w) + size_t(x)]; }
    float at(int x, int y) const { return v[size_t(y) * size_t(w) + size_t(x)]; }
    float cl(int x, int y) const { return at(std::clamp(x, 0, w - 1), std::clamp(y, 0, h - 1)); }
};

// Two pass chamfer distance (Borgefors 1986) to nonzero mask pixels.
Map2 distanceTo(const std::vector<uint8_t>& mask, int w, int h) {
    Map2 d(w, h, 1e6f);
    for (size_t i = 0; i < mask.size(); i++)
        if (mask[i]) d.v[i] = 0;
    const float a = 0.9551f, b = 1.3693f;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            float v = d.at(x, y);
            if (x) v = std::min(v, d.at(x - 1, y) + a);
            if (y) {
                v = std::min(v, d.at(x, y - 1) + a);
                if (x) v = std::min(v, d.at(x - 1, y - 1) + b);
                if (x + 1 < w) v = std::min(v, d.at(x + 1, y - 1) + b);
            }
            d.at(x, y) = v;
        }
    for (int y = h - 1; y >= 0; y--)
        for (int x = w - 1; x >= 0; x--) {
            float v = d.at(x, y);
            if (x + 1 < w) v = std::min(v, d.at(x + 1, y) + a);
            if (y + 1 < h) {
                v = std::min(v, d.at(x, y + 1) + a);
                if (x) v = std::min(v, d.at(x - 1, y + 1) + b);
                if (x + 1 < w) v = std::min(v, d.at(x + 1, y + 1) + b);
            }
            d.at(x, y) = v;
        }
    return d;
}

struct RefMaps {
    int w, h;
    std::vector<uint8_t> mask, outline, inner;
    std::vector<V2> innerDir; // gradient direction
    Map2 dMask, dBg, dOutline, dInner;
    size_t area = 0;
};

std::vector<uint8_t> outlineOf(const std::vector<uint8_t>& m, int w, int h) {
    std::vector<uint8_t> o(m.size(), 0);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            size_t i = size_t(y) * size_t(w) + size_t(x);
            if (!m[i]) continue;
            o[i] = x == 0 || y == 0 || x + 1 == w || y + 1 == h || !m[i - 1] || !m[i + 1] || !m[i - size_t(w)] || !m[i + size_t(w)];
        }
    return o;
}

RefMaps referenceMaps(const Image& ref, double s) {
    RefMaps r;
    r.w = int(std::lround(ref.w * s));
    r.h = int(std::lround(ref.h * s));
    Image pre = ref;
    for (V4& p : pre.px) p = V4(srgbToLinear(p.xyz()) * p.w, p.w); // premultiplied linear
    Image im = resizeTo(pre, r.w, r.h);
    size_t n = im.px.size();
    r.mask.resize(n);
    std::vector<V3> lab(n);
    for (size_t i = 0; i < n; i++) {
        r.mask[i] = im.px[i].w > 0.5f;
        r.area += r.mask[i];
        lab[i] = linearToLab(im.px[i].xyz() * (1 / std::max(im.px[i].w, 1e-3f)));
    }
    r.outline = outlineOf(r.mask, r.w, r.h);
    std::vector<uint8_t> bg(n);
    for (size_t i = 0; i < n; i++) bg[i] = !r.mask[i];
    r.dMask = distanceTo(r.mask, r.w, r.h);
    r.dBg = distanceTo(bg, r.w, r.h);
    r.dOutline = distanceTo(r.outline, r.w, r.h);
    // Colour edges: chroma differences separate materials, shading mostly changes lightness.
    std::vector<V3> f(n);
    for (size_t i = 0; i < n; i++) f[i] = {lab[i].x * 0.35f, lab[i].y, lab[i].z};
    for (int it = 0; it < 2; it++) {
        std::vector<V3> g = f;
        for (int y = 1; y + 1 < r.h; y++)
            for (int x = 1; x + 1 < r.w; x++) {
                size_t i = size_t(y) * size_t(r.w) + size_t(x), W = size_t(r.w);
                if (r.dBg.v[i] < 2) continue;
                g[i] = f[i] * 0.25f + (f[i - 1] + f[i + 1] + f[i - W] + f[i + W]) * 0.125f + (f[i - W - 1] + f[i - W + 1] + f[i + W - 1] + f[i + W + 1]) * 0.0625f;
            }
        f.swap(g);
    }
    Map2 mag(r.w, r.h);
    r.innerDir.assign(n, {0, 0});
    for (int y = 1; y + 1 < r.h; y++)
        for (int x = 1; x + 1 < r.w; x++) {
            size_t i = size_t(y) * size_t(r.w) + size_t(x), W = size_t(r.w);
            if (r.dBg.v[i] < 3) continue;
            V3 gx = (f[i + 1] - f[i - 1]) * 2.f + (f[i + 1 + W] - f[i - 1 + W]) + (f[i + 1 - W] - f[i - 1 - W]);
            V3 gy = (f[i + W] - f[i - W]) * 2.f + (f[i + W + 1] - f[i - W + 1]) + (f[i + W - 1] - f[i - W - 1]);
            // Dominant direction of the colour structure tensor.
            float xx = dot(gx, gx), yy = dot(gy, gy), xy = dot(gx, gy);
            float th = 0.5f * std::atan2(2 * xy, xx - yy);
            mag.v[i] = std::sqrt(xx + yy) / 8;
            r.innerDir[i] = {std::cos(th), std::sin(th)};
        }
    r.inner.assign(n, 0);
    for (int y = 1; y + 1 < r.h; y++)
        for (int x = 1; x + 1 < r.w; x++) {
            size_t i = size_t(y) * size_t(r.w) + size_t(x);
            V2 d = r.innerDir[i];
            int ox = int(std::lround(d.x)), oy = int(std::lround(d.y));
            float m = mag.v[i];
            r.inner[i] = m > 3.2f && m >= mag.cl(x + ox, y + oy) && m >= mag.cl(x - ox, y - oy);
        }
    r.dInner = distanceTo(r.inner, r.w, r.h);
    return r;
}

struct ModelMaps {
    std::vector<uint8_t> mask, outline, inner;
};

ModelMaps modelMaps(const Mesh& m, const FitCamera& c, bool wantInner, bool parallel) {
    ModelMaps o;
    std::vector<V4> clip(m.pos.size());
    Mat4 M = c.clipMatrix();
    for (size_t i = 0; i < clip.size(); i++) clip[i] = M.mul(m.pos[i]);
    RasterBuffer rb;
    RasterOptions ro;
    ro.parallel = parallel;
    rasterize(clip.data(), clip.size(), m.idx.data(), m.triangleCount(), c.w, c.h, rb, ro);
    size_t n = rb.tri.size();
    o.mask.resize(n);
    for (size_t i = 0; i < n; i++) o.mask[i] = rb.tri[i] >= 0;
    o.outline = outlineOf(o.mask, c.w, c.h);
    o.inner.assign(n, 0);
    if (!wantInner) return o;
    // Depth steps and sharp creases.
    std::vector<float> z(n, 0);
    std::vector<V3> nr(n);
    for (size_t i = 0; i < n; i++) {
        if (rb.tri[i] < 0) continue;
        const uint32_t* q = &m.idx[size_t(rb.tri[i]) * 3];
        float u = rb.u[i], v = rb.v[i];
        z[i] = clip[q[0]].w * (1 - u - v) + clip[q[1]].w * u + clip[q[2]].w * v;
        nr[i] = normalize(interpolate(rb, i, m.nrm, m.idx.data()));
    }
    float px = float(1 / c.scale);
    size_t W = size_t(c.w);
    // Creases are measured over a fixed physical width so that the result does not depend on
    // the picture size: normals are compared k pixels to either side.
    const int k = std::max(1, int(std::lround(c.h * 0.005)));
    std::vector<float> cr(n * 2, 0.f);
    for (int y = k; y + k < c.h; y++)
        for (int x = k; x + k < c.w; x++) {
            size_t i = size_t(y) * W + size_t(x);
            if (!o.mask[i]) continue;
            for (int a = 0; a < 2; a++) {
                size_t st = a ? W : 1;
                size_t j = i + st, l = i - st * size_t(k), r = i + st * size_t(k);
                if (o.mask[j] && std::fabs(z[j] - z[i]) > 6 * px) o.inner[z[j] > z[i] ? i : j] = 1;
                if (o.mask[l] && o.mask[r] && std::fabs(z[l] - z[r]) < 8 * px * float(k)) cr[i * 2 + size_t(a)] = 1 - dot(nr[l], nr[r]);
            }
        }
    for (int y = k; y + k < c.h; y++)
        for (int x = k; x + k < c.w; x++) {
            size_t i = size_t(y) * W + size_t(x);
            for (int a = 0; a < 2; a++) {
                float v = cr[i * 2 + size_t(a)];
                if (v < 0.55f) continue;
                size_t st = a ? W : 1;
                bool top = true;
                for (int q = 1; q <= k && top; q++) top = v >= cr[(i - st * size_t(q)) * 2 + size_t(a)] && v > cr[(i + st * size_t(q)) * 2 + size_t(a)];
                if (top) o.inner[i] = 1;
            }
        }
    return o;
}

double iouOf(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    size_t i = 0, u = 0;
    for (size_t k = 0; k < a.size(); k++) { i += a[k] && b[k]; u += a[k] || b[k]; }
    return u ? double(i) / double(u) : 0;
}

// Mean distance between the outlines of model and picture, both ways, as a share of the size of the
// object in the picture. Unlike the overlap it does not punish thin parts for a shift of a pixel.
double outlineGap(const ModelMaps& mm, const RefMaps& r) {
    Map2 dm = distanceTo(mm.outline, r.w, r.h);
    double a = 0, b = 0;
    size_t na = 0, nb = 0;
    int x0 = r.w, x1 = 0, y0 = r.h, y1 = 0;
    for (size_t i = 0; i < mm.outline.size(); i++) {
        if (mm.outline[i]) { a += r.dOutline.v[i]; na++; }
        if (!r.outline[i]) continue;
        b += dm.v[i];
        nb++;
        int x = int(i % size_t(r.w)), y = int(i / size_t(r.w));
        x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y);
    }
    if (!na || !nb) return 1;
    return (a / double(na) + b / double(nb)) / 2 / std::max({1, x1 - x0, y1 - y0});
}

// Right directions of real models came to 0.3 to 0.9 % of the size, wrong ones to 0.9 to 5 %.
constexpr double kLookAroundOutline = 0.5, kDoubtfulOutline = 1.5;
// A second pose must be this much better to replace the level one; a short search may still miss by the slack.
constexpr double kClearlyBetter = 0.93, kSearchSlack = 1.25;

struct Score { double loss, iou, edge; };

Score evaluate(const Mesh& m, const FitCamera& c, const RefMaps& r, bool edges, bool parallel = false) {
    ModelMaps mm = modelMaps(m, c, edges, parallel);
    double miss = 0;
    const float cap = float(r.h) * 0.06f;
    for (size_t i = 0; i < mm.mask.size(); i++) {
        if (mm.mask[i] && !r.mask[i]) miss += 1 + std::min(cap, r.dMask.v[i]);
        else if (!mm.mask[i] && r.mask[i]) miss += 1 + std::min(cap, r.dBg.v[i]);
    }
    Score s;
    s.iou = iouOf(mm.mask, r.mask);
    s.loss = miss / double(r.area);
    s.edge = 0;
    if (edges) {
        const float ce = float(r.h) * 0.025f;
        std::vector<uint8_t> any = mm.inner;
        for (size_t i = 0; i < any.size(); i++) any[i] |= mm.outline[i];
        Map2 dm = distanceTo(any, r.w, r.h);
        double a = 0, b = 0;
        size_t na = 0, nb = 0;
        for (size_t i = 0; i < any.size(); i++) {
            if (r.inner[i]) { a += std::min(ce, dm.v[i]); na++; }
            if (mm.inner[i]) { b += std::min(ce, std::min(r.dInner.v[i], r.dOutline.v[i])); nb++; }
        }
        s.edge = na ? a / double(na) : 0;
        s.loss += (0.35 * s.edge + 0.15 * (nb ? b / double(nb) : 0)) / ce;
    }
    return s;
}

// Nelder and Mead (1965) downhill simplex.
double nelderMead(std::vector<double>& x, const std::vector<double>& step, int iters, const std::function<double(const std::vector<double>&)>& f) {
    size_t n = x.size();
    std::vector<std::vector<double>> p(n + 1, x);
    std::vector<double> v(n + 1);
    for (size_t i = 0; i < n; i++) p[i + 1][i] += step[i];
    for (size_t i = 0; i <= n; i++) v[i] = f(p[i]);
    for (int it = 0; it < iters; it++) {
        std::vector<size_t> o(n + 1);
        for (size_t i = 0; i <= n; i++) o[i] = i;
        std::sort(o.begin(), o.end(), [&](size_t a, size_t b) { return v[a] < v[b]; });
        size_t hi = o[n], lo = o[0];
        if (v[hi] - v[lo] < 1e-6) break;
        std::vector<double> c(n, 0);
        for (size_t i = 0; i <= n; i++)
            if (i != hi) for (size_t k = 0; k < n; k++) c[k] += p[i][k] / double(n);
        auto along = [&](double t) {
            std::vector<double> q(n);
            for (size_t k = 0; k < n; k++) q[k] = c[k] + (p[hi][k] - c[k]) * t;
            return q;
        };
        auto r = along(-1);
        double fr = f(r);
        if (fr < v[lo]) {
            auto e = along(-2);
            double fe = f(e);
            if (fe < fr) { p[hi] = e; v[hi] = fe; } else { p[hi] = r; v[hi] = fr; }
        } else if (fr < v[o[n - 1]]) {
            p[hi] = r; v[hi] = fr;
        } else {
            auto k = along(fr < v[hi] ? -0.5 : 0.5);
            double fk = f(k);
            if (fk < std::min(fr, v[hi])) { p[hi] = k; v[hi] = fk; }
            else for (size_t i = 0; i <= n; i++) {
                if (i == lo) continue;
                for (size_t q = 0; q < n; q++) p[i][q] = p[lo][q] + 0.5 * (p[i][q] - p[lo][q]);
                v[i] = f(p[i]);
            }
        }
    }
    size_t b = size_t(std::min_element(v.begin(), v.end()) - v.begin());
    x = p[b];
    return v[b];
}

struct Box { double x0, y0, x1, y1; };
Box maskBox(const std::vector<uint8_t>& m, int w, int h) {
    Box b{1e9, 1e9, -1e9, -1e9};
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            if (m[size_t(y) * size_t(w) + size_t(x)]) {
                b.x0 = std::min(b.x0, double(x)); b.x1 = std::max(b.x1, x + 1.0);
                b.y0 = std::min(b.y0, double(y)); b.y1 = std::max(b.y1, y + 1.0);
            }
    return b;
}

// Local edge tangent by principal axis of the edge pixels in a small window (unit vector or zero).
std::vector<V2> edgeTangents(const std::vector<uint8_t>& e, int w, int h) {
    std::vector<V2> t(e.size(), {0, 0});
    const int r = 4;
    for (int y = r; y + r < h; y++)
        for (int x = r; x + r < w; x++) {
            size_t i = size_t(y) * size_t(w) + size_t(x);
            if (!e[i]) continue;
            float xx = 0, yy = 0, xy = 0;
            for (int j = -r; j <= r; j++)
                for (int k = -r; k <= r; k++)
                    if (e[size_t(y + j) * size_t(w) + size_t(x + k)]) { xx += float(k * k); yy += float(j * j); xy += float(k * j); }
            float an = 0.5f * std::atan2(2 * xy, xx - yy), aniso = std::sqrt((xx - yy) * (xx - yy) + 4 * xy * xy) / std::max(1.f, xx + yy);
            if (aniso > 0.4f) t[i] = {std::cos(an), std::sin(an)};
        }
    return t;
}

// Nearest edge pixel search with compatible direction.
bool findEdge(const std::vector<uint8_t>& e, const std::vector<V2>& tan, V2 dir, int w, int h, int x, int y, int rad, int& bx, int& by) {
    int best = rad * rad + 1;
    for (int j = std::max(0, y - rad); j <= std::min(h - 1, y + rad); j++)
        for (int i = std::max(0, x - rad); i <= std::min(w - 1, x + rad); i++) {
            if (!e[size_t(j) * size_t(w) + size_t(i)]) continue;
            int d = (i - x) * (i - x) + (j - y) * (j - y);
            if (d >= best) continue;
            V2 o = tan[size_t(j) * size_t(w) + size_t(i)];
            if (dot(o, o) > 0 && dot(dir, dir) > 0 && std::fabs(dot(o, dir)) < 0.8f) continue;
            best = d;
            bx = i;
            by = j;
        }
    return best <= rad * rad;
}

} // namespace

std::string maskProblem(const Image& im) {
    size_t in = 0;
    for (const V4& p : im.px) in += p.w > 0.5f;
    if (double(in) > 0.99 * double(im.px.size())) return "the picture has no mask: cut the object out so that the alpha channel is transparent around it";
    if (double(in) < 0.0005 * double(im.px.size())) return "the picture's mask is empty: the alpha channel must be opaque on the object";
    return "";
}

FitResult fitCamera(const Mesh& full, const Image& ref, const FitOptions& given) {
    FitOptions opt = given;
    const bool searched = !std::isfinite(opt.azimuth), anyElevation = !std::isfinite(opt.elevation);
    if (anyElevation) opt.elevation = 0;
    std::string problem = maskProblem(ref);
    if (!problem.empty()) throw std::runtime_error(problem);
    FitResult out;
    Mesh m = decimate(full, 60000);
    computeNormals(m);
    // The search starts and steps suit an object of about one unit. A power of two keeps the
    // coordinates exact.
    V3 size = boundsOf(m).size();
    const float unit = std::exp2(-std::round(std::log2(std::max({size.x, size.y, size.z, 1e-30f}))));
    for (V3& p : m.pos) p = p * unit;
    Bounds b = boundsOf(m);
    const double s1 = 256.0 / std::max(ref.w, ref.h), s2 = 512.0 / std::max(ref.w, ref.h);
    RefMaps r1 = referenceMaps(ref, s1), r2 = referenceMaps(ref, s2);

    // Near-orthographic view stretched to the bounding box of the alpha mask.
    auto towards = [&](double az, double dist, double el, const RefMaps& r) {
        FitCamera c;
        c.azimuth = az;
        c.elevation = el;
        c.target = D3(b.center());
        c.distance = dist;
        c.w = r.w;
        c.h = r.h;
        c.cx = r.w / 2.0;
        c.cy = r.h / 2.0;
        c.scale = r.h * 0.5;
        Box rb = maskBox(r.mask, r.w, r.h);
        for (int k = 0; k < 4; k++) {
            Box mb = maskBox(modelMaps(m, c, false, false).mask, r.w, r.h);
            if (mb.x1 < mb.x0) break;
            double f = std::sqrt((rb.x1 - rb.x0) * (rb.y1 - rb.y0) / ((mb.x1 - mb.x0) * (mb.y1 - mb.y0)));
            double ox = (mb.x0 + mb.x1) / 2 - c.cx, oy = (mb.y0 + mb.y1) / 2 - c.cy;
            c.scale *= f;
            c.cx = (rb.x0 + rb.x1) / 2 - ox * f;
            c.cy = (rb.y0 + rb.y1) / 2 - oy * f;
        }
        return c;
    };
    auto initial = [&](double dist, double el, const RefMaps& r) { return towards(opt.azimuth, dist, el, r); };

    auto pack = [](const FitCamera& c) { return std::vector<double>{c.azimuth / 10, c.elevation / 10, c.roll / 5, std::log(c.distance) * 3, std::log(c.scale) * 20, c.cx / c.w * 20, c.cy / c.h * 20}; };
    auto unpack = [&](const std::vector<double>& x, const FitCamera& t) {
        FitCamera c = t;
        c.azimuth = x[0] * 10; c.elevation = x[1] * 10; c.roll = x[2] * 5;
        c.distance = std::exp(x[3] / 3); c.scale = std::exp(x[4] / 20);
        c.cx = x[5] / 20 * c.w; c.cy = x[6] / 20 * c.h;
        return c;
    };
    const double diag = length(D3(b.size()));
    auto objectiveNear = [&](double az, const RefMaps& r, const FitCamera& t, bool edges) {
        return [&, az, t, edges](const std::vector<double>& x) {
            FitCamera c = unpack(x, t);
            // Soft limits around the approximate direction given by the user; cameras
            // inside the object or tilted beyond reason are rejected.
            double pen = 0;
            pen += std::max(0.0, std::fabs(c.azimuth - az) - opt.azimuthTolerance) * 0.05;
            pen += std::max(0.0, std::fabs(c.elevation - opt.elevation) - opt.elevationTolerance) * 0.05;
            pen += std::max(0.0, std::fabs(c.roll) - 5) * 0.05;
            if (c.distance < diag * 0.8) return 1e3 + diag / c.distance;
            pen += 0.002 * std::pow(c.roll / 3, 2);
            return evaluate(m, c, r, edges).loss + pen;
        };
    };
    auto objective = [&](const RefMaps& r, const FitCamera& t, bool edges) { return objectiveNear(opt.azimuth, r, t, edges); };

    // Tries the whole circle: a rough score every 15 degrees, then a short fit of the best few.
    // Pictures are often taken from slightly above, so the fit starts level and from above.
    // Returns the candidates, best first, at least 30 degrees apart.
    struct Direction { double loss, az, el; };
    auto searchCircle = [&] {
        const RefMaps r0 = referenceMaps(ref, 128.0 / std::max(ref.w, ref.h));
        std::vector<Direction> rough(24), best;
        parallelFor(rough.size(), 1, [&](size_t bi, size_t ei, int) {
            for (size_t i = bi; i < ei; i++) {
                double az = double(i) * 15;
                rough[i] = {evaluate(m, towards(az, 2.6 * diag / 1.5, opt.elevation, r0), r0, opt.edges).loss, az, opt.elevation};
            }
        });
        auto apart = [](double a, double q) { return std::fabs(std::remainder(a - q, 360.0)); };
        auto keep = [&](std::vector<Direction>& v, size_t n) {
            std::sort(v.begin(), v.end(), [](auto& p, auto& q) { return p.loss < q.loss; });
            std::vector<Direction> k;
            for (auto& c : v) {
                bool isNew = k.size() < n;
                for (auto& o : k) isNew = isNew && apart(c.az, o.az) > 29;
                if (isNew) k.push_back(c);
            }
            v = k;
        };
        keep(rough, 6);
        best.resize(rough.size() * 2);
        parallelFor(best.size(), 1, [&](size_t bi, size_t ei, int) {
            for (size_t i = bi; i < ei; i++) {
                const double az0 = rough[i / 2].az;
                FitCamera c = towards(az0, 2.6 * diag / 1.5, opt.elevation + (i % 2 ? std::min(15.0, opt.elevationTolerance) : 0.0), r1);
                auto x = pack(c);
                double v = nelderMead(x, {0.6, 0.4, 0.2, 0.5, 0.4, 0.2, 0.2}, 160, objectiveNear(az0, r1, c, opt.edges));
                FitCamera got = unpack(x, c);
                double az = std::fmod(got.azimuth, 360.0);
                best[i] = {v, az < 0 ? az + 360 : az, got.elevation};
            }
        });
        keep(best, 8);
        if (opt.verbose)
            for (auto& q : best) std::printf("  direction %.0f, elevation %.0f: loss %.4f\n", q.az, q.el, q.loss);
        return best;
    };
    struct Start { double d, el; };
    struct Pose { double loss = 1e30; FitCamera cam; double azimuth = 0, rival = -1; };
    // Fits the camera around opt.elevation, and around opt.azimuth or, after a search, any direction.
    // Gives up when the search finds nothing below `limit`. The loss is free of the penalties, so
    // that poses found around different elevations compare.
    auto fitPose = [&](double limit) {
        Pose p;
        p.azimuth = opt.azimuth;
        double startElevation = opt.elevation;
        if (searched) {
            auto found = searchCircle();
            if (found[0].loss > limit) return p;
            p.azimuth = opt.azimuth = found[0].az;
            // The starts below cover 6 degrees to either side; let one of them begin at this elevation.
            startElevation = std::clamp(found[0].el, opt.elevation - opt.elevationTolerance, opt.elevation + opt.elevationTolerance);
            if (found.size() > 1 && found[1].loss < found[0].loss * 1.15) p.rival = found[1].az;
        }
        std::vector<Start> starts;
        for (double d : {1.6, 2.6, 5.0})
            for (double e : {-1.0, 1.0}) starts.push_back({d * diag / 1.5, startElevation + e * std::min(6.0, opt.elevationTolerance)});
        std::vector<std::pair<double, std::vector<double>>> res(starts.size());
        parallelFor(starts.size(), 1, [&](size_t bi, size_t ei, int) {
            for (size_t i = bi; i < ei; i++) {
                FitCamera c = initial(starts[i].d, starts[i].el, r1);
                auto x = pack(c);
                auto f = objective(r1, c, opt.edges);
                nelderMead(x, {0.4, 0.4, 0.2, 0.5, 0.4, 0.2, 0.2}, 160, f);
                double v = nelderMead(x, {0.2, 0.2, 0.2, 0.4, 0.2, 0.1, 0.1}, 140, f);
                res[i] = {v, x};
            }
        });
        std::sort(res.begin(), res.end(), [](auto& p, auto& q) { return p.first < q.first; });
        if (opt.verbose)
            for (auto& q : res) {
                FitCamera c = unpack(q.second, initial(2, 0, r1));
                std::printf("  start result: loss %.4f az %.2f el %.2f roll %.2f dist %.2f fov %.1f\n", q.first, c.azimuth, c.elevation, c.roll, c.distance, c.fovDegrees());
            }
        // Refine the best candidates at twice the resolution.
        const FitCamera t = initial(50, opt.elevation, r2);
        size_t nr = std::min<size_t>(3, res.size());
        std::vector<std::pair<double, FitCamera>> fine(nr);
        parallelFor(nr, 1, [&](size_t bi, size_t ei, int) {
            for (size_t i = bi; i < ei; i++) {
                FitCamera low = t;
                low.w = r1.w;
                low.h = r1.h;
                FitCamera c = unpack(res[i].second, low).scaled(s2 / s1);
                c.w = t.w;
                c.h = t.h;
                auto x = pack(c);
                double v = nelderMead(x, {0.1, 0.1, 0.1, 0.2, 0.1, 0.05, 0.05}, 160, objective(r2, t, opt.edges));
                fine[i] = {v, unpack(x, t)};
            }
        });
        std::sort(fine.begin(), fine.end(), [](auto& p, auto& q) { return p.first < q.first; });
        p.cam = fine[0].second;
        p.loss = evaluate(m, p.cam, r2, opt.edges).loss;
        return p;
    };
    Pose pose = fitPose(1e30);
    out.report.rivalAzimuth = pose.rival;
    if (anyElevation) {
        // Seen from below and from above many objects have the same outline, and a level start then
        // ends on the wrong side. Look again from high above when the first fit is not clearly good.
        const double el = pose.cam.elevation, gap = outlineGap(modelMaps(m, pose.cam, false, true), r2) * 100;
        if (gap > kLookAroundOutline || el < -10 || el > opt.elevationTolerance - 5) {
            const FitOptions level = opt;
            opt.elevation = 50;
            opt.elevationTolerance = 25;
            Pose high = fitPose(evaluate(m, pose.cam.scaled(s1 / s2), r1, opt.edges).loss * kSearchSlack);
            if (opt.verbose && high.loss < 1e30) std::printf("  from above: azimuth %.0f elevation %.0f loss %.4f, level: azimuth %.0f elevation %.0f loss %.4f\n", high.cam.azimuth, high.cam.elevation, high.loss, pose.cam.azimuth, pose.cam.elevation, pose.loss);
            const bool better = high.loss < pose.loss * kClearlyBetter, close = std::max(high.loss, pose.loss) < std::min(high.loss, pose.loss) * 1.15;
            const bool apart = std::fabs(high.cam.elevation - el) > 12 || std::fabs(std::remainder(high.cam.azimuth - pose.cam.azimuth, 360.0)) > 25;
            const FitCamera other = better ? pose.cam : high.cam;
            if (better) {
                pose = high;
                out.report.rivalAzimuth = high.rival;
            } else opt = level;
            if (close && apart) {
                out.report.rivalAzimuth = std::fmod(std::fmod(other.azimuth, 360.0) + 360, 360.0);
                out.report.rivalElevation = other.elevation;
            }
        }
        out.report.fromBelow = pose.cam.elevation < -10;
    }
    opt.azimuth = pose.azimuth;
    FitCamera cam = pose.cam;
    Score before = evaluate(m, initial(50, opt.elevation, r2), r2, true);
    out.report.iouBefore = before.iou;
    out.report.edgeBefore = before.edge / r2.h * 100;
    Score sc = evaluate(m, cam, r2, true);
    out.report.iouCamera = out.report.iouAfter = sc.iou;
    out.report.edgeCamera = out.report.edgeAfter = sc.edge / r2.h * 100;
    out.report.outlineDistance = outlineGap(modelMaps(m, cam, false, true), r2) * 100;
    out.report.doubtful = out.report.outlineDistance > kDoubtfulOutline;
    if (out.report.outlineDistance > kLookAroundOutline && !searched) {
        double here = evaluate(m, cam.scaled(s1 / s2), r1, opt.edges).loss;
        auto found = searchCircle();
        if (found[0].loss < here * 0.8 && std::fabs(std::remainder(found[0].az - cam.azimuth, 360.0)) > 25) {
            out.report.betterAzimuth = found[0].az;
            out.report.doubtful = true;
        }
    }

    // --- elastic correction: pull model outlines and inner edges to their picture counterparts
    if (opt.elastic) {
        ModelMaps mm = modelMaps(m, cam, true, true);
        Warp w;
        w.gw = 65;
        w.gh = 65;
        w.w = r2.w;
        w.h = r2.h;
        w.d.assign(size_t(w.gw * w.gh), {0, 0});
        auto refOutTan = edgeTangents(r2.outline, r2.w, r2.h), refInTan = edgeTangents(r2.inner, r2.w, r2.h);
        auto outTan = edgeTangents(mm.outline, r2.w, r2.h), inTan = edgeTangents(mm.inner, r2.w, r2.h);
        const int full2 = std::max(3, int(opt.maxWarp * r2.h));
        for (int it = 0; it < 10; it++) {
            int rad = std::max(3, int(full2 * (1.0 - 0.07 * it)));
            std::vector<V2> num(w.d.size(), {0, 0});
            std::vector<float> den(w.d.size(), 0);
            auto splat = [&](float x, float y, V2 v, float wt) {
                float fx = clampf(x / float(w.w) * float(w.gw - 1), 0, float(w.gw) - 1.001f), fy = clampf(y / float(w.h) * float(w.gh - 1), 0, float(w.gh) - 1.001f);
                int ix = int(fx), iy = int(fy);
                float tx = fx - float(ix), ty = fy - float(iy);
                for (int k = 0; k < 4; k++) {
                    float q = wt * ((k & 1) ? tx : 1 - tx) * ((k >> 1) ? ty : 1 - ty);
                    size_t id = size_t((iy + (k >> 1)) * w.gw + ix + (k & 1));
                    num[id] = num[id] + v * q;
                    den[id] += q;
                }
            };
            for (int y = 0; y < r2.h; y++)
                for (int x = 0; x < r2.w; x++) {
                    size_t i = size_t(y) * size_t(r2.w) + size_t(x);
                    bool o = mm.outline[i], in = mm.inner[i];
                    if (!o && !in) continue;
                    V2 d = w.at(float(x) + 0.5f, float(y) + 0.5f);
                    int px = int(std::lround(float(x) + d.x)), py = int(std::lround(float(y) + d.y)), bx = 0, by = 0;
                    if (!findEdge(o ? r2.outline : r2.inner, o ? refOutTan : refInTan, o ? outTan[i] : inTan[i], r2.w, r2.h, px, py, o ? rad : rad * 2 / 3, bx, by)) continue;
                    V2 v{float(bx - px), float(by - py)};
                    float wt = o ? 1.f : 0.7f;
                    float dist = std::sqrt(dot(v, v));
                    splat(float(x) + 0.5f, float(y) + 0.5f, d + v, wt / (1 + dist * 0.15f));
                }
            // Diffuse the sparse displacements over the grid (screened membrane energy).
            float stiff = it < 4 ? 14.f : it < 7 ? 7.f : 3.f;
            std::vector<V2> f = w.d;
            for (int k = 0; k < 300; k++)
                for (int y = 0; y < w.gh; y++)
                    for (int x = 0; x < w.gw; x++) {
                        size_t i = size_t(y * w.gw + x);
                        V2 s{0, 0};
                        float c = 0;
                        if (x) { s = s + f[i - 1]; c++; }
                        if (y) { s = s + f[i - size_t(w.gw)]; c++; }
                        if (x + 1 < w.gw) { s = s + f[i + 1]; c++; }
                        if (y + 1 < w.gh) { s = s + f[i + size_t(w.gw)]; c++; }
                        float k0 = stiff;
                        f[i] = (num[i] + s * k0) * (1 / (den[i] + c * k0 + 0.02f));
                    }
            w.d = f;
        }
        double sum = 0, mx = 0;
        size_t cnt = 0;
        std::vector<uint8_t> warped(r2.mask.size(), 0);
        // Evaluate by pulling the picture mask through the warp at every model pixel.
        size_t inter = 0, onlyModel = 0;
        for (int y = 0; y < r2.h; y++)
            for (int x = 0; x < r2.w; x++) {
                size_t i = size_t(y) * size_t(r2.w) + size_t(x);
                V2 d = w.at(float(x) + 0.5f, float(y) + 0.5f);
                int qx = std::clamp(int(std::floor(float(x) + 0.5f + d.x)), 0, r2.w - 1), qy = std::clamp(int(std::floor(float(y) + 0.5f + d.y)), 0, r2.h - 1);
                bool rm = r2.mask[size_t(qy) * size_t(r2.w) + size_t(qx)];
                warped[i] = rm;
                inter += mm.mask[i] && rm;
                onlyModel += mm.mask[i] || rm;
                if (mm.mask[i]) {
                    double l = std::sqrt(dot(d, d));
                    sum += l;
                    mx = std::max(mx, l);
                    cnt++;
                }
            }
        out.report.iouAfter = double(inter) / double(std::max<size_t>(1, onlyModel));
        {
            std::vector<uint8_t> any = mm.inner;
            for (size_t i = 0; i < any.size(); i++) any[i] |= mm.outline[i];
            std::vector<uint8_t> moved(any.size(), 0);
            for (int y = 0; y < r2.h; y++)
                for (int x = 0; x < r2.w; x++)
                    if (any[size_t(y) * size_t(r2.w) + size_t(x)]) {
                        V2 d = w.at(float(x) + 0.5f, float(y) + 0.5f);
                        int qx = int(std::floor(float(x) + 0.5f + d.x)), qy = int(std::floor(float(y) + 0.5f + d.y));
                        if (qx >= 0 && qy >= 0 && qx < r2.w && qy < r2.h) moved[size_t(qy) * size_t(r2.w) + size_t(qx)] = 1;
                    }
            Map2 dm = distanceTo(moved, r2.w, r2.h);
            double e = 0;
            size_t ne = 0;
            for (size_t i = 0; i < any.size(); i++) if (r2.inner[i]) { e += std::min(float(r2.h) * 0.025f, dm.v[i]); ne++; }
            out.report.edgeAfter = ne ? e / double(ne) / r2.h * 100 : 0;
        }
        double up = double(ref.h) / r2.h;
        out.report.meanWarp = cnt ? sum / double(cnt) * up : 0;
        out.report.maxWarp = mx * up;
        w.w = ref.w;
        w.h = ref.h;
        for (V2& v : w.d) v = v * float(up);
        out.warp = w;
    }
    cam.target = cam.target / double(unit);
    cam.distance /= unit;
    cam.scale *= unit;
    out.cam = cam.scaled(double(ref.h) / r2.h);
    out.cam.w = ref.w;
    out.cam.h = ref.h;
    return out;
}

Image fitOverlay(const Mesh& full, const Image& ref, const FitResult& fit) {
    Mesh m = decimate(full, 200000);
    computeNormals(m);
    Image o = ref;
    for (V4& p : o.px) p = V4(p.xyz() * p.w + V3{0.3f, 0.3f, 0.3f} * (1 - p.w), 1);
    ModelMaps mm = modelMaps(m, fit.cam, true, true);
    for (int y = 0; y < ref.h; y++)
        for (int x = 0; x < ref.w; x++) {
            size_t i = size_t(y) * size_t(ref.w) + size_t(x);
            if (!mm.outline[i] && !mm.inner[i]) continue;
            V2 d = fit.warp.at(float(x) + 0.5f, float(y) + 0.5f);
            int qx = int(std::floor(float(x) + 0.5f + d.x)), qy = int(std::floor(float(y) + 0.5f + d.y));
            for (int k = 0; k < 4; k++) {
                int ax = qx + (k & 1), ay = qy + (k >> 1);
                if (ax >= 0 && ay >= 0 && ax < ref.w && ay < ref.h) o.at(ax, ay) = mm.outline[i] ? V4{0.1f, 1, 0.2f, 1} : V4{0, 0.9f, 1, 1};
            }
        }
    return o;
}

} // namespace mk
