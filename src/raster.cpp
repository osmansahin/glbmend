#include "mk/raster.hpp"
#include "mk/parallel.hpp"

namespace mk {
namespace {

constexpr int kSub = 256;       // sub-pixel steps
constexpr double kGuard = 8.0;  // guard band in clip space units of w

struct ScreenTri {
    int64_t x[3], y[3];
    float z[3], iw[3];
    float bu[3], bv[3]; // barycentrics of the original triangle at each corner
    int32_t id;
    int y0, y1, x0, x1;
};
struct ClipVert { double x, y, z, w, u, v; };

double planeDist(const ClipVert& p, int plane) {
    switch (plane) {
    case 0: return p.z + p.w;
    case 1: return p.w - p.z;
    case 2: return p.x + kGuard * p.w;
    case 3: return kGuard * p.w - p.x;
    case 4: return p.y + kGuard * p.w;
    default: return kGuard * p.w - p.y;
    }
}

} // namespace

void rasterize(const V4* clip, size_t, const uint32_t* idx, size_t triCount, int w, int h, RasterBuffer& out, const RasterOptions& opt) {
    out.w = w;
    out.h = h;
    size_t np = size_t(w) * size_t(h);
    out.tri.assign(np, -1);
    out.u.assign(np, 0.f);
    out.v.assign(np, 0.f);
    out.z.assign(np, 1e30f);
    if (!triCount || !np) return;

    const int bandH = std::max(8, h / 48);
    const int bands = (h + bandH - 1) / bandH;
    const size_t grain = 16384;
    const size_t chunks = (triCount + grain - 1) / grain;
    struct Chunk {
        std::vector<ScreenTri> tris;
        std::vector<std::vector<uint32_t>> bin;
    };
    std::vector<Chunk> chunk(chunks);

    auto setup = [&](size_t c) {
        Chunk& ck = chunk[c];
        ck.bin.resize(size_t(bands));
        size_t tb = c * grain, te = std::min(triCount, tb + grain);
        ck.tris.reserve(te - tb);
        auto emit = [&](const ClipVert& a, const ClipVert& b, const ClipVert& d, int32_t id) {
            const ClipVert* p[3] = {&a, &b, &d};
            ScreenTri s;
            for (int k = 0; k < 3; k++) {
                double iw = 1.0 / p[k]->w;
                double sx = (p[k]->x * iw * 0.5 + 0.5) * w;
                double sy = (opt.flipY ? 0.5 - p[k]->y * iw * 0.5 : 0.5 + p[k]->y * iw * 0.5) * h;
                s.x[k] = llround(sx * kSub);
                s.y[k] = llround(sy * kSub);
                s.z[k] = float(p[k]->z * iw);
                s.iw[k] = float(iw);
                s.bu[k] = float(p[k]->u);
                s.bv[k] = float(p[k]->v);
            }
            int64_t area = (s.x[1] - s.x[0]) * (s.y[2] - s.y[0]) - (s.x[2] - s.x[0]) * (s.y[1] - s.y[0]);
            if (area == 0) return;
            bool front = opt.flipY ? area < 0 : area > 0; // counter-clockwise with y up
            if (opt.cullBack && !front) return;
            if (area < 0) {
                std::swap(s.x[1], s.x[2]); std::swap(s.y[1], s.y[2]); std::swap(s.z[1], s.z[2]);
                std::swap(s.iw[1], s.iw[2]); std::swap(s.bu[1], s.bu[2]); std::swap(s.bv[1], s.bv[2]);
            }
            int64_t mx = std::min({s.x[0], s.x[1], s.x[2]}), Mx = std::max({s.x[0], s.x[1], s.x[2]});
            int64_t my = std::min({s.y[0], s.y[1], s.y[2]}), My = std::max({s.y[0], s.y[1], s.y[2]});
            // First and last pixel centres inside the bounding box.
            auto first = [](int64_t a) { return int((a + kSub / 2 - 1) >> 8); };
            auto last = [](int64_t a) { return int((a - kSub / 2) >> 8); };
            s.x0 = std::max(0, first(mx)); s.x1 = std::min(w - 1, last(Mx));
            s.y0 = std::max(0, first(my)); s.y1 = std::min(h - 1, last(My));
            if (s.x0 > s.x1 || s.y0 > s.y1) return;
            s.id = id;
            uint32_t at = uint32_t(ck.tris.size());
            ck.tris.push_back(s);
            for (int b2 = s.y0 / bandH; b2 <= s.y1 / bandH; b2++) ck.bin[size_t(b2)].push_back(at);
        };
        for (size_t t = tb; t < te; t++) {
            ClipVert v[3];
            for (int k = 0; k < 3; k++) {
                V4 p = clip[idx[t * 3 + size_t(k)]];
                v[k] = {p.x, p.y, p.z, p.w, k == 1 ? 1.0 : 0.0, k == 2 ? 1.0 : 0.0};
            }
            int needs = 0;
            bool rejected = false;
            for (int pl = 0; pl < 6 && !rejected; pl++) {
                int neg = 0;
                for (auto& q : v) neg += planeDist(q, pl) < 0;
                if (neg == 3) rejected = true;
                if (neg) needs |= 1 << pl;
            }
            if (rejected) continue;
            if (!needs && v[0].w > 0 && v[1].w > 0 && v[2].w > 0) {
                emit(v[0], v[1], v[2], int32_t(t));
                continue;
            }
            // Sutherland-Hodgman against the violated planes.
            std::vector<ClipVert> poly(v, v + 3), tmp;
            for (int pl = 0; pl < 6; pl++) {
                if (!(needs >> pl & 1)) continue;
                tmp.clear();
                for (size_t i = 0; i < poly.size(); i++) {
                    const ClipVert &a = poly[i], &b = poly[(i + 1) % poly.size()];
                    double da = planeDist(a, pl), db = planeDist(b, pl);
                    if (da >= 0) tmp.push_back(a);
                    if ((da >= 0) != (db >= 0)) {
                        double s = da / (da - db);
                        tmp.push_back({a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, a.z + (b.z - a.z) * s,
                                       a.w + (b.w - a.w) * s, a.u + (b.u - a.u) * s, a.v + (b.v - a.v) * s});
                    }
                }
                poly.swap(tmp);
                if (poly.size() < 3) break;
            }
            if (poly.size() < 3) continue;
            bool ok = true;
            for (auto& q : poly) ok = ok && q.w > 1e-12;
            if (!ok) continue;
            for (size_t i = 1; i + 1 < poly.size(); i++) emit(poly[0], poly[i], poly[i + 1], int32_t(t));
        }
    };

    auto drawBand = [&](int b) {
        int by0 = b * bandH, by1 = std::min(h, by0 + bandH) - 1;
        for (Chunk& ck : chunk)
            for (uint32_t ti : ck.bin[size_t(b)]) {
                const ScreenTri& s = ck.tris[ti];
                int64_t A[3], B[3], C[3]; // edge k is opposite corner k
                for (int k = 0; k < 3; k++) {
                    int i = (k + 1) % 3, j = (k + 2) % 3;
                    int64_t dx = s.x[j] - s.x[i], dy = s.y[j] - s.y[i];
                    A[k] = -dy;
                    B[k] = dx;
                    C[k] = dy * s.x[i] - dx * s.y[i];
                    // Fill rule with y down and positive area: own top and left edges.
                    bool topLeft = dy < 0 || (dy == 0 && dx > 0);
                    if (!topLeft) C[k] -= 1;
                }
                double inv = 1.0 / double((s.x[1] - s.x[0]) * (s.y[2] - s.y[0]) - (s.x[2] - s.x[0]) * (s.y[1] - s.y[0]));
                int y0 = std::max(s.y0, by0), y1 = std::min(s.y1, by1);
                for (int y = y0; y <= y1; y++) {
                    int64_t py = int64_t(y) * kSub + kSub / 2, px = int64_t(s.x0) * kSub + kSub / 2;
                    int64_t e0 = A[0] * px + B[0] * py + C[0], e1 = A[1] * px + B[1] * py + C[1], e2 = A[2] * px + B[2] * py + C[2];
                    size_t o = out.index(s.x0, y);
                    for (int x = s.x0; x <= s.x1; x++, o++, e0 += A[0] * kSub, e1 += A[1] * kSub, e2 += A[2] * kSub) {
                        if ((e0 | e1 | e2) < 0) continue;
                        double l0 = double(e0) * inv, l1 = double(e1) * inv, l2 = 1 - l0 - l1;
                        float z = float(l0 * s.z[0] + l1 * s.z[1] + l2 * s.z[2]);
                        if (z >= out.z[o]) continue;
                        double w0 = l0 * s.iw[0], w1 = l1 * s.iw[1], w2 = l2 * s.iw[2], n = 1 / (w0 + w1 + w2);
                        out.z[o] = z;
                        out.tri[o] = s.id;
                        out.u[o] = float((w0 * s.bu[0] + w1 * s.bu[1] + w2 * s.bu[2]) * n);
                        out.v[o] = float((w0 * s.bv[0] + w1 * s.bv[1] + w2 * s.bv[2]) * n);
                    }
                }
            }
    };

    if (opt.parallel) {
        parallelFor(chunks, 1, [&](size_t b, size_t e, int) { for (size_t i = b; i < e; i++) setup(i); });
        parallelFor(size_t(bands), 1, [&](size_t b, size_t e, int) { for (size_t i = b; i < e; i++) drawBand(int(i)); });
    } else {
        for (size_t i = 0; i < chunks; i++) setup(i);
        for (int b = 0; b < bands; b++) drawBand(b);
    }
}

} // namespace mk
