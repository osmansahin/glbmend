// Regular grid and exact distances on it. Internal to the repair stage.
#pragma once
#include "mk/math.hpp"
#include "mk/parallel.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace mk {

struct Grid {
    int nx, ny, nz;
    V3 org;
    float h;
    size_t size() const { return size_t(nx) * size_t(ny) * size_t(nz); }
    size_t at(int x, int y, int z) const { return (size_t(z) * size_t(ny) + size_t(y)) * size_t(nx) + size_t(x); }
    size_t stride(int a) const { return a == 0 ? 1 : a == 1 ? size_t(nx) : size_t(nx) * size_t(ny); }
    int dim(int a) const { return a == 0 ? nx : a == 1 ? ny : nz; }
};

// Squared Euclidean distance in voxels to nodes with seed(i) true, capped at (cap+1)^2.
template <class T, class Seed> std::vector<T> distanceField(const Grid& g, int cap, Seed seed) {
    const T far = T((cap + 1) * (cap + 1));
    std::vector<T> d(g.size());
    const size_t nx = size_t(g.nx), ny = size_t(g.ny), nz = size_t(g.nz);
    parallelFor(nz, 4, [&](size_t b, size_t e, int) {
        std::vector<T> tmp(nx * ny);
        for (size_t z = b; z < e; z++) {
            T* s = &d[z * nx * ny];
            for (size_t y = 0; y < ny; y++) {
                T* r = s + y * nx;
                int run = cap + 1;
                for (size_t x = 0; x < nx; x++) {
                    run = seed(z * nx * ny + y * nx + x) ? 0 : std::min(run + 1, cap + 1);
                    r[x] = T(run);
                }
                run = cap + 1;
                for (size_t x = nx; x-- > 0;) {
                    run = std::min(int(r[x]), std::min(run + 1, cap + 1));
                    r[x] = T(run);
                }
                for (size_t x = 0; x < nx; x++) r[x] = T(r[x] * r[x]);
            }
            std::copy(s, s + nx * ny, tmp.begin());
            for (int k = 1; k <= cap; k++) {
                T k2 = T(k * k);
                for (size_t y = 0; y < ny; y++)
                    for (int sg = -1; sg <= 1; sg += 2) {
                        ptrdiff_t yy = ptrdiff_t(y) + sg * k;
                        if (yy < 0 || yy >= ptrdiff_t(ny)) continue;
                        T* o = s + y * nx;
                        const T* q = &tmp[size_t(yy) * nx];
                        for (size_t x = 0; x < nx; x++) o[x] = std::min<T>(o[x], T(q[x] + k2));
                    }
            }
        }
    });
    parallelFor(ny, 4, [&](size_t b, size_t e, int) {
        std::vector<T> tmp(nx * nz);
        for (size_t y = b; y < e; y++) {
            for (size_t z = 0; z < nz; z++) std::copy_n(&d[(z * ny + y) * nx], nx, &tmp[z * nx]);
            for (int k = 1; k <= cap; k++) {
                T k2 = T(k * k);
                for (size_t z = 0; z < nz; z++)
                    for (int sg = -1; sg <= 1; sg += 2) {
                        ptrdiff_t zz = ptrdiff_t(z) + sg * k;
                        if (zz < 0 || zz >= ptrdiff_t(nz)) continue;
                        T* o = &d[(z * ny + y) * nx];
                        const T* q = &tmp[size_t(zz) * nx];
                        for (size_t x = 0; x < nx; x++) o[x] = std::min<T>(o[x], T(q[x] + k2));
                    }
            }
            for (size_t z = 0; z < nz; z++) {
                T* o = &d[(z * ny + y) * nx];
                for (size_t x = 0; x < nx; x++) o[x] = std::min(o[x], far);
            }
        }
    });
    return d;
}
// 16 bits per node hold every intermediate sum up to a cap of 180; wider balls take 32 bits.
struct DistanceField {
    std::vector<uint16_t> small;
    std::vector<uint32_t> wide;
    uint32_t operator[](size_t i) const { return wide.empty() ? small[i] : wide[i]; }
};
template <class Seed> DistanceField distance2(const Grid& g, int cap, Seed seed) {
    DistanceField f;
    if (cap <= 180) f.small = distanceField<uint16_t>(g, cap, seed);
    else f.wide = distanceField<uint32_t>(g, cap, seed);
    return f;
}

} // namespace mk
