#include "mk/mask.hpp"
#include "mk/parallel.hpp"
#include <array>
#include <stdexcept>

namespace mk {
namespace {

using Six = std::array<double, 6>;
Six basis(double x, double y) { return {1, x, y, x * x, x * y, y * y}; }

// Least squares for three channels at once; false when the points do not determine the surface.
bool solve(std::array<Six, 6> a, std::array<std::array<double, 3>, 6> b, std::array<std::array<double, 3>, 6>& x) {
    for (size_t i = 0; i < 6; i++) {
        size_t p = i;
        for (size_t r = i + 1; r < 6; r++) if (std::fabs(a[r][i]) > std::fabs(a[p][i])) p = r;
        if (std::fabs(a[p][i]) < 1e-9) return false;
        std::swap(a[i], a[p]);
        std::swap(b[i], b[p]);
        for (size_t r = 0; r < 6; r++) {
            if (r == i) continue;
            const double f = a[r][i] / a[i][i];
            for (size_t c = i; c < 6; c++) a[r][c] -= f * a[i][c];
            for (size_t c = 0; c < 3; c++) b[r][c] -= f * b[i][c];
        }
    }
    for (size_t i = 0; i < 6; i++) for (size_t c = 0; c < 3; c++) x[i][c] = b[i][c] / a[i][i];
    return true;
}

} // namespace

Image cutOut(const Image& photo, const MaskOptions& opt, MaskReport* reportOut) {
    const int w = photo.w, h = photo.h;
    if (w < 32 || h < 32) throw std::runtime_error("the photo is too small");
    if (!(opt.tolerance > 0 && opt.tolerance <= 10)) throw std::runtime_error("the tolerance must be above 0 and at most 10");
    MaskReport rep;
    const size_t n = photo.px.size(), W = size_t(w);
    std::vector<V3> lab(n);
    parallelFor(n, 65536, [&](size_t b, size_t e, int) { for (size_t i = b; i < e; i++) lab[i] = linearToLab(srgbToLinear(photo.px[i].xyz())); });

    // --- the background: a smooth change of colour, fitted to the border. What does not belong to it
    // (an object that reaches the border) loses its say from round to round.
    const int band = std::max(2, std::min(w, h) / 60);
    std::vector<size_t> rim;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            if (x >= band && y >= band && x < w - band && y < h - band) { x = w - band - 1; continue; }
            rim.push_back(size_t(y) * W + size_t(x));
        }
    auto at = [&](size_t i) { return basis(double(i % W) / w * 2 - 1, double(i / W) / h * 2 - 1); };
    std::array<std::array<double, 3>, 6> model{};
    auto background = [&](size_t i) {
        const Six q = at(i);
        V3 v{0, 0, 0};
        for (size_t k = 0; k < 6; k++) for (int c = 0; c < 3; c++) v[c] += float(q[k] * model[k][size_t(c)]);
        return v;
    };
    std::vector<float> off(rim.size(), 0);
    { // start from the median, which half of the border may not spoil
        for (int c = 0; c < 3; c++) {
            std::vector<float> v;
            for (size_t i : rim) v.push_back(lab[i][c]);
            std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
            model[0][size_t(c)] = v[v.size() / 2];
        }
        for (size_t k = 0; k < rim.size(); k++) off[k] = length(lab[rim[k]] - background(rim[k]));
    }
    auto median = [](std::vector<float> v) { std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end()); return double(v[v.size() / 2]); };
    for (int round = 0; round < 12; round++) {
        const double limit = std::max(1.5, 3 * median(off));
        std::array<Six, 6> a{};
        std::array<std::array<double, 3>, 6> b{}, x{};
        for (size_t k = 0; k < rim.size(); k++) {
            if (off[k] > limit) continue;
            const Six q = at(rim[k]);
            for (size_t i = 0; i < 6; i++) {
                for (size_t j = 0; j < 6; j++) a[i][j] += q[i] * q[j];
                for (int c = 0; c < 3; c++) b[i][size_t(c)] += q[i] * double(lab[rim[k]][c]);
            }
        }
        for (size_t i = 0; i < 6; i++) a[i][i] *= 1 + 1e-9;
        if (!solve(a, b, x)) break;
        model = x;
        for (size_t k = 0; k < rim.size(); k++) off[k] = length(lab[rim[k]] - background(rim[k]));
    }
    const double noise = rep.backgroundNoise = median(off);
    const float near = float(std::max(4.0, 4 * noise) * opt.tolerance);
    size_t plain = 0;
    for (float f : off) plain += f < near;
    if (noise > 6 || plain * 2 < rim.size()) throw std::runtime_error("the background is not plain; photograph the product in front of one even colour, or cut it out by hand");
    if (plain * 20 < rim.size() * 19) rep.warnings.push_back("something reaches the border of the photo; if the product is cut off there, its outline is not complete");

    // --- distance to the background, and how quickly the picture changes
    std::vector<float> dist(n), slope(n, 0);
    std::vector<V3> blur(n);
    parallelFor(size_t(h), 8, [&](size_t yb, size_t ye, int) {
        for (size_t y = yb; y < ye; y++)
            for (size_t x = 0; x < W; x++) {
                V3 s{0, 0, 0};
                int k = 0;
                for (size_t j = y ? y - 1 : 0; j <= std::min(size_t(h) - 1, y + 1); j++)
                    for (size_t i = x ? x - 1 : 0; i <= std::min(W - 1, x + 1); i++) { s += lab[j * W + i]; k++; }
                blur[y * W + x] = s / float(k);
                dist[y * W + x] = length(lab[y * W + x] - background(y * W + x));
            }
    });
    parallelFor(size_t(h), 8, [&](size_t yb, size_t ye, int) {
        for (size_t y = yb; y < ye; y++)
            for (size_t x = 0; x < W; x++) {
                const size_t l = y * W + (x > 1 ? x - 2 : 0), r = y * W + std::min(W - 1, x + 2), u = (y > 1 ? y - 2 : 0) * W + x, d = std::min(size_t(h) - 1, y + 2) * W + x;
                slope[y * W + x] = std::max(length(blur[l] - blur[r]), length(blur[u] - blur[d]));
            }
    });
    // A shadow is the background with less light: the same hue, darker, and without a hard edge. The
    // closer the hue, the quicker it may darken.
    const float finer = std::min(1.f, 1500.f / float(std::max(w, h))); // the same edge is softer in a larger photo
    auto shaded = [&](size_t i) {
        const V3 b = background(i), c = blur[i];
        if (!opt.shadow || c.x >= b.x || c.x < b.x * 0.4f) return false;
        const float k = c.x / b.x, hue = std::hypot(c.y - b.y * k, c.z - b.z * k) / float(opt.tolerance); // chroma shrinks with the light
        return hue < 4 && slope[i] < (hue < 2 ? 10.f : 4.f) * finer;
    };

    // --- follow it from the border inwards
    std::vector<uint8_t> open(n, 0);
    std::vector<size_t> st;
    auto enter = [&](size_t i) { if (!open[i] && (dist[i] < near || shaded(i))) { open[i] = 1; st.push_back(i); } };
    auto spread = [&] {
        while (!st.empty()) {
            const size_t i = st.back(), x = i % W;
            st.pop_back();
            if (x) enter(i - 1);
            if (x + 1 < W) enter(i + 1);
            if (i >= W) enter(i - W);
            if (i + W < n) enter(i + W);
        }
    };
    for (size_t i : rim) if (dist[i] < near) enter(i);
    spread();
    // Regions that are left: background behind openings of the object, the object itself, and crumbs.
    std::vector<uint32_t> id(n, 0);
    auto regions = [&](auto&& in, std::vector<size_t>& size) {
        std::fill(id.begin(), id.end(), 0u);
        size.assign(1, 0);
        for (size_t s = 0; s < n; s++) {
            if (id[s] || !in(s)) continue;
            const uint32_t c = uint32_t(size.size());
            size.push_back(0);
            id[s] = c;
            st.push_back(s);
            while (!st.empty()) {
                const size_t i = st.back(), x = i % W;
                st.pop_back();
                size[c]++;
                auto go = [&](size_t q) { if (!id[q] && in(q)) { id[q] = c; st.push_back(q); } };
                if (x) go(i - 1);
                if (x + 1 < W) go(i + 1);
                if (i >= W) go(i - W);
                if (i + W < n) go(i + W);
            }
        }
    };
    std::vector<size_t> size;
    if (opt.holes) {
        // Much closer to the background than asked of the outside: a white label on the product must stay.
        const float same = float(std::max(1.6, 2.2 * noise) * opt.tolerance);
        regions([&](size_t i) { return !open[i] && dist[i] < near; }, size);
        std::vector<double> sum(size.size(), 0);
        for (size_t i = 0; i < n; i++) if (id[i]) sum[id[i]] += double(dist[i]);
        std::vector<uint8_t> hole(size.size(), 0);
        for (size_t c = 1; c < size.size(); c++) {
            hole[c] = size[c] > n / 20000 + 12 && sum[c] / double(size[c]) < double(same);
            rep.holes += hole[c];
        }
        for (size_t i = 0; i < n; i++) if (id[i] && hole[id[i]]) open[i] = 1;
    }
    regions([&](size_t i) { return !open[i]; }, size);
    const size_t largest = *std::max_element(size.begin(), size.end());
    size_t object = 0;
    for (size_t i = 0; i < n; i++) {
        if (!open[i] && size[id[i]] * 50 < largest) open[i] = 1;
        object += !open[i];
    }
    regions([&](size_t i) { return open[i] != 0; }, size); // pinpricks inside the object
    for (size_t i = 0; i < n; i++) if (open[i] && size[id[i]] < n / 60000 + 6) { open[i] = 0; object++; }
    rep.objectShare = double(object) / double(n);
    if (rep.objectShare < 0.005) throw std::runtime_error("nothing stands out from the background");
    if (rep.objectShare > 0.97) throw std::runtime_error("the object fills the whole photo; leave some background around it");

    // --- soft edge: how far a border pixel is from the background towards the object next to it
    Image o(w, h, {0, 0, 0, 0});
    parallelFor(size_t(h), 8, [&](size_t yb, size_t ye, int) {
        for (size_t y = yb; y < ye; y++)
            for (size_t x = 0; x < W; x++) {
                const size_t i = y * W + x;
                bool border = false;
                float most = 0;
                size_t from = i;
                for (int j = -3; j <= 3; j++)
                    for (int k = -3; k <= 3; k++) {
                        const int xx = int(x) + k, yy = int(y) + j;
                        if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
                        const size_t q = size_t(yy) * W + size_t(xx);
                        if (std::abs(j) <= 2 && std::abs(k) <= 2) border |= open[q] != open[i];
                        if (!open[q] && dist[q] > most) { most = dist[q]; from = q; }
                    }
                V3 c = photo.px[i].xyz();
                float a = open[i] ? 0.f : 1.f;
                if (border && most > 0) {
                    a = saturate(dist[i] / std::max(most, 1e-3f));
                    if (open[i]) a = std::min(a, 0.5f);
                    c = photo.px[from].xyz(); // without the background that is mixed into the pixel
                }
                o.px[i] = V4(c, a);
            }
    });
    if (reportOut) *reportOut = rep;
    return o;
}

} // namespace mk
