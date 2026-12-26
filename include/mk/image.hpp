// Float RGBA image with PNG/JPEG input and PNG output.
#pragma once
#include "math.hpp"
#include <string>
#include <vector>

namespace mk {

inline float srgbToLinear(float c) { return c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f); }
inline float linearToSrgb(float c) {
    c = saturate(c);
    return c <= 0.0031308f ? c * 12.92f : 1.055f * std::pow(c, 1 / 2.4f) - 0.055f;
}
inline V3 srgbToLinear(V3 c) { return {srgbToLinear(c.x), srgbToLinear(c.y), srgbToLinear(c.z)}; }
inline V3 linearToSrgb(V3 c) { return {linearToSrgb(c.x), linearToSrgb(c.y), linearToSrgb(c.z)}; }
inline float luminance(V3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }
V3 linearToLab(V3 c);

struct Image {
    int w = 0, h = 0;
    std::vector<V4> px; // row 0 is the top row
    Image() = default;
    Image(int w_, int h_, V4 fill = {0, 0, 0, 1}) : w(w_), h(h_), px(size_t(w_) * size_t(h_), fill) {}
    V4& at(int x, int y) { return px[size_t(y) * size_t(w) + size_t(x)]; }
    const V4& at(int x, int y) const { return px[size_t(y) * size_t(w) + size_t(x)]; }
    const V4& clamped(int x, int y) const { return at(std::clamp(x, 0, w - 1), std::clamp(y, 0, h - 1)); }
    // Bilinear sample, pixel centres at +0.5.
    V4 sample(float x, float y) const;
    V4 texture(V2 uv) const; // the same with glTF texture coordinates, which repeat outside of 0..1
};

// Loads raw encoded values in [0,1] (no colour conversion). Throws on failure.
Image loadImage(const std::string& path);
Image decodeImage(const uint8_t* data, size_t size);
void savePng(const std::string& path, const Image& im, bool alpha = false);
std::vector<uint8_t> encodePng(const Image& im, bool alpha = false);
Image resizeBox(const Image& im, int factor);
Image resizeTo(const Image& im, int w, int h);

} // namespace mk
