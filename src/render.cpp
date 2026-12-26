#include "mk/render.hpp"
#include "mk/parallel.hpp"

namespace mk {

D3 directionFromAzimuth(double az, double el) {
    double a = az * kPi / 180, e = el * kPi / 180;
    return {std::cos(a) * std::cos(e), std::sin(e), -std::sin(a) * std::cos(e)};
}

ViewCamera orbitCamera(D3 target, double dist, double az, double el, double fovy, double aspect) {
    ViewCamera c;
    c.eye = target + directionFromAzimuth(az, el) * dist;
    c.view = lookAt(c.eye, target, {0, 1, 0});
    c.proj = perspective(fovy * kPi / 180, aspect, dist * 0.02, dist * 20);
    return c;
}

std::vector<V4> transformPoints(const Mat4& m, const std::vector<V3>& p) {
    std::vector<V4> o(p.size());
    parallelFor(p.size(), 65536, [&](size_t b, size_t e, int) {
        for (size_t i = b; i < e; i++) o[i] = m.mul(p[i]);
    });
    return o;
}

ViewCamera inspectionCamera(const Bounds& b, double az, double el, double u, double v, double span) {
    D3 dir = directionFromAzimuth(az, el), right = normalize(cross(D3{0, 1, 0}, dir)), up = cross(dir, right);
    D3 c(b.center()), s(b.size());
    double w = std::fabs(right.x) * s.x + std::fabs(right.y) * s.y + std::fabs(right.z) * s.z;
    double h = std::fabs(up.x) * s.x + std::fabs(up.y) * s.y + std::fabs(up.z) * s.z;
    D3 focus = c + right * ((u - 0.5) * w) + up * ((0.5 - v) * h);
    double size = std::max(w, h) * span, fov = 20 * kPi / 180;
    ViewCamera cam;
    double dist = size / 2 / std::tan(fov / 2);
    double diag = length(s);
    dist = std::max(dist, diag * 1.2);
    fov = 2 * std::atan(size / 2 / dist);
    cam.eye = focus + dir * dist;
    cam.view = lookAt(cam.eye, focus, {0, 1, 0});
    cam.proj = perspective(fov, 1, dist * 0.05, dist + diag * 2);
    return cam;
}

SurfacePoint surfaceAt(const Mesh& m, const Material& mt, size_t tri, float u, float v) {
    const uint32_t* q = &m.idx[tri * 3];
    const float s = 1 - u - v;
    auto mix = [&](const auto& a) { return a[q[0]] * s + a[q[1]] * u + a[q[2]] * v; };
    SurfacePoint r;
    r.albedo = mt.baseColor;
    r.normal = m.nrm.empty() ? V3{0, 0, 1} : normalize(mix(m.nrm));
    r.roughness = mt.roughness;
    r.metallic = mt.metallic;
    if (!m.col.empty()) r.albedo = r.albedo * mix(m.col);
    if (m.uv.empty()) return r;
    const V2 t = mix(m.uv);
    if (mt.baseColorTex.w) r.albedo = r.albedo * srgbToLinear(mt.baseColorTex.texture(t).xyz());
    if (mt.metallicRoughnessTex.w) {
        V4 o = mt.metallicRoughnessTex.texture(t);
        r.roughness *= o.y;
        r.metallic *= o.z;
        if (mt.occlusionInOrm) r.occlusion = o.x;
    }
    if (mt.normalTex.w && !m.tan.empty()) {
        const V3 tx = mix(m.tan).xyz(), bt = cross(r.normal, tx) * m.tan[q[0]].w, e = mt.normalTex.texture(t).xyz() * 2.f - V3{1, 1, 1};
        r.normal = normalize(tx * e.x + bt * e.y + r.normal * e.z);
    }
    return r;
}

Image renderView(const Model& model, const ViewCamera& cam, const ViewOptions& opt) {
    const Mesh& m = model.mesh;
    const Material& mt = model.material;
    int ss = std::max(1, opt.supersample), W = opt.w * ss, H = opt.h * ss;
    auto clip = transformPoints(cam.viewProj(), m.pos);
    RasterBuffer rb;
    rasterize(clip.data(), clip.size(), m.idx.data(), m.triangleCount(), W, H, rb);
    D3 fwd = normalize(D3{-cam.view.at(2, 0), -cam.view.at(2, 1), -cam.view.at(2, 2)});
    V3 toCam = -V3(fwd), right = V3(normalize(cross(fwd, D3{0, 1, 0}))), up = cross(right, V3(fwd));
    V3 key = normalize(toCam * 0.8f + up * 0.7f - right * 0.55f), fill = normalize(toCam * 0.7f + right * 0.8f + up * 0.1f);
    Image im(W, H, V4(opt.background, 1));
    parallelFor(size_t(H), 16, [&](size_t b, size_t e, int) {
        for (size_t i = b * size_t(W); i < e * size_t(W); i++) {
            if (rb.tri[i] < 0) continue;
            SurfacePoint sp = surfaceAt(m, mt, size_t(rb.tri[i]), rb.u[i], rb.v[i]);
            V3 n = sp.normal, alb = sp.albedo;
            float rough = sp.roughness, metal = sp.metallic;
            V3 p = interpolate(rb, i, m.pos, m.idx.data());
            V3 v = normalize(V3(cam.eye) - p);
            const uint32_t* q = &m.idx[size_t(rb.tri[i]) * 3];
            V3 gn = cross(m.pos[q[1]] - m.pos[q[0]], m.pos[q[2]] - m.pos[q[0]]);
            bool back = dot(gn, v) < 0;
            V3 c;
            if (opt.shade == Shade::Normal) {
                c = srgbToLinear(n * 0.5f + V3{0.5f, 0.5f, 0.5f});
            } else if (opt.shade == Shade::Albedo) {
                c = alb;
            } else {
                if (opt.shade == Shade::Clay) { alb = {0.55f, 0.53f, 0.5f}; rough = 0.7f; metal = 0; }
                float hemi = 0.5f + 0.5f * n.y;
                V3 li = V3{0.30f, 0.30f, 0.32f} * lerp(0.55f, 1.f, hemi) + V3{1.f, 0.97f, 0.92f} * (0.78f * std::max(0.f, dot(n, key))) + V3{0.8f, 0.9f, 1.f} * (0.22f * std::max(0.f, dot(n, fill)));
                V3 hv = normalize(key + v);
                float a = std::max(0.05f, rough * rough), nh = std::max(0.f, dot(n, hv)), dd = nh * nh * (a * a - 1) + 1;
                V3 f0 = lerp(V3{0.04f, 0.04f, 0.04f}, alb, metal);
                float spec = a * a / (4 * dd * dd) * std::max(0.f, dot(n, key));
                c = alb * li * (1 - 0.6f * metal) + f0 * std::min(spec, 4.f) * 0.5f;
                if (back) c = {0.35f, 0.02f, 0.3f}; // interior seen through a hole: make it obvious
            }
            im.px[i] = V4(c, 1);
        }
    });
    im = resizeBox(im, ss);
    for (V4& p : im.px) p = V4(linearToSrgb(p.xyz()), 1);
    return im;
}

Image hstack(const std::vector<Image>& ims) {
    int w = 0, h = 0;
    for (auto& i : ims) { w += i.w; h = std::max(h, i.h); }
    Image o(w, h, {0.2f, 0.2f, 0.2f, 1});
    int x = 0;
    for (auto& i : ims) {
        for (int y = 0; y < i.h; y++) std::copy_n(&i.at(0, y), i.w, &o.at(x, y));
        x += i.w;
    }
    return o;
}
Image vstack(const std::vector<Image>& ims) {
    int w = 0, h = 0;
    for (auto& i : ims) { h += i.h; w = std::max(w, i.w); }
    Image o(w, h, {0.2f, 0.2f, 0.2f, 1});
    int y0 = 0;
    for (auto& i : ims) {
        for (int y = 0; y < i.h; y++) std::copy_n(&i.at(0, y), i.w, &o.at(0, y0 + y));
        y0 += i.h;
    }
    return o;
}

} // namespace mk
