#include "mk/scene.hpp"
#include "mk/bvh.hpp"
#include "mk/files.hpp"
#include "mk/parallel.hpp"
#include <array>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#ifndef _WIN32
#include <csignal>
#endif

namespace mk {
namespace {

uint32_t hash(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}
float rnd(uint32_t a, uint32_t b) { return float(hash(a * 0x9E3779B1u + hash(b))) / 4294967296.f; }
float noise2(float x, float y, uint32_t seed) {
    int ix = int(std::floor(x)), iy = int(std::floor(y));
    float fx = x - float(ix), fy = y - float(iy);
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    auto v = [&](int a, int b) { return rnd(uint32_t(a) * 73856093u ^ uint32_t(b) * 19349663u, seed); };
    return lerp(lerp(v(ix, iy), v(ix + 1, iy), fx), lerp(v(ix, iy + 1), v(ix + 1, iy + 1), fx), fy);
}
float fbm(float x, float y, uint32_t seed, int oct) {
    float s = 0, a = 0.5f;
    for (int i = 0; i < oct; i++) { s += a * noise2(x, y, seed + uint32_t(i)); x *= 2.03f; y *= 2.03f; a *= 0.5f; }
    return s;
}
void frame(V3 n, V3& t, V3& b) {
    float s = std::copysign(1.f, n.z), a = -1 / (s + n.z), c = n.x * n.y * a;
    t = {1 + s * n.x * n.x * a, s * c, -s * n.x};
    b = {c, s + n.y * n.y * a, -n.y};
}

const V3 kKeyDir = normalize(V3{-0.55f, 0.95f, 0.75f});
const V3 kKeyColor{4.1f, 3.55f, 2.85f};
const V3 kRimDir = normalize(V3{0.75f, 0.55f, -0.8f});
const V3 kRimColor{0.75f, 0.85f, 1.05f};
constexpr float kKeyRadius = 0.13f; // angular radius of the soft key light (radians)

// Studio surroundings: soft gradient with a large light panel, also used for reflections.
V3 environment(V3 d, float rough) {
    float t = 0.5f + 0.5f * d.y;
    V3 sky = lerp(V3{0.15f, 0.13f, 0.115f}, V3{0.42f, 0.45f, 0.52f}, smoothstep(0.25f, 1.f, t));
    float blur = 0.02f + rough * 0.6f;
    float k = smoothstep(0.93f - blur, 0.97f + blur * 0.05f, dot(d, kKeyDir));
    float r = smoothstep(0.86f - blur, 0.92f + blur * 0.05f, dot(d, kRimDir));
    return sky + kKeyColor * (k * lerp(1.7f, 0.5f, rough)) + kRimColor * (r * lerp(1.1f, 0.4f, rough));
}

struct Lit { V3 sky; float key, rim; }; // diffuse irradiance / pi from the surroundings, visibilities

struct Baked {
    Mesh mesh;                   // world space
    const Material* mat = nullptr;
    std::vector<Lit> light;      // per vertex of a refined light mesh = mesh vertices
};

Lit gather(const Bvh& bvh, V3 p, V3 n, float eps, int rays, uint32_t seed, bool plane) {
    V3 t, b;
    frame(n, t, b);
    Lit l{{0, 0, 0}, 0, 0};
    V3 o = p + n * eps;
    float r1 = rnd(seed, 1), r2 = rnd(seed, 2);
    for (int i = 0; i < rays; i++) {
        float a = (float(i) + r1) / float(rays), c = std::fmod(float(i) * 0.61803399f + r2, 1.f) * float(2 * kPi), rr = std::sqrt(a);
        V3 d = t * (rr * std::cos(c)) + b * (rr * std::sin(c)) + n * std::sqrt(1 - a);
        if (!plane && d.y < 0 && -o.y / d.y < 1e6f) {
            // Ground bounce: warm floor lit by the key light.
            if (!bvh.occluded(o, d, 0, std::max(0.f, -o.y / d.y))) l.sky += V3{0.20f, 0.14f, 0.10f};
            else l.sky += V3{0.03f, 0.02f, 0.018f};
            continue;
        }
        if (!bvh.occluded(o, d, 0, 1e6f)) l.sky += environment(d, 1.f) * 0.85f;
        else l.sky += V3{0.035f, 0.024f, 0.02f}; // interreflection between nearby surfaces
    }
    l.sky = l.sky / float(rays);
    int sr = std::max(8, rays / 3);
    auto vis = [&](V3 dir, float rad) {
        V3 u, v;
        frame(dir, u, v);
        int open = 0;
        for (int i = 0; i < sr; i++) {
            float q = std::sqrt((float(i) + r2) / float(sr)) * rad, c = std::fmod(float(i) * 0.61803399f + r1, 1.f) * float(2 * kPi);
            V3 d = normalize(dir + u * (q * std::cos(c)) + v * (q * std::sin(c)));
            if (dot(d, n) > 0) open += !bvh.occluded(o, d, 0, 1e6f);
        }
        return float(open) / float(sr);
    };
    if (dot(n, kKeyDir) > -0.1f) l.key = vis(kKeyDir, kKeyRadius);
    if (dot(n, kRimDir) > -0.1f) l.rim = vis(kRimDir, kKeyRadius);
    return l;
}

V3 shade(V3 alb, float rough, float metal, V3 n, V3 v, const Lit& l) {
    V3 f0 = lerp(V3{0.04f, 0.04f, 0.04f}, alb, metal);
    float nv = std::max(0.02f, dot(n, v));
    V3 c = alb * l.sky * (1 - metal);
    auto lamp = [&](V3 dir, V3 col, float vis) {
        float nl = dot(n, dir);
        float wrap = std::max(0.f, (nl + 0.08f) / 1.08f); // the lamp is an area, not a point
        if (vis <= 0 || wrap <= 0) return;
        c += alb * col * (wrap * vis * (1 - metal) / float(kPi) * 1.15f);
        if (nl <= 0) return;
        // GGX with Smith visibility (Walter et al. 2007) and Schlick's Fresnel.
        V3 h = normalize(dir + v);
        float a = std::max(0.08f, rough * rough), nh = std::max(0.f, dot(n, h)), d = nh * nh * (a * a - 1) + 1;
        float D = a * a / (float(kPi) * d * d), k = a * 0.5f;
        float V = 0.25f / ((nl * (1 - k) + k) * (nv * (1 - k) + k));
        float fr = std::pow(1 - std::max(0.f, dot(h, v)), 5.f) * (1 - 0.85f * rough);
        c += (f0 + (V3{1, 1, 1} - f0) * fr) * col * (std::min(D * V, 12.f) * nl * vis);
    };
    lamp(kKeyDir, kKeyColor, l.key);
    lamp(kRimDir, kRimColor, l.rim);
    V3 r = n * (2 * dot(n, v)) - v;
    float occ = saturate(luminance(l.sky) / 0.38f);
    float fr = std::pow(1 - nv, 5.f) * (1 - rough) * 0.8f;
    c += (f0 + (V3{1, 1, 1} - f0) * fr) * environment(r, rough) * occ * lerp(0.35f * (1 - 0.9f * rough), 1.f, metal);
    return c;
}

// Woven rug: field with stepped medallions, two borders and a fringe. All procedural.
bool rugColor(float x, float z, V3& c) {
    const float hx = 0.98f, hz = 0.80f;
    float ax = std::fabs(x), az = std::fabs(z);
    if (ax > hx + 0.055f || az > hz) return false;
    const V3 red{0.115f, 0.022f, 0.016f}, navy{0.014f, 0.022f, 0.040f}, cream{0.34f, 0.265f, 0.165f}, ochre{0.21f, 0.115f, 0.036f};
    float knot = 0.0065f;
    float qx = std::floor(x / knot), qz = std::floor(z / knot);
    float kx = (qx + 0.5f) * knot, kz = (qz + 0.5f) * knot;
    ax = std::fabs(kx);
    az = std::fabs(kz);
    if (ax > hx) { // fringe
        float s = std::fmod(std::fabs(z) * 60.f, 1.f);
        if (s > 0.62f + 0.2f * noise2(z * 200, x * 30, 3)) return false;
        c = cream * 0.8f;
        return true;
    }
    float e = std::min(hx - ax, hz - az);
    if (e < 0.02f) c = navy;
    else if (e < 0.035f) c = cream;
    else if (e < 0.135f) {
        float u = (hx - ax < hz - az) ? az : ax;
        float w = std::fabs(std::fmod(u + 0.05f, 0.10f) - 0.05f), v = std::fabs(e - 0.085f);
        float dia = std::floor((w + v) / 0.013f);
        c = dia < 1 ? cream : dia < 2 ? navy : dia < 3 ? ochre : red;
    } else if (e < 0.150f) c = cream;
    else {
        float u = std::fabs(std::fmod(ax + 0.17f, 0.34f) - 0.17f), v = std::fabs(std::fmod(az + 0.17f, 0.34f) - 0.17f);
        float d = std::floor((u + v) / 0.0195f);
        c = navy; // dark field keeps the attention on the figure
        if (d < 1) c = cream;
        else if (d < 2) c = red;
        else if (d == 3) c = ochre;
        else if (d == 4) c = red;
        else if (d == 8) c = red * 0.8f;
    }
    float n = rnd(uint32_t(int(qx) + 5000) * 7919u, uint32_t(int(qz) + 5000));
    c = c * (0.80f + 0.32f * n) * (0.86f + 0.28f * fbm(kx * 7, kz * 7, 9, 3));
    return true;
}

V3 groundAlbedo(float x, float z, bool rug, float& rough, V3& n) {
    V3 c;
    n = {0, 1, 0};
    rough = 0.95f;
    if (rug && rugColor(x, z, c)) return c;
    // Pale stone floor with worn slabs.
    float s = 0.62f;
    float row = std::floor(z / s);
    float xo = x + (std::fmod(std::fabs(row), 2.f) > 0.5f ? s * 0.55f : 0.f);
    float col = std::floor(xo / (s * 1.25f));
    float ex = std::fabs(xo / (s * 1.25f) - col - 0.5f), ez = std::fabs(z / s - row - 0.5f);
    float joint = std::max(smoothstep(0.488f, 0.497f, ex), smoothstep(0.485f, 0.496f, ez));
    float tone = rnd(uint32_t(int(col) + 999), uint32_t(int(row) + 777));
    float g = 0.75f + 0.18f * tone + 0.35f * (fbm(x * 3 + tone * 9, z * 3, 21, 5) - 0.5f) + 0.12f * (noise2(x * 90, z * 90, 5) - 0.5f);
    rough = 0.75f;
    return V3{0.225f, 0.19f, 0.15f} * g * (1 - 0.6f * joint);
}

// Exponential tone curve with a soft shoulder, applied per channel in linear light.
V3 tonemap(V3 c) {
    auto f = [](float x) {
        x = std::max(0.f, x);
        const float a = 0.72f; // linear up to a, then a smooth roll-off to 1
        return x <= a ? x : a + (1 - a) * (1 - std::exp(-(x - a) / (1 - a)));
    };
    return {f(c.x), f(c.y), f(c.z)};
}

} // namespace

SceneReport renderTurntable(std::vector<SceneObject> objs, const std::string& dir, const SceneOptions& opt) {
    if (objs.empty()) throw std::runtime_error("scene without objects");
    SceneReport rep;
    auto now = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
    double t0 = now();
    std::vector<Baked> world;
    Mesh all;
    for (SceneObject& o : objs) {
        Bounds b;
        for (const Model& p : o.parts) for (V3 v : p.mesh.pos) b.add(v);
        float s = o.height / std::max(1e-9f, b.size().y), a = o.yaw * float(kPi / 180), c = std::cos(a), q = std::sin(a);
        auto rot = [&](V3 v) { return V3{c * v.x + q * v.z, v.y, -q * v.x + c * v.z}; };
        V3 base{b.center().x, b.lo.y, b.center().z};
        for (const Model& part : o.parts) {
            Mesh m = part.mesh;
            if (m.nrm.empty()) computeNormals(m);
            for (V3& p : m.pos) p = rot(p - base) * s + o.position;
            for (V3& n : m.nrm) n = rot(n);
            for (V4& t : m.tan) t = V4(rot(t.xyz()), t.w);
            uint32_t off = uint32_t(all.pos.size());
            all.pos.insert(all.pos.end(), m.pos.begin(), m.pos.end());
            for (uint32_t k : m.idx) all.idx.push_back(k + off);
            Baked w;
            w.mesh = std::move(m);
            w.mat = &part.material;
            world.push_back(std::move(w));
        }
    }
    Bvh bvh(all);
    // Lighting is static while the camera moves, so it is gathered once per vertex and per ground texel.
    for (Baked& w : world) {
        w.light.resize(w.mesh.pos.size());
        parallelFor(w.light.size(), 256, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++) w.light[i] = gather(bvh, w.mesh.pos[i], w.mesh.nrm[i], 0.004f, opt.bakeRays, uint32_t(i), false);
        });
        // One smoothing pass over welded neighbours hides sampling noise.
        Adjacency adj = buildAdjacency(w.mesh);
        std::vector<Lit> s(w.light.size());
        parallelFor(s.size(), 4096, [&](size_t b, size_t e, int) {
            for (size_t i = b; i < e; i++) {
                Lit a = w.light[i];
                a.sky = a.sky * 2.f; a.key *= 2; a.rim *= 2;
                float n = 2;
                for (uint32_t j = adj.start[i]; j < adj.start[i + 1]; j++) {
                    const Lit& o = w.light[adj.nbr[j]];
                    if (dot(w.mesh.nrm[adj.nbr[j]], w.mesh.nrm[i]) < 0.7f) continue;
                    a.sky += o.sky; a.key += o.key; a.rim += o.rim; n++;
                }
                s[i] = {a.sky / n, a.key / n, a.rim / n};
            }
        });
        w.light.swap(s);
    }
    const int G = opt.lightmap;
    const float gs = 2.2f; // half size of the detailed ground light map
    std::vector<Lit> ground(size_t(G) * size_t(G));
    parallelFor(size_t(G), 4, [&](size_t b, size_t e, int) {
        for (size_t y = b; y < e; y++)
            for (int x = 0; x < G; x++) {
                V3 p{((float(x) + 0.5f) / float(G) * 2 - 1) * gs, 0, ((float(y) + 0.5f) / float(G) * 2 - 1) * gs};
                ground[y * size_t(G) + size_t(x)] = gather(bvh, p, {0, 1, 0}, 0.002f, opt.bakeRays * 2 / 3, uint32_t(y * size_t(G) + size_t(x)) + 77777u, true);
            }
    });
    {
        // Small blur against noise; shadows are soft anyway.
        std::vector<Lit> s = ground;
        for (int ax = 0; ax < 2; ax++) {
            parallelFor(size_t(G), 16, [&](size_t b, size_t e, int) {
                for (int y = int(b); y < int(e); y++)
                    for (int x = 0; x < G; x++) {
                        Lit a{{0, 0, 0}, 0, 0};
                        const float w[5] = {1, 4, 6, 4, 1};
                        for (int k = -2; k <= 2; k++) {
                            const Lit& o = ground[size_t(std::clamp(ax ? y + k : y, 0, G - 1)) * size_t(G) + size_t(std::clamp(ax ? x : x + k, 0, G - 1))];
                            a.sky += o.sky * (w[k + 2] / 16); a.key += o.key * w[k + 2] / 16; a.rim += o.rim * w[k + 2] / 16;
                        }
                        s[size_t(y) * size_t(G) + size_t(x)] = a;
                    }
            });
            ground = s;
        }
    }
    Lit open = gather(bvh, {60, 0, 60}, {0, 1, 0}, 0.002f, 512, 5, true);
    rep.bakeSeconds = now() - t0;
    std::printf("  lighting gathered in %.1f s\n", rep.bakeSeconds);

    std::filesystem::create_directories(toPath(dir));
#ifndef _WIN32
    // A missing ffmpeg closes the pipe; the write must fail instead of ending the program.
    struct PipeSignal {
        void (*old)(int) = std::signal(SIGPIPE, SIG_IGN);
        ~PipeSignal() { std::signal(SIGPIPE, old == SIG_ERR ? SIG_DFL : old); }
    } pipeSignal;
#endif
    int frames = std::max(1, int(std::lround(opt.seconds * opt.fps)));
    std::FILE* pipe = nullptr;
    std::string mp4 = dir + ".mp4";
    if (opt.still < 0 && !opt.ffmpeg.empty()) {
        std::string cmd = "\"" + opt.ffmpeg + "\" -y -loglevel error -f rawvideo -pix_fmt rgb24 -s " + std::to_string(opt.w) + "x" + std::to_string(opt.h) + " -r " + std::to_string(opt.fps) +
                          " -i - -threads 4 -c:v libx264 -preset slow -crf " + std::to_string(opt.crf) + (opt.w % 2 || opt.h % 2 ? " -vf \"pad=ceil(iw/2)*2:ceil(ih/2)*2\"" : "") + " -pix_fmt yuv420p -movflags +faststart \"" + mp4 + "\"";
#ifdef _WIN32
        pipe = _wpopen(toPath("\"" + cmd + "\"").c_str(), L"wb");
#else
        pipe = popen(cmd.c_str(), "w");
#endif
    }
    t0 = now();
    const int SS = std::max(1, opt.supersample), W = opt.w * SS, H = opt.h * SS;
    const float unit = objs[0].height;
    std::vector<V3> hdr(size_t(W) * size_t(H));
    for (int f = 0; f < frames; f++) {
        if (opt.still >= 0 && f != opt.still) continue;
        double t = double(f) / frames, az = opt.startAzimuth + opt.sweep * t;
        double el = opt.elevation + opt.elevationSwing * std::sin(2 * kPi * t);
        D3 target{0, opt.targetHeight * unit, 0};
        ViewCamera cam = orbitCamera(target, opt.distance * unit, az, el, opt.fov, double(opt.w) / opt.h);
        Mat4 vp = cam.viewProj();
        V3 eye(cam.eye), fwd = normalize(V3(target - cam.eye)), right = normalize(cross(fwd, V3{0, 1, 0})), up = cross(right, fwd);
        float th = float(std::tan(opt.fov * kPi / 360)), asp = float(opt.w) / float(opt.h);
        std::vector<RasterBuffer> rb(world.size());
        for (size_t k = 0; k < world.size(); k++) {
            auto clip = transformPoints(vp, world[k].mesh.pos);
            rasterize(clip.data(), clip.size(), world[k].mesh.idx.data(), world[k].mesh.triangleCount(), W, H, rb[k]);
        }
        parallelFor(size_t(H), 8, [&](size_t yb, size_t ye, int) {
            for (int y = int(yb); y < int(ye); y++)
                for (int x = 0; x < W; x++) {
                    size_t i = size_t(y) * size_t(W) + size_t(x);
                    int hit = -1;
                    float z = 1e30f;
                    for (size_t k = 0; k < rb.size(); k++) if (rb[k].tri[i] >= 0 && rb[k].z[i] < z) { z = rb[k].z[i]; hit = int(k); }
                    V3 rd = normalize(fwd + right * (((float(x) + 0.5f) / float(W) * 2 - 1) * th * asp) + up * ((1 - (float(y) + 0.5f) / float(H) * 2) * th));
                    V3 c;
                    if (hit >= 0) {
                        const Baked& w = world[size_t(hit)];
                        const Mesh& m = w.mesh;
                        const Material& mt = *w.mat;
                        const RasterBuffer& r = rb[size_t(hit)];
                        const uint32_t* q = &m.idx[size_t(r.tri[i]) * 3];
                        float u = r.u[i], v = r.v[i], s = 1 - u - v;
                        V3 p = m.pos[q[0]] * s + m.pos[q[1]] * u + m.pos[q[2]] * v;
                        V3 n = normalize(m.nrm[q[0]] * s + m.nrm[q[1]] * u + m.nrm[q[2]] * v);
                        V3 alb = mt.baseColor;
                        float rough = mt.roughness, metal = mt.metallic, ao = 1;
                        if (!m.uv.empty() && mt.baseColorTex.w) {
                            V2 tc = m.uv[q[0]] * s + m.uv[q[1]] * u + m.uv[q[2]] * v;
                            alb = alb * srgbToLinear(mt.baseColorTex.sample(tc.x * float(mt.baseColorTex.w), tc.y * float(mt.baseColorTex.h)).xyz());
                            if (mt.metallicRoughnessTex.w) {
                                V4 o = mt.metallicRoughnessTex.sample(tc.x * float(mt.metallicRoughnessTex.w), tc.y * float(mt.metallicRoughnessTex.h));
                                rough *= o.y;
                                metal *= o.z;
                                if (mt.occlusionInOrm) ao = o.x;
                            }
                            if (mt.normalTex.w && !m.tan.empty()) {
                                V4 ta = m.tan[q[0]] * s + m.tan[q[1]] * u + m.tan[q[2]] * v;
                                V3 tx = ta.xyz(), bt = cross(n, tx) * m.tan[q[0]].w;
                                V3 e = mt.normalTex.sample(tc.x * float(mt.normalTex.w), tc.y * float(mt.normalTex.h)).xyz() * 2.f - V3{1, 1, 1};
                                n = normalize(tx * e.x + bt * e.y + n * e.z);
                            }
                        } else if (!m.col.empty()) alb = alb * (m.col[q[0]] * s + m.col[q[1]] * u + m.col[q[2]] * v);
                        Lit l{w.light[q[0]].sky * s + w.light[q[1]].sky * u + w.light[q[2]].sky * v,
                              w.light[q[0]].key * s + w.light[q[1]].key * u + w.light[q[2]].key * v,
                              w.light[q[0]].rim * s + w.light[q[1]].rim * u + w.light[q[2]].rim * v};
                        // Texture resolution occlusion refines creases between light samples.
                        l.sky = l.sky * lerp(1.f, 0.6f + 0.4f * ao, 0.35f);
                        V3 v3 = normalize(eye - p);
                        if (dot(n, v3) < 0) n = normalize(n - v3 * dot(n, v3) * 1.01f);
                        c = shade(alb, clampf(rough, 0.05f, 1), metal, n, v3, l);
                    } else {
                        // Backdrop: warm studio wall that the floor fades into.
                        V3 wall = lerp(V3{0.105f, 0.085f, 0.07f}, V3{0.035f, 0.034f, 0.038f}, smoothstep(-0.08f, 0.30f, rd.y));
                        c = wall;
                        if (rd.y < -1e-4f) {
                            float dist = -eye.y / rd.y;
                            V3 p = (eye + rd * dist) / unit;
                            Lit l = open;
                            float gx = (p.x / gs * 0.5f + 0.5f) * float(G) - 0.5f, gz = (p.z / gs * 0.5f + 0.5f) * float(G) - 0.5f;
                            if (gx > 0 && gz > 0 && gx < float(G - 1) && gz < float(G - 1)) {
                                int ix = int(gx), iz = int(gz);
                                float tx = gx - float(ix), tz = gz - float(iz);
                                const Lit *a = &ground[size_t(iz) * size_t(G) + size_t(ix)], *b = a + G;
                                auto mix4 = [&](auto g) { return lerp(lerp(g(a[0]), g(a[1]), tx), lerp(g(b[0]), g(b[1]), tx), tz); };
                                l.sky = mix4([](const Lit& q) { return q.sky; });
                                l.key = mix4([](const Lit& q) { return q.key; });
                                l.rim = mix4([](const Lit& q) { return q.rim; });
                                float edge = smoothstep(0.8f, 1.f, std::max(std::fabs(p.x), std::fabs(p.z)) / gs);
                                l.sky = lerp(l.sky, open.sky, edge);
                                l.key = lerp(l.key, open.key, edge);
                                l.rim = lerp(l.rim, open.rim, edge);
                            }
                            float rough;
                            V3 n;
                            V3 alb = groundAlbedo(p.x, p.z, opt.rug, rough, n);
                            V3 g = shade(alb, rough, 0, n, -rd, l);
                            float pool = 1 - 0.75f * smoothstep(1.0f, 4.2f, std::sqrt(p.x * p.x + p.z * p.z)); // light falls off around the subject
                            c = lerp(g * pool, wall, smoothstep(3.0f, 9.0f, std::sqrt(p.x * p.x + p.z * p.z)));
                        }
                    }
                    hdr[i] = c;
                }
        });
        Image im(opt.w, opt.h);
        parallelFor(size_t(opt.h), 16, [&](size_t yb, size_t ye, int) {
            for (int y = int(yb); y < int(ye); y++)
                for (int x = 0; x < opt.w; x++) {
                    V3 s{0, 0, 0};
                    for (int j = 0; j < SS; j++)
                        for (int k = 0; k < SS; k++) s += tonemap(hdr[size_t(y * SS + j) * size_t(W) + size_t(x * SS + k)]);
                    s = s / float(SS * SS);
                    float vx = (float(x) + 0.5f) / float(opt.w) - 0.5f, vy = (float(y) + 0.5f) / float(opt.h) - 0.5f;
                    s = s * (1 - 0.55f * (vx * vx + vy * vy));
                    im.at(x, y) = V4(linearToSrgb(s), 1);
                }
        });
        char name[64];
        std::snprintf(name, sizeof name, "/frame_%04d.png", f);
        savePng(dir + name, im);
        if (pipe) {
            std::vector<uint8_t> raw(im.px.size() * 3);
            for (size_t i = 0; i < im.px.size(); i++) {
                raw[i * 3] = uint8_t(im.px[i].x * 255 + 0.5f);
                raw[i * 3 + 1] = uint8_t(im.px[i].y * 255 + 0.5f);
                raw[i * 3 + 2] = uint8_t(im.px[i].z * 255 + 0.5f);
            }
            if (std::fwrite(raw.data(), 1, raw.size(), pipe) != raw.size()) {
#ifdef _WIN32
                _pclose(pipe);
#else
                pclose(pipe);
#endif
                pipe = nullptr;
            }
        }
        rep.frames++;
    }
    if (pipe) {
#ifdef _WIN32
        rep.video = _pclose(pipe) == 0;
#else
        rep.video = pclose(pipe) == 0;
#endif
    }
    rep.renderSeconds = now() - t0;
    return rep;
}

} // namespace mk
