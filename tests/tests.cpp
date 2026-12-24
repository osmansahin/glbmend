// Unit and regression tests. No framework: every CHECK prints its location on failure.
// Usage: mk_tests [--models figure.glb figure.png azimuth  ewer.glb ewer.png azimuth]
#include "mk/bake.hpp"
#include "mk/bvh.hpp"
#include "mk/camera.hpp"
#include "mk/color.hpp"
#include "mk/glb.hpp"
#include "mk/raster.hpp"
#include "mk/render.hpp"
#include "mk/repair.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <random>
#include <string>

using namespace mk;

static int g_checks = 0, g_failed = 0;
#define CHECK(c) do { g_checks++; if (!(c)) { g_failed++; std::printf("  FAILED %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, e) do { g_checks++; double _a = double(a), _b = double(b); if (!(std::fabs(_a - _b) <= (e))) { g_failed++; std::printf("  FAILED %s:%d  %s = %.6g, expected %.6g +- %g\n", __FILE__, __LINE__, #a, _a, _b, double(e)); } } while (0)

// ---------------------------------------------------------------- synthetic meshes
static Mesh sphere(int nu, int nv, float r, V3 c = {0, 0, 0}, const std::function<bool(V3)>& keep = {}, bool inward = false) {
    Mesh m;
    auto at = [&](int i, int j) {
        double t = kPi * j / nv, p = 2 * kPi * (i % nu) / nu;
        if (j == 0) return V3{0, 1, 0};
        if (j == nv) return V3{0, -1, 0};
        return V3{float(std::sin(t) * std::cos(p)), float(std::cos(t)), float(std::sin(t) * std::sin(p))};
    };
    auto tri = [&](V3 a, V3 b, V3 d) {
        if (length(cross(b - a, d - a)) < 1e-12f) return;
        if (keep && !keep((a + b + d) / 3.f)) return;
        if ((dot(cross(b - a, d - a), a + b + d) < 0) != inward) std::swap(b, d);
        uint32_t o = uint32_t(m.pos.size());
        m.pos.insert(m.pos.end(), {c + a * r, c + b * r, c + d * r});
        m.idx.insert(m.idx.end(), {o, o + 1, o + 2});
    };
    for (int j = 0; j < nv; j++)
        for (int i = 0; i < nu; i++) {
            tri(at(i, j), at(i + 1, j), at(i, j + 1));
            tri(at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
        }
    return weldPositions(m);
}
static Mesh cube(float s) {
    Mesh m;
    for (int i = 0; i < 8; i++) m.pos.push_back({(i & 1 ? s : -s), (i & 2 ? s : -s), (i & 4 ? s : -s)});
    m.idx = {0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5};
    return m;
}
static void append(Mesh& a, const Mesh& b) {
    uint32_t o = uint32_t(a.pos.size());
    a.pos.insert(a.pos.end(), b.pos.begin(), b.pos.end());
    for (uint32_t i : b.idx) a.idx.push_back(i + o);
    a.nrm.clear();
    a.col.clear();
}
// Wall between two radii; every opening in `keep` gets proper tunnel walls.
static Mesh shell(int nu, int nv, float outer, float inner, const std::function<bool(V3)>& keep) {
    Mesh o = sphere(nu, nv, 1, {0, 0, 0}, keep);
    std::map<std::pair<uint32_t, uint32_t>, int> e;
    for (size_t t = 0; t < o.idx.size(); t += 3)
        for (size_t k = 0; k < 3; k++) e[{o.idx[t + k], o.idx[t + (k + 1) % 3]}]++;
    Mesh m;
    uint32_t n = uint32_t(o.pos.size());
    for (V3 p : o.pos) m.pos.push_back(p * outer);
    for (V3 p : o.pos) m.pos.push_back(p * inner);
    m.idx = o.idx;
    for (size_t t = 0; t < o.idx.size(); t += 3) m.idx.insert(m.idx.end(), {o.idx[t] + n, o.idx[t + 2] + n, o.idx[t + 1] + n});
    for (auto& q : e) {
        uint32_t a = q.first.first, b = q.first.second;
        if (!e.count({b, a})) m.idx.insert(m.idx.end(), {b, a, a + n, b, a + n, b + n});
    }
    return m;
}
static std::string tempFile(const char* name) {
    const char* t = std::getenv("TEMP");
    return std::string(t ? t : ".") + "/" + name;
}

// ---------------------------------------------------------------- tests
static void testMath() {
    Mat4 v = lookAt({0, 0, 5}, {0, 0, 0}, {0, 1, 0});
    V4 p = v.mul({1, 2, 0});
    NEAR(p.x, 1, 1e-6);
    NEAR(p.y, 2, 1e-6);
    NEAR(p.z, -5, 1e-6);
    Mat4 q = perspective(kPi / 2, 1, 1, 10);
    V4 c = q.mul({0, 1, -1});
    NEAR(c.y / c.w, 1, 1e-6);
    NEAR(q.mul({0, 0, -1}).z / q.mul({0, 0, -1}).w, -1, 1e-6);
    NEAR(q.mul({0, 0, -10}).z / q.mul({0, 0, -10}).w, 1, 1e-6);
    // 270 degrees is the glTF front, 0 the +X side.
    D3 f = directionFromAzimuth(270, 0), s = directionFromAzimuth(0, 0);
    NEAR(f.z, 1, 1e-9);
    NEAR(s.x, 1, 1e-9);
    std::vector<double> A{4, 1, 1, 3}, b{1, 2};
    CHECK(solveSPD(A, b, 2));
    NEAR(b[0], 1.0 / 11, 1e-12);
    NEAR(b[1], 7.0 / 11, 1e-12);
    for (float x : {0.f, 0.01f, 0.2f, 0.9f, 1.f}) NEAR(linearToSrgb(srgbToLinear(x)), x, 1e-5);
    // The fitted camera and its clip matrix must agree.
    FitCamera cam;
    cam.azimuth = 250; cam.elevation = 12; cam.roll = 3; cam.distance = 2.2; cam.scale = 700;
    cam.cx = 510; cam.cy = 480; cam.w = 1000; cam.h = 900; cam.target = {0.1, 0.2, -0.05};
    V3 w{0.3f, -0.2f, 0.25f}, px = cam.project(w);
    V4 cl = cam.clipMatrix().mul(w);
    NEAR((cl.x / cl.w * 0.5 + 0.5) * cam.w, px.x, 1e-2);
    NEAR((0.5 - cl.y / cl.w * 0.5) * cam.h, px.y, 1e-2);
    NEAR(cl.w, px.z, 1e-5);
}

static void testRaster() {
    // Two triangles covering the left half of the view: every pixel exactly once, none twice.
    std::vector<V4> v{{-1, -1, 0, 1}, {0, -1, 0, 1}, {0, 1, 0, 1}, {-1, 1, 0, 1}};
    std::vector<uint32_t> i{0, 1, 2, 0, 2, 3};
    RasterBuffer r;
    rasterize(v.data(), 4, i.data(), 2, 64, 32, r);
    int n = 0;
    for (int y = 0; y < 32; y++) for (int x = 0; x < 64; x++) { n += r.covered(x, y); CHECK(r.covered(x, y) == (x < 32)); }
    CHECK(n == 32 * 32);
    // Shared edges: the two halves drawn alone never overlap and leave no gap.
    std::mt19937 g(7);
    std::uniform_real_distribution<float> u(-1, 1);
    for (int k = 0; k < 50; k++) {
        std::vector<V4> q{{u(g), u(g), 0, 1}, {u(g), u(g), 0, 1}, {u(g), u(g), 0, 1}, {0, 0, 0, 1}};
        V2 m{(q[0].x + q[1].x) / 2, (q[0].y + q[1].y) / 2};
        q[3] = {2 * m.x - q[2].x, 2 * m.y - q[2].y, 0, 1}; // opposite corner of a parallelogram
        uint32_t a[3] = {0, 1, 2}, b[3] = {1, 0, 3};
        RasterBuffer ra, rb;
        rasterize(q.data(), 4, a, 1, 97, 61, ra);
        rasterize(q.data(), 4, b, 1, 97, 61, rb);
        int both = 0;
        for (size_t j = 0; j < ra.tri.size(); j++) both += ra.tri[j] >= 0 && rb.tri[j] >= 0;
        CHECK(both == 0);
    }
    // Perspective correct interpolation on a slanted plane against the analytic ray hit.
    Mat4 P = perspective(kPi / 3, 1, 0.1, 100);
    std::vector<V3> w{{-4, -1, -2}, {4, -1, -2}, {4, -1, -30}, {-4, -1, -30}};
    std::vector<V4> c;
    for (V3 p : w) c.push_back(P.mul(p));
    RasterBuffer rp;
    rasterize(c.data(), 4, i.data(), 2, 200, 200, rp);
    int seen = 0;
    double worst = 0;
    double t = std::tan(kPi / 6);
    for (int y = 0; y < 200; y++)
        for (int x = 0; x < 200; x++) {
            if (!rp.covered(x, y)) continue;
            seen++;
            V3 h = interpolate(rp, rp.index(x, y), w, i.data());
            double dy = (1 - (y + 0.5) / 100) * t, dx = ((x + 0.5) / 100 - 1) * t, z = -1 / dy;
            worst = std::max(worst, std::fabs(h.z + z) / z); // hit at (dx*z, -1, -z)
            worst = std::max(worst, std::fabs(h.x - dx * z) / z);
        }
    CHECK(seen > 2000);
    CHECK(worst < 0.02);
    // Near plane clipping: a triangle passing behind the camera still draws its visible part.
    std::vector<V3> n3{{-1, -0.5f, -3}, {1, -0.5f, -3}, {0, -0.5f, 3}};
    std::vector<V4> c3;
    for (V3 p : n3) c3.push_back(P.mul(p));
    uint32_t i3[3] = {0, 1, 2};
    rasterize(c3.data(), 3, i3, 1, 100, 100, rp);
    CHECK(rp.covered(50, 99));
    CHECK(!rp.covered(50, 20));
    // Depth test keeps the nearer triangle whatever the order.
    std::vector<V4> dz{{-1, -1, 0.5f, 1}, {3, -1, 0.5f, 1}, {-1, 3, 0.5f, 1}, {-1, -1, -0.5f, 1}, {3, -1, -0.5f, 1}, {-1, 3, -0.5f, 1}};
    std::vector<uint32_t> o1{0, 1, 2, 3, 4, 5}, o2{3, 4, 5, 0, 1, 2};
    rasterize(dz.data(), 6, o1.data(), 2, 8, 8, r);
    CHECK(r.tri[10] == 1);
    rasterize(dz.data(), 6, o2.data(), 2, 8, 8, r);
    CHECK(r.tri[10] == 0);
}

static void testBvh() {
    Mesh s = sphere(64, 32, 1);
    Bvh b(s);
    std::mt19937 g(3);
    std::uniform_real_distribution<float> u(-1.5f, 1.5f);
    for (int k = 0; k < 300; k++) {
        V3 p{u(g), u(g), u(g)};
        ClosestHit h = b.closest(p);
        float best = 1e30f, uu, vv;
        for (size_t t = 0; t < s.idx.size(); t += 3) best = std::min(best, length2(p - closestPointOnTriangle(p, s.pos[s.idx[t]], s.pos[s.idx[t + 1]], s.pos[s.idx[t + 2]], uu, vv)));
        NEAR(h.dist2, best, 1e-6);
    }
    RayHit r = b.raycast({0.01f, 0.02f, 5}, {0, 0, -1});
    CHECK(r.tri >= 0);
    NEAR(r.t, 4, 0.01);
    CHECK(b.occluded({0, 0, 0}, normalize(V3{1, 2, 3}), 0, 10));
    CHECK(!b.occluded({0, 0, 3}, {0, 0, 1}, 0, 10));
}

static void testTopologyAndGlb() {
    Topology c = analyzeTopology(cube(1));
    CHECK(c.watertight());
    CHECK(c.euler == 2 && c.components == 1);
    NEAR(c.volume, 8, 1e-5);
    Mesh open = cube(1);
    open.idx.resize(open.idx.size() - 3);
    Topology o = analyzeTopology(open);
    CHECK(!o.watertight());
    CHECK(o.boundaryEdges == 3);
    CHECK(o.explain().find("3 open edges") != std::string::npos);

    Model m;
    m.mesh = sphere(24, 12, 0.5f);
    computeNormals(m.mesh);
    for (V3 p : m.mesh.pos) { m.mesh.col.push_back({p.x + 0.5f, 0.25f, 0.75f}); m.mesh.uv.push_back({p.x + 0.5f, p.y + 0.5f}); m.mesh.tan.push_back({1, 0, 0, -1}); }
    m.material.roughness = 0.35f;
    m.material.metallic = 0.8f;
    m.material.baseColorTex = Image(16, 8);
    for (int y = 0; y < 8; y++) for (int x = 0; x < 16; x++) m.material.baseColorTex.at(x, y) = {x / 15.f, y / 7.f, 0.5f, 1};
    std::string f = tempFile("mk_roundtrip.glb");
    saveGlb(f, m);
    Model r = loadGlb(f);
    std::remove(f.c_str());
    CHECK(r.mesh.pos.size() == m.mesh.pos.size() && r.mesh.idx == m.mesh.idx);
    CHECK(r.mesh.uv.size() == m.mesh.uv.size() && r.mesh.tan.size() == m.mesh.tan.size());
    double e = 0;
    for (size_t i = 0; i < m.mesh.pos.size(); i++) e = std::max({e, double(length(r.mesh.pos[i] - m.mesh.pos[i])), double(length(r.mesh.col[i] - m.mesh.col[i])), double(length(r.mesh.nrm[i] - m.mesh.nrm[i]))});
    CHECK(e < 1e-4);
    NEAR(r.material.roughness, 0.35, 1e-6);
    NEAR(r.material.metallic, 0.8, 1e-6);
    CHECK(r.material.baseColorTex.w == 16 && r.material.baseColorTex.h == 8);
    NEAR(r.material.baseColorTex.at(15, 7).x, 1, 1.0 / 255);
}

static RepairOptions quiet(int res) {
    RepairOptions o;
    o.resolution = res;
    o.verbose = false;
    return o;
}
static void testRepair() {
    // Thick hollow shell with three small holes through the wall and floating crumbs: the
    // cavity must be sealed, the crumbs removed and the outside preserved.
    auto holed = [](V3 p) { p = normalize(p); return p.x < 0.9995f && p.y < 0.9995f && dot(p, normalize(V3{-1, -1, -1})) < 0.9995f; };
    Mesh m = shell(256, 128, 0.5f, 0.47f, holed);
    CHECK(analyzeTopology(m).watertight() && analyzeTopology(m).euler == 0 - 2); // two spheres joined by three tunnels
    for (int k = 0; k < 5; k++) append(m, sphere(8, 6, 0.004f, {0.6f, 0.1f * float(k), 0}));
    RepairReport r;
    Mesh c = repairMesh(m, quiet(160), &r);
    CHECK(r.after.watertight());
    CHECK(r.after.components == 1);
    CHECK(r.after.nonManifoldVertices == 0);
    CHECK(r.after.euler == 2); // no tunnels left
    CHECK(r.removedComponents == 5);
    CHECK(r.tunnelPatches >= 3);
    NEAR(r.after.volume, 4.0 / 3 * kPi * 0.125, 0.006); // solid: the cavity is filled
    double worst = 0;
    for (V3 p : c.pos) worst = std::max(worst, std::fabs(double(length(p)) - 0.5));
    std::printf("  hole patches: worst radial error %.4f at a voxel size of %.4f\n", worst, 1.1 / 160);
    CHECK(worst < 0.006);
    // A real opening larger than the limit stays open (a bowl keeps its inside).
    auto bowl = [](V3 p) { return p.y < 0.f; };
    Mesh b = shell(128, 64, 0.5f, 0.42f, bowl);
    Mesh bc = repairMesh(b, quiet(128), &r);
    CHECK(r.after.watertight());
    CHECK(r.after.volume < 0.6 * (2.0 / 3 * kPi * 0.125));
    // An open surface without any thickness (holes in a single sheet) is closed as well.
    Mesh sheet = sphere(256, 128, 0.5f, {0, 0, 0}, holed);
    CHECK(analyzeTopology(sheet).boundaryEdges > 0);
    repairMesh(sheet, quiet(160), &r);
    CHECK(r.after.watertight() && r.after.euler == 2);
    // Clean input passes through with sub-voxel error.
    Mesh s = repairMesh(sphere(96, 48, 0.5f), quiet(128), &r);
    CHECK(r.after.watertight());
    CHECK(r.devMax < 0.002);
    CHECK(r.covP99 < 0.004);
}

static void testDecimate() {
    Mesh s = sphere(256, 128, 0.5f);
    Mesh d = decimate(s, 4000, nullptr, true);
    CHECK(d.triangleCount() <= 4000);
    CHECK(analyzeTopology(d).watertight());
    NEAR(analyzeTopology(d).volume, analyzeTopology(s).volume, 0.003);
}

// A cube whose colour is known everywhere: the picture of its front must come back in the texture.
static void testColorAndBake() {
    Mesh c = repairMesh(cube(0.5f), quiet(128));
    computeNormals(c);
    // Reference: orthogonal-looking front view with a red upper and a blue lower half.
    Mesh ref = cube(0.5f);
    FitCamera cam;
    cam.azimuth = 270; cam.distance = 6; cam.w = cam.h = 400; cam.scale = 260; cam.cx = cam.cy = 200;
    std::vector<V4> clip;
    for (V3 p : ref.pos) clip.push_back(cam.clipMatrix().mul(p));
    RasterBuffer rb;
    rasterize(clip.data(), clip.size(), ref.idx.data(), ref.triangleCount(), 400, 400, rb);
    ReferenceView v;
    v.image = Image(400, 400, {0, 0, 0, 0});
    for (size_t i = 0; i < rb.tri.size(); i++)
        if (rb.tri[i] >= 0) v.image.px[i] = interpolate(rb, i, ref.pos, ref.idx.data()).y > 0 ? V4{0.8f, 0.15f, 0.1f, 1} : V4{0.1f, 0.2f, 0.8f, 1};
    v.azimuth = 270;
    ColorOptions co;
    co.verbose = false;
    co.fit.verbose = false;
    co.fit.elastic = false;
    co.delight = 0;
    SurfaceColor sc;
    std::vector<FitResult> fits;
    sc.build(c, {v}, co, &fits);
    CHECK(fits.size() == 1 && fits[0].report.iouCamera > 0.97);
    BakeOptions bo;
    bo.triangles = 3000;
    bo.texture = 256;
    bo.verbose = false;
    BakeReport br;
    Model m = bakeModel(c, &sc, bo, &br);
    CHECK(br.topology.watertight());
    CHECK(m.material.baseColorTex.w == 256 && m.material.normalTex.w == 256);
    // Look at every vertex of the result: upper half red, lower half blue, also on unseen sides.
    int good = 0, bad = 0;
    for (size_t t = 0; t < m.mesh.idx.size(); t += 3) {
        V3 p = (m.mesh.pos[m.mesh.idx[t]] + m.mesh.pos[m.mesh.idx[t + 1]] + m.mesh.pos[m.mesh.idx[t + 2]]) / 3.f;
        V2 uv = (m.mesh.uv[m.mesh.idx[t]] + m.mesh.uv[m.mesh.idx[t + 1]] + m.mesh.uv[m.mesh.idx[t + 2]]) * (1 / 3.f);
        if (std::fabs(p.y) < 0.12f || std::fabs(p.y) > 0.49f) continue;
        V4 q = m.material.baseColorTex.sample(uv.x * 256, uv.y * 256);
        ((q.x > q.z) == (p.y > 0) ? good : bad)++;
    }
    CHECK(good > 100);
    CHECK(bad * 20 < good);
    // Flat faces must give a flat normal map (z close to 1) for almost all texels.
    size_t flat = 0;
    for (V4 q : m.material.normalTex.px) flat += q.z > 0.9f;
    CHECK(double(flat) > 0.85 * double(m.material.normalTex.px.size()));
}

// Front and back pictures of a two-coloured object: each side must take its own picture.
static void testTwoViews() {
    Mesh m = sphere(64, 32, 0.4f);
    append(m, sphere(32, 16, 0.2f, {0.35f, 0.35f, 0.05f}));
    m = repairMesh(m, quiet(128));
    computeNormals(m);
    std::vector<ReferenceView> views;
    for (double az : {270.0, 90.0}) {
        FitCamera cam;
        cam.azimuth = az; cam.distance = 4; cam.w = cam.h = 400; cam.scale = 260; cam.cx = cam.cy = 200;
        cam.target = D3(boundsOf(m).center());
        std::vector<V4> clip;
        for (V3 p : m.pos) clip.push_back(cam.clipMatrix().mul(p));
        RasterBuffer rb;
        rasterize(clip.data(), clip.size(), m.idx.data(), m.triangleCount(), 400, 400, rb);
        ReferenceView v;
        v.azimuth = az;
        v.image = Image(400, 400, {0, 0, 0, 0});
        for (size_t i = 0; i < rb.tri.size(); i++) if (rb.tri[i] >= 0) v.image.px[i] = az > 180 ? V4{0.8f, 0.15f, 0.1f, 1} : V4{0.1f, 0.6f, 0.2f, 1};
        views.push_back(v);
    }
    ColorOptions co;
    co.verbose = false;
    co.delight = 0;
    SurfaceColor sc;
    std::vector<FitResult> fits;
    sc.build(m, views, co, &fits);
    CHECK(fits.size() == 2 && fits[0].report.iouCamera > 0.97 && fits[1].report.iouCamera > 0.97);
    auto c = sc.vertexColors();
    size_t good = 0, n = 0;
    for (size_t i = 0; i < c.size(); i++) {
        if (std::fabs(m.nrm[i].z) < 0.6f) continue;
        n++;
        good += (c[i].x > c[i].y) == (m.nrm[i].z > 0);
    }
    CHECK(n > 1000);
    CHECK(double(good) > 0.98 * double(n));
    CHECK(sc.seenShare() > 0.6);
}

static void testCameraRecovery() {
    // Render an asymmetric object with a known camera and recover it from the silhouette.
    Mesh m = sphere(48, 24, 0.3f);
    append(m, sphere(32, 16, 0.15f, {0.35f, 0.3f, 0.1f}));
    append(m, sphere(32, 16, 0.1f, {-0.3f, -0.35f, 0.2f}));
    append(m, sphere(32, 16, 0.12f, {0.1f, 0.45f, -0.25f}));
    FitCamera cam;
    cam.azimuth = 275; cam.elevation = 5; cam.distance = 2.5; cam.w = cam.h = 512; cam.scale = 380; cam.cx = 250; cam.cy = 262;
    cam.target = D3(boundsOf(m).center());
    std::vector<V4> clip;
    for (V3 p : m.pos) clip.push_back(cam.clipMatrix().mul(p));
    RasterBuffer rb;
    rasterize(clip.data(), clip.size(), m.idx.data(), m.triangleCount(), 512, 512, rb);
    Image im(512, 512, {0, 0, 0, 0});
    for (size_t i = 0; i < rb.tri.size(); i++) if (rb.tri[i] >= 0) im.px[i] = {0.5f, 0.5f, 0.5f, 1};
    FitOptions fo;
    fo.verbose = false;
    fo.elastic = false;
    fo.edges = false;
    FitResult r = fitCamera(m, im, fo);
    CHECK(r.report.iouCamera > 0.98);
    CHECK(r.report.iouCamera > r.report.iouBefore);
    NEAR(r.cam.azimuth, 275, 2.5);
    NEAR(r.cam.elevation, 5, 2.5);
}

static void testRealModel(const std::string& glb, const std::string& png, double azimuth, double minIou) {
    Model in = loadGlb(glb);
    RepairReport r;
    Mesh c = repairMesh(in.mesh, quiet(320), &r);
    std::printf("  %s: %zu triangles, %s, coverage p95 %.3f %%, deviation p99 %.4f %%\n", glb.c_str(), r.after.triangles, r.after.explain().c_str(), r.covP95 * 100, r.devP99 * 100);
    CHECK(r.after.watertight());
    CHECK(r.after.components == 1);
    CHECK(r.devP99 < 0.0005);
    CHECK(r.covP95 < 0.003);
    computeNormals(c);
    FitOptions fo;
    fo.azimuth = azimuth;
    fo.verbose = false;
    FitResult f = fitCamera(c, loadImage(png), fo);
    std::printf("  IoU %.4f -> %.4f -> %.4f\n", f.report.iouBefore, f.report.iouCamera, f.report.iouAfter);
    CHECK(f.report.iouCamera > f.report.iouBefore);
    CHECK(f.report.iouAfter > minIou);
}

int main(int argc, char** argv) {
    struct T { const char* name; void (*f)(); } tests[] = {{"math", testMath}, {"rasteriser", testRaster}, {"bvh", testBvh}, {"topology and glb", testTopologyAndGlb}, {"repair", testRepair}, {"simplification", testDecimate}, {"camera recovery", testCameraRecovery}, {"colour and baking", testColorAndBake}, {"two views", testTwoViews}};
    const char* only = argc > 2 && !std::strcmp(argv[1], "--only") ? argv[2] : nullptr;
    for (auto& t : tests) {
        if (only && std::strcmp(only, t.name)) continue;
        int before = g_failed;
        try { t.f(); } catch (const std::exception& e) { g_failed++; std::printf("  EXCEPTION %s\n", e.what()); }
        std::printf("%-18s %s\n", t.name, g_failed == before ? "ok" : "FAILED");
        std::fflush(stdout);
    }
    if (argc > 1 && !std::strcmp(argv[1], "--models"))
        for (int i = 2; i + 2 < argc; i += 3) {
            int before = g_failed;
            try { testRealModel(argv[i], argv[i + 1], std::stod(argv[i + 2]), 0.95); } catch (const std::exception& e) { g_failed++; std::printf("  EXCEPTION %s\n", e.what()); }
            std::printf("%-18s %s\n", "real model", g_failed == before ? "ok" : "FAILED");
        }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
