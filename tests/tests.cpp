// Unit and regression tests. No framework: every CHECK prints its location on failure.
// Usage: mk_tests [--only name | --part i/n | --models figure.glb figure.png azimuth  ewer.glb ewer.png azimuth]
#include "mk/bake.hpp"
#include "mk/bvh.hpp"
#include "mk/camera.hpp"
#include "mk/color.hpp"
#include "mk/files.hpp"
#include "mk/glb.hpp"
#include "mk/parallel.hpp"
#include "mk/raster.hpp"
#include "mk/render.hpp"
#include "mk/repair.hpp"
#include "mk/shapes.hpp"
#include "mk/scene.hpp"
#include "../src/grid.hpp"
#include <algorithm>
#include <atomic>
#include <clocale>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>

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

static void testSharpEdges() {
    // A box keeps its edges and corners, whether it stands along the grid or not; a ball gets none.
    for (int turned = 0; turned < 2; turned++) {
        Mesh m = weldPositions(cube(0.5f));
        const float c = std::cos(0.5f), s = std::sin(0.5f);
        auto turn = [&](V3 p) { return turned ? V3{c * p.x - s * p.y, s * p.x + c * p.y, p.z} * 0.9f : p; };
        for (V3& p : m.pos) p = turn(p);
        const Bounds b = boundsOf(m);
        const double voxel = std::max({b.size().x, b.size().y, b.size().z}) / 96;
        double worst[2] = {}, mean[2] = {};
        for (int sharp = 0; sharp < 2; sharp++) {
            RepairOptions o = quiet(96);
            o.sharpEdges = sharp;
            RepairReport r;
            const Mesh out = repairMesh(m, o, &r);
            CHECK(r.after.watertight() && r.after.euler == 2 && r.after.nonManifoldVertices == 0);
            NEAR(r.after.volume, r.before.volume, sharp ? 2e-4 : 5e-3);
            const Bvh bvh(out);
            int n = 0;
            for (size_t t = 0; t < m.idx.size(); t++) { // along every side of every triangle that is an edge of the box
                const V3 p = m.pos[m.idx[t]], q = m.pos[m.idx[t / 3 * 3 + (t + 1) % 3]];
                if (length(p - q) > (turned ? 0.95f : 1.05f)) continue; // a diagonal
                for (int k = 0; k <= 50; k++) {
                    const double d = std::sqrt(double(bvh.closest(lerp(p, q, float(k) / 50)).dist2)) / voxel;
                    worst[sharp] = std::max(worst[sharp], d);
                    mean[sharp] += d;
                    n++;
                }
            }
            mean[sharp] /= std::max(1, n);
            CHECK(n > 200);
        }
        std::printf("  box edges: %.3f voxels off on average, %.3f at most; without the step %.3f and %.3f\n", mean[1], worst[1], mean[0], worst[0]);
        CHECK(mean[1] < 0.02 && worst[1] < 0.35);
        CHECK(mean[0] > 0.1); // the test can tell the difference
    }
    RepairReport a, b;
    RepairOptions o = quiet(96);
    const Mesh with = repairMesh(sphere(96, 48, 0.5f), o, &a);
    o.sharpEdges = false;
    const Mesh without = repairMesh(sphere(96, 48, 0.5f), o, &b);
    CHECK(with.pos.size() == without.pos.size() && !std::memcmp(with.pos.data(), without.pos.data(), with.pos.size() * sizeof(V3)));
}

static void testFlatAndRoundFaces() {
    // A wavy box with rounded edges becomes flat and sharp, a wavy ball round.
    auto wavy = [](const Mesh& in) {
        RepairOptions o = quiet(96);
        o.sharpEdges = false;
        RepairReport r;
        Mesh m = repairMesh(in, o, &r);
        computeNormals(m);
        for (size_t v = 0; v < m.pos.size(); v++) {
            const V3 p = m.pos[v];
            m.pos[v] = p + m.nrm[v] * (0.001f * (std::sin(23 * p.x + 11 * p.y) + std::sin(19 * p.z - 13 * p.x)));
        }
        return m;
    };
    ShapeOptions so;
    so.verbose = false;
    so.tolerance = 0.006;
    Mesh m = wavy(weldPositions(cube(0.5f)));
    auto offBox = [](const Mesh& q) {
        double worst = 0;
        for (const V3& p : q.pos) worst = std::max(worst, std::fabs(double(std::max({std::fabs(p.x), std::fabs(p.y), std::fabs(p.z)})) - 0.5));
        return worst;
    };
    const double before = offBox(m);
    ShapeReport r = fitShapes(m, so);
    CHECK(r.planes == 6 && !r.cylinders && !r.cones && !r.balls);
    CHECK(r.covered > 0.99);
    const Topology t = analyzeTopology(m);
    CHECK(t.closedManifold() && t.euler == 2);
    std::printf("  wavy box: at most %.5f off before, %.5f after\n", before, offBox(m));
    CHECK(before > 0.0015 && offBox(m) < 0.0007);
    NEAR(t.volume, 1, 0.003);
    const size_t vertices = m.pos.size();
    splitHardEdges(m, 40);
    CHECK(m.pos.size() > vertices && analyzeTopology(m).closedManifold());
    size_t upright = 0;
    for (const V3& n : m.nrm) upright += std::max({std::fabs(n.x), std::fabs(n.y), std::fabs(n.z)}) > 0.999f;
    CHECK(double(upright) > 0.99 * double(m.nrm.size())); // no normal leans over an edge

    Mesh b = wavy(sphere(96, 48, 0.5f));
    r = fitShapes(b, so);
    CHECK(r.balls == 1 && !r.planes && !r.cylinders && !r.cones);
    double lo = 1, hi = 0;
    for (const V3& p : b.pos) { lo = std::min(lo, double(length(p))); hi = std::max(hi, double(length(p))); }
    CHECK(hi - lo < 0.001);
    so.tolerance = 0.2;
    bool refused = false;
    try { fitShapes(b, so); } catch (const std::exception&) { refused = true; }
    CHECK(refused);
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
    CHECK(!r.report.doubtful);
    // Without an azimuth the whole circle is searched.
    fo.azimuth = std::nan("");
    r = fitCamera(m, im, fo);
    CHECK(r.report.iouCamera > 0.98);
    NEAR(std::remainder(r.cam.azimuth - 275, 360.0), 0, 3);
    CHECK(!r.report.doubtful);
    // A wrong azimuth is kept, but reported together with the better one.
    fo.azimuth = 180;
    r = fitCamera(m, im, fo);
    CHECK(r.report.doubtful);
    CHECK(r.report.betterAzimuth >= 0);
    NEAR(std::remainder(r.report.betterAzimuth - 275, 360.0), 0, 10);
}

// ---------------------------------------------------------------- regressions found by review
template <class F> static std::string errorOf(F f) {
    try { f(); } catch (const std::exception& e) { return e.what(); }
    return "";
}
static bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }

static void testParallelErrors() {
    setThreadCount(6);
    for (size_t bad : {size_t(0), size_t(500), size_t(999)})
        CHECK(has(errorOf([&] { parallelFor(1000, 1, [&](size_t b, size_t, int) { if (b == bad) throw std::runtime_error("from a worker"); }); }), "from a worker"));
    CHECK(!insideParallel());
    std::vector<int> n(1000, 0); // the loop still works afterwards
    parallelFor(n.size(), 7, [&](size_t b, size_t e, int) { for (size_t i = b; i < e; i++) n[i]++; });
    CHECK(std::count(n.begin(), n.end(), 1) == 1000);
}

static void testBrokenInput() {
    // One vertex that is not a number costs its triangles, nothing else.
    for (float v : {std::nanf(""), INFINITY}) {
        Mesh m = sphere(96, 48, 0.5f);
        m.pos[1000].y = v;
        Bvh(m).closest({0, 0, 1});
        RepairReport r;
        repairMesh(m, quiet(96), &r);
        CHECK(r.after.watertight());
        NEAR(r.after.volume, 4.0 / 3 * kPi * 0.125, 0.01);
    }
    // Nothing to close: an error, not an empty mesh.
    Mesh plane;
    plane.pos = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    plane.idx = {0, 1, 2, 0, 2, 3};
    CHECK(has(errorOf([&] { repairMesh(plane, quiet(64)); }), "volume"));
    CHECK(!errorOf([&] { repairMesh(Mesh(), quiet(64)); }).empty());
    RepairOptions o = quiet(64);
    o.holeRadius = 3;
    CHECK(!errorOf([&] { repairMesh(cube(0.5f), o); }).empty());
}

static void testManyShells() {
    // 600 equal pieces, each below the crumb limit: they are the model, not dirt.
    Mesh m;
    for (int i = 0; i < 600; i++) append(m, sphere(12, 8, 0.03f, {0.1f * float(i % 10), 0.1f * float(i / 10 % 10), 0.1f * float(i / 100)}));
    RepairReport r;
    repairMesh(m, quiet(200), &r);
    CHECK(r.removedComponents == 0);
    CHECK(r.after.watertight());
    CHECK(r.after.components == 600);
    // A trunk with 300 small leaves of slightly different size keeps them as well.
    Mesh t = sphere(64, 32, 0.25f);
    for (int i = 0; i < 300; i++) append(t, sphere(8, 6, 0.0112f + 0.00001f * float(i % 7), {0.35f + 0.05f * float(i % 10), 0.05f * float(i / 10 % 10), 0.05f * float(i / 100)}));
    repairMesh(t, quiet(256), &r);
    CHECK(r.removedComponents == 0);
}

static void testGridDistance() {
    // Distances stay exact beyond 180 voxels, where their squares no longer fit 16 bits.
    Grid g{420, 410, 3, {0, 0, 0}, 1};
    const int seeds[][3] = {{5, 7, 0}, {8, 380, 2}, {30, 20, 1}};
    std::vector<uint8_t> on(g.size(), 0);
    for (auto& s : seeds) on[g.at(s[0], s[1], s[2])] = 1;
    for (int cap : {40, 180, 181, 200, 300}) {
        DistanceField d = distance2(g, cap, [&](size_t i) { return on[i] != 0; });
        size_t wrong = 0;
        for (int z = 0; z < g.nz; z++)
            for (int y = 0; y < g.ny; y++)
                for (int x = 0; x < g.nx; x++) {
                    int best = (cap + 1) * (cap + 1);
                    for (auto& s : seeds) {
                        int a = x - s[0], b = y - s[1], c = z - s[2];
                        if (std::abs(a) <= cap && std::abs(b) <= cap) best = std::min(best, a * a + b * b + c * c);
                    }
                    wrong += int(d[g.at(x, y, z)]) != best;
                }
        CHECK(wrong == 0);
        if (cap > 180) { // what 16 bits would give
            auto narrow = distanceField<uint16_t>(g, cap, [&](size_t i) { return on[i] != 0; });
            size_t bad = 0;
            for (size_t i = 0; i < g.size(); i++) bad += narrow[i] != d[i];
            std::printf("  cap %d: %zu of %zu nodes would be wrong with 16 bits\n", cap, bad, g.size());
        }
    }
}

static Mesh bumpy(int nu, int nv, float size) {
    Mesh m = sphere(nu, nv, 1);
    for (V3& p : m.pos) p = p * (size * 0.5f * (1 + 0.08f * std::sin(9 * p.x) * std::sin(11 * p.y) * std::sin(10 * p.z)));
    return m;
}

static void testReversedInput() {
    // Clockwise faces, all of them or one patch only, must not cost any detail.
    Mesh good = bumpy(256, 128, 1), all = good, part = good;
    for (size_t t = 0; t < all.idx.size(); t += 3) {
        std::swap(all.idx[t + 1], all.idx[t + 2]);
        if (part.pos[part.idx[t]].x > 0.2f) std::swap(part.idx[t + 1], part.idx[t + 2]);
    }
    RepairReport r;
    for (const Mesh* m : {&good, &all, &part}) {
        Mesh o = repairMesh(*m, quiet(160), &r);
        Bvh b(good);
        double worst = 0;
        for (V3 p : o.pos) worst = std::max(worst, double(std::sqrt(b.closest(p).dist2)));
        std::printf("  new surface %.2f %%, worst distance %.5f\n", r.newSurfaceShare * 100, worst);
        CHECK(r.after.watertight());
        CHECK(r.newSurfaceShare < 0.01);
        CHECK(worst < 0.003);
        CHECK(r.covP99 > 0 && r.covP99 < 0.004);
    }
}

static void testRepeatable() {
    Mesh m;
    std::mt19937 g(5);
    std::uniform_real_distribution<float> u(-0.4f, 0.4f);
    for (int i = 0; i < 60; i++) append(m, sphere(16, 10, 0.12f, {u(g), u(g), u(g)}));
    Mesh first = repairMesh(m, quiet(160));
    for (int k = 0; k < 4; k++) {
        setThreadCount(k == 3 ? 1 : 6);
        Mesh o = repairMesh(m, quiet(160));
        CHECK(o.pos.size() == first.pos.size() && o.idx == first.idx);
    }
    setThreadCount(6);
}

// Front picture of any mesh with a near-orthographic camera that suits its size.
static ReferenceView frontPicture(const Mesh& m, const std::function<V4(V3)>& paint, double azimuth = 270, double elevation = 0) {
    Bounds b = boundsOf(m);
    double s = std::max({b.size().x, b.size().y, b.size().z});
    FitCamera cam;
    cam.azimuth = azimuth; cam.elevation = elevation; cam.distance = 5 * s; cam.w = cam.h = 400; cam.scale = 280 / s; cam.cx = cam.cy = 200;
    cam.target = D3(b.center());
    std::vector<V4> clip;
    for (V3 p : m.pos) clip.push_back(cam.clipMatrix().mul(p));
    RasterBuffer rb;
    rasterize(clip.data(), clip.size(), m.idx.data(), m.triangleCount(), 400, 400, rb);
    ReferenceView v;
    v.azimuth = azimuth;
    v.elevation = elevation;
    v.image = Image(400, 400, {0, 0, 0, 0});
    for (size_t i = 0; i < rb.tri.size(); i++) if (rb.tri[i] >= 0) v.image.px[i] = paint(interpolate(rb, i, m.pos, m.idx.data()));
    return v;
}
static ColorOptions quietColor() {
    ColorOptions o;
    o.verbose = false;
    o.fit.elastic = false;
    o.delight = 0;
    return o;
}
static const V4 kRed{0.8f, 0.15f, 0.1f, 1}, kBlue{0.1f, 0.2f, 0.8f, 1}, kGreen{0.1f, 0.6f, 0.2f, 1};
static V4 twoTone(V3 p) { return p.y > 0 ? kRed : kBlue; }
static double colourShare(const Mesh& m, const std::vector<V3>& c, float skip) {
    size_t good = 0, n = 0;
    for (size_t i = 0; i < c.size(); i++) {
        if (std::fabs(m.pos[i].y) < skip) continue;
        n++;
        good += (c[i].x > c[i].z) == (m.pos[i].y > 0);
    }
    return double(good) / double(std::max<size_t>(1, n));
}

// The border between two materials lies lower on the back than on the front. Only the washed out
// colours of the raw model know that; colours that say nothing must change nothing.
static void testRawColourHint() {
    Mesh m = bumpy(160, 80, 1.f);
    computeNormals(m);
    auto truth = [](V3 p) { return p.y > (p.z > 0 ? 0.05f : -0.2f) ? kRed : kBlue; };
    Model raw;
    raw.mesh = m;
    for (V3 p : m.pos) raw.mesh.col.push_back(V3{0.4f, 0.4f, 0.4f} * 0.7f + srgbToLinear(truth(p).xyz()) * 0.3f);
    std::vector<V3> taken = surfaceColors(raw, m.pos);
    CHECK(taken.size() == m.pos.size());
    double off = 0;
    for (size_t i = 0; i < taken.size(); i++) off = std::max(off, double(length(taken[i] - raw.mesh.col[i])));
    CHECK(off < 0.02);
    auto redBehind = [&](const std::vector<V3>& hint, double* trust) {
        ColorOptions o = quietColor();
        o.rawColor = hint;
        SurfaceColor c;
        c.build(m, {frontPicture(m, truth)}, o);
        *trust = c.rawColorTrust();
        auto v = c.vertexColors();
        size_t red = 0, n = 0;
        for (size_t i = 0; i < v.size(); i++) {
            if (!(m.pos[i].z < -0.3f && m.pos[i].y > -0.15f && m.pos[i].y < 0)) continue;
            n++;
            red += v[i].x > v[i].z;
        }
        return double(red) / double(std::max<size_t>(1, n));
    };
    double with = 0, without = 0, grey = 0;
    double a = redBehind(taken, &with), b = redBehind({}, &without), c = redBehind(std::vector<V3>(m.pos.size(), V3{0.4f, 0.4f, 0.4f}), &grey);
    std::printf("  red behind: with raw colours %.2f (trust %.2f), without %.2f, grey %.2f (trust %.2f)\n", a, with, b, c, grey);
    CHECK(with > 0.8 && a > 0.9);
    CHECK(b < 0.5);
    CHECK(grey < 0.1 && c == b);
}

// A rod along a closed path with a radius that may change.
static Mesh ring(const std::function<V3(float)>& path, const std::function<float(float)>& radius, V3 up, int n) {
    Mesh m;
    const int k = 12;
    for (int i = 0; i < n; i++) {
        float t = float(i) / float(n);
        V3 p = path(t), d = normalize(path(t + 1e-3f) - path(t - 1e-3f)), a = normalize(cross(d, up)), b = cross(a, d);
        for (int j = 0; j < k; j++) {
            float w = float(2 * kPi * j / k);
            m.pos.push_back(p + (a * std::cos(w) + b * std::sin(w)) * radius(t));
        }
    }
    for (int i = 0; i < n; i++)
        for (int j = 0; j < k; j++) {
            uint32_t a = uint32_t(i * k + j), b = uint32_t(i * k + (j + 1) % k), c = uint32_t((i + 1) % n * k + j), d = uint32_t((i + 1) % n * k + (j + 1) % k);
            m.idx.insert(m.idx.end(), {a, b, c, b, d, c});
        }
    return m;
}
// Found with a brass lantern and a pot plant: half of the carrying ring and many leaves were
// taken for flakes, because their thinner stretches vanish under the opening.
static void testThinPartsAreNoFlakes() {
    Mesh m = sphere(96, 48, 0.4f);
    append(m, ring([](float t) { return V3{0.11f * std::cos(6.2831853f * t), 0.49f + 0.11f * std::sin(6.2831853f * t), 0}; },
                  [](float t) { return t > 0.3f && t < 0.7f ? 0.0036f : 0.009f; }, {0, 0, 1}, 160));
    Mesh leaf = cube(1);
    for (V3& v : leaf.pos) v = {0.53f + v.x * 0.15f, v.y * 0.02f, v.z * 0.0036f};
    append(m, leaf);
    RepairReport r;
    Mesh o = repairMesh(m, quiet(256), &r);
    CHECK(r.after.watertight());
    NEAR(r.after.euler, 0, 0); // genus 1: the ring is whole
    CHECK(boundsOf(o).hi.x > 0.66f); // the leaf is still there
    // A loose plate next to the body goes.
    Mesh p = sphere(96, 48, 0.4f), plate = cube(1);
    for (V3& v : plate.pos) v = {0.43f + v.x * 0.0025f, v.y * 0.05f, v.z * 0.05f};
    append(p, plate);
    CHECK(boundsOf(repairMesh(p, quiet(256), &r)).hi.x < 0.41f);
}

// One material in several tones stays one, two materials with a sharp border stay two.
static void testTonesOfOneMaterial() {
    Mesh m = bumpy(160, 80, 1.f);
    computeNormals(m);
    auto kinds = [&](const std::function<V3(V3)>& lin) {
        SurfaceColor c;
        c.build(m, {frontPicture(m, [&](V3 p) { return V4(linearToSrgb(lin(p)), 1); })}, quietColor());
        std::map<int, double> share;
        for (auto& r : c.regions()) share[r.material] += r.surfaceShare;
        int n = 0;
        for (auto& q : share) n += q.second > 0.05;
        return n;
    };
    const V3 coat{0.29f, 0.09f, 0.036f};
    auto ramp = [](float x) { return clampf(0.5f + x / 0.5f, 0, 1); };
    CHECK(kinds([&](V3 p) { return coat * (0.3f + 0.9f * ramp(p.y)); }) == 1);                 // shaded coat
    CHECK(kinds([&](V3 p) { return coat * 0.5f + V3{0.16f, 0.16f, 0.16f} * ramp(p.y); }) == 1); // sheen on leather
    CHECK(kinds([&](V3 p) { return p.y > 0 ? V3{0.6f, 0.55f, 0.45f} : coat; }) == 2);           // shirt and trousers
}

// One picture from the front left; the other flank has stripes that only its mirror image knows.
static void testMirroredView() {
    Mesh m = sphere(96, 48, 0.3f);
    for (float s : {-1.f, 1.f}) {
        append(m, sphere(48, 24, 0.12f, {s * 0.3f, -0.15f, 0.05f}));
        append(m, sphere(48, 24, 0.07f, {s * 0.14f, 0.3f, 0.08f}));
    }
    append(m, sphere(48, 24, 0.09f, {0, 0.02f, 0.3f}));
    m = repairMesh(m, quiet(160));
    computeNormals(m);
    auto truth = [](V3 p) { return std::fabs(p.x) > 0.27f ? kRed : p.y > 0.24f ? kGreen : V4{0.75f, 0.7f, 0.6f, 1}; };
    Symmetry s = findSymmetry(m);
    CHECK(s.good());
    NEAR(s.azimuth, 90, 1);
    auto right = [&](bool mirror) {
        std::vector<ReferenceView> v{frontPicture(m, truth, 225)};
        if (mirror) CHECK(addMirroredViews(v, m) && v.size() == 2);
        SurfaceColor c;
        std::vector<FitResult> f;
        c.build(m, v, quietColor(), &f);
        if (mirror) { CHECK(!f[1].report.doubtful); NEAR(std::remainder(f[1].cam.azimuth - 315, 360.0), 0, 3); }
        auto col = c.vertexColors();
        size_t good = 0, n = 0;
        for (size_t i = 0; i < col.size(); i++) {
            if (!(m.pos[i].x > 0.3f && m.nrm[i].x > 0.5f)) continue; // the ear and paw of the hidden flank
            n++;
            good += col[i].x > 2 * col[i].y;
        }
        return double(good) / double(std::max<size_t>(1, n));
    };
    double with = right(true), without = right(false);
    std::printf("  hidden flank right: with mirror %.2f, without %.2f\n", with, without);
    CHECK(with > 0.98);
    CHECK(without < 0.95);
    // The same object standing askew.
    Mesh t = m;
    for (V3& p : t.pos) p = {p.x * std::cos(0.4f) + p.z * std::sin(0.4f), p.y, p.z * std::cos(0.4f) - p.x * std::sin(0.4f)};
    s = findSymmetry(t);
    CHECK(s.good());
    NEAR(s.azimuth, 90 + 0.4 * 180 / kPi, 1.5);
    // Bulges that no plane maps onto each other: no mirroring.
    append(m, sphere(48, 24, 0.2f, {0.5f, 0.2f, 0.2f}));
    append(m, sphere(48, 24, 0.17f, {-0.35f, 0.3f, -0.35f}));
    std::vector<ReferenceView> v(1);
    v[0].image = Image(8, 8, {1, 1, 1, 1});
    CHECK(!addMirroredViews(v, m) && v.size() == 1);
}

// Wicker: a wall with hundreds of openings has to stay closed however few triangles are asked for.
static void testOpenworkReduction() {
    Mesh m = shell(240, 120, 0.5f, 0.46f, [](V3 p) {
        double a = std::atan2(p.z, p.x) * 24 / kPi, b = std::asin(std::clamp(p.y, -1.f, 1.f)) * 24 / kPi;
        return std::fabs(p.y) > 0.9f || a - std::floor(a) < 0.45 || b - std::floor(b) < 0.45;
    });
    Topology full = analyzeTopology(m);
    CHECK(full.watertight());
    for (size_t target : {size_t(20000), size_t(8000)}) {
        Mesh o = decimate(m, target, nullptr, true);
        Topology t = analyzeTopology(o);
        std::printf("  openwork, genus %lld: asked for %zu triangles, got %zu\n", 1 - full.euler / 2, target, o.triangleCount());
        CHECK(t.watertight());
        CHECK(o.triangleCount() < 4 * target);
    }
}

static void testAnySize() {
    for (float size : {0.01f, 0.05f, 1.f, 10.f, 180.f}) {
        Mesh m = bumpy(160, 80, size);
        computeNormals(m);
        SurfaceColor c;
        std::vector<FitResult> f;
        c.build(m, {frontPicture(m, twoTone)}, quietColor(), &f);
        double share = colourShare(m, c.vertexColors(), 0.06f * size);
        BakeOptions bo;
        bo.triangles = 20000;
        bo.texture = 512;
        bo.verbose = false;
        BakeReport br;
        Model b = bakeModel(m, &c, bo, &br);
        size_t lost = 0;
        for (size_t t = 0; t < b.mesh.idx.size(); t += 3) {
            V2 q[3] = {b.mesh.uv[b.mesh.idx[t]], b.mesh.uv[b.mesh.idx[t + 1]], b.mesh.uv[b.mesh.idx[t + 2]]};
            lost += std::max({q[0].x, q[0].y, q[1].x, q[1].y, q[2].x, q[2].y}) <= 0;
        }
        size_t tangents = 0;
        for (V4 t : b.mesh.tan) tangents += std::fabs(length(t.xyz()) - 1) < 0.01f;
        std::printf("  size %6.2f: IoU %.4f, colours %.1f %%, triangles without UV %zu of %zu\n", size, f[0].report.iouCamera, share * 100, lost, b.mesh.triangleCount());
        CHECK(f[0].report.iouCamera > 0.97);
        CHECK(share > 0.95);
        CHECK(lost == 0);
        CHECK(tangents == b.mesh.tan.size());
    }
}

static void testDenseBake() {
    // Many triangles on a small texture: a coarse result, but a result.
    Mesh m = repairMesh(bumpy(256, 128, 1), quiet(256));
    const int cases[][2] = {{150000, 1024}, {150000, 512}, {20000, 256}, {20000, 64}};
    for (auto& c : cases) {
        BakeOptions bo;
        bo.triangles = size_t(c[0]);
        bo.texture = c[1];
        bo.verbose = false;
        BakeReport br;
        std::string e = errorOf([&] {
            Model b = bakeModel(m, nullptr, bo, &br);
            for (V2 q : b.mesh.uv) if (!(q.x >= 0 && q.y >= 0 && q.x <= 1 && q.y <= 1)) throw std::runtime_error("UV outside the texture");
        });
        std::printf("  %d triangles, texture %d: %s\n", c[0], c[1], e.empty() ? "ok" : e.c_str());
        CHECK(e.empty());
    }
}

static void testMaterialsAndSamples() {
    Mesh m = sphere(96, 48, 0.5f);
    computeNormals(m);
    SurfaceColor c;
    c.build(m, {frontPicture(m, twoTone)}, quietColor());
    BakeOptions bo;
    bo.triangles = 4000;
    bo.texture = 256;
    bo.verbose = false;
    bo.occlusion = false;
    bo.materials = {{srgbToLinear(V3{0.75f, 0.2f, 0.1f}), 0.3f, 1.f}}; // the red half only
    auto at = [&](const Image& im, const Mesh& q, size_t t) {
        V2 uv = (q.uv[q.idx[t]] + q.uv[q.idx[t + 1]] + q.uv[q.idx[t + 2]]) * (1 / 3.f);
        return im.at(std::min(im.w - 1, int(uv.x * float(im.w))), std::min(im.h - 1, int(uv.y * float(im.h))));
    };
    Model b = bakeModel(m, &c, bo);
    size_t metalUp = 0, metalDown = 0, up = 0, down = 0;
    for (size_t t = 0; t < b.mesh.idx.size(); t += 3) {
        float y = b.mesh.pos[b.mesh.idx[t]].y;
        if (std::fabs(y) < 0.1f) continue;
        bool metal = at(b.material.metallicRoughnessTex, b.mesh, t).z > 0.5f;
        (y > 0 ? up : down)++;
        if (metal) (y > 0 ? metalUp : metalDown)++;
    }
    std::printf("  metal: upper %.1f %%, lower %.1f %%\n", 100.0 * double(metalUp) / double(up), 100.0 * double(metalDown) / double(down));
    CHECK(double(metalUp) > 0.95 * double(up));
    CHECK(double(metalDown) < 0.05 * double(down));
    // More samples per texel must not change the colours.
    bo.materials.clear();
    bo.triangles = 1000;
    bo.texture = 64;
    Model ref = bakeModel(m, &c, bo);
    bo.samples = 16;
    Model s16 = bakeModel(m, &c, bo);
    double diff = 0;
    for (size_t t = 0; t < ref.mesh.idx.size(); t += 3) {
        if (std::fabs(ref.mesh.pos[ref.mesh.idx[t]].y) < 0.1f) continue;
        V4 p = at(ref.material.baseColorTex, ref.mesh, t), q = at(s16.material.baseColorTex, s16.mesh, t);
        diff = std::max(diff, double(length(p.xyz() - q.xyz())));
    }
    std::printf("  16 samples: largest colour change %.4f\n", diff);
    CHECK(diff < 0.1);
    bo.samples = 1000;
    CHECK(!errorOf([&] { bakeModel(m, &c, bo); }).empty());
}

static void testSplitAndSeparateParts() {
    // The same sphere with three own vertices per triangle: hidden colours must match the welded one.
    Mesh m = sphere(96, 48, 0.5f), flat;
    for (uint32_t i : m.idx) { flat.idx.push_back(uint32_t(flat.pos.size())); flat.pos.push_back(m.pos[i]); }
    // A second solid behind the first that no picture shows.
    Mesh two = m;
    append(two, sphere(48, 24, 0.2f, {0.02f, 0.22f, -0.75f}));
    append(two, sphere(48, 24, 0.2f, {-0.02f, -0.22f, -0.75f}));
    for (Mesh* q : {&m, &flat, &two}) {
        computeNormals(*q);
        SurfaceColor c;
        c.build(*q, {frontPicture(*q, twoTone)}, quietColor());
        auto v = c.vertexColors();
        Mesh back;
        std::vector<V3> bc;
        for (size_t i = 0; i < v.size(); i++) if (q->pos[i].z < -0.15f) { back.pos.push_back(q->pos[i]); bc.push_back(v[i]); }
        double s = colourShare(back, bc, 0.08f);
        std::printf("  hidden side: %.1f %% right\n", s * 100);
        CHECK(s > 0.95);
    }
}

static void testViewWeight() {
    // A back view with a low weight is still the only view of the back: its colours count fully.
    Mesh m = sphere(256, 128, 0.5f);
    computeNormals(m);
    auto stripes = [](V3 p) { float l = p.y * 12 - std::floor(p.y * 12) < 0.5f ? 1.f : 0.8f; return V4{0.1f * l, 0.6f * l, 0.2f * l, 1}; };
    ReferenceView front = frontPicture(m, [](V3) { return kRed; }), back = frontPicture(m, stripes, 90);
    std::vector<V3> c[2];
    for (int k = 0; k < 2; k++) {
        back.weight = k ? 0.3 : 1;
        SurfaceColor s;
        s.build(m, {front, back}, quietColor());
        c[k] = s.vertexColors();
    }
    double worst = 0;
    for (size_t i = 0; i < m.pos.size(); i++) if (m.nrm[i].z < -0.7f) worst = std::max(worst, double(length(c[1][i] - c[0][i])));
    std::printf("  back view, weight 0.3 against 1: largest change %.4f\n", worst);
    CHECK(worst < 0.01);
    // Weight 0: the picture must not colour any spot, also not those that no other view shows.
    back.weight = 0;
    SurfaceColor none;
    none.build(m, {front, back}, quietColor());
    size_t green = 0;
    for (V3 v : none.vertexColors()) green += v.y > v.x;
    CHECK(green == 0);
    front.weight = 0;
    bool refused = false;
    try { none.build(m, {front, back}, quietColor()); } catch (const std::exception&) { refused = true; }
    CHECK(refused);
    front.weight = 1;
    // With painted light, shading removal must run for the weak view too.
    ReferenceView lit = frontPicture(m, [](V3 p) { float l = 0.8f + 0.5f * p.y; return V4{0.3f * l, 0.8f * l, 0.35f * l, 1}; }, 90);
    ColorOptions o = quietColor();
    o.delight = 1;
    double spread[2];
    for (int k = 0; k < 2; k++) {
        lit.weight = k ? 0.3 : 1;
        SurfaceColor s;
        s.build(m, {front, lit}, o);
        auto v = s.vertexColors();
        double lo = 1e9, hi = 0;
        for (size_t i = 0; i < v.size(); i++) if (m.nrm[i].z < -0.75f) { lo = std::min(lo, double(luminance(v[i]))); hi = std::max(hi, double(luminance(v[i]))); }
        spread[k] = hi / lo;
    }
    std::printf("  brightness range left after shading removal: %.2f at weight 1, %.2f at weight 0.3\n", spread[0], spread[1]);
    CHECK(spread[0] < 1.5); // 1.8 in the picture
    NEAR(spread[1], spread[0], 0.05 * spread[0]);
}

static void testMaskNeeded() {
    Mesh m = sphere(48, 24, 0.5f);
    computeNormals(m);
    ReferenceView v = frontPicture(m, twoTone);
    FitOptions fo;
    fo.verbose = false;
    fo.elastic = false;
    Image opaque = v.image, empty = v.image;
    for (V4& p : opaque.px) p.w = 1;
    for (V4& p : empty.px) p.w = 0;
    CHECK(has(errorOf([&] { fitCamera(m, opaque, fo); }), "mask"));
    CHECK(has(errorOf([&] { fitCamera(m, empty, fo); }), "mask"));
    CHECK(errorOf([&] { fitCamera(m, v.image, fo); }).empty());
}

static void testDetailAlignment() {
    // The largest square of a material may start at any pixel; the hidden side gets its pattern anyway.
    Mesh m = repairMesh(cube(0.5f), quiet(96));
    computeNormals(m);
    int missing = 0;
    for (int shift = 0; shift < 4; shift++) {
        ReferenceView v = frontPicture(m, [](V3) { return V4{0.2f, 0.25f, 0.75f, 1}; });
        Image& im = v.image;
        for (int y = 0; y < im.h; y++) // a textured red patch, 17 pixels wide
            for (int x = 0; x < im.w; x++) {
                int a = x - 150 - shift, b = y - 170 - shift;
                if (a >= 0 && b >= 0 && a < 80 && b < 18) { float k = ((a / 2 + b / 2) & 1) ? 1.f : 0.6f; im.at(x, y) = {0.85f * k, 0.15f * k, 0.1f * k, 1}; }
            }
        SurfaceColor c;
        c.build(m, {v}, quietColor());
        for (auto& r : c.regions()) {
            if (r.imageShare < 0.01) continue;
            std::printf("  shift %d: region of %.1f %%, pattern of %d pixels\n", shift, r.imageShare * 100, c.detailSize(r.material));
            missing += c.detailSize(r.material) == 0;
        }
    }
    CHECK(missing == 0);
}

// ---------------------------------------------------------------- hand made GLB files
struct RawGlb {
    std::string js, extra;
    std::vector<uint8_t> bin;
    std::string views, acc, prims;
    int nv = 0, na = 0;
    int add(const void* p, size_t bytes, int comp, size_t count, const char* type, const std::string& more = "") {
        size_t off = bin.size();
        bin.insert(bin.end(), (const uint8_t*)p, (const uint8_t*)p + bytes);
        while (bin.size() % 4) bin.push_back(0);
        views += std::string(nv ? "," : "") + "{\"buffer\":0,\"byteOffset\":" + std::to_string(off) + ",\"byteLength\":" + std::to_string(bytes) + "}";
        acc += std::string(na ? "," : "") + "{\"bufferView\":" + std::to_string(nv++) + ",\"componentType\":" + std::to_string(comp) + ",\"count\":" + std::to_string(count) + ",\"type\":\"" + type + "\"" + more + "}";
        return na++;
    }
    void prim(const Mesh& m, int material, bool nrm, bool uv) {
        std::string a = "\"POSITION\":" + std::to_string(add(m.pos.data(), m.pos.size() * 12, 5126, m.pos.size(), "VEC3", ",\"min\":[-9,-9,-9],\"max\":[9,9,9]"));
        if (nrm) a += ",\"NORMAL\":" + std::to_string(add(m.nrm.data(), m.nrm.size() * 12, 5126, m.nrm.size(), "VEC3"));
        if (uv) { std::vector<V2> t(m.pos.size(), {0.5f, 0.5f}); a += ",\"TEXCOORD_0\":" + std::to_string(add(t.data(), t.size() * 8, 5126, t.size(), "VEC2")); }
        int i = add(m.idx.data(), m.idx.size() * 4, 5125, m.idx.size(), "SCALAR");
        prims += std::string(prims.empty() ? "" : ",") + "{\"attributes\":{" + a + "},\"indices\":" + std::to_string(i) + (material >= 0 ? ",\"material\":" + std::to_string(material) : "") + "}";
    }
    std::string write(const char* name) {
        std::string j = "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}]," + extra + "\"meshes\":[{\"primitives\":[" + prims + "]}],\"accessors\":[" + acc + "],\"bufferViews\":[" + views + "],\"buffers\":[{\"byteLength\":" + std::to_string(bin.size()) + "}]}";
        while (j.size() % 4) j += ' ';
        std::string f = tempFile(name);
        uint32_t h[5] = {0x46546C67u, 2u, uint32_t(28 + j.size() + bin.size()), uint32_t(j.size()), 0x4E4F534Au}, b[2] = {uint32_t(bin.size()), 0x004E4942u};
        FILE* o = std::fopen(f.c_str(), "wb");
        std::fwrite(h, 4, 5, o);
        std::fwrite(j.data(), 1, j.size(), o);
        std::fwrite(b, 4, 2, o);
        std::fwrite(bin.data(), 1, bin.size(), o);
        std::fclose(o);
        return f;
    }
};

static void testForeignGlb() {
    Mesh a = sphere(24, 12, 0.3f, {-0.5f, 0, 0}), b = sphere(24, 12, 0.3f, {0.5f, 0, 0});
    computeNormals(a);
    computeNormals(b);
    {   // The first part has no normals or UVs, the second has: no zero filled gaps.
        RawGlb g;
        g.prim(a, -1, false, false);
        g.prim(b, -1, true, true);
        std::string f = g.write("mk_mixed.glb");
        Model m = loadGlb(f);
        std::remove(f.c_str());
        CHECK(m.mesh.pos.size() == a.pos.size() + b.pos.size());
        size_t zero = 0;
        for (V3 n : m.mesh.nrm) zero += length(n) < 0.5f;
        CHECK(zero == 0);
        CHECK(m.mesh.uv.empty());
    }
    {   // Two materials: the red part stays red, the blue part blue.
        RawGlb g;
        g.extra = "\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,0,0,1]}},{\"pbrMetallicRoughness\":{\"baseColorFactor\":[0,0,1,1]}}],";
        g.prim(a, 0, true, true);
        g.prim(b, 1, true, true);
        std::string f = g.write("mk_two.glb");
        Model m = loadGlb(f);
        std::remove(f.c_str());
        size_t good = 0;
        for (size_t i = 0; i < m.mesh.pos.size(); i++) {
            V3 c = m.material.baseColor * (m.mesh.col.empty() ? V3{1, 1, 1} : m.mesh.col[i]);
            good += m.mesh.pos[i].x < 0 ? c.x > 0.9f && c.z < 0.1f : c.z > 0.9f && c.x < 0.1f;
        }
        CHECK(good == m.mesh.pos.size());
    }
    {   // Compressed geometry is refused with a clear message.
        std::string j = "{\"asset\":{\"version\":\"2.0\"},\"extensionsRequired\":[\"KHR_draco_mesh_compression\"],\"extensionsUsed\":[\"KHR_draco_mesh_compression\"],\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}],"
                        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1,\"extensions\":{\"KHR_draco_mesh_compression\":{\"bufferView\":0,\"attributes\":{\"POSITION\":0}}}}]}],"
                        "\"accessors\":[{\"componentType\":5126,\"count\":30,\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,1]},{\"componentType\":5125,\"count\":60,\"type\":\"SCALAR\"}],\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":16}],\"buffers\":[{\"byteLength\":16}]}";
        while (j.size() % 4) j += ' ';
        std::string f = tempFile("mk_draco.glb");
        uint8_t zero[16] = {};
        uint32_t h[5] = {0x46546C67u, 2u, uint32_t(28 + j.size() + 16), uint32_t(j.size()), 0x4E4F534Au}, b2[2] = {16u, 0x004E4942u};
        FILE* o = std::fopen(f.c_str(), "wb");
        std::fwrite(h, 4, 5, o);
        std::fwrite(j.data(), 1, j.size(), o);
        std::fwrite(b2, 4, 2, o);
        std::fwrite(zero, 1, 16, o);
        std::fclose(o);
        std::string e = errorOf([&] { loadGlb(f); });
        std::remove(f.c_str());
        std::printf("  draco: %s\n", e.c_str());
        CHECK(has(e, "ompress"));
    }
}

// Bowls whose wall is thinner than a grid cell, or a little thicker, keep a wall without holes and an open mouth.
static void testThinWalls() {
    const int res = 128;
    for (float cells : {0.5f, 1.f, 2.f})
        for (V3 shift : {V3{0, 0, 0}, V3{0.31f, 0.47f, 0.13f}, V3{0.5f, 0.77f, 0.62f}}) {
            const float wall = cells / float(res);
            Mesh m = shell(256, 128, 0.5f, 0.5f - wall, [](V3 p) { return p.y > 0.02f; });
            append(m, sphere(8, 6, 0.003f, {0.5f + shift.x / float(res), 0.3f, 0})); // moves the grid, dropped as a crumb
            for (V3& p : m.pos) p = p + shift / float(res);
            RepairReport r;
            Mesh o = repairMesh(m, quiet(res), &r);
            Bvh bvh(o);
            int all = 0, lost = 0;
            double off = 0;
            V3 c = shift / float(res);
            for (int j = 1; j < 45; j++)
                for (int i = 0; i < 180; i++) {
                    float t = float(kPi) / 2 * float(j) / 48, p = 2 * float(kPi) * (float(i) + 0.3f) / 180;
                    V3 d{std::sin(t) * std::cos(p), std::cos(t), std::sin(t) * std::sin(p)};
                    RayHit h = bvh.raycast(c + d * 2.f, -d);
                    all++;
                    if (h.tri < 0 || h.t > 1.56f) lost++;
                    else off = std::max(off, std::fabs(h.t - 1.5));
                }
            RayHit up = bvh.raycast(c + V3{0.02f, -1, 0.03f}, {0, 1, 0});
            std::printf("  wall of %.1f cells: %d of %d rays fall through, radial error %.4f, genus %lld\n", cells, lost, all, off, 1 - r.after.euler / 2);
            CHECK(lost == 0);
            CHECK(r.after.closedManifold() && r.after.components == 1 && r.after.euler == 2);
            CHECK(up.tri >= 0 && up.t > 1.4f); // through the mouth to the inner side of the top
            CHECK(off < 1.0 / res);
        }
}

// Two solids that touch in one point have closed edges everywhere, and still are not a clean surface.
static void testTouchingParts() {
    Mesh m;
    m.pos = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
    m.idx = {0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3, 0, 4, 5, 0, 6, 4, 0, 5, 6, 4, 6, 5};
    Topology t = analyzeTopology(m);
    CHECK(t.watertight() && t.nonManifoldVertices == 1 && t.components == 1 && !t.closedManifold());
    Mesh n = m;
    CHECK(splitPinchedVertices(n) == 1);
    t = analyzeTopology(n);
    CHECK(t.closedManifold() && t.components == 2 && t.triangles == 8 && t.vertices == 8);
    NEAR(t.volume, analyzeTopology(m).volume, 0.02);
    // The same with a separate copy of the point for every triangle.
    Mesh s;
    for (uint32_t i : m.idx) { s.idx.push_back(uint32_t(s.pos.size())); s.pos.push_back(m.pos[i]); }
    CHECK(splitPinchedVertices(s) == 1 && analyzeTopology(s).closedManifold());
    Mesh ball = sphere(24, 12, 0.5f);
    const auto before = ball.idx;
    CHECK(splitPinchedVertices(ball) == 0 && ball.idx == before);
    CHECK(analyzeTopology(ball).closedManifold());
}

// The two faces of a wall that is thinner than the simplification error keep their own details.
static void testThinWallBake() {
    Mesh m = shell(256, 128, 0.5f, 0.4985f, [](V3 p) { return p.y > 0.02f; });
    computeNormals(m);
    BakeOptions bo;
    bo.triangles = 1200;
    bo.texture = 256;
    bo.verbose = false;
    Model o = bakeModel(m, nullptr, bo);
    // Look at the middle of every triangle away from the sharp rim.
    size_t turned = 0, all = 0;
    for (size_t t = 0; t < o.mesh.idx.size(); t += 3) {
        const uint32_t* q = &o.mesh.idx[t];
        if ((o.mesh.pos[q[0]].y + o.mesh.pos[q[1]].y + o.mesh.pos[q[2]].y) / 3 < 0.08f) continue;
        V2 uv = (o.mesh.uv[q[0]] + o.mesh.uv[q[1]] + o.mesh.uv[q[2]]) * (1 / 3.f);
        turned += o.material.normalTex.sample(uv.x * 256, uv.y * 256).z < 0.6f;
        all++;
    }
    std::printf("  normals of the other face: %zu of %zu triangles\n", turned, all);
    CHECK(all > 500 && turned == 0);
}

// Half a fruit from above: from below its outline is nearly the same.
static void testPictureFromAbove() {
    Mesh m = sphere(96, 48, 1);
    for (V3& p : m.pos) p = {p.x * 0.5f, std::min(p.y, 0.f) * 0.33f, p.z * 0.36f}; // the upper half collapses to the cut
    m = weldPositions(m);
    append(m, sphere(24, 12, 0.05f, {0.12f, 0.02f, 0.04f}));
    computeNormals(m);
    FitCamera cam;
    cam.azimuth = 290; cam.elevation = 52; cam.distance = 3; cam.w = cam.h = 512; cam.scale = 420; cam.cx = cam.cy = 256;
    cam.target = D3(boundsOf(m).center());
    std::vector<V4> clip;
    for (V3 p : m.pos) clip.push_back(cam.clipMatrix().mul(p));
    RasterBuffer rb;
    rasterize(clip.data(), clip.size(), m.idx.data(), m.triangleCount(), 512, 512, rb);
    Image im(512, 512, {0, 0, 0, 0});
    for (size_t i = 0; i < rb.tri.size(); i++) {
        if (rb.tri[i] < 0) continue;
        V3 p = interpolate(rb, i, m.pos, m.idx.data());
        im.px[i] = p.y > 0.005f ? V4{0.5f, 0.25f, 0.1f, 1} : p.y > -0.005f ? V4{0.9f, 0.85f, 0.5f, 1} : V4{0.25f, 0.45f, 0.15f, 1};
    }
    FitOptions fo;
    fo.verbose = false;
    fo.elastic = false;
    fo.azimuth = fo.elevation = std::nan("");
    FitResult r = fitCamera(m, im, fo);
    std::printf("  from above: azimuth %.1f, elevation %.1f, IoU %.4f\n", r.cam.azimuth, r.cam.elevation, r.report.iouCamera);
    NEAR(r.cam.elevation, 52, 5);
    CHECK(r.report.iouCamera > 0.97 && !r.report.fromBelow);
    // A given elevation counts, 0 as well.
    fo.elevation = 0;
    CHECK(std::fabs(fitCamera(m, im, fo).cam.elevation) < 30);
}

// Half a melon seen from above: the pale cut face reaches the outline at the back, the rind shows
// at the front only. Behind the rim the rind goes on, because everything that looks down is rind.
static void testHiddenSideFollowsTheProfile() {
    for (int repaired = 0; repaired < 2; repaired++) { // as modelled, and with the sharp rim that the repair gives it
        Mesh m = sphere(192, 96, 1);
        for (V3& p : m.pos) p = {p.x * 0.5f, std::min(p.y, 0.f) * 0.45f, p.z * 0.5f};
        m = weldPositions(m);
        if (repaired) {
            RepairReport r;
            m = repairMesh(m, quiet(192), &r);
        }
        computeNormals(m, repaired);
        const ReferenceView v = frontPicture(m, [](V3 p) { return p.y > -0.004f ? V4{0.93f, 0.89f, 0.68f, 1} : V4{0.78f, 0.5f, 0.12f, 1}; }, 290, 55);
        SurfaceColor c;
        c.build(m, {v}, quietColor());
        const auto col = c.vertexColors();
        size_t rind = 0, below = 0, face = 0, top = 0;
        for (size_t i = 0; i < col.size(); i++) {
            const bool orange = col[i].x > 3 * col[i].z;
            if (m.pos[i].y < -0.06f) { below++; rind += orange; }
            else if (m.pos[i].y > (repaired ? -1e-3f : -1e-6f) && std::hypot(m.pos[i].x, m.pos[i].z) < 0.45f) { top++; face += !orange; }
        }
        std::printf("  melon: %.3f of the outside is rind, %.3f of the cut face is not\n", double(rind) / double(below), double(face) / double(std::max<size_t>(1, top)));
        CHECK(double(rind) > 0.97 * double(below));
        CHECK(top > 0 && double(face) > 0.97 * double(top));
    }
}

// The bright middle of a belly borders on the dark stand and on darker parts of its own metal. It
// is no print on the stand and must be free to spread.
static void testBrightMiddleIsNoPrint() {
    Mesh m = sphere(160, 80, 0.5f);
    computeNormals(m);
    SurfaceColor c;
    c.build(m, {frontPicture(m, [](V3 p) {
        if (p.y < -0.2f) return V4(linearToSrgb(V3{0.045f, 0.044f, 0.043f}), 1);
        return V4(linearToSrgb(p.x * p.x + (p.y + 0.08f) * (p.y + 0.08f) < 0.04f ? V3{0.27f, 0.195f, 0.125f} : V3{0.16f, 0.1f, 0.05f}), 1);
    })}, quietColor());
    double most = 0;
    for (auto& r : c.regions()) if (r.imageShare > 0.04) most = std::max(most, r.spreadCost);
    CHECK(c.regions().size() > 2);
    CHECK(most < 12);
}

// How far the tone of the seen side fades into the hidden one is a matter of size, not of triangles.
static void testFadeDoesNotDependOnTheMesh() {
    auto coloured = [&](int nu) {
        Model o;
        o.mesh = sphere(nu, nu / 2, 0.5f);
        computeNormals(o.mesh);
        ColorOptions co = quietColor();
        co.detail = 0;
        SurfaceColor c;
        c.build(o.mesh, {frontPicture(o.mesh, [](V3 p) { return V4(linearToSrgb(V3{0.3f, 0.2f, 0.12f} * (1 + 1.6f * p.x)), 1); })}, co);
        o.mesh.col = c.vertexColors();
        return o;
    };
    const Model coarse = coloured(96), fine = coloured(384);
    const std::vector<V3> there = surfaceColors(fine, coarse.mesh.pos);
    double off = 0;
    size_t n = 0;
    for (size_t i = 0; i < there.size(); i++)
        if (coarse.mesh.pos[i].z < -0.05f) { off += std::fabs(std::log(luminance(there[i]) / luminance(coarse.mesh.col[i]))); n++; }
    std::printf("  fade: %.4f apart between 9 thousand and 147 thousand triangles\n", off / double(n));
    CHECK(off / double(n) < 0.02);
}

// Clouds in the hue of a material go on where no picture looks; folds, which only change the
// lightness, are not repeated as stains.
static void testCloudedMaterials() {
    Mesh m = sphere(240, 120, 0.5f);
    computeNormals(m);
    auto spread = [&](bool hue, double detail) { // standard deviation of log blue : green, seen and hidden
        ColorOptions co = quietColor();
        co.detail = detail;
        SurfaceColor c;
        c.build(m, {frontPicture(m, [&](V3 p) {
            const float w = std::exp(0.25f * std::sin(38 * p.x + 5 * p.z) * std::sin(41 * p.y + 1));
            return V4(linearToSrgb(hue ? V3{0.5f, 0.38f, 0.25f * w} : V3{0.5f, 0.38f, 0.25f} * w), 1);
        })}, co);
        const auto col = c.vertexColors();
        std::array<double, 2> out{};
        for (int side = 0; side < 2; side++) {
            double s = 0, s2 = 0, n = 0;
            for (size_t i = 0; i < col.size(); i++) {
                if (side ? m.pos[i].z > -0.15f : m.pos[i].z < 0.25f) continue;
                const double q = std::log(col[i].z / col[i].y);
                s += q; s2 += q * q; n++;
            }
            out[size_t(side)] = std::sqrt(std::max(0.0, s2 / n - s / n * (s / n)));
        }
        return out;
    };
    const auto clouds = spread(true, 1), off = spread(true, 0), folds = spread(false, 1);
    std::printf("  clouds: seen %.3f hidden %.3f, without detail %.3f; folds: hidden %.3f\n", clouds[0], clouds[1], off[1], folds[1]);
    CHECK(clouds[1] > 0.4 * clouds[0] && clouds[1] < 1.5 * clouds[0]);
    CHECK(off[1] < 0.02);
    CHECK(folds[1] < 0.02);
}

// What is painted dark in a spread mask shows where the picture sees it and goes nowhere else.
static void testSpreadMask() {
    Mesh m = bumpy(160, 80, 1.f);
    computeNormals(m);
    auto shares = [&](const ReferenceView& v) { // blue on the seen and on the hidden lower half
        SurfaceColor c;
        c.build(m, {v}, quietColor());
        const auto col = c.vertexColors();
        std::array<double, 2> blue{}, n{};
        for (size_t i = 0; i < col.size(); i++) {
            const size_t side = m.nrm[i].z > 0.5f ? 0 : m.nrm[i].z < -0.3f ? 1 : 2;
            if (side == 2 || m.pos[i].y > -0.15f || m.pos[i].y < -0.4f) continue; // not the very bottom, which is hidden too
            n[side]++;
            blue[side] += col[i].z > col[i].x;
        }
        return std::array<double, 2>{blue[0] / n[0], blue[1] / n[1]};
    };
    ReferenceView v = frontPicture(m, twoTone);
    const auto plain = shares(v);
    v.spread = Image(200, 200, {1, 1, 1, 1}); // may be smaller than the picture
    const auto open = shares(v);
    CHECK(plain == open);
    CHECK(plain[0] > 0.98 && plain[1] > 0.9);
    for (int y = 98; y < 200; y++) for (int x = 0; x < 200; x++) v.spread.at(x, y) = {0, 0, 0, 1};
    const auto masked = shares(v);
    std::printf("  spread mask: blue below %.2f seen, %.2f hidden (without mask %.2f)\n", masked[0], masked[1], plain[1]);
    CHECK(masked[0] > 0.95); // narrow places between the bumps are hidden and change
    CHECK(masked[1] < 0.02);
    for (V4& p : v.spread.px) p.w = 0; // transparent: nothing is painted
    CHECK(shares(v) == plain);
    v.spread = Image(200, 200, {0, 0, 0, 1});
    std::string e = errorOf([&] { shares(v); });
    CHECK(has(e, "leaves nothing"));
    v.spread = Image(200, 100, {1, 1, 1, 1});
    CHECK(has(errorOf([&] { shares(v); }), "shape of its picture"));
    // The mask is flipped together with its picture.
    Mesh ball = sphere(96, 48, 0.5f);
    computeNormals(ball);
    std::vector<ReferenceView> two{frontPicture(ball, twoTone, 225)};
    two[0].spread = Image(400, 400, {1, 1, 1, 1});
    two[0].spread.at(3, 7) = {0, 0, 0, 1};
    CHECK(addMirroredViews(two, ball) && two.size() == 2);
    CHECK(two[1].spread.at(396, 7).x == 0 && two[1].spread.at(3, 7).x == 1);
}

// The preview multiplies vertex colours and textures as the projection does, and textures repeat.
static void testPreviewColours() {
    Model m;
    m.mesh.pos = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    m.mesh.idx = {0, 1, 2, 0, 2, 3};
    m.mesh.nrm.assign(4, {0, 0, 1});
    m.mesh.col.assign(4, {1, 0, 0});
    m.mesh.uv = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    ViewOptions vo;
    vo.w = vo.h = 32;
    vo.shade = Shade::Albedo;
    auto middle = [&] { return renderView(m, inspectionCamera(boundsOf(m.mesh), 270, 0, 0.5, 0.5, 1.2), vo).at(16, 16).xyz(); };
    CHECK(length(middle() - V3{1, 0, 0}) < 0.01f);
    m.material.baseColorTex = Image(4, 4, {1, 1, 1, 1});
    CHECK(length(middle() - V3{1, 0, 0}) < 0.01f);
    m.mesh.col.clear();
    CHECK(length(middle() - V3{1, 1, 1}) < 0.01f);
    // Left half green, right half blue, looked up two tiles further on.
    for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) m.material.baseColorTex.at(x, y) = x < 2 ? V4{0, 1, 0, 1} : V4{0, 0, 1, 1};
    m.mesh.uv = {{2.1f, 0}, {2.3f, 0}, {2.3f, 1}, {2.1f, 1}};
    CHECK(length(middle() - V3{0, 1, 0}) < 0.01f);
    // A normal map works without a colour texture.
    m.material.baseColorTex = {};
    m.material.normalTex = Image(4, 4, {1, 0.5f, 0.5f, 1});
    m.mesh.tan.assign(4, {1, 0, 0, 1});
    SurfacePoint p = surfaceAt(m.mesh, m.material, 0, 0.3f, 0.3f);
    CHECK(p.normal.x > 0.99f);
}

static void testFilesAreReplacedWhole() {
    const std::string dir = tempFile("mk_replace"), f = dir + "/a.bin";
    std::filesystem::remove_all(dir);
    createParentFolder(f);
    writeFile(f, {{"old", 3}});
    writeFile(f, {{"ne", 2}, {"w!", 2}});
    auto b = readFile(f);
    CHECK(std::string(b.begin(), b.end()) == "new!");
    CHECK(sameFile(f, dir + "/../mk_replace/a.bin") && !sameFile(f, dir + "/b.bin"));
    using std::filesystem::perms;
    std::filesystem::permissions(f, perms::owner_write | perms::group_write | perms::others_write, std::filesystem::perm_options::remove);
    std::string e = errorOf([&] { writeFile(f, {{"x", 1}}); });
    b = readFile(f);
#ifdef _WIN32 // root may write everywhere
    CHECK(has(e, "cannot write"));
    CHECK(std::string(b.begin(), b.end()) == "new!");
#endif
    std::filesystem::permissions(f, perms::owner_write, std::filesystem::perm_options::add);
    CHECK(has(errorOf([&] { writeFile(dir, {{"x", 1}}); }), "cannot write")); // a folder
    size_t files = 0;
    for (auto& p : std::filesystem::directory_iterator(dir)) { (void)p; files++; }
    CHECK(files == 1); // no temporary files left
    std::filesystem::remove_all(dir);
}

static void testLocaleAndPaths() {
    Model m;
    m.mesh = sphere(24, 12, 0.5f, {0.25f, 0.125f, -0.3f});
    computeNormals(m.mesh);
    m.material.roughness = 0.35f;
    const char* old = std::setlocale(LC_ALL, nullptr);
    std::string keep = old ? old : "C";
    bool comma = std::setlocale(LC_ALL, "tr-TR") || std::setlocale(LC_ALL, "tr_TR.UTF-8") || std::setlocale(LC_ALL, "de_DE.UTF-8");
    std::string f = tempFile("mk_locale.glb"), e = errorOf([&] {
        saveGlb(f, m);
        Model r = loadGlb(f);
        NEAR(r.material.roughness, 0.35, 1e-6);
    });
    std::setlocale(LC_ALL, keep.c_str());
    CHECK(e.empty());
    std::string text;
    if (FILE* i = std::fopen(f.c_str(), "rb")) { char b[4096]; size_t n = std::fread(b, 1, sizeof b, i); text.assign(b, n); std::fclose(i); }
    std::remove(f.c_str());
    size_t at = text.find("\"min\":[");
    CHECK(at != std::string::npos);
    if (at != std::string::npos) CHECK(std::count(text.begin() + ptrdiff_t(at), text.begin() + ptrdiff_t(text.find(']', at)), ',') == 2);
    if (!comma) std::printf("  no locale with a decimal comma here, that part was not tested\n");
    // Paths are UTF-8 on every system.
    std::string dir = tempFile("mk_\xC4\xB1\xC5\x9Fler"), g = dir + "/\xC3\xA7\xC4\xB1kt\xC4\xB1.glb";
    std::filesystem::path d(std::u8string(dir.begin(), dir.end())), p(std::u8string(g.begin(), g.end()));
    std::filesystem::create_directories(d);
    CHECK(errorOf([&] { saveGlb(g, m); }).empty());
    CHECK(std::filesystem::exists(p));
    CHECK(errorOf([&] { CHECK(loadGlb(g).mesh.idx == m.mesh.idx); }).empty());
    std::filesystem::remove_all(d);
}

// Triangles whose distance grows by a constant factor make every split peel off a few of them.
static void testDeepTree() {
    Mesh m;
    std::vector<V3> mid;
    for (double x = 1e-37; x < 1e14; x *= 17)
        for (int a = 0; a < 3; a++) {
            float p = float(x * std::pow(17.0, a / 3.0));
            uint32_t n = uint32_t(m.pos.size());
            V3 q{0, 0, 0};
            q[a] = p;
            V3 r = q, s = q;
            r[(a + 1) % 3] = p * 1e-3f;
            s[(a + 2) % 3] = p * 1e-3f;
            m.pos.insert(m.pos.end(), {q, r, s});
            m.idx.insert(m.idx.end(), {n, n + 1, n + 2});
            mid.push_back((q + r + s) / 3.f);
        }
    Bvh b(m);
    CHECK(b.depth() <= Bvh::kMaxDepth);
    std::printf("  %zu triangles, depth %d\n", m.triangleCount(), b.depth());
    for (size_t t = 0; t < mid.size(); t++) {
        if (length(mid[t]) < 1e-6f || length(mid[t]) > 1e6f) continue; // squares of the rest leave the range of float
        ClosestHit h = b.closest(mid[t] * 1.0001f);
        CHECK(h.tri == int(t));
        V3 n = normalize(cross(m.pos[t * 3 + 1] - m.pos[t * 3], m.pos[t * 3 + 2] - m.pos[t * 3]));
        float d = length(mid[t]) * 0.01f;
        RayHit r = b.raycast(mid[t] + n * d, -n, 0, d * 2);
        CHECK(r.tri == int(t));
    }
    // Equal boxes cannot be told apart by position; the depth must stay logarithmic.
    Mesh same;
    for (uint32_t i = 0; i < 3000; i++) {
        same.pos.insert(same.pos.end(), {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}});
        same.idx.insert(same.idx.end(), {i * 3, i * 3 + 1, i * 3 + 2});
    }
    CHECK(Bvh(same).depth() < 20);
}

static void testThreadCountChanges() {
    // Another thread of the program may change the thread cap at any time.
    Mesh m = sphere(60, 30, 0.5f);
    for (size_t i = 0; i < m.pos.size(); i++) m.pos[i] *= 1 + 0.12f * float(std::sin(double(i) * 12.9898));
    std::atomic<bool> stop{false};
    std::thread other([&] { for (int i = 0; !stop; i++) setThreadCount(i % 2 ? 16 : 1); });
    size_t triangles = 0;
    bool same = true;
    for (int i = 0; i < 25; i++) {
        size_t n = repairMesh(m, quiet(72)).triangleCount();
        if (!triangles) triangles = n;
        same &= n == triangles;
    }
    stop = true;
    other.join();
    setThreadCount(6);
    CHECK(same);
}

static void testSeamLighting() {
    // The same ball once as one surface and once cut along every edge, as unwrapping does at chart borders.
    Model ball, cut;
    ball.mesh = sphere(48, 24, 0.5f);
    for (V3 p : ball.mesh.pos) ball.mesh.nrm.push_back(normalize(p));
    for (uint32_t i : ball.mesh.idx) {
        cut.mesh.idx.push_back(uint32_t(cut.mesh.pos.size()));
        cut.mesh.pos.push_back(ball.mesh.pos[i]);
        cut.mesh.nrm.push_back(ball.mesh.nrm[i]);
    }
    const std::string dir = (std::filesystem::temp_directory_path() / "mk_test_seams").string();
    auto shot = [&](const Model& m, int rays) {
        SceneOptions o;
        o.w = o.h = 160;
        o.supersample = 1;
        o.still = 0;
        o.lightmap = 64;
        o.rug = false;
        o.bakeRays = rays;
        SceneObject b;
        b.parts = {m};
        renderTurntable({b}, dir, o);
        return loadImage(dir + "/frame_0000.png");
    };
    Image exact = shot(ball, 4096), one = shot(ball, 24), split = shot(cut, 24);
    auto error = [&](const Image& a) {
        double s = 0;
        int n = 0;
        for (int y = 45; y < 100; y++)
            for (int x = 55; x < 105; x++, n++) s += length2(a.at(x, y).xyz() - exact.at(x, y).xyz());
        return std::sqrt(s / n);
    };
    double whole = error(one), seams = error(split);
    std::printf("  lighting noise: one surface %.4f, cut along every edge %.4f\n", whole, seams);
    CHECK(seams < whole * 1.05);
    std::filesystem::remove_all(dir);
}

static void testManyRegions() {
    // Four busy pictures have more areas together than fit into 8 bits; the last ones must still count.
    Mesh m = sphere(160, 80, 0.5f);
    computeNormals(m);
    const V3 pal[4] = {{.85f, .12f, .10f}, {.10f, .65f, .15f}, {.12f, .2f, .85f}, {.9f, .8f, .1f}};
    const int S = 340;
    Image im(S, S);
    for (int y = 0; y < S; y++)
        for (int x = 0; x < S; x++) {
            double dx = x - S / 2 + .5, dy = y - S / 2 + .5;
            V3 c = pal[(x / 20 + 2 * (y / 20)) % 4];
            im.px[size_t(y) * S + size_t(x)] = {c.x, c.y, c.z, dx * dx + dy * dy < (S * .4) * (S * .4) ? 1.f : 0.f};
        }
    std::vector<ReferenceView> refs;
    for (double az : {270., 0., 90., 180.}) {
        ReferenceView r;
        r.image = im;
        r.azimuth = az;
        refs.push_back(r);
    }
    ColorOptions o;
    o.verbose = false;
    o.fit.elastic = false;
    std::vector<FitResult> fits;
    SurfaceColor c;
    c.build(m, refs, o, &fits);
    std::printf("  %zu regions\n", c.regions().size());
    CHECK(c.regions().size() > 300);
    auto col = c.vertexColors();
    for (auto& f : fits) {
        double a = f.cam.azimuth * kPi / 180, err = 0, n = 0;
        V3 dir{float(std::cos(a)), 0, float(-std::sin(a))};
        for (size_t i = 0; i < m.pos.size(); i++) {
            if (dot(m.nrm[i], dir) < 0.85f) continue;
            V3 q = f.cam.project(m.pos[i]), e = col[i] - srgbToLinear(im.sample(q.x, q.y).xyz());
            err += (std::fabs(e.x) + std::fabs(e.y) + std::fabs(e.z)) / 3;
            n++;
        }
        std::printf("  azimuth %.0f: colour error %.3f\n", f.cam.azimuth, err / n);
        CHECK(err / n < 0.12);
    }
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
    struct T { const char* name; void (*f)(); } tests[] = {{"math", testMath}, {"rasteriser", testRaster}, {"bvh", testBvh}, {"topology and glb", testTopologyAndGlb}, {"repair", testRepair}, {"sharp edges", testSharpEdges}, {"flat and round", testFlatAndRoundFaces}, {"simplification", testDecimate}, {"camera recovery", testCameraRecovery}, {"colour and baking", testColorAndBake}, {"two views", testTwoViews}, {"raw colour hint", testRawColourHint}, {"thin parts", testThinPartsAreNoFlakes}, {"tones", testTonesOfOneMaterial}, {"mirror", testMirroredView}, {"openwork", testOpenworkReduction},
        {"parallel errors", testParallelErrors}, {"broken input", testBrokenInput}, {"many shells", testManyShells}, {"grid distance", testGridDistance}, {"reversed input", testReversedInput}, {"repeatable", testRepeatable}, {"any size", testAnySize},
        {"dense bake", testDenseBake}, {"materials, samples", testMaterialsAndSamples}, {"split and separate", testSplitAndSeparateParts}, {"view weight", testViewWeight}, {"mask needed", testMaskNeeded}, {"detail alignment", testDetailAlignment},
        {"foreign glb", testForeignGlb}, {"locale and paths", testLocaleAndPaths}, {"deep tree", testDeepTree}, {"thread count", testThreadCountChanges}, {"seam lighting", testSeamLighting}, {"many regions", testManyRegions},
        {"thin walls", testThinWalls}, {"touching parts", testTouchingParts}, {"thin wall bake", testThinWallBake}, {"from above", testPictureFromAbove}, {"preview colours", testPreviewColours}, {"whole files", testFilesAreReplacedWhole},
        {"hidden profile", testHiddenSideFollowsTheProfile}, {"bright middle", testBrightMiddleIsNoPrint}, {"fade", testFadeDoesNotDependOnTheMesh}, {"clouds", testCloudedMaterials}, {"spread mask", testSpreadMask}};
    const char* only = argc > 2 && !std::strcmp(argv[1], "--only") ? argv[2] : nullptr;
    int part = 0, parts = 1, number = 0;
    if (argc > 2 && !std::strcmp(argv[1], "--part")) std::sscanf(argv[2], "%d/%d", &part, &parts);
    const bool models = argc > 1 && !std::strcmp(argv[1], "--models"); // these alone
    for (auto& t : tests) {
        if (models) break;
        if (number++ % parts != part % parts) continue;
        if (only && std::strcmp(only, t.name)) continue;
        int before = g_failed;
        try { t.f(); } catch (const std::exception& e) { g_failed++; std::printf("  EXCEPTION %s\n", e.what()); }
        std::printf("%-18s %s\n", t.name, g_failed == before ? "ok" : "FAILED");
        std::fflush(stdout);
    }
    if (models)
        for (int i = 2; i + 2 < argc; i += 3) {
            int before = g_failed;
            try { testRealModel(argv[i], argv[i + 1], std::stod(argv[i + 2]), 0.95); } catch (const std::exception& e) { g_failed++; std::printf("  EXCEPTION %s\n", e.what()); }
            std::printf("%-18s %s\n", "real model", g_failed == before ? "ok" : "FAILED");
        }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
