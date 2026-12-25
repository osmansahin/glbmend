// Command line front end.
#include "mk/bake.hpp"
#include "mk/camera.hpp"
#include "mk/color.hpp"
#include "mk/files.hpp"
#include "mk/glb.hpp"
#include "mk/parallel.hpp"
#include "mk/render.hpp"
#include "mk/repair.hpp"
#include "mk/scene.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>
#include <shellapi.h>
#pragma comment(lib, "psapi.lib")
#pragma comment(lib, "shell32.lib")
#endif

using namespace mk;

static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
static double peakMemoryMb() {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS c{};
    GetProcessMemoryInfo(GetCurrentProcess(), &c, sizeof c);
    return double(c.PeakWorkingSetSize) / 1048576.0;
#else
    return 0;
#endif
}

#ifdef _WIN32
static std::string fromWide(const wchar_t* w) {
    int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s(size_t(std::max(1, n)), 0);
    WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
    s.pop_back();
    return s;
}
#endif

// Throws unless all of `s` is one number. `what` names the option in the message.
static double number(const std::string& what, const std::string& s) {
    size_t used = 0;
    double v = 0;
    try { v = std::stod(s, &used); } catch (const std::exception&) { used = 0; }
    if (!used || used != s.size() || !std::isfinite(v)) throw std::runtime_error(what + ": '" + s + "' is not a number");
    return v;
}
static int whole(const std::string& what, double v) {
    if (!(std::fabs(v) <= 2147483647.0)) throw std::runtime_error(what + " is out of range");
    return int(v);
}

struct Args {
    std::vector<std::string> pos;
    std::multimap<std::string, std::string> opt;
    bool has(const std::string& k) const { return opt.count(k) > 0; }
    std::string str(const std::string& k, const std::string& d = "") const {
        auto it = opt.find(k);
        return it == opt.end() ? d : it->second;
    }
    double num(const std::string& k, double d) const { return has(k) ? number("--" + k, str(k)) : d; }
    int integer(const std::string& k, int d) const { return whole("--" + k, num(k, d)); }
    std::vector<std::string> all(const std::string& k) const {
        std::vector<std::string> r;
        auto q = opt.equal_range(k);
        for (auto i = q.first; i != q.second; ++i) r.push_back(i->second);
        return r;
    }
};
static std::vector<double> numbers(const std::string& what, const std::string& s) {
    std::vector<double> r;
    std::stringstream ss(s);
    std::string t;
    while (std::getline(ss, t, ',')) r.push_back(number(what, t));
    return r;
}

static void printTopology(const char* label, const Mesh& m) {
    Topology t = analyzeTopology(m);
    Bounds b = boundsOf(m);
    std::printf("%s: %zu vertices, %zu triangles, %zu components, open %zu, nonmanifold edges %zu, misoriented %zu, nonmanifold vertices %zu, degenerate %zu, volume %.5f, area %.4f, size %.3f %.3f %.3f, %s\n",
                label, t.vertices, t.triangles, t.components, t.boundaryEdges, t.nonManifoldEdges, t.misorientedEdges, t.nonManifoldVertices, t.degenerateTriangles, t.volume, t.area, b.size().x, b.size().y, b.size().z, t.explain().c_str());
}

static int cmdInfo(const Args& a) {
    for (auto& p : a.pos) printTopology(p.c_str(), loadGlb(p).mesh);
    return 0;
}

// panel in.glb out.png [--front 270] [--view az,el,u,v,span]... [--shade lit|albedo|clay|normal] [--size 640]
static int cmdPanel(const Args& a) {
    if (a.pos.size() < 2) throw std::runtime_error("panel needs input.glb output.png");
    createParentFolder(a.pos[1]);
    Model m = loadGlb(a.pos[0]);
    if (m.mesh.nrm.empty()) computeNormals(m.mesh);
    double f = a.num("front", 270);
    ViewOptions o;
    o.w = o.h = a.integer("size", 640);
    std::string sh = a.str("shade", "lit");
    o.shade = sh == "clay" ? Shade::Clay : sh == "albedo" ? Shade::Albedo : sh == "normal" ? Shade::Normal : Shade::Lit;
    std::vector<std::vector<double>> views;
    for (auto& s : a.all("view")) views.push_back(numbers("--view", s));
    if (views.empty()) views = {{f, 0, .5, .5, 1.08}, {f + 90, 0, .5, .5, 1.08}, {f + 180, 0, .5, .5, 1.08}, {f - 90, 0, .5, .5, 1.08}};
    Bounds b = boundsOf(m.mesh);
    std::vector<Image> ims, rows;
    size_t cols = size_t(std::max(1, a.integer("cols", 4)));
    for (auto& v : views) {
        v.resize(5, .5);
        ims.push_back(renderView(m, inspectionCamera(b, v[0], v[1], v[2], v[3], v[4]), o));
        if (ims.size() == cols) { rows.push_back(hstack(ims)); ims.clear(); }
    }
    if (!ims.empty()) rows.push_back(hstack(ims));
    savePng(a.pos[1], vstack(rows));
    return 0;
}

static RepairOptions repairOptions(const Args& a) {
    RepairOptions o;
    o.resolution = a.integer("res", o.resolution);
    o.holeRadius = a.num("hole", o.holeRadius);
    o.patchRadius = a.num("patch", o.patchRadius);
    o.vesselRadius = a.num("vessel", o.vesselRadius);
    o.flakeThickness = a.num("flake", o.flakeThickness);
    o.minComponent = a.num("min-component", o.minComponent);
    o.polish = a.num("polish", o.polish);
    return o;
}
static void printRepair(const RepairReport& r) {
    std::printf("repair: %zu of %zu input shells removed, %zu flakes (%zu voxels), %zu loose solids, %zu ambiguous nodes fixed, %zu new patches (%.2f %% of vertices)\n",
                r.removedComponents, r.inputComponents, r.flakeCount, r.flakeVoxels, r.removedSolids, r.ambiguousFixes, r.tunnelPatches, r.newSurfaceShare * 100);
    std::printf("repair: %zu triangles, genus %lld, %s, nonmanifold vertices %zu\n", r.after.triangles, (2 * (long long)r.after.components - r.after.euler) / 2, r.after.explain().c_str(), r.after.nonManifoldVertices);
    std::printf("deviation (%% of longest side): repaired to input mean %.4f p95 %.4f p99 %.4f max %.4f; visible input to repaired mean %.4f p95 %.4f p99 %.4f\n",
                r.devMean * 100, r.devP95 * 100, r.devP99 * 100, r.devMax * 100, r.covMean * 100, r.covP95 * 100, r.covP99 * 100);
    if (r.newSurfaceShare > 0.1 && r.newSurfaceShare <= 0.5) std::printf("note: closing openings made %.0f %% of the surface; for openwork, wicker or foliage try --hole 0\n", r.newSurfaceShare * 100);
    if (r.newSurfaceShare > 0.5) std::printf("warning: most of the result does not follow the input surface; check it by eye\n");
    std::printf("repair time %.1f s\n", r.seconds);
}
// repair in.glb out.glb [--res 512] [--hole 0.012] [--flake 0.0085] [--polish 0]
static int cmdRepair(const Args& a) {
    if (a.pos.size() < 2) throw std::runtime_error("repair needs input.glb output.glb");
    createParentFolder(a.pos[1]);
    Model m = loadGlb(a.pos[0]);
    RepairReport r;
    std::vector<uint8_t> gen;
    Model o;
    o.mesh = repairMesh(m.mesh, repairOptions(a), &r, &gen);
    printRepair(r);
    if (a.has("mark")) {
        o.mesh.col.assign(o.mesh.pos.size(), {0.6f, 0.6f, 0.6f});
        for (size_t i = 0; i < gen.size(); i++) if (gen[i]) o.mesh.col[i] = {0.9f, 0.1f, 0.05f};
    }
    saveGlb(a.pos[1], o);
    return 0;
}

static void printFit(const FitReport& r, const FitCamera& c) {
    std::printf("camera: azimuth %.2f elevation %.2f roll %.2f distance %.3f fov %.1f deg\n", c.azimuth, c.elevation, c.roll, c.distance, c.fovDegrees());
    std::printf("silhouette IoU: bounding box fit %.4f, camera fit %.4f, with elastic correction %.4f; outlines %.2f %% apart\n", r.iouBefore, r.iouCamera, r.iouAfter, r.outlineDistance);
    std::printf("colour edge distance (%% of picture height): %.3f, %.3f, %.3f; elastic shift mean %.1f px, max %.1f px\n", r.edgeBefore, r.edgeCamera, r.edgeAfter, r.meanWarp, r.maxWarp);
    if (r.doubtful) {
        std::fprintf(stderr, "warning: the picture does not match the model from azimuth %.0f (the outlines are %.1f %% of its size apart); its colours may land in the wrong place\n", c.azimuth, r.outlineDistance);
        if (r.betterAzimuth >= 0) std::fprintf(stderr, "warning: azimuth %.0f fits better, try that or leave the azimuth out\n", r.betterAzimuth);
    }
    if (r.rivalAzimuth >= 0) std::printf("note: azimuth %.0f fits almost as well; give the azimuth if the colours are on the wrong side\n", r.rivalAzimuth);
}
// align model.glb reference.png [--azimuth 270] [--overlay out.png]
static int cmdAlign(const Args& a) {
    if (a.pos.size() < 2) throw std::runtime_error("align needs model.glb reference.png");
    Model m = loadGlb(a.pos[0]);
    Image ref = loadImage(a.pos[1]);
    FitOptions o;
    o.azimuth = a.has("azimuth") ? a.num("azimuth", 270) : std::nan("");
    o.elevation = a.num("elevation", 0);
    o.elevationTolerance = a.num("elevation-tolerance", o.elevationTolerance);
    o.azimuthTolerance = a.num("azimuth-tolerance", o.azimuthTolerance);
    o.edges = !a.has("no-edges");
    FitResult f = fitCamera(m.mesh, ref, o);
    printFit(f.report, f.cam);
    if (a.has("overlay")) {
        savePng(a.str("overlay"), fitOverlay(m.mesh, ref, f));
        FitResult g = f;
        g.warp = {};
        savePng(a.str("overlay") + ".rigid.png", fitOverlay(m.mesh, ref, g));
    }
    return 0;
}

// --ref file[,azimuth|auto[,elevation[,weight]]] (repeatable); without an azimuth the direction is searched for
static std::vector<ReferenceView> referenceViews(const Args& a) {
    std::vector<ReferenceView> r;
    for (auto& s : a.all("ref")) {
        std::vector<std::string> p;
        std::stringstream ss(s);
        std::string t;
        while (std::getline(ss, t, ',')) p.push_back(t);
        ReferenceView v;
        v.image = loadImage(p.at(0));
        std::string problem = maskProblem(v.image);
        if (!problem.empty()) throw std::runtime_error(p[0] + ": " + problem);
        v.azimuth = std::nan("");
        if (p.size() > 1 && p[1] != "auto") v.azimuth = number("--ref azimuth", p[1]);
        if (p.size() > 2) v.elevation = number("--ref elevation", p[2]);
        if (p.size() > 3) v.weight = number("--ref weight", p[3]);
        if (v.weight < 0) throw std::runtime_error("--ref weight must not be negative");
        r.push_back(std::move(v));
    }
    if (r.empty()) throw std::runtime_error("at least one --ref image is needed");
    return r;
}
static ColorOptions colorOptions(const Args& a) {
    ColorOptions o;
    o.regions = a.integer("regions", o.regions);
    if (o.regions < 1 || o.regions > kMaxClusters) throw std::runtime_error("--regions must be between 1 and " + std::to_string(kMaxClusters));
    o.mergeDistance = a.num("merge", o.mergeDistance);
    o.delight = a.num("delight", o.delight);
    o.detail = a.num("detail", o.detail);
    o.fit.elastic = !a.has("no-elastic");
    o.fit.elevationTolerance = a.num("elevation-tolerance", o.fit.elevationTolerance);
    o.fit.azimuthTolerance = a.num("azimuth-tolerance", o.fit.azimuthTolerance);
    return o;
}
static void printRegions(const SurfaceColor& c) {
    std::printf("colour: %.1f %% of the surface is seen by the references; raw colours tell the materials apart by %.0f %%\n", c.seenShare() * 100, c.rawColorTrust() * 100);
    for (size_t i = 0; i < c.regions().size(); i++) {
        auto& r = c.regions()[i];
        V3 s = linearToSrgb(r.color) * 255.f;
        std::printf("  region %zu: material %d, colour %3.0f %3.0f %3.0f, picture %.1f %%, surface %.1f %%, spread cost %.1f\n", i, r.material, s.x, s.y, s.z, r.imageShare * 100, r.surfaceShare * 100, r.spreadCost);
    }
}
// color clean.glb out.glb --ref image.png,azimuth ... writes vertex colours (debug aid)
static int cmdColor(const Args& a) {
    if (a.pos.size() < 2) throw std::runtime_error("color needs clean.glb out.glb");
    createParentFolder(a.pos[1]);
    Model m;
    m.mesh = loadGlb(a.pos[0]).mesh;
    m.mesh.uv.clear();
    m.mesh.tan.clear();
    if (m.mesh.nrm.empty()) computeNormals(m.mesh);
    SurfaceColor c;
    std::vector<FitResult> fits;
    c.build(m.mesh, referenceViews(a), colorOptions(a), &fits);
    for (auto& f : fits) printFit(f.report, f.cam);
    printRegions(c);
    m.mesh.col = a.has("show-regions") ? c.vertexRegions() : c.vertexColors();
    saveGlb(a.pos[1], m);
    if (a.has("show-regions")) return 0;
    Model r = m;
    r.mesh.col = c.vertexRegions();
    saveGlb(a.pos[1] + ".regions.glb", r);
    return 0;
}

static std::vector<std::string> split(const std::string& s, char c) {
    std::vector<std::string> r;
    std::stringstream ss(s);
    std::string t;
    while (std::getline(ss, t, c)) r.push_back(t);
    return r;
}
static BakeOptions bakeOptions(const Args& a) {
    BakeOptions o;
    o.roughness = float(a.num("roughness", o.roughness));
    o.metallic = float(a.num("metallic", o.metallic));
    o.samples = a.integer("samples", o.samples);
    for (auto& s : a.all("material")) { // r,g,b,roughness,metallic with sRGB 0..255 colours
        auto v = numbers("--material", s);
        if (v.size() != 5) throw std::runtime_error("--material needs r,g,b,roughness,metallic");
        o.materials.push_back({srgbToLinear(V3{float(v[0]), float(v[1]), float(v[2])} / 255.f), float(v[3]), float(v[4])});
    }
    return o;
}

static std::string jsonString(const std::string& s) {
    std::string o = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        if (static_cast<unsigned char>(c) < 32) {
            char b[8];
            std::snprintf(b, sizeof b, "\\u%04x", c);
            o += b;
        } else o += c;
    }
    return o + "\"";
}

struct Lod { size_t triangles; int texture; std::string name; };
// Counts may be given as 150000 or 150k. Names are "150k" or "1500". Levels with equal triangle counts carry the texture size as well.
static std::vector<Lod> lodList(const Args& a) {
    auto given = a.all("lod");
    if (given.empty()) given = {"150000,2048"};
    std::vector<Lod> r;
    for (auto& s : given) {
        std::string plain = s;
        size_t comma = std::min(s.find(','), s.size());
        double unit = 1;
        if (comma > 1 && (s[comma - 1] == 'k' || s[comma - 1] == 'K')) {
            plain.erase(comma - 1, 1);
            unit = 1000;
        }
        auto v = numbers("--lod", plain);
        if (!v.empty()) v[0] = std::round(v[0] * unit);
        if (v.empty() || v.size() > 2 || !(v[0] >= 4 && v[0] < 1e9) || (v.size() > 1 && !(v[1] >= 16 && v[1] <= 16384))) throw std::runtime_error("--lod needs triangles,texture with a texture size from 16 to 16384");
        Lod l{size_t(v[0]), v.size() > 1 ? int(v[1]) : 2048, ""};
        l.name = l.triangles % 1000 ? std::to_string(l.triangles) : std::to_string(l.triangles / 1000) + "k";
        for (auto& o : r) if (o.triangles == l.triangles && o.texture == l.texture) throw std::runtime_error("--lod " + s + " is given twice");
        r.push_back(l);
    }
    for (Lod& l : r) {
        int same = 0;
        for (const Lod& o : r) same += o.triangles == l.triangles;
        if (same > 1) l.name += "-" + std::to_string(l.texture);
    }
    return r;
}

// finish in.glb outdir/name --ref image,azimuth [--ref ...] [--lod triangles,texture]... : the whole pipeline
static int cmdFinish(const Args& a) {
    if (a.pos.size() < 2) throw std::runtime_error("finish needs input.glb and an output prefix");
    double t0 = now();
    // Everything that can be wrong with the arguments shows before the long computation.
    createParentFolder(a.pos[1]);
    const BakeOptions baking = bakeOptions(a);
    const RepairOptions repairing = repairOptions(a);
    ColorOptions colouring = colorOptions(a);
    std::vector<Lod> lods = lodList(a);
    auto views = referenceViews(a);
    Model in = loadGlb(a.pos[0]);
    RepairReport rr;
    Mesh clean;
    if (a.has("clean")) { // reuse a mesh written by `repair`
        clean = weldPositions(loadGlb(a.str("clean")).mesh);
        rr.after = analyzeTopology(clean);
    } else {
        clean = repairMesh(in.mesh, repairing, &rr);
        printRepair(rr);
    }
    clean.col.clear();
    computeNormals(clean);
    if (!a.has("no-raw-color")) colouring.rawColor = surfaceColors(in, clean.pos);
    const size_t given = views.size();
    if (a.has("mirror")) {
        Symmetry s;
        if (addMirroredViews(views, clean, &s)) std::printf("mirror: the two halves are %.2f %% apart (plane towards azimuth %.0f), the pictures are used for both\n", s.gap * 100, s.azimuth);
        else std::fprintf(stderr, "warning: --mirror ignored, the model is not symmetric (its halves are %.1f %% apart)\n", s.gap * 100);
    }
    SurfaceColor color;
    std::vector<FitResult> fits;
    color.build(clean, views, colouring, &fits);
    for (size_t i = 0; i < fits.size(); i++) {
        if (i >= given && fits[i].report.doubtful) std::fprintf(stderr, "warning: the mirrored picture does not fit the other half and is not used\n");
        else printFit(fits[i].report, fits[i].cam);
    }
    printRegions(color);
    std::string js = "{\n  \"input_triangles\": " + std::to_string(in.mesh.triangleCount()) + ",\n  \"repaired_triangles\": " + std::to_string(clean.triangleCount()) +
                     ",\n  \"repaired_watertight\": " + (rr.after.watertight() ? "true" : "false") + ",\n  \"topology\": \"" + rr.after.explain() + "\"";
    char buf[512];
    std::snprintf(buf, sizeof buf, ",\n  \"deviation_percent\": {\"repaired_to_input_p99\": %.4f, \"repaired_to_input_max\": %.4f, \"visible_input_to_repaired_mean\": %.4f, \"visible_input_to_repaired_p95\": %.4f, \"visible_input_to_repaired_p99\": %.4f}", rr.devP99 * 100, rr.devMax * 100, rr.covMean * 100, rr.covP95 * 100, rr.covP99 * 100);
    js += buf;
    js += ",\n  \"views\": [";
    for (size_t i = 0; i < fits.size(); i++) {
        auto& f = fits[i];
        std::snprintf(buf, sizeof buf, "%s\n    {\"azimuth\": %.3f, \"elevation\": %.3f, \"roll\": %.3f, \"fov\": %.2f, \"distance\": %.4f, \"iou_bbox\": %.4f, \"iou_camera\": %.4f, \"iou_elastic\": %.4f, \"outline_distance_percent\": %.3f, \"doubtful\": %s}", i ? "," : "", f.cam.azimuth, f.cam.elevation, f.cam.roll, f.cam.fovDegrees(), f.cam.distance, f.report.iouBefore, f.report.iouCamera, f.report.iouAfter, f.report.outlineDistance, f.report.doubtful ? "true" : "false");
        js += buf;
    }
    js += "\n  ],\n  \"outputs\": [";
    bool first = true;
    int failed = 0;
    for (const Lod& l : lods) {
        BakeOptions bo = baking;
        bo.triangles = l.triangles;
        bo.texture = l.texture;
        BakeReport br;
        std::string path = a.pos[1] + "-" + l.name + ".glb", file = jsonString(fromPath(toPath(path).filename()));
        try {
            Model m = bakeModel(clean, &color, bo, &br);
            saveGlb(path, m);
        } catch (const std::exception& e) { // the other levels are still worth having
            std::fprintf(stderr, "error: %s: %s\n", path.c_str(), e.what());
            js += std::string(first ? "" : ",") + "\n    {\"file\": " + file + ", \"error\": " + jsonString(e.what()) + "}";
            first = false;
            failed++;
            continue;
        }
        std::printf("bake: %s, %zu triangles, %zu vertices, %zu charts, atlas use %.0f %%, %s, simplification error mean %.4f %% p99 %.4f %% max %.4f %%, %.1f s\n", path.c_str(), br.triangles, br.vertices, br.charts, br.utilization * 100, br.topology.explain().c_str(), br.devMean * 100, br.devP99 * 100, br.devMax * 100, br.seconds);
        std::snprintf(buf, sizeof buf, ", \"triangles\": %zu, \"texture\": %d, \"watertight\": %s, \"error_p99_percent\": %.4f}", br.triangles, bo.texture, br.topology.watertight() ? "true" : "false", br.devP99 * 100);
        js += std::string(first ? "" : ",") + "\n    {\"file\": " + file + buf;
        first = false;
    }
    std::snprintf(buf, sizeof buf, "\n  ],\n  \"seconds\": %.1f,\n  \"peak_memory_mb\": %.0f\n}\n", now() - t0, peakMemoryMb());
    js += buf;
    std::string report = a.pos[1] + "-report.json";
    FILE* f = openFile(report, "wb");
    if (!f) throw std::runtime_error("cannot write " + report);
    bool ok = std::fwrite(js.data(), 1, js.size(), f) == js.size();
    ok = std::fclose(f) == 0 && ok;
    if (!ok) throw std::runtime_error("short write " + report);
    return failed ? 1 : 0;
}

// scene main.glb outdir [--yaw deg] [--add file.glb,x,z,height,yaw]... [--seconds 6] [--still frame]
static int cmdScene(const Args& a) {
    if (a.pos.size() < 2) throw std::runtime_error("scene needs model.glb and an output folder");
    std::vector<SceneObject> objs(1);
    objs[0].parts = loadGlbParts(a.pos[0]);
    objs[0].yaw = float(a.num("yaw", 0));
    for (auto& s : a.all("add")) {
        auto p = split(s, ',');
        if (p.size() < 5) throw std::runtime_error("--add needs file,x,z,height,yaw");
        SceneObject o;
        o.parts = loadGlbParts(p[0]);
        o.position = {float(number("--add x", p[1])), 0, float(number("--add z", p[2]))};
        o.height = float(number("--add height", p[3]));
        o.yaw = float(number("--add yaw", p[4]));
        objs.push_back(std::move(o));
    }
    SceneOptions o;
    o.w = a.integer("width", o.w);
    o.h = a.integer("height", o.h);
    o.seconds = a.num("seconds", o.seconds);
    o.fps = a.num("fps", o.fps);
    o.supersample = a.integer("ss", o.supersample);
    o.startAzimuth = a.num("azimuth", o.startAzimuth);
    o.sweep = a.num("sweep", o.sweep);
    o.elevation = a.num("elevation", o.elevation);
    o.elevationSwing = a.num("swing", o.elevationSwing);
    o.distance = a.num("distance", o.distance);
    o.targetHeight = a.num("target", o.targetHeight);
    o.fov = a.num("fov", o.fov);
    o.bakeRays = a.integer("rays", o.bakeRays);
    o.rug = !a.has("no-rug");
    o.still = a.integer("still", -1);
    o.ffmpeg = a.str("ffmpeg", o.ffmpeg);
    SceneReport r = renderTurntable(std::move(objs), a.pos[1], o);
    std::printf("scene: %d frames, lighting %.1f s, rendering %.1f s, video %s\n", r.frames, r.bakeSeconds, r.renderSeconds, r.video ? (a.pos[1] + ".mp4").c_str() : "not written");
    return 0;
}

int main(int argc, char** argv) {
    std::vector<std::string> args(argv, argv + argc);
#ifdef _WIN32
    SetPriorityClass(GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS);
    // argv is in the ANSI code page; the library takes UTF-8.
    int wc = 0;
    if (wchar_t** w = CommandLineToArgvW(GetCommandLineW(), &wc)) {
        args.clear();
        for (int i = 0; i < wc; i++) args.push_back(fromWide(w[i]));
        LocalFree(w);
        argc = wc;
    }
    struct Utf8Console { // messages contain paths
        UINT old = GetConsoleOutputCP();
        Utf8Console() { SetConsoleOutputCP(CP_UTF8); }
        ~Utf8Console() { if (old) SetConsoleOutputCP(old); }
    } console;
#endif
    std::map<std::string, std::function<int(const Args&)>> cmds = {{"info", cmdInfo}, {"panel", cmdPanel}, {"repair", cmdRepair}, {"align", cmdAlign}, {"color", cmdColor}, {"finish", cmdFinish}, {"scene", cmdScene}};
    if (argc < 2 || !cmds.count(args[1])) {
        std::printf(MK_PUBLIC_NAME " " MK_VERSION "\nusage: " MK_PUBLIC_NAME " <command> ...\ncommands:");
        for (auto& c : cmds) std::printf(" %s", c.first.c_str());
        std::printf("\n");
        return argc < 2 ? 0 : 2;
    }
    // Options that stand alone; every other one takes the argument that follows it.
    static const std::set<std::string> switches = {"mark", "no-edges", "mirror", "no-elastic", "no-raw-color", "no-rug", "show-regions"};
    Args a;
    double t0 = now();
    try {
        for (int i = 2; i < argc; i++) {
            std::string s = args[size_t(i)];
            if (s.rfind("--", 0) != 0) { a.pos.push_back(s); continue; }
            s.erase(0, 2);
            const bool alone = switches.count(s) > 0;
            if (!alone && (i + 1 >= argc || args[size_t(i) + 1].rfind("--", 0) == 0)) throw std::runtime_error("--" + s + " needs a value");
            a.opt.emplace(s, alone ? "1" : args[size_t(++i)]);
        }
        setThreadCount(a.integer("threads", 6));
        int r = cmds[args[1]](a);
        std::printf("done in %.1f s, peak memory %.0f MB\n", now() - t0, peakMemoryMb());
        return r;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
