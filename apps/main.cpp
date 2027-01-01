// Command line front end.
#include "mk/bake.hpp"
#include "mk/camera.hpp"
#include "mk/color.hpp"
#include "mk/files.hpp"
#include "mk/glb.hpp"
#include "mk/mask.hpp"
#include "mk/parallel.hpp"
#include "mk/parts.hpp"
#include "mk/render.hpp"
#include "mk/repair.hpp"
#include "mk/scene.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <sstream>
#include <stdexcept>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>
#include <shellapi.h>
#pragma comment(lib, "psapi.lib")
#pragma comment(lib, "shell32.lib")
#else
#include <sys/resource.h>
#endif

using namespace mk;

static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
static double peakMemoryMb() {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS c{};
    GetProcessMemoryInfo(GetCurrentProcess(), &c, sizeof c);
    return double(c.PeakWorkingSetSize) / 1048576.0;
#else
    rusage u{};
    getrusage(RUSAGE_SELF, &u);
#ifdef __APPLE__
    return double(u.ru_maxrss) / 1048576.0;
#else
    return double(u.ru_maxrss) / 1024.0;
#endif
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
    if (v != std::trunc(v)) throw std::runtime_error(what + " must be a whole number");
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

// What a person should know about a result. Warnings count for --strict, notes do not.
struct Findings {
    std::vector<std::string> warnings, notes;
    void warn(const std::string& s) { std::fflush(stdout); std::fprintf(stderr, "warning: %s\n", s.c_str()); warnings.push_back(s); }
    void note(const std::string& s) { std::printf("note: %s\n", s.c_str()); notes.push_back(s); }
};
template <class... T> static std::string text(const char* format, T... v) {
    char b[1024];
    std::snprintf(b, sizeof b, format, v...);
    return b;
}
static Model load(const std::string& path, Findings& f) {
    std::vector<std::string> notes;
    Model m = loadGlb(path, &notes);
    for (auto& n : notes) f.note(path + ": " + n);
    return m;
}
// The raw model is often the only copy.
static void keepInputs(const std::vector<std::string>& inputs, const std::vector<std::string>& outputs) {
    for (auto& o : outputs)
        for (auto& i : inputs)
            if (!i.empty() && sameFile(i, o)) throw std::runtime_error("the output " + o + " is also an input; choose another name");
}
constexpr int kStrictExit = 3; // finished, but --strict found warnings

// --- what a file holds, before something is done to it

// repair, color and finish turn everything into one surface. This names what a file would lose by that.
static bool fidelityGuard(const std::string& path) {
    const FidelityProfile f = inspectFidelity(path);
    std::printf("FIDELITY {\"legacy_eligible\":%s,\"quality_accepted\":false,\"nodes\":%zu,\"active_nodes\":%zu,\"mesh_instances\":%zu,\"primitives\":%zu,\"materials\":%zu,\"textures\":%zu,\"animations\":%zu,\"skins\":%zu,\"morph_targets\":%zu,\"reasons\":[",
                f.eligible() ? "true" : "false", f.nodes, f.activeNodes, f.meshInstances, f.primitives, f.materials, f.textures, f.animations, f.skins, f.morphTargets);
    for (size_t i = 0; i < f.reasons.size(); i++) std::printf("%s\"%s\"", i ? "," : "", f.reasons[i].c_str());
    std::printf("]}\n");
    return f.eligible();
}
static int cmdFidelity(const Args& a) { return fidelityGuard(a.pos[0]) ? 0 : kStrictExit; }

static int cmdRawTopology(const Args& a) {
    const auto reports = inspectRawTopology(a.pos[0]);
    std::printf("{\"scope\":\"raw_primitive_not_welded\",\"primitives\":[");
    for (size_t i = 0; i < reports.size(); i++) {
        const auto& r = reports[i];
        std::printf("%s{\"mesh\":%zu,\"primitive\":%zu,\"indexed\":%s,\"vertices\":%zu,\"used\":%zu,\"triangles\":%zu,\"degenerate\":%zu,\"open_edges\":%zu,\"nonmanifold_edges\":%zu,\"inconsistent_edges\":%zu,\"disconnected_fans\":%zu}",
                    i ? "," : "", r.mesh, r.primitive, r.indexed ? "true" : "false", r.vertices, r.used, r.triangles, r.degenerate, r.openEdges, r.nonmanifoldEdges, r.inconsistentEdges, r.disconnectedFans);
    }
    std::printf("]}\n");
    return 0;
}

// compare-geometry source.glb candidate.glb --max-percent 0.1 [--preserve-components]
// The largest distance counts, not only a percentile: a small missing part shows nowhere else.
static int cmdCompareGeometry(const Args& a) {
    const double limit = a.num("max-percent", -1);
    if (!(limit >= 0 && limit <= 100)) throw std::runtime_error("--max-percent must be given, 0 to 100 percent of the longest side");
    auto read = [](const std::string& path) {
        Mesh m = loadGlb(path).mesh;
        compact(m); // vertices that no triangle uses must not stretch the size
        return m;
    };
    const Mesh source = read(a.pos[0]), candidate = read(a.pos[1]);
    const V3 size = boundsOf(source).size();
    const double side = std::max({size.x, size.y, size.z});
    if (!(side > 0)) throw std::runtime_error("the source has no size");
    const SurfaceGap there = surfaceGap(source, candidate), back = surfaceGap(candidate, source);
    const size_t before = analyzeTopology(source).components, after = analyzeTopology(candidate).components;
    const double percent = 100 * std::max(there.max, back.max) / side;
    const bool ok = percent <= limit && (!a.has("preserve-components") || before == after);
    std::printf("GEOMETRY {\"sampled_pass\":%s,\"quality_accepted\":false,\"source_samples\":%zu,\"candidate_samples\":%zu,\"source_to_candidate_p99\":%.9g,\"candidate_to_source_p99\":%.9g,\"source_to_candidate_max\":%.9g,\"candidate_to_source_max\":%.9g,\"maximum_percent\":%.9g,\"source_components\":%zu,\"candidate_components\":%zu}\n",
                ok ? "true" : "false", there.samples, back.samples, there.p99, back.p99, there.max, back.max, percent, before, after);
    return ok ? 0 : kStrictExit;
}

static void printTopology(const char* label, const Mesh& m) {
    Topology t = analyzeTopology(m);
    Bounds b = boundsOf(m);
    std::printf("%s: %zu vertices, %zu triangles, %zu components, open %zu, nonmanifold edges %zu, misoriented %zu, nonmanifold vertices %zu, degenerate %zu, volume %.5f, area %.4f, size %.3f %.3f %.3f, %s\n",
                label, t.vertices, t.triangles, t.components, t.boundaryEdges, t.nonManifoldEdges, t.misorientedEdges, t.nonManifoldVertices, t.degenerateTriangles, t.volume, t.area, b.size().x, b.size().y, b.size().z, t.explain().c_str());
}

static int cmdInfo(const Args& a) {
    Findings f;
    for (auto& p : a.pos) printTopology(p.c_str(), load(p, f).mesh);
    return 0;
}

// panel in.glb out.png [--front 270] [--view az,el,u,v,span]... [--shade lit|albedo|clay|normal] [--size 640]
static int cmdPanel(const Args& a) {
    keepInputs({a.pos[0]}, {a.pos[1]});
    createParentFolder(a.pos[1]);
    Model m = loadGlb(a.pos[0]);
    if (m.mesh.nrm.empty()) computeNormals(m.mesh);
    double f = a.num("front", 270);
    ViewOptions o;
    o.w = o.h = a.integer("size", 640);
    std::string sh = a.str("shade", "lit");
    if (sh != "lit" && sh != "albedo" && sh != "clay" && sh != "normal") throw std::runtime_error("--shade is lit, albedo, clay or normal");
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
    o.hardSurface = a.num("hard-surface", 0) / 100;
    return o;
}
// Flat faces want edges that also shade sharp.
static double hardEdges(const Args& a) {
    const double d = a.num("hard-edges", a.num("hard-surface", 0) > 0 ? 40 : 0);
    if (d < 0 || d > 180) throw std::runtime_error("--hard-edges must be an angle between 0 and 180 degrees");
    return d;
}
static void printRepair(const RepairReport& r, Findings& f) {
    std::printf("repair: %zu of %zu input shells removed, %zu flakes (%zu voxels), %zu loose solids, %zu ambiguous nodes fixed, %zu new patches (%.2f %% of vertices)\n",
                r.removedComponents, r.inputComponents, r.flakeCount, r.flakeVoxels, r.removedSolids, r.ambiguousFixes, r.tunnelPatches, r.newSurfaceShare * 100);
    std::printf("repair: %zu triangles, genus %lld, %s, nonmanifold vertices %zu\n", r.after.triangles, (2 * (long long)r.after.components - r.after.euler) / 2, r.after.explain().c_str(), r.after.nonManifoldVertices);
    std::printf("deviation (%% of longest side): repaired to input mean %.4f p95 %.4f p99 %.4f max %.4f; visible input to repaired mean %.4f p95 %.4f p99 %.4f\n",
                r.devMean * 100, r.devP95 * 100, r.devP99 * 100, r.devMax * 100, r.covMean * 100, r.covP95 * 100, r.covP99 * 100);
    if (r.newSurfaceShare > 0.1 && r.newSurfaceShare <= 0.5) f.note(text("closing openings made %.0f %% of the surface; for openwork, wicker or foliage try --hole 0", r.newSurfaceShare * 100));
    if (r.newSurfaceShare > 0.5) f.warn("most of the result does not follow the input surface; check it by eye");
    std::printf("repair time %.1f s\n", r.seconds);
}
static void checkSurface(const std::string& what, const Topology& t, Findings& f) {
    if (!t.watertight()) f.warn(what + " is " + t.explain());
    else if (t.nonManifoldVertices) f.warn(text("%s has %zu points where two parts of the surface touch", what.c_str(), t.nonManifoldVertices));
}
// repair in.glb out.glb [--res 512] [--hole 0.012] [--flake 0.0085] [--polish 0]
static int cmdRepair(const Args& a) {
    if(a.has("fidelity-guard") && !fidelityGuard(a.pos[0])) return kStrictExit;
    keepInputs({a.pos[0]}, {a.pos[1]});
    createParentFolder(a.pos[1]);
    const double edges = hardEdges(a);
    Findings found;
    Model m = load(a.pos[0], found);
    RepairReport r;
    std::vector<uint8_t> gen;
    Model o;
    o.mesh = repairMesh(m.mesh, repairOptions(a), &r, &gen);
    printRepair(r, found);
    checkSurface("the result", r.after, found);
    if (a.has("mark")) {
        o.mesh.col.assign(o.mesh.pos.size(), {0.6f, 0.6f, 0.6f});
        for (size_t i = 0; i < gen.size(); i++) if (gen[i]) o.mesh.col[i] = {0.9f, 0.1f, 0.05f};
    }
    if (edges > 0) splitHardEdges(o.mesh, edges);
    saveGlb(a.pos[1], o);
    return a.has("strict") && !found.warnings.empty() ? kStrictExit : 0;
}

static void printFit(const FitReport& r, const FitCamera& c, Findings& f) {
    std::printf("camera: azimuth %.2f elevation %.2f roll %.2f distance %.3f fov %.1f deg\n", c.azimuth, c.elevation, c.roll, c.distance, c.fovDegrees());
    std::printf("silhouette IoU: bounding box fit %.4f, camera fit %.4f, with elastic correction %.4f; outlines %.2f %% apart\n", r.iouBefore, r.iouCamera, r.iouAfter, r.outlineDistance);
    std::printf("colour edge distance (%% of picture height): %.3f, %.3f, %.3f; elastic shift mean %.1f px, max %.1f px\n", r.edgeBefore, r.edgeCamera, r.edgeAfter, r.meanWarp, r.maxWarp);
    if (r.doubtful) {
        f.warn(text("the picture does not match the model from azimuth %.0f (the outlines are %.1f %% of its size apart); its colours may land in the wrong place", c.azimuth, r.outlineDistance));
        if (r.betterAzimuth >= 0) f.warn(text("azimuth %.0f fits better, try that or leave the azimuth out", r.betterAzimuth));
    }
    if (r.rivalElevation < 1e9) f.note(text("azimuth %.0f, elevation %.0f fits almost as well; give both if the colours are in the wrong place", r.rivalAzimuth, r.rivalElevation));
    else if (r.rivalAzimuth >= 0) f.note(text("azimuth %.0f fits almost as well; give the azimuth if the colours are on the wrong side", r.rivalAzimuth));
    if (r.fromBelow) f.note("this camera looks up at the object; if the picture was taken from above, give the elevation, for example 30");
}
// align model.glb reference.png [--azimuth 270] [--overlay out.png]
static int cmdAlign(const Args& a) {
    if (a.has("overlay")) {
        keepInputs({a.pos[0], a.pos[1]}, {a.str("overlay"), a.str("overlay") + ".rigid.png"});
        createParentFolder(a.str("overlay"));
    }
    Findings found;
    Model m = load(a.pos[0], found);
    Image ref = loadImage(a.pos[1]);
    FitOptions o;
    o.azimuth = a.has("azimuth") ? a.num("azimuth", 270) : std::nan("");
    o.elevation = a.has("elevation") || a.has("elevation-tolerance") ? a.num("elevation", 0) : std::nan("");
    o.elevationTolerance = a.num("elevation-tolerance", o.elevationTolerance);
    o.azimuthTolerance = a.num("azimuth-tolerance", o.azimuthTolerance);
    o.edges = !a.has("no-edges");
    o.elastic = !a.has("no-elastic");
    FitResult f = fitCamera(m.mesh, ref, o);
    printFit(f.report, f.cam, found);
    if (a.has("overlay")) {
        savePng(a.str("overlay"), fitOverlay(m.mesh, ref, f));
        FitResult g = f;
        g.warp = {};
        savePng(a.str("overlay") + ".rigid.png", fitOverlay(m.mesh, ref, g));
    }
    return 0;
}

// "file,a,b" -> {file, a, b} with at most `most` values. File names may contain commas, so values are
// only split off until the rest is the name of a file.
static std::vector<std::string> fileAndValues(const std::string& s, size_t most) {
    std::string file = s;
    std::vector<std::string> v;
    while (!isFile(file) && v.size() < most && file.find(',') != std::string::npos) {
        size_t c = file.rfind(',');
        v.insert(v.begin(), file.substr(c + 1));
        file.erase(c);
    }
    if (!isFile(file)) throw std::runtime_error("cannot open " + s.substr(0, s.find(',')));
    v.insert(v.begin(), file);
    return v;
}
// --ref file[,azimuth|auto[,elevation|auto[,weight]]] (repeatable); what is not given is searched for
static std::vector<ReferenceView> referenceViews(const Args& a) {
    std::vector<ReferenceView> r;
    for (auto& s : a.all("ref")) {
        const std::vector<std::string> p = fileAndValues(s, 3);
        ReferenceView v;
        v.image = loadImage(p.at(0));
        std::string problem = maskProblem(v.image);
        if (!problem.empty()) throw std::runtime_error(p[0] + ": " + problem);
        v.azimuth = std::nan("");
        if (p.size() > 1 && p[1] != "auto") v.azimuth = number("--ref azimuth", p[1]);
        v.elevation = a.has("elevation-tolerance") ? 0 : std::nan("");
        if (p.size() > 2 && p[2] != "auto") v.elevation = number("--ref elevation", p[2]);
        if (p.size() > 3) v.weight = number("--ref weight", p[3]);
        if (v.weight < 0) throw std::runtime_error("--ref weight must not be negative");
        r.push_back(std::move(v));
    }
    if (r.empty()) throw std::runtime_error("at least one --ref image is needed");
    // The first --spread-mask belongs to the first --ref, and so on; "none" leaves one out.
    const std::vector<std::string> masks = a.all("spread-mask");
    if (masks.size() > r.size()) throw std::runtime_error("more --spread-mask than --ref");
    for (size_t i = 0; i < masks.size(); i++) if (masks[i] != "none") r[i].spread = loadImage(masks[i]);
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
    o.fit.edges = !a.has("no-edges");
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
    if(a.has("fidelity-guard") && !fidelityGuard(a.pos[0])) return kStrictExit;
    std::vector<std::string> inputs{a.pos[0]};
    for (auto& s : a.all("ref")) inputs.push_back(fileAndValues(s, 3)[0]);
    for (auto& s : a.all("spread-mask")) inputs.push_back(s);
    keepInputs(inputs, {a.pos[1], a.pos[1] + ".regions.glb"});
    createParentFolder(a.pos[1]);
    Findings found;
    Model m;
    m.mesh = load(a.pos[0], found).mesh;
    m.mesh.uv.clear();
    m.mesh.tan.clear();
    if (m.mesh.nrm.empty()) computeNormals(m.mesh);
    SurfaceColor c;
    std::vector<FitResult> fits;
    c.build(m.mesh, referenceViews(a), colorOptions(a), &fits);
    for (auto& f : fits) printFit(f.report, f.cam, found);
    printRegions(c);
    m.mesh.col = a.has("show-regions") ? c.vertexRegions() : c.vertexColors();
    saveGlb(a.pos[1], m);
    if (a.has("show-regions")) return 0;
    Model r = m;
    r.mesh.col = c.vertexRegions();
    saveGlb(a.pos[1] + ".regions.glb", r);
    return 0;
}

static BakeOptions bakeOptions(const Args& a) {
    BakeOptions o;
    o.roughness = float(a.num("roughness", o.roughness));
    o.metallic = float(a.num("metallic", o.metallic));
    o.hardEdges = hardEdges(a);
    o.samples = a.integer("samples", o.samples);
    if (o.samples < 1 || o.samples > 16) throw std::runtime_error("--samples must be between 1 and 16");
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
        if (!v.empty()) v[0] = unit > 1 ? std::round(v[0] * unit * 1e6) / 1e6 : v[0];
        for (double q : v) whole("--lod", q);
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

// Turns, scales and moves a finished model: the middle of its base goes to the origin.
struct Placement {
    double turn = 0, scale = 1; // degrees around the vertical axis, as for azimuths
    V3 base;
    void apply(Mesh& m) const {
        const float c = float(std::cos(turn * kPi / 180)), s = float(std::sin(turn * kPi / 180));
        auto rot = [&](V3 v) { return V3{c * v.x + s * v.z, v.y, c * v.z - s * v.x}; };
        for (V3& p : m.pos) p = rot(p - base) * float(scale);
        for (V3& n : m.nrm) n = rot(n);
        for (V4& t : m.tan) t = V4(rot(t.xyz()), t.w);
    }
};

static std::string jsonList(const std::vector<std::string>& v) {
    std::string s;
    for (auto& t : v) s += (s.empty() ? "\n    " : ",\n    ") + jsonString(t);
    return s.empty() ? "[]" : "[" + s + "\n  ]";
}

// finish in.glb outdir/name --ref image,azimuth [--ref ...] [--lod triangles,texture]... : the whole pipeline
static int cmdFinish(const Args& a) {
    if(a.has("fidelity-guard") && (!fidelityGuard(a.pos[0]) ||
        (a.has("clean") && !fidelityGuard(a.str("clean"))))) return kStrictExit;
    double t0 = now();
    // Everything that can be wrong with the arguments shows before the long computation.
    const BakeOptions baking = bakeOptions(a);
    const RepairOptions repairing = repairOptions(a);
    ColorOptions colouring = colorOptions(a);
    std::vector<Lod> lods = lodList(a);
    const double height = a.num("height", 0);
    if (a.has("height") && !(height > 0)) throw std::runtime_error("--height must be more than 0");
    const std::string report = a.pos[1] + "-report.json";
    auto pathOf = [&](const Lod& l) { return a.pos[1] + "-" + l.name + ".glb"; };
    std::vector<std::string> inputs{a.pos[0], a.str("clean")}, outputs{report}, pictures;
    for (auto& s : a.all("ref")) pictures.push_back(fileAndValues(s, 3)[0]);
    inputs.insert(inputs.end(), pictures.begin(), pictures.end());
    for (auto& s : a.all("spread-mask")) inputs.push_back(s);
    for (auto& l : lods) outputs.push_back(pathOf(l));
    keepInputs(inputs, outputs);
    auto views = referenceViews(a);
    createParentFolder(a.pos[1]);
    Findings found;
    Model in = load(a.pos[0], found);
    RepairReport rr;
    Mesh clean;
    const bool reused = a.has("clean"); // a mesh written by `repair`
    if (reused) {
        clean = weldPositions(load(a.str("clean"), found).mesh);
        rr.after = analyzeTopology(clean);
        for (const char* k : {"res", "hole", "patch", "vessel", "flake", "min-component", "polish", "hard-surface"})
            if (a.has(k)) found.note(std::string("--") + k + " has no effect together with --clean");
    } else {
        clean = repairMesh(in.mesh, repairing, &rr);
        printRepair(rr, found);
    }
    checkSurface("the repaired surface", rr.after, found);
    clean.col.clear();
    computeNormals(clean, true);
    if (!a.has("no-raw-color")) colouring.rawColor = surfaceColors(in, clean.pos);
    const size_t given = views.size();
    if (a.has("mirror")) {
        Symmetry s;
        if (addMirroredViews(views, clean, &s)) std::printf("mirror: the two halves are %.2f %% apart (plane towards azimuth %.0f), the pictures are used for both\n", s.gap * 100, s.azimuth);
        else found.note(text("--mirror ignored, the model is not symmetric (its halves are %.1f %% apart)", s.gap * 100));
    }
    SurfaceColor color;
    std::vector<FitResult> fits;
    color.build(clean, views, colouring, &fits);
    for (size_t i = 0; i < fits.size(); i++) {
        Findings mirrored; // says nothing new
        if (i >= given && fits[i].report.doubtful) found.note("the mirrored picture does not fit the other half and is not used");
        else printFit(fits[i].report, fits[i].cam, i < given ? found : mirrored);
    }
    printRegions(color);

    Placement place;
    const Bounds box = boundsOf(clean);
    const bool placed = a.has("height") || a.has("face-front");
    if (placed) place.base = {box.center().x, box.lo.y, box.center().z};
    if (a.has("height")) place.scale = height / std::max(1e-30, double(box.size().y));
    if (a.has("face-front")) {
        size_t front = 0;
        while (front < given && !(views[front].weight > 0)) front++;
        if (front == given || fits[front].report.doubtful) found.warn("--face-front ignored, no picture shows for certain where the front is");
        else place.turn = std::remainder(270 - fits[front].cam.azimuth, 360.0);
    }

    auto flag = [](bool b) { return b ? "true" : "false"; };
    std::string js = "{\n  \"tool\": \"" MK_PUBLIC_NAME " " MK_VERSION "\",\n  \"input_triangles\": " + std::to_string(in.mesh.triangleCount()) + ",\n  \"repaired_triangles\": " + std::to_string(clean.triangleCount()) +
                     ",\n  \"repaired_watertight\": " + flag(rr.after.watertight()) + ",\n  \"repaired_closed_manifold\": " + flag(rr.after.closedManifold()) + ",\n  \"topology\": \"" + rr.after.explain() + "\"";
    if (reused) js += ",\n  \"deviation_percent\": null"; // not measured
    else js += text(",\n  \"deviation_percent\": {\"repaired_to_input_p99\": %.4f, \"repaired_to_input_max\": %.4f, \"visible_input_to_repaired_mean\": %.4f, \"visible_input_to_repaired_p95\": %.4f, \"visible_input_to_repaired_p99\": %.4f}", rr.devP99 * 100, rr.devMax * 100, rr.covMean * 100, rr.covP95 * 100, rr.covP99 * 100);
    js += ",\n  \"views\": [";
    for (size_t i = 0; i < fits.size(); i++) {
        auto& f = fits[i];
        const size_t source = i < given ? i : size_t(views[i].mirrorOf);
        js += std::string(i ? "," : "") + "\n    {\"picture\": " + jsonString(fromPath(toPath(pictures[source]).filename())) + ", \"mirrored\": " + flag(i >= given);
        js += text(", \"azimuth\": %.3f, \"elevation\": %.3f, \"roll\": %.3f, \"fov\": %.2f, \"distance\": %.4f, \"iou_bbox\": %.4f, \"iou_camera\": %.4f, \"iou_elastic\": %.4f, \"outline_distance_percent\": %.3f, \"edge_distance_percent\": %.3f, \"doubtful\": %s", f.cam.azimuth, f.cam.elevation, f.cam.roll, f.cam.fovDegrees(), f.cam.distance, f.report.iouBefore, f.report.iouCamera, f.report.iouAfter, f.report.outlineDistance, f.report.edgeCamera, flag(f.report.doubtful));
        js += ", \"rival_azimuth\": " + (f.report.rivalAzimuth >= 0 ? text("%.1f", f.report.rivalAzimuth) : "null") + ", \"rival_elevation\": " + (f.report.rivalElevation < 1e9 ? text("%.1f", f.report.rivalElevation) : "null") + "}";
    }
    js += "\n  ]";
    if (placed) js += text(",\n  \"placement\": {\"turned_degrees\": %.3f, \"scale\": %.6g, \"base_was_at\": [%.6g, %.6g, %.6g]}", place.turn, place.scale, place.base.x, place.base.y, place.base.z);
    js += ",\n  \"outputs\": [";
    bool first = true;
    int failed = 0;
    for (const Lod& l : lods) {
        BakeOptions bo = baking;
        bo.triangles = l.triangles;
        bo.texture = l.texture;
        BakeReport br;
        const std::string path = pathOf(l), name = fromPath(toPath(path).filename());
        js += std::string(first ? "" : ",") + "\n    {\"file\": " + jsonString(name);
        first = false;
        double tall = 0;
        try {
            Model m = bakeModel(clean, &color, bo, &br);
            if (placed) place.apply(m.mesh);
            tall = boundsOf(m.mesh).size().y;
            saveGlb(path, m);
        } catch (const std::exception& e) { // the other levels are still worth having
            std::fprintf(stderr, "error: %s: %s\n", path.c_str(), e.what());
            js += ", \"error\": " + jsonString(e.what()) + "}";
            failed++;
            continue;
        }
        std::printf("bake: %s, %zu triangles, %zu vertices, %zu charts, atlas use %.0f %%, %s, simplification error mean %.4f %% p99 %.4f %% max %.4f %%, %.1f s\n", path.c_str(), br.triangles, br.vertices, br.charts, br.utilization * 100, br.topology.explain().c_str(), br.devMean * 100, br.devP99 * 100, br.devMax * 100, br.seconds);
        checkSurface(name, br.topology, found);
        if (br.triangles > l.triangles + l.triangles / 4) found.note(text("%s keeps %zu triangles, fewer would tear its thin parts", name.c_str(), br.triangles));
        js += text(", \"triangles\": %zu, \"wanted_triangles\": %zu, \"texture\": %d, \"height\": %.6g, \"watertight\": %s, \"closed_manifold\": %s, \"touching_points\": %zu, \"components\": %zu, \"error_p99_percent\": %.4f}", br.triangles, l.triangles, bo.texture, tall, flag(br.topology.watertight()), flag(br.topology.closedManifold()), br.topology.nonManifoldVertices, br.topology.components, br.devP99 * 100);
    }
    js += "\n  ],\n  \"warnings\": " + jsonList(found.warnings) + ",\n  \"notes\": " + jsonList(found.notes);
    js += text(",\n  \"seconds\": %.1f,\n  \"peak_memory_mb\": %.0f\n}\n", now() - t0, peakMemoryMb());
    writeFile(report, {{js.data(), js.size()}});
    if (failed) return 1;
    return a.has("strict") && !found.warnings.empty() ? kStrictExit : 0;
}

// scene main.glb outdir [--yaw deg] [--add file.glb,x,z,height,yaw]... [--seconds 6] [--still frame]
static int cmdScene(const Args& a) {
    std::vector<SceneObject> objs(1);
    objs[0].parts = loadGlbParts(a.pos[0]);
    objs[0].yaw = float(a.num("yaw", 0));
    for (auto& s : a.all("add")) {
        auto p = fileAndValues(s, 4);
        if (p.size() != 5) throw std::runtime_error("--add needs file,x,z,height,yaw");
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

// cutout photo.jpg picture.png [--tolerance 1] [--no-holes] [--no-shadow]
static int cmdCutout(const Args& a) {
    MaskOptions o;
    o.tolerance = a.num("tolerance", o.tolerance);
    o.holes = !a.has("no-holes");
    o.shadow = !a.has("no-shadow");
    keepInputs({a.pos[0]}, {a.pos[1]});
    const Image photo = loadImage(a.pos[0]);
    if (maskProblem(photo).empty()) throw std::runtime_error(a.pos[0] + " has a mask already");
    MaskReport r;
    const Image im = cutOut(photo, o, &r);
    createParentFolder(a.pos[1]);
    savePng(a.pos[1], im, true);
    for (auto& w : r.warnings) std::fprintf(stderr, "warning: %s\n", w.c_str());
    std::printf("cut out: the object covers %.1f %% of the picture, %zu openings show the background, background noise %.2f\n", r.objectShare * 100, r.holes, r.backgroundNoise);
    std::printf("note: look at the edges before you go on; what has the colour of the background cannot be told from it\n");
    return a.has("strict") && !r.warnings.empty() ? kStrictExit : 0;
}

// parts in.glb out.glb [--max-error 0.01] [--look name=steel[,#rrggbb]]... [--drop-hidden] [--report file.json]
static int cmdParts(const Args& a) {
    PartsOptions o;
    o.maxError = a.num("max-error", o.maxError * 100) / 100;
    o.dropHidden = a.has("drop-hidden");
    for (auto& s : a.all("look")) {
        const size_t eq = s.rfind('=');
        if (eq == std::string::npos || !eq) throw std::runtime_error("--look needs part=material, for example \"Bolt*=steel\"");
        Look l;
        l.part = s.substr(0, eq);
        l.material = s.substr(eq + 1);
        const size_t comma = l.material.find(',');
        if (comma != std::string::npos) {
            const std::string c = l.material.substr(comma + 1);
            l.material.erase(comma);
            if (c.size() != 7 || c[0] != '#' || c.find_first_not_of("0123456789abcdefABCDEF", 1) != std::string::npos) throw std::runtime_error("the colour in --look " + s + " must look like #e5501e");
            const unsigned long v = std::stoul(c.substr(1), nullptr, 16);
            l.color = srgbToLinear(V3{float(v >> 16 & 255), float(v >> 8 & 255), float(v & 255)} / 255.f);
            l.tinted = true;
        }
        if (std::find(lookNames().begin(), lookNames().end(), l.material) == lookNames().end()) {
            std::string all;
            for (auto& n : lookNames()) all += " " + n;
            throw std::runtime_error("there is no material called " + l.material + "; known are:" + all);
        }
        o.looks.push_back(l);
    }
    const std::string report = a.str("report");
    keepInputs({a.pos[0]}, report.empty() ? std::vector<std::string>{a.pos[1]} : std::vector<std::string>{a.pos[1], report});
    createParentFolder(a.pos[1]);
    if (!report.empty()) createParentFolder(report);
    const PartsReport r = slimParts(a.pos[0], a.pos[1], o);
    for (auto& n : r.notes) std::printf("note: %s\n", n.c_str());
    for (auto& h : r.hidden) std::printf("left out, not visible from outside: %s\n", h.c_str());
    std::printf("parts: %zu, draw calls %zu -> %zu, triangles %zu -> %zu, file %.2f -> %.2f MB\n", r.parts.size(), r.drawsBefore, r.drawsAfter, r.trianglesBefore, r.trianglesAfter, double(r.bytesBefore) / 1e6, double(r.bytesAfter) / 1e6);
    std::printf("largest distance between the surfaces before and after: %.4f %% of the longest side (%.4g in file units), allowed %.4f %%\n", r.deviation * 100, r.deviation * r.longestSide, o.maxError * 100);
    if (!report.empty()) {
        std::string js = text("{\n  \"tool\": \"" MK_PUBLIC_NAME " " MK_VERSION "\",\n  \"draw_calls\": [%zu, %zu],\n  \"triangles\": [%zu, %zu],\n  \"bytes\": [%zu, %zu],\n  \"longest_side\": %.6g,\n  \"deviation_percent\": %.5f,\n  \"parts\": [", r.drawsBefore, r.drawsAfter, r.trianglesBefore, r.trianglesAfter, r.bytesBefore, r.bytesAfter, r.longestSide, r.deviation * 100);
        for (size_t i = 0; i < r.parts.size(); i++) js += std::string(i ? "," : "") + "\n    {\"name\": " + jsonString(r.parts[i].name) + text(", \"triangles\": [%zu, %zu], \"deviation_percent\": %.5f}", r.parts[i].trianglesBefore, r.parts[i].trianglesAfter, r.parts[i].deviation * 100);
        js += "\n  ],\n  \"hidden\": " + jsonList(r.hidden) + ",\n  \"notes\": " + jsonList(r.notes) + "\n}\n";
        writeFile(report, {{js.data(), js.size()}});
    }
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
    // What a command takes: files, options (`*` may be repeated, `!` stands alone, every other one
    // takes the argument that follows it). A misspelt option must not pass for a finished job.
    struct Command { std::function<int(const Args&)> run; size_t least, most; const char *files, *options; };
    const std::string fit = " azimuth-tolerance elevation-tolerance no-edges! no-elastic!", repairs = " res hole patch vessel flake min-component polish hard-surface hard-edges strict! fidelity-guard!", colours = " ref* spread-mask* regions merge delight detail" + fit;
    const std::string finishing = repairs + colours + " mirror! no-raw-color! clean lod* samples roughness metallic material* height face-front!", marking = repairs + " mark!", aligning = " azimuth elevation overlay" + fit, showing = colours + " show-regions! fidelity-guard!";
    const std::map<std::string, Command> cmds = {
        {"info", {cmdInfo, 1, 1000000, "file.glb...", ""}},
        {"cutout", {cmdCutout, 2, 2, "photo.jpg picture.png", " tolerance no-holes! no-shadow! strict!"}},
        {"parts", {cmdParts, 2, 2, "input.glb output.glb", " max-error look* drop-hidden! report"}},
        {"fidelity", {cmdFidelity, 1, 1, "file.glb", ""}},
        {"raw-topology", {cmdRawTopology, 1, 1, "file.glb", ""}},
        {"compare-geometry", {cmdCompareGeometry, 2, 2, "source.glb candidate.glb", " max-percent preserve-components!"}},
        {"panel", {cmdPanel, 2, 2, "input.glb output.png", " front view* shade size cols"}},
        {"repair", {cmdRepair, 2, 2, "input.glb output.glb", marking.c_str()}},
        {"align", {cmdAlign, 2, 2, "model.glb reference.png", aligning.c_str()}},
        {"color", {cmdColor, 2, 2, "clean.glb out.glb", showing.c_str()}},
        {"finish", {cmdFinish, 2, 2, "input.glb and an output prefix", finishing.c_str()}},
        {"scene", {cmdScene, 2, 2, "model.glb and an output folder", " yaw add* width height seconds fps ss azimuth sweep elevation swing distance target fov rays no-rug! still ffmpeg"}}};
    if (argc < 2 || !cmds.count(args[1])) {
        std::printf(MK_PUBLIC_NAME " " MK_VERSION "\nusage: " MK_PUBLIC_NAME " <command> ...\ncommands:");
        for (auto& c : cmds) std::printf(" %s", c.first.c_str());
        std::printf("\n");
        return argc < 2 ? 0 : 2;
    }
    const Command& cmd = cmds.at(args[1]);
    std::map<std::string, char> known{{"threads", ' '}}; // name -> kind
    std::stringstream names(cmd.options);
    for (std::string n; names >> n;) {
        const char kind = n.back() == '*' || n.back() == '!' ? n.back() : ' ';
        if (kind != ' ') n.pop_back();
        known[n] = kind;
    }
    Args a;
    double t0 = now();
    try {
        for (int i = 2; i < argc; i++) {
            std::string s = args[size_t(i)];
            if (s.rfind("--", 0) != 0) { a.pos.push_back(s); continue; }
            s.erase(0, 2);
            if (!known.count(s)) throw std::runtime_error(args[1] + " has no option --" + s);
            const bool alone = known[s] == '!';
            if (known[s] != '*' && a.has(s)) throw std::runtime_error("--" + s + " is given twice");
            if (!alone && (i + 1 >= argc || args[size_t(i) + 1].rfind("--", 0) == 0)) throw std::runtime_error("--" + s + " needs a value");
            a.opt.emplace(s, alone ? "1" : args[size_t(++i)]);
        }
        setThreadCount(a.integer("threads", 6));
        if (a.pos.size() < cmd.least) throw std::runtime_error(args[1] + " needs " + cmd.files);
        if (a.pos.size() > cmd.most) throw std::runtime_error("one argument too many: " + a.pos[cmd.most] + " (" + args[1] + " takes " + cmd.files + "; names with spaces need quotes)");
        int r = cmd.run(a);
        std::printf("done in %.1f s, peak memory %.0f MB\n", now() - t0, peakMemoryMb());
        return r;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
