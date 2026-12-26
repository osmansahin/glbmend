#include "mk/capi.h"
#include "mk/bake.hpp"
#include "mk/color.hpp"
#include "mk/files.hpp"
#include "mk/glb.hpp"
#include "mk/parallel.hpp"
#include "mk/repair.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

struct mk_mesh { mk::Mesh m; };
struct mk_color { mk::Mesh mesh; mk::SurfaceColor color; std::vector<mk::FitResult> fits; };
struct mk_model { mk::Model m; };

namespace {
thread_local std::string g_error;

struct BadArgument : std::runtime_error { using std::runtime_error::runtime_error; };
void need(bool c, const char* what) { if (!c) throw BadArgument(what); }

template <class F> mk_status guard(F&& f) {
    try {
        g_error.clear();
        f();
        return MK_OK;
    } catch (const BadArgument& e) {
        g_error = e.what();
        return MK_BAD_ARGUMENT;
    } catch (const std::exception& e) {
        g_error = e.what();
        return MK_ERROR;
    } catch (...) {
        g_error = "unknown error";
        return MK_ERROR;
    }
}

mk::Image toImage(const mk_view& v) {
    need(v.rgba && v.width > 0 && v.height > 0, "view without pixels");
    mk::Image im(v.width, v.height);
    for (size_t i = 0; i < im.px.size(); i++) {
        const uint8_t* p = v.rgba + i * 4;
        im.px[i] = {p[0] / 255.f, p[1] / 255.f, p[2] / 255.f, p[3] / 255.f};
    }
    std::string problem = mk::maskProblem(im);
    need(problem.empty(), problem.c_str());
    return im;
}

void fill(mk_camera* o, const mk::FitResult& f) {
    const mk::FitCamera& c = f.cam;
    *o = {c.azimuth, c.elevation, c.roll, c.distance, c.scale, c.cx, c.cy, {c.target.x, c.target.y, c.target.z}, c.fovDegrees(), f.report.iouBefore, f.report.iouCamera, f.report.iouAfter};
}

// Structs of callers that were compiled with fewer or more fields: only the common part is copied.
template <class T> void giveSized(T* to, size_t size, T v) {
    if (!to || size < sizeof(uint32_t)) return;
    size = std::min(size, sizeof(T));
    v.struct_size = uint32_t(size);
    std::memcpy(to, &v, size);
}
template <class T> T takeSized(const T* from, void (*defaults)(T*, size_t), const char* problem) {
    T v;
    defaults(&v, sizeof v);
    if (!from) return v;
    need(from->struct_size > sizeof(uint32_t), problem);
    std::memcpy(&v, from, std::min<size_t>(from->struct_size, sizeof v));
    return v;
}

const mk::Image* texture(const mk_model* m, int which) {
    const mk::Material& t = m->m.material;
    return which == 0 ? &t.baseColorTex : which == 1 ? &t.normalTex : which == 2 ? &t.metallicRoughnessTex : nullptr;
}
} // namespace

extern "C" {

int mk_abi_version(void) { return MK_ABI_VERSION; }
const char* mk_version(void) { return MK_VERSION; }
const char* mk_last_error(void) { return g_error.c_str(); }
void mk_set_threads(int n) { mk::setThreadCount(n); }

mk_status mk_mesh_create(const float* xyz, size_t nv, const uint32_t* f, size_t nt, mk_mesh** out) {
    return guard([&] {
        need(xyz && f && out && nv >= 3 && nt >= 1, "empty mesh");
        auto r = std::make_unique<mk_mesh>();
        r->m.pos.resize(nv);
        for (size_t i = 0; i < nv; i++) r->m.pos[i] = {xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]};
        r->m.idx.assign(f, f + nt * 3);
        for (uint32_t i : r->m.idx) need(i < nv, "face index out of range");
        for (size_t i = 0; i < nv * 3; i++) need(std::fabs(xyz[i]) < 1e18f, "vertex coordinates must be finite numbers");
        mk::computeNormals(r->m);
        *out = r.release();
    });
}
mk_status mk_mesh_load(const char* path, mk_mesh** out) {
    return guard([&] {
        need(path && out, "missing argument");
        auto r = std::make_unique<mk_mesh>();
        r->m = mk::loadGlb(path).mesh;
        if (r->m.nrm.empty()) mk::computeNormals(r->m);
        *out = r.release();
    });
}
size_t mk_mesh_vertex_count(const mk_mesh* m) { return m ? m->m.pos.size() : 0; }
size_t mk_mesh_triangle_count(const mk_mesh* m) { return m ? m->m.triangleCount() : 0; }
const float* mk_mesh_positions(const mk_mesh* m) { return m && !m->m.pos.empty() ? &m->m.pos[0].x : nullptr; }
const float* mk_mesh_normals(const mk_mesh* m) { return m && !m->m.nrm.empty() ? &m->m.nrm[0].x : nullptr; }
const uint32_t* mk_mesh_faces(const mk_mesh* m) { return m ? m->m.idx.data() : nullptr; }
void mk_mesh_free(mk_mesh* m) { delete m; }

void mk_repair_defaults(mk_repair_options* o, size_t size) {
    mk::RepairOptions d;
    giveSized(o, size, {0, d.resolution, d.holeRadius, d.flakeThickness, d.minComponent});
}
mk_status mk_repair(const mk_mesh* in, const mk_repair_options* o, mk_mesh** out, mk_repair_report* rep) {
    return guard([&] {
        need(in && out, "missing argument");
        mk::RepairOptions r;
        r.verbose = false;
        const mk_repair_options u = takeSized(o, mk_repair_defaults, "struct_size not set; call mk_repair_defaults first");
        need(!rep || rep->struct_size > sizeof(uint32_t), "struct_size of the report not set");
        need(u.resolution >= 16 && u.resolution <= 2048, "resolution must be between 16 and 2048");
        need(u.hole_radius >= 0 && u.hole_radius <= 0.5 && u.flake_thickness >= 0 && u.flake_thickness <= 0.5, "hole_radius and flake_thickness must be between 0 and 0.5");
        r.resolution = u.resolution;
        r.holeRadius = u.hole_radius;
        r.flakeThickness = u.flake_thickness;
        r.minComponent = u.min_component;
        mk::RepairReport q;
        auto m = std::make_unique<mk_mesh>();
        m->m = mk::repairMesh(in->m, r, &q);
        if (rep) {
            const mk::Topology& t = q.after;
            giveSized(rep, rep->struct_size, {0, t.watertight(), int64_t(t.triangles), int64_t(t.components), int64_t(t.boundaryEdges), int64_t(t.nonManifoldEdges), q.devP99, q.devMax, q.covP95, q.covP99, q.seconds});
        }
        *out = m.release();
    });
}

mk_status mk_align_camera(const mk_mesh* m, const mk_view* v, mk_camera* out) {
    return guard([&] {
        need(m && v && out, "missing argument");
        mk::FitOptions f;
        f.azimuth = v->azimuth;
        f.elevation = v->elevation;
        f.verbose = false;
        fill(out, mk::fitCamera(m->m, toImage(*v), f));
    });
}

void mk_color_defaults(mk_color_options* o, size_t size) {
    mk::ColorOptions d;
    giveSized(o, size, {0, d.delight, d.detail, d.fit.azimuthTolerance, d.fit.elevationTolerance});
}
mk_status mk_project_color(const mk_mesh* m, const mk_view* v, size_t n, const mk_color_options* o, mk_color** out) {
    return guard([&] {
        need(m && v && n && out, "missing argument");
        mk::ColorOptions c;
        c.verbose = false;
        const mk_color_options u = takeSized(o, mk_color_defaults, "struct_size not set; call mk_color_defaults first");
        c.delight = u.delight;
        c.detail = u.detail;
        c.fit.azimuthTolerance = u.azimuth_tolerance;
        c.fit.elevationTolerance = u.elevation_tolerance;
        std::vector<mk::ReferenceView> views;
        for (size_t i = 0; i < n; i++) {
            mk::ReferenceView r;
            r.image = toImage(v[i]);
            r.azimuth = v[i].azimuth;
            r.elevation = v[i].elevation;
            need(v[i].weight >= 0 && v[i].weight < 1e30, "a view weight must be a finite number, 0 or more");
            r.weight = v[i].weight;
            views.push_back(std::move(r));
        }
        auto r = std::make_unique<mk_color>();
        r->mesh = m->m;
        r->mesh.col.clear();
        mk::computeNormals(r->mesh);
        r->color.build(r->mesh, views, c, &r->fits);
        *out = r.release();
    });
}
mk_status mk_color_camera(const mk_color* c, size_t view, mk_camera* out) {
    return guard([&] {
        need(c && out && view < c->fits.size(), "no such view");
        fill(out, c->fits[view]);
    });
}
mk_status mk_color_vertices(const mk_color* c, float* rgb, size_t nv) {
    return guard([&] {
        need(c && rgb && nv == c->mesh.pos.size(), "vertex count does not match the mesh");
        auto v = c->color.vertexColors();
        for (size_t i = 0; i < nv; i++) { rgb[i * 3] = v[i].x; rgb[i * 3 + 1] = v[i].y; rgb[i * 3 + 2] = v[i].z; }
    });
}
void mk_color_free(mk_color* c) { delete c; }

void mk_bake_defaults(mk_bake_options* o, size_t size) {
    mk::BakeOptions d;
    giveSized(o, size, {0, int64_t(d.triangles), d.texture, d.roughness, d.metallic, 0});
}
mk_status mk_bake(const mk_color* c, const mk_bake_options* o, mk_model** out) {
    return guard([&] {
        need(c && out, "missing argument");
        mk::BakeOptions b;
        b.verbose = false;
        const mk_bake_options u = takeSized(o, mk_bake_defaults, "struct_size not set; call mk_bake_defaults first");
        need(u.triangles >= 4 && u.texture_size >= 16 && u.texture_size <= 8192, "bake options out of range");
        b.triangles = size_t(u.triangles);
        b.texture = u.texture_size;
        b.roughness = u.roughness;
        b.metallic = u.metallic;
        auto r = std::make_unique<mk_model>();
        r->m = mk::bakeModel(c->mesh, &c->color, b);
        *out = r.release();
    });
}
size_t mk_model_vertex_count(const mk_model* m) { return m ? m->m.mesh.pos.size() : 0; }
size_t mk_model_triangle_count(const mk_model* m) { return m ? m->m.mesh.triangleCount() : 0; }
const float* mk_model_positions(const mk_model* m) { return m ? &m->m.mesh.pos[0].x : nullptr; }
const float* mk_model_normals(const mk_model* m) { return m ? &m->m.mesh.nrm[0].x : nullptr; }
const float* mk_model_uvs(const mk_model* m) { return m ? &m->m.mesh.uv[0].x : nullptr; }
const uint32_t* mk_model_faces(const mk_model* m) { return m ? m->m.mesh.idx.data() : nullptr; }
int32_t mk_model_texture_size(const mk_model* m) { return m ? m->m.material.baseColorTex.w : 0; }
mk_status mk_model_texture(const mk_model* m, int which, uint8_t* rgb) {
    return guard([&] {
        need(m && rgb, "missing argument");
        const mk::Image* t = texture(m, which);
        need(t && t->w, "no such texture");
        for (size_t i = 0; i < t->px.size(); i++)
            for (size_t k = 0; k < 3; k++) rgb[i * 3 + k] = uint8_t(mk::saturate((&t->px[i].x)[k]) * 255.f + 0.5f);
    });
}
mk_status mk_model_set_geometry(mk_model* m, const float* xyz, const float* normals, const float* uv, size_t nv, const uint32_t* f, size_t nt) {
    return guard([&] {
        need(m && xyz && normals && uv && f && nv >= 3 && nt >= 1, "missing or empty array");
        for (size_t i = 0; i < nt * 3; i++) need(f[i] < nv, "face index out of range");
        mk::Mesh g;
        g.pos.resize(nv);
        g.nrm.resize(nv);
        g.uv.resize(nv);
        for (size_t i = 0; i < nv; i++) {
            g.pos[i] = {xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]};
            g.nrm[i] = {normals[i * 3], normals[i * 3 + 1], normals[i * 3 + 2]};
            g.uv[i] = {uv[i * 2], uv[i * 2 + 1]};
            for (int k = 0; k < 3; k++) need(std::fabs(g.pos[i][k]) < 1e18f, "vertex coordinates must be finite numbers");
            need(std::fabs(uv[i * 2]) < 1e18f && std::fabs(uv[i * 2 + 1]) < 1e18f, "texture coordinates must be finite numbers");
            const float l = mk::length(g.nrm[i]);
            need(l > 0.5f && l < 2, "normals must have a length of one");
            if (std::fabs(l - 1) > 1e-3f) g.nrm[i] = g.nrm[i] / l;
        }
        g.idx.assign(f, f + nt * 3);
        mk::computeTangents(g);
        m->m.mesh = std::move(g);
    });
}
mk_status mk_model_set_texture(mk_model* m, int which, const uint8_t* rgb, int32_t size) {
    return guard([&] {
        need(m && rgb && size >= 1 && size <= 16384, "missing argument or bad texture size");
        need(texture(m, which) != nullptr, "no such texture");
        mk::Image im(size, size);
        for (size_t i = 0; i < im.px.size(); i++) im.px[i] = {rgb[i * 3] / 255.f, rgb[i * 3 + 1] / 255.f, rgb[i * 3 + 2] / 255.f, 1};
        mk::Material& t = m->m.material;
        (which == 0 ? t.baseColorTex : which == 1 ? t.normalTex : t.metallicRoughnessTex) = std::move(im);
    });
}
mk_status mk_model_topology(const mk_model* m, mk_topology* out) {
    return guard([&] {
        need(m && out, "missing argument");
        need(out->struct_size > sizeof(uint32_t), "struct_size not set");
        const mk::Topology t = mk::analyzeTopology(m->m.mesh);
        giveSized(out, out->struct_size, {0, t.closedManifold(), int64_t(t.triangles), int64_t(t.components), int64_t(t.boundaryEdges), int64_t(t.nonManifoldEdges), int64_t(t.misorientedEdges), int64_t(t.nonManifoldVertices)});
    });
}
mk_status mk_model_save(const mk_model* m, const char* path) {
    return guard([&] {
        need(m && path, "missing argument");
        mk::createParentFolder(path);
        mk::saveGlb(path, m->m);
    });
}
void mk_model_free(mk_model* m) { delete m; }

} // extern "C"
