/* Stable C interface of the mesh finishing core.
 *
 * Conventions
 *  - Plain C, no exceptions cross this boundary. Functions return MK_OK or an error code;
 *    mk_last_error() describes the last failure of the calling thread.
 *  - Handles are opaque and owned by the caller: release them with the matching *_free.
 *  - Arrays passed in are copied. Pointers returned by getters stay valid until the handle is freed.
 *  - Structs that start with `struct_size` may grow: new fields are only ever appended. The caller
 *    passes the size it was compiled with, to the *_defaults functions as an argument and in
 *    mk_repair_report by setting struct_size. Nothing past that size is read or written, and fields
 *    that the caller does not know keep their defaults, so older callers keep working.
 *  - Every other change of a struct (mk_view and mk_camera have no size) or of a function raises
 *    MK_ABI_VERSION. Compare it with mk_abi_version() when the library is loaded at run time.
 *  - Paths are UTF-8 on every system, Windows included.
 *  - Geometry is glTF: right handed, +Y up, counter-clockwise front faces. Vertex colours are linear RGB.
 *  - Azimuth is given in degrees in the Z-up convention of 3D editors: 270 looks at glTF +Z, 0 from +X.
 */
#ifndef MK_CAPI_H
#define MK_CAPI_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) && defined(MK_CAPI_EXPORTS)
#define MK_API __declspec(dllexport)
#elif defined(_WIN32)
#define MK_API __declspec(dllimport)
#else
#define MK_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define MK_ABI_VERSION 2

typedef enum mk_status { MK_OK = 0, MK_ERROR = 1, MK_BAD_ARGUMENT = 2 } mk_status;

typedef struct mk_mesh mk_mesh;   /* indexed triangle mesh */
typedef struct mk_color mk_color; /* colour field on a mesh, made from reference pictures */
typedef struct mk_model mk_model; /* textured low-poly result */

typedef struct mk_repair_options {
    uint32_t struct_size;
    int32_t resolution;      /* grid nodes along the longest side */
    double hole_radius;      /* fraction of the longest side */
    double flake_thickness;  /* fraction of the longest side, 0 disables */
    double min_component;    /* share of the largest solid */
} mk_repair_options;

typedef struct mk_repair_report {
    uint32_t struct_size; /* set to sizeof(mk_repair_report) before the call */
    int32_t watertight;
    int64_t triangles, components, open_edges, nonmanifold_edges;
    double deviation_p99, deviation_max; /* output to input, fraction of the longest side */
    double coverage_p95, coverage_p99;   /* visible input to output */
    double seconds;
} mk_repair_report;

typedef struct mk_view {
    const uint8_t* rgba; /* 8 bit sRGB, straight alpha = object mask (transparent around the object), top row first */
    int32_t width, height;
    double azimuth, elevation; /* approximate direction in degrees; what is NaN is searched for */
    double weight;             /* share against other views that see the same spot: 1 = normal, 0 = only find
                                  the camera of this picture and ignore its colours; never negative */
} mk_view;

typedef struct mk_camera {
    double azimuth, elevation, roll; /* degrees */
    double distance, scale;          /* model units; pixels per unit at the target */
    double cx, cy;                   /* picture position of the target */
    double target[3];
    double fov;                      /* vertical, degrees */
    double iou_bbox, iou_camera, iou_elastic; /* silhouette overlap before, after, with local correction */
} mk_camera;

typedef struct mk_color_options {
    uint32_t struct_size;
    double delight;              /* 0..1 removal of baked shading */
    double detail;               /* fine detail in unseen areas */
    double azimuth_tolerance;    /* degrees the fit may move freely */
    double elevation_tolerance;
} mk_color_options;

typedef struct mk_bake_options {
    uint32_t struct_size;
    int64_t triangles;
    int32_t texture_size;
    float roughness, metallic;
    int32_t reserved; /* 0; fills the padding, so that a later field changes the size */
} mk_bake_options;

typedef struct mk_topology {
    uint32_t struct_size;
    int32_t closed_manifold; /* no open or shared edges, and no two parts that touch in one point */
    int64_t triangles, components, open_edges, nonmanifold_edges, misoriented_edges, touching_points;
} mk_topology;

MK_API int mk_abi_version(void);
MK_API const char* mk_version(void);
MK_API const char* mk_last_error(void);
MK_API void mk_set_threads(int n); /* default: at most 6 */

/* mesh */
MK_API mk_status mk_mesh_create(const float* xyz, size_t vertices, const uint32_t* faces, size_t triangles, mk_mesh** out);
MK_API mk_status mk_mesh_load(const char* glb_path, mk_mesh** out);
MK_API size_t mk_mesh_vertex_count(const mk_mesh* m);
MK_API size_t mk_mesh_triangle_count(const mk_mesh* m);
MK_API const float* mk_mesh_positions(const mk_mesh* m);  /* 3 per vertex */
MK_API const float* mk_mesh_normals(const mk_mesh* m);    /* 3 per vertex */
MK_API const uint32_t* mk_mesh_faces(const mk_mesh* m);   /* 3 per triangle */
MK_API void mk_mesh_free(mk_mesh* m);

/* repair */
MK_API void mk_repair_defaults(mk_repair_options* o, size_t struct_size); /* sizeof *o, also below */
MK_API mk_status mk_repair(const mk_mesh* in, const mk_repair_options* o, mk_mesh** out, mk_repair_report* report);

/* camera of one picture */
MK_API mk_status mk_align_camera(const mk_mesh* m, const mk_view* view, mk_camera* out);

/* colour from one or more pictures; the mesh is copied into the colour object */
MK_API void mk_color_defaults(mk_color_options* o, size_t struct_size);
MK_API mk_status mk_project_color(const mk_mesh* m, const mk_view* views, size_t count, const mk_color_options* o, mk_color** out);
MK_API mk_status mk_color_camera(const mk_color* c, size_t view, mk_camera* out);
MK_API mk_status mk_color_vertices(const mk_color* c, float* rgb_out, size_t vertices); /* linear, 3 per vertex */
MK_API void mk_color_free(mk_color* c);

/* bake and export */
MK_API void mk_bake_defaults(mk_bake_options* o, size_t struct_size);
MK_API mk_status mk_bake(const mk_color* c, const mk_bake_options* o, mk_model** out);
MK_API size_t mk_model_vertex_count(const mk_model* m);
MK_API size_t mk_model_triangle_count(const mk_model* m);
MK_API const float* mk_model_positions(const mk_model* m);
MK_API const float* mk_model_normals(const mk_model* m);
MK_API const float* mk_model_uvs(const mk_model* m);       /* 2 per vertex, v grows downwards */
MK_API const uint32_t* mk_model_faces(const mk_model* m);
MK_API int32_t mk_model_texture_size(const mk_model* m);
/* which: 0 base colour (sRGB), 1 normal, 2 occlusion-roughness-metallic; writes size*size*3 bytes */
MK_API mk_status mk_model_texture(const mk_model* m, int which, uint8_t* rgb_out);
/* Changes: the arrays replace the present ones. xyz and normals have 3 values per vertex, uv 2; tangents
 * follow from them. Pixels are RGB, square, for the same `which` as above; textures of one model may differ
 * in size. The normal map stays as it is, so only move vertices as far as it still fits. */
MK_API mk_status mk_model_set_geometry(mk_model* m, const float* xyz, const float* normals, const float* uv, size_t vertices, const uint32_t* faces, size_t triangles);
MK_API mk_status mk_model_set_texture(mk_model* m, int which, const uint8_t* rgb, int32_t size);
MK_API mk_status mk_model_topology(const mk_model* m, mk_topology* out); /* set struct_size before the call */
MK_API mk_status mk_model_save(const mk_model* m, const char* glb_path); /* creates the folder */
MK_API void mk_model_free(mk_model* m);

#ifdef __cplusplus
}
#endif
#endif
