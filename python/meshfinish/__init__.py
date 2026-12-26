"""Thin ctypes wrapper around the C ABI (include/mk/capi.h).

Works on NumPy arrays only; no files are needed. ctypes was chosen because it needs no
compiled extension: one shared library serves every Python version.
"""
from __future__ import annotations

import ctypes as C
import os
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

__all__ = ["Camera", "Model", "RepairReport", "Topology", "View", "align_camera", "finish", "project_color", "repair", "set_threads"]

_ABI = 2


def _library_path() -> str:
    name = {"win32": "mkcore.dll", "darwin": "libmkcore.dylib"}.get(sys.platform, "libmkcore.so")
    here = Path(__file__).resolve().parent
    for p in (os.environ.get("MKCORE_LIBRARY"), here / name, here.parents[1] / "build" / name):
        if p and Path(p).is_file():
            return str(p)
    raise ImportError(f"{name} not found; build the shared library or set MKCORE_LIBRARY")


_lib = C.CDLL(_library_path())


class _RepairOptions(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("resolution", C.c_int32), ("hole_radius", C.c_double), ("flake_thickness", C.c_double), ("min_component", C.c_double)]


class RepairReport(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("watertight", C.c_int32), ("triangles", C.c_int64), ("components", C.c_int64), ("open_edges", C.c_int64), ("nonmanifold_edges", C.c_int64),
                ("deviation_p99", C.c_double), ("deviation_max", C.c_double), ("coverage_p95", C.c_double), ("coverage_p99", C.c_double), ("seconds", C.c_double)]


class Topology(C.Structure):
    """`closed_manifold`: no open or shared edges, and no two parts that touch in one point."""

    _fields_ = [("struct_size", C.c_uint32), ("closed_manifold", C.c_int32)] + [(n, C.c_int64) for n in ("triangles", "components", "open_edges", "nonmanifold_edges", "misoriented_edges", "touching_points")]


class _View(C.Structure):
    _fields_ = [("rgba", C.c_void_p), ("width", C.c_int32), ("height", C.c_int32), ("azimuth", C.c_double), ("elevation", C.c_double), ("weight", C.c_double)]


class Camera(C.Structure):
    _fields_ = [(n, C.c_double) for n in ("azimuth", "elevation", "roll", "distance", "scale", "cx", "cy")] + [("target", C.c_double * 3)] + [(n, C.c_double) for n in ("fov", "iou_bbox", "iou_camera", "iou_elastic")]


class _ColorOptions(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("delight", C.c_double), ("detail", C.c_double), ("azimuth_tolerance", C.c_double), ("elevation_tolerance", C.c_double)]


class _BakeOptions(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("triangles", C.c_int64), ("texture_size", C.c_int32), ("roughness", C.c_float), ("metallic", C.c_float), ("reserved", C.c_int32)]


def _bind(name, res, *args):
    f = getattr(_lib, name)
    f.restype, f.argtypes = res, args
    return f


_P, _S, _I = C.c_void_p, C.c_size_t, C.c_int
_FP, _UP = C.POINTER(C.c_float), C.POINTER(C.c_uint32)
_abi = _bind("mk_abi_version", _I)
_last_error = _bind("mk_last_error", C.c_char_p)
_set_threads = _bind("mk_set_threads", None, _I)
_mesh_create = _bind("mk_mesh_create", _I, _P, _S, _P, _S, C.POINTER(_P))
_mesh_nv, _mesh_nt = _bind("mk_mesh_vertex_count", _S, _P), _bind("mk_mesh_triangle_count", _S, _P)
_mesh_pos, _mesh_faces = _bind("mk_mesh_positions", _FP, _P), _bind("mk_mesh_faces", _UP, _P)
_mesh_free = _bind("mk_mesh_free", None, _P)
_repair_defaults = _bind("mk_repair_defaults", None, C.POINTER(_RepairOptions), _S)
_repair = _bind("mk_repair", _I, _P, C.POINTER(_RepairOptions), C.POINTER(_P), C.POINTER(RepairReport))
_align = _bind("mk_align_camera", _I, _P, C.POINTER(_View), C.POINTER(Camera))
_color_defaults = _bind("mk_color_defaults", None, C.POINTER(_ColorOptions), _S)
_project = _bind("mk_project_color", _I, _P, C.POINTER(_View), _S, C.POINTER(_ColorOptions), C.POINTER(_P))
_color_camera = _bind("mk_color_camera", _I, _P, _S, C.POINTER(Camera))
_color_vertices = _bind("mk_color_vertices", _I, _P, _P, _S)
_color_free = _bind("mk_color_free", None, _P)
_bake_defaults = _bind("mk_bake_defaults", None, C.POINTER(_BakeOptions), _S)
_bake = _bind("mk_bake", _I, _P, C.POINTER(_BakeOptions), C.POINTER(_P))
_model_nv, _model_nt = _bind("mk_model_vertex_count", _S, _P), _bind("mk_model_triangle_count", _S, _P)
_model_pos, _model_nrm, _model_uv = (_bind(n, _FP, _P) for n in ("mk_model_positions", "mk_model_normals", "mk_model_uvs"))
_model_faces = _bind("mk_model_faces", _UP, _P)
_model_tex_size = _bind("mk_model_texture_size", C.c_int32, _P)
_model_texture = _bind("mk_model_texture", _I, _P, _I, _P)
_model_set_geometry = _bind("mk_model_set_geometry", _I, _P, _P, _P, _P, _S, _P, _S)
_model_set_texture = _bind("mk_model_set_texture", _I, _P, _I, _P, C.c_int32)
_model_topology = _bind("mk_model_topology", _I, _P, C.POINTER(Topology))
_model_save = _bind("mk_model_save", _I, _P, C.c_char_p)
_model_free = _bind("mk_model_free", None, _P)

if _abi() != _ABI:
    raise ImportError(f"shared library has ABI {_abi()}, this package needs {_ABI}")


def _check(status: int) -> None:
    if status:
        msg = _last_error().decode("utf-8", "replace")
        raise ValueError(msg) if status == 2 else RuntimeError(msg)


class _Handle:
    def __init__(self, ptr, free):
        self.ptr, self._free = ptr, free

    def __del__(self):
        if self.ptr:
            self._free(self.ptr)
            self.ptr = None


def _array(ptr, count, width, dtype):
    return np.ctypeslib.as_array(ptr, shape=(count, width)).astype(dtype, copy=True)


def _floats(a, width, name):
    a = np.ascontiguousarray(a, dtype=np.float32)
    if a.ndim != 2 or a.shape[1] != width:
        raise ValueError(f"{name} must have shape (n, {width})")
    return a


def _faces(faces, vertex_count):
    """uint32 copy. Checked before the conversion, which would round fractions and wrap large numbers."""
    f = np.asarray(faces)
    if f.ndim != 2 or f.shape[1] != 3 or f.dtype.kind not in "iu":
        raise ValueError("faces must be whole numbers of shape (n, 3)")
    if f.size and not (0 <= int(f.min()) and int(f.max()) < vertex_count):
        raise ValueError("face index out of range")
    return np.ascontiguousarray(f, dtype=np.uint32)


def _mesh(vertices, faces) -> _Handle:
    v = _floats(vertices, 3, "vertices")
    f = _faces(faces, len(v))
    out = _P()
    _check(_mesh_create(v.ctypes.data, len(v), f.ctypes.data, len(f), C.byref(out)))
    return _Handle(out, _mesh_free)


@dataclass
class View:
    """RGBA picture (uint8, alpha masks the object) and its approximate direction in degrees.

    An `azimuth` or `elevation` of `float("nan")` lets the fit search for it.

    `weight` is the share against other views that see the same spot; 0 ignores the colours.
    """

    image: np.ndarray
    azimuth: float = 270.0
    elevation: float = 0.0
    weight: float = 1.0

    def _native(self):
        im = np.ascontiguousarray(self.image)
        if im.dtype != np.uint8 or im.ndim != 3 or im.shape[2] != 4:
            raise ValueError("a view needs a uint8 array of shape (height, width, 4)")
        return _View(im.ctypes.data, im.shape[1], im.shape[0], self.azimuth, self.elevation, self.weight), im


@dataclass
class Model:
    """Finished model. The arrays may be edited; `save` writes what they hold at that moment.

    After a change of the shape bring `normals` up to date as well. The normal map was made for the
    original surface and is not computed again.
    """

    vertices: np.ndarray
    normals: np.ndarray
    uvs: np.ndarray
    faces: np.ndarray
    base_color: np.ndarray  # sRGB, uint8
    normal_map: np.ndarray
    orm: np.ndarray  # occlusion, roughness, metallic
    cameras: list
    report: RepairReport | None
    _handle: _Handle

    def _sync(self) -> None:
        v, n, t = _floats(self.vertices, 3, "vertices"), _floats(self.normals, 3, "normals"), _floats(self.uvs, 2, "uvs")
        if not len(v) == len(n) == len(t):
            raise ValueError("vertices, normals and uvs must have the same length")
        f = _faces(self.faces, len(v))
        textures = []
        for name in ("base_color", "normal_map", "orm"):
            a = np.ascontiguousarray(getattr(self, name))
            if a.dtype != np.uint8 or a.ndim != 3 or a.shape[2] != 3 or a.shape[0] != a.shape[1]:
                raise ValueError(f"{name} must be a uint8 array of shape (size, size, 3)")
            textures.append(a)
        _check(_model_set_geometry(self._handle.ptr, v.ctypes.data, n.ctypes.data, t.ctypes.data, len(v), f.ctypes.data, len(f)))
        for k, a in enumerate(textures):
            _check(_model_set_texture(self._handle.ptr, k, a.ctypes.data, len(a)))

    @property
    def topology(self) -> Topology:
        """Of the arrays as they are now; `report` describes the surface before the simplification."""
        self._sync()
        t = Topology(struct_size=C.sizeof(Topology))
        _check(_model_topology(self._handle.ptr, C.byref(t)))
        return t

    def save(self, path) -> None:
        """Writes a GLB with the present arrays. Missing folders are created."""
        self._sync()
        _check(_model_save(self._handle.ptr, os.fsencode(path)))


def set_threads(n: int) -> None:
    _set_threads(int(n))


def repair(vertices, faces, **options):
    """Returns (vertices, faces, report) of one closed surface."""
    m, o, out, rep = _mesh(vertices, faces), _RepairOptions(), _P(), RepairReport(struct_size=C.sizeof(RepairReport))
    _repair_defaults(C.byref(o), C.sizeof(o))
    _apply(o, options)
    _check(_repair(m.ptr, C.byref(o), C.byref(out), C.byref(rep)))
    r = _Handle(out, _mesh_free)
    return _array(_mesh_pos(r.ptr), _mesh_nv(r.ptr), 3, np.float32), _array(_mesh_faces(r.ptr), _mesh_nt(r.ptr), 3, np.uint32), rep


def align_camera(vertices, faces, view: View) -> Camera:
    m, cam = _mesh(vertices, faces), Camera()
    native, keep = view._native()
    _check(_align(m.ptr, C.byref(native), C.byref(cam)))
    del keep
    return cam


def _apply(struct, options):
    names = {f[0] for f in struct._fields_} - {"struct_size", "reserved"}
    for k, v in options.items():
        if k not in names:
            raise TypeError(f"unknown option {k!r}; expected one of {sorted(names)}")
        setattr(struct, k, v)


def _project_handle(mesh: _Handle, views, options) -> _Handle:
    pairs = [v._native() for v in views]
    arr = (_View * len(pairs))(*[p[0] for p in pairs])
    o, out = _ColorOptions(), _P()
    _color_defaults(C.byref(o), C.sizeof(o))
    _apply(o, options)
    _check(_project(mesh.ptr, arr, len(pairs), C.byref(o), C.byref(out)))
    return _Handle(out, _color_free)


def project_color(vertices, faces, views, **options) -> np.ndarray:
    """Linear RGB per vertex of a closed mesh, unseen areas included."""
    c = _project_handle(_mesh(vertices, faces), views, options)
    rgb = np.empty((len(vertices), 3), np.float32)
    _check(_color_vertices(c.ptr, rgb.ctypes.data, len(rgb)))
    return rgb


def finish(vertices, faces, views, *, repair_options=None, color_options=None, already_clean=False, **bake_options) -> Model:
    """Whole pipeline: raw arrays and pictures in, textured low-poly model out."""
    rep, views = None, tuple(views)  # may be a generator
    # Everything that can be wrong with the arguments shows before the long computation.
    if not views:
        raise ValueError("at least one view is needed")
    for v in views:
        v._native()
    _apply(_ColorOptions(), color_options or {})
    _apply(_BakeOptions(), bake_options)
    if not already_clean:
        vertices, faces, rep = repair(vertices, faces, **(repair_options or {}))
    c = _project_handle(_mesh(vertices, faces), views, color_options or {})
    o, out = _BakeOptions(), _P()
    _bake_defaults(C.byref(o), C.sizeof(o))
    _apply(o, bake_options)
    _check(_bake(c.ptr, C.byref(o), C.byref(out)))
    m = _Handle(out, _model_free)
    size, nv = _model_tex_size(m.ptr), _model_nv(m.ptr)
    tex = []
    for k in range(3):
        t = np.empty((size, size, 3), np.uint8)
        _check(_model_texture(m.ptr, k, t.ctypes.data))
        tex.append(t)
    cams = []
    for i in range(len(views)):
        cam = Camera()
        _check(_color_camera(c.ptr, i, C.byref(cam)))
        cams.append(cam)
    return Model(_array(_model_pos(m.ptr), nv, 3, np.float32), _array(_model_nrm(m.ptr), nv, 3, np.float32), _array(_model_uv(m.ptr), nv, 2, np.float32),
                 _array(_model_faces(m.ptr), _model_nt(m.ptr), 3, np.uint32), *tex, cams, rep, m)
