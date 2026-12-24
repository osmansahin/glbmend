# glbmend (working name)

Turns the raw output of image-to-3D models into a clean, textured GLB on the CPU, with permissively licensed code only.

Models of the TRELLIS family produce very good shapes, but the raw meshes have pinholes, loose flakes, a hidden inner wall and washed out colours. The usual last step relies on GPU libraries whose licences exclude commercial use. This project replaces that step:

- **Repair**: one closed, manifold surface. Fingers and folds stay on the original surface.
- **Camera fit**: finds the perspective camera of the reference picture.
- **Colour**: projects one or more pictures, completes unseen sides material by material.
- **Bake**: fewer triangles, UVs, base colour, normal map, occlusion/roughness/metallic.
- **Scene**: a small renderer with soft shadow and ambient occlusion, PNG frames and MP4.
- **Rasteriser**: usable on its own (`mk/raster.hpp`): triangle, barycentrics and depth per pixel. Not differentiable.

No GPU, no Python and no external libraries are needed to build or run the tool.

## Build

C++20 compiler and CMake 3.20 or newer. Tested with Visual Studio 2022 on Windows and GCC 14 on Debian 13; macOS has not been tried.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
```

## Use

```
glbmend finish raw.glb out/name --ref front.png,270 --lod 150000,2048 --lod 20000,1024
```

`--ref file,azimuth[,elevation[,weight]]` may be repeated for side and back views. The picture needs an alpha channel that masks the object; a photo with its background is refused. A weight sets the share of a view where several views see the same spot; 0 only finds its camera and ignores its colours. The azimuth is approximate: 270 is the glTF front (+Z), 0 the +X side, 90 the back. If the picture looks down on the object, give the elevation as well and narrow the search, for example `--ref jug.png,270,15 --elevation-tolerance 2`.

| Command | Purpose |
|---|---|
| `finish in.glb prefix` | whole pipeline, writes one file such as `prefix-150k.glb` for every `--lod triangles,texture` (`150000` and `150k` mean the same) and `prefix-report.json`; levels with equal triangle counts are named `prefix-20k-2048.glb` |
| `repair in.glb out.glb` | only the surface; `--res 512 --hole 0.02 --flake 0.0085` |
| `align model.glb ref.png` | only the camera; `--overlay file.png` shows the fit |
| `color clean.glb out.glb` | vertex colours, for inspection |
| `scene model.glb folder` | turntable; `--add other.glb,x,z,height,yaw` |
| `panel model.glb out.png` | contact sheet of several views |
| `info file.glb` | topology report |

Useful options of `finish`: `--delight 0..1`, `--detail 0..1`, `--roughness`, `--metallic`, `--material r,g,b,roughness,metallic` (repeatable; each entry applies to the one material with the closest colour), `--threads n`.

From C or other languages use `mk/capi.h`. `python/` holds a small ctypes package that takes and returns NumPy arrays; see `python/examples/finish_arrays.py`.

## Limits

- Unseen sides are a plausible guess. Add a back view when it matters.
- Holes wider than `--hole` that lead into a cavity stay open; a vessel keeps its mouth.
- Repaired thin parts are at least about two grid cells thick.
- Small parts that differ between model and picture, such as fingers, can receive a neighbour's colours. Several cameras then fit almost equally well, and a tiny change of the input may pick another one.
- Draco and meshopt compressed files must be decompressed first.
- Highlights and deep folds painted into the picture are only partly removed.

Licence: MIT. Third-party code: [THIRD_PARTY.md](THIRD_PARTY.md). Methods and papers: [docs/ALGORITHMS.md](docs/ALGORITHMS.md). [Türkçe özet](README.tr.md).
