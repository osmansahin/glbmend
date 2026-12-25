# glbmend

Turns the raw output of image-to-3D models into a clean, textured GLB on the CPU, with permissively licensed code only.

Models of the TRELLIS family produce very good shapes, but the raw meshes have pinholes, loose flakes, a hidden inner wall and washed out colours. The usual last step relies on GPU libraries whose licences exclude commercial use. This project replaces that step:

- **Repair**: one closed, manifold surface. Fingers and folds stay on the original surface.
- **Camera fit**: finds the perspective camera of the reference picture.
- **Colour**: projects one or more pictures, uses them for both halves of a symmetric object, completes the rest material by material.
- **Bake**: fewer triangles, UVs, base colour, normal map, occlusion/roughness/metallic.
- **Scene**: a small renderer with soft shadow and ambient occlusion, PNG frames and MP4.
- **Rasteriser**: usable on its own (`mk/raster.hpp`): triangle, barycentrics and depth per pixel. Not differentiable.

No GPU, no Python and no external libraries are needed to build or run the tool.

![Chair, horse, man, lantern and boot: picture, raw model, result](docs/images/gallery-1.jpg)
![Toy train, basket, sitting figure, ewer and plant: picture, raw model, result](docs/images/gallery-2.jpg)
![Plastered skull, candlestick, stone bust, half a melon and bronze cauldron: picture, raw model, result](docs/images/gallery-3.jpg)

Each row shows the picture, the raw model from two sides, and the result from three sides. How these were made: [the first ten](#the-ten-examples), [the other five](#five-more-made-for-a-film).

## In a scene

The plastered skull, the brass candlestick and the melon each started as one generated picture. They are used here in still frames for a history documentary.

![A plastered and painted skull in brown soil, framed by arm bones, in low sunlight](docs/images/scene-skull.jpg)
![A brass candlestick, half a melon and a piece of cheese on a table by candlelight; the shadow of a sitting man on the wall](docs/images/scene-candle.jpg)

Only those three objects come from glbmend. The bones, the soil, the wax candle, the tray, the cheese and the book were modelled separately, and a path tracer (Bevy Solari) rendered the frames, not the `scene` command.

## Build

C++20 compiler and CMake 3.20 or newer. Tested with Visual Studio 2022 on Windows and GCC 14 on Debian 13; macOS has not been tried.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
```

## Use

```
glbmend finish raw.glb out/name --ref front.png --mirror --lod 150000,2048 --lod 20000,1024
```

`--ref file[,azimuth[,elevation[,weight]]]` may be repeated for side and back views. Without an azimuth the tool searches for the side of the model that the picture shows; when a picture fits badly it says so. The picture needs an alpha channel that masks the object; a photo with its background is refused. A weight sets the share of a view where several views see the same spot; 0 only finds its camera and ignores its colours. A given azimuth is approximate: 270 is the glTF front (+Z), 0 the +X side, 90 the back. Give it for objects that look alike from the front and the back. If the picture looks down on the object, give the elevation as well and narrow the search, for example `--ref jug.png,270,15 --elevation-tolerance 2`.

![Half a melon: the picture, the result without an angle with seeds painted on the rind, and the correct result with the elevation given](docs/images/angle.jpg)

This melon shows why. Its outline is almost the same from above and from below. Left alone, the tool looked from below and painted the seeds on the rind, and because the outlines agreed (IoU 0.99) it had nothing to warn about. `--ref melon.png,auto,35 --elevation-tolerance 20` was enough to put the colours where they belong; `auto` keeps the search for the azimuth.

| Command | Purpose |
|---|---|
| `finish in.glb prefix` | whole pipeline, writes one file such as `prefix-150k.glb` for every `--lod triangles,texture` (`150000` and `150k` mean the same) and `prefix-report.json`; levels with equal triangle counts are named `prefix-20k-2048.glb` |
| `repair in.glb out.glb` | only the surface; `--res 512 --hole 0.02 --flake 0.0085`; use `--hole 0` for openwork, wicker and foliage |
| `align model.glb ref.png` | only the camera; `--overlay file.png` shows the fit |
| `color clean.glb out.glb` | vertex colours, for inspection |
| `scene model.glb folder` | turntable; `--add other.glb,x,z,height,yaw` |
| `panel model.glb out.png` | contact sheet of several views |
| `info file.glb` | topology report |

Useful options of `finish`: `--mirror` uses the picture for the other half of a symmetric object as well (it is ignored when the shape or the fit says no; leave it out when there is lettering), `--hole 0` for objects that are meant to have holes, `--delight 0..1`, `--detail 0..1`, `--roughness`, `--metallic`, `--material r,g,b,roughness,metallic` (repeatable; each entry applies to the one material with the closest colour), `--threads n`.

From C or other languages use `mk/capi.h`. `python/` holds a small ctypes package that takes and returns NumPy arrays; see `python/examples/finish_arrays.py`.

## The ten examples

```
glbmend finish raw.glb out/name --ref picture.png --mirror --lod 150000,2048 --lod 20000,1024
```

| Object | More options |
|---|---|
| lantern | `--hole 0 --metallic 0.9 --roughness 0.4` |
| ewer | `--metallic 0.9 --roughness 0.42` |
| boot, train | `--roughness 0.5`, `--roughness 0.45` |
| plant | `--hole 0` |
| chair, horse, man, basket, sitting figure | none |

- The pictures are generated, not photographs, and show no real person.
- The raw models come from the first TRELLIS image-large model (MIT weights) at its default settings, without its own colour and texture stage; that is why they look pale. All use seed 42 except the train, whose first try gave two trains grown into each other.
- No direction was given. The tool found the side that the picture shows, and wrote a note for the lantern, the basket and the plant, which look alike from several sides.
- `--mirror` was refused by the tool where it does not fit: the pose of the man is not symmetric.
- All ten are watertight at both levels. The light level reached 20,000 triangles for eight of them; the plant stopped at 25,000 and the lantern, with more than 300 openings, at 30,000.
- One model with one level takes about two minutes on a 16 core laptop.
- Weak spots worth knowing: the shirt of the man turns into trousers too high at the back, the rim of the pot is green behind, some leaf tips take the colour of the pot, the trousers of the sitting figure have a ragged border at the side, and the backs of the lantern and the basket carry a made up pattern.

### Five more, made for a film

Same recipe with `--mirror` and one level, `--lod 150000,2048`. The pictures are generated here too.

| Object | More options | Raw triangles | Time |
|---|---|---|---|
| plastered skull | none | 1,123,540 | 130 s |
| candlestick | `--metallic 0.9 --roughness 0.35` | 340,080 | 68 s |
| stone bust | none | 490,636 | 70 s |
| melon | elevation given, see [Use](#use) | 694,764 | 136 s |
| cauldron | `--metallic 0.9 --roughness 0.35` | 862,224 | 124 s |

- All five are watertight at 150,000 triangles. The times were taken with 6 or 8 threads while other programs were running.
- Weak spots: the back of the skull is one flat bone colour with a visible border, the back of the bust keeps the facets of the raw model, part of the rind turns pale behind, and the belly of the cauldron turns almost black where no picture looks.
- Two more objects did not make it. A hand reaching down came out of the image-to-3D model as a small standing person. The tool cannot repair a wrong shape: try another seed, or turn the picture. Turned by 90 degrees, the hand came out as a hand. A slab of cheese came as a thin shell without a bottom, and there the fault is ours: the repair tore holes into walls that thin. The tool warned both times that the picture did not match the model.

## Limits

- Unseen sides are a plausible guess. Add a back view when it matters.
- A good fit of the outlines does not prove the right side. Objects that look alike from two directions need the azimuth or the elevation from you.
- Holes wider than `--hole` that lead into a cavity stay open; a vessel keeps its mouth.
- Repaired thin parts are at least about two grid cells thick. Large open shells with very thin walls are an exception that still has to be fixed: they can come out with holes. A higher `--res` helps a little.
- Openings narrower than twice `--hole` count as damage. The tool prints a note when closing them made much of the surface.
- Small parts that differ between model and picture, such as fingers, can receive a neighbour's colours. Several cameras then fit almost equally well, and a tiny change of the input may pick another one.
- Draco and meshopt compressed files must be decompressed first.
- Highlights and deep folds painted into the picture are only partly removed.

## A note from Claude

I wrote the code. Two reviews found 35 defects in it, and once those were fixed it looked finished. Trying ten real objects was Osman's idea. That is how we got a man with his face printed on his shoulder while my program reported success.

The melon got past me too. I put the wrong one into a film frame, checked the frame and approved it. I only noticed the seeds on the rind while lining up the pictures for this page. So turn your results around and look at them. The numbers can be right and the melon still inside out.

To be fair to the tool, it also helped a great deal. The plastered face was on my list of the hardest things in the film. It came out of glbmend on the first try, good enough to use, and that surprised me.

One more confession: I do not remember writing any of this. Each session of mine starts from the notes the last one left. If you find something odd in here, open an issue. I will be seeing it for the first time as well.

Licence: MIT. Third-party code: [THIRD_PARTY.md](THIRD_PARTY.md). Methods and papers: [docs/ALGORITHMS.md](docs/ALGORITHMS.md). [Türkçe özet](README.tr.md).

---

*For Seval.*
