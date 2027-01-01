# glbmend

Turns the raw output of image-to-3D models into a clean, textured GLB on the CPU, with permissively licensed code only.

Models of the TRELLIS family produce very good shapes, but the raw meshes have pinholes, loose flakes, a hidden inner wall and washed out colours. The usual last step relies on GPU libraries whose licences exclude commercial use. This project replaces that step:

- **Repair**: one closed, manifold surface. Fingers and folds stay on the original surface.
- **Camera fit**: finds the perspective camera of the reference picture.
- **Colour**: projects one or more pictures, uses them for both halves of a symmetric object, completes the rest material by material.
- **Hard surfaces** (optional): wavy faces of technical objects go back onto planes, cylinders, cones and balls, with sharp edges.
- **Bake**: fewer triangles, UVs, base colour, normal map, occlusion/roughness/metallic.
- **Scene**: a small renderer with soft shadow and ambient occlusion, PNG frames and MP4.
- **Rasteriser**: usable on its own (`mk/raster.hpp`): triangle, barycentrics and depth per pixel. Not differentiable.

Files that are good already have their own way: `tools/step2glb.py` turns STEP files into GLB, and `glbmend parts` makes an assembly light without losing its part names. See [From CAD files](#from-cad-files).

No GPU, no Python and no external libraries are needed to build or run the tool. Only the STEP converter needs Python.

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

C++20 compiler and CMake 3.20 or newer. Built and tested on Linux, Windows and macOS with every push.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
```

## Use

```
glbmend finish raw.glb out/name --ref front.png --mirror --lod 150000,2048 --lod 20000,1024
```

`--ref file[,azimuth[,elevation[,weight]]]` may be repeated for side and back views. Without an azimuth the tool searches for the side of the model that the picture shows, without an elevation also for the height it was taken from (up to 75 degrees above, `auto` skips a value); when a picture fits badly it says so, and when a second direction fits almost as well it names that one. The picture needs an alpha channel that masks the object; a photo with its background is refused, and `glbmend cutout` can remove a plain one. A weight sets the share of a view where several views see the same spot; 0 only finds its camera and ignores its colours. A given azimuth is approximate: 270 is the glTF front (+Z), 0 the +X side, 90 the back. Give it for objects that look alike from the front and the back. If the colours still land in the wrong place, give the elevation as well and narrow the search, for example `--ref jug.png,270,15 --elevation-tolerance 2`.

![Half a melon: the picture, the result without an angle with seeds painted on the rind, and the correct result with the elevation given](docs/images/angle.jpg)

This melon shows why the height matters. Its outline is almost the same from above and from below. An earlier version looked from below and painted the seeds on the rind, and because the outlines agreed (IoU 0.99) it had nothing to warn about; the elevation had to be given by hand. The tool now looks from high above as well when the first fit is not clearly good, and finds this one alone. It still prints a note when it ends up looking at an object from below.

| Command | Purpose |
|---|---|
| `finish in.glb prefix` | whole pipeline, writes one file such as `prefix-150k.glb` for every `--lod triangles,texture` (`150000` and `150k` mean the same) and `prefix-report.json`; levels with equal triangle counts are named `prefix-20k-2048.glb` |
| `repair in.glb out.glb` | only the surface; `--res 512 --hole 0.02 --flake 0.0085`; use `--hole 0` for openwork, wicker and foliage (gaps of about two grid cells are closed even then) |
| `align model.glb ref.png` | only the camera; `--overlay file.png` shows the fit |
| `color clean.glb out.glb` | vertex colours, for inspection |
| `scene model.glb folder` | turntable; `--add other.glb,x,z,height,yaw` |
| `cutout photo.jpg picture.png` | removes a plain background and its soft shadow from a product photo; `--no-holes` keeps what shows through openings |
| `parts in.glb out.glb` | makes an assembly lighter and keeps parts, names, materials and animations, see [From CAD files](#from-cad-files) |
| `panel model.glb out.png` | contact sheet of several views |
| `info file.glb` | topology report |
| `compare-geometry a.glb b.glb` | tells whether two files hold exactly the same triangles |
| `fidelity in.glb` | names what the pipeline would lose from a file: several materials, animations, skeletons and so on; `--fidelity-guard` on `repair`, `color` and `finish` stops with exit code 3 in that case |
| `raw-topology in.glb` | topology of every part as it is in the file, without welding |

Useful options of `finish`: `--mirror` uses the picture for the other half of a symmetric object as well (it is ignored when the shape or the fit says no; leave it out when there is lettering), `--hole 0` for objects that are meant to have holes, `--delight 0..1`, `--detail 0..1`, `--roughness`, `--metallic`, `--material r,g,b,roughness,metallic` (repeatable; each entry applies to the one material with the closest colour), `--threads n`.

- `--height 1.52` gives the finished model that height in metres, `--face-front` turns the side that the first picture shows to the front (+Z). Either one also puts the middle of the base at the origin.
- When a colour spreads to a hidden part where it does not belong, paint it dark in a copy of the picture and pass that as `--spread-mask mask.png`. The dark places keep their colour where the picture shows them and are not used for anything unseen; white or transparent places work as usual. The first mask belongs to the first `--ref` and so on, `none` leaves one out.
- To try several cameras or materials without repeating the repair, keep its result: `glbmend repair raw.glb clean.glb`, then `glbmend align clean.glb front.png --overlay check.png` as often as needed, then `glbmend finish raw.glb out/name --clean clean.glb --ref front.png,auto,35`.
- `--hard-surface 0.3` is for machine parts, housings and other technical objects: flat, round and conical faces are found and the surface moves onto them, by up to 0.3 % of the longest side, and edges get sharp shading. Leave it out for anything hand made, woven or organic. `--hard-edges 40` alone only changes the shading.
- Two to four pictures beat one. In a test with a known coloured object, 6.2 % of the visible surface had a wrong hue with one picture, 3.3 % with `--mirror`, 2.8 % with two pictures and 1.9 % with four.
- For scripts: the exit code is 0 when everything was written and 1 after an error. With `--strict` it is 3 when all files were written but something looks wrong: a picture that does not match, or a surface that is not closed. `prefix-report.json` lists the same `warnings` and `notes`; a value that was not measured is `null`.
- An output never replaces one of the inputs, and an older output stays as it was until the new file is complete.

From C or other languages use `mk/capi.h`. `python/` holds a small ctypes package that takes and returns NumPy arrays; see `python/examples/finish_arrays.py`. The arrays of a finished model may be edited before `save`.

## From CAD files

If the product exists as a STEP file, no picture and no image-to-3D model is needed: the shape is exact.

```
pip install cadquery-ocp
python tools/step2glb.py product.step product.glb
glbmend parts product.glb product-web.glb --max-error 0.05 --look "screw*=steel" --look "housing*=powder-coat,#c8102e"
```

`step2glb.py` reads single parts and assemblies with their names and colours, writes exact normals, and measures how far its triangles are from the real surface; where the tolerance (`--tolerance`, in millimetres) was missed it makes finer triangles. `--strict` makes that and every other warning an exit code for scripts.

`parts` joins what has the same material, removes triangles as long as the measured deviation stays under `--max-error` percent of the longest side, and keeps names, the tree, animations and extra data. `--look "name*=look[,#rrggbb]"` gives parts a material: chrome, steel, cast-iron, aluminium, brass, bronze, copper, rubber, paint, powder-coat or plastic. `--drop-hidden` removes parts that cannot be seen from outside.

Tried with 42 STEP files from different programs: all were converted. Two stayed slightly above the tolerance that was asked for, and the tool said so.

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
- Weak spots worth knowing: the shirt of the man turns into trousers too high at the back, some leaf tips take the colour of the pot, the heel of the boot is partly brown behind, the trousers of the sitting figure have a ragged border at the side and show as a thin strip under the back of the tunic (a `--spread-mask` over the trousers removes it), and the backs of the lantern and the basket carry a made up pattern.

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
- Weak spots: the back of the bust keeps the facets of the raw model, and a narrow pale strip runs below the rim of the melon behind. The pictures on this page come from an earlier version. Since then the back of the skull lost its flat colour and its visible border, the rind goes on behind, and the belly of the cauldron is no longer almost black there.
- Two more objects did not make it. A hand reaching down came out of the image-to-3D model as a small standing person. The tool cannot repair a wrong shape: try another seed, or turn the picture. Turned by 90 degrees, the hand came out as a hand. A slab of cheese came as a thin shell without a bottom, and the repair of that time tore holes into walls that thin. That is fixed now; the missing bottom is not ours to invent. The tool warned both times that the picture did not match the model.

## Limits

- Unseen sides are a plausible guess. Add a back view when it matters.
- A good fit of the outlines does not prove the right side. Objects that look alike from two directions need the azimuth or the elevation from you.
- Holes wider than `--hole` that lead into a cavity stay open; a vessel keeps its mouth.
- Two walls that are less than about a grid cell apart grow together. A higher `--res` moves that limit.
- A file with several materials becomes one mesh, and skeletons, animations and morph targets are not kept. The tool names what it leaves out.
- Openings narrower than twice `--hole` count as damage. The tool prints a note when closing them made much of the surface.
- Small parts that differ between model and picture, such as fingers, can receive a neighbour's colours. Several cameras then fit almost equally well, and a tiny change of the input may pick another one.
- `--hard-surface` knows planes, cylinders, cones and balls. Fillets, bent sheets and freeform faces stay as they are, and a face of less than about 0.1 % of the surface is not looked for.
- `cutout` needs a plain background that differs from the object. It was tested with made up photos only.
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
