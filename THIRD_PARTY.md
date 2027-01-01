# Third-party code

Everything below is compiled into the library. Licence texts sit next to the sources. Licences and file headers were read at the pinned commit.

| Component | Pinned commit | Files used | Licence | Used for |
|---|---|---|---|---|
| [cgltf](https://github.com/jkuhlmann/cgltf) | `85cd62382dfea638278962690cf515023f33ed00` | `cgltf.h` | MIT; embeds jsmn (MIT) | reading glTF |
| [stb](https://github.com/nothings/stb) | `21866938dc8288aec83f31bb02e655a0d3847cd7` | `stb_image.h`, `stb_image_write.h` | MIT or public domain | reading and writing pictures |
| [xatlas](https://github.com/jpcy/xatlas) | `f700c7790aaa030e794b52ba7791a05c085faf0c` | `xatlas.cpp`, `xatlas.h` | MIT; embeds thekla_atlas (MIT, with an NVIDIA copyright notice from 2006 under the same MIT terms), Fast-BVH (MIT) and OpenNL (BSD-3-Clause) | UV charts and packing |
| [meshoptimizer](https://github.com/zeux/meshoptimizer) | `67a14bf4845963b35b67f857234ab3baf62260d9` (1.3) | `meshoptimizer.h`, `simplifier.cpp`, `allocator.cpp`, `vcacheoptimizer.cpp`, `vfetchoptimizer.cpp`, `indexgenerator.cpp` | MIT | triangle count reduction |

Local change: in `xatlas.cpp` the number of worker threads is read from the macro `XA_THREAD_COUNT` (default unchanged). The place is marked `LOCAL MODIFICATION`.

Optional, not linked and not distributed:

- `ffmpeg` is started as a separate program to write MP4 files if it is installed. Its own licence applies (LGPL or GPL depending on the build).
- `tools/step2glb.py` uses Open CASCADE through `cadquery-ocp` (Apache-2.0), which the user installs. Open CASCADE itself is LGPL-2.1 with an exception. The script is a program of its own; the library and the command line tool neither contain nor need it.
- The Python package needs NumPy (BSD-3-Clause) at run time.

Not used in any form: nvdiffrast, nvdiffrec, cuBVH, diso, Hunyuan components, Gaussian splatting code under research licences, SMPL-type body models, GPL or LGPL code inside the library or the command line tool.
