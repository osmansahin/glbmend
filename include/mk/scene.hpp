// Small scene renderer on top of the rasteriser: ground, soft key light with shadow,
// ambient occlusion, anti-aliasing, turntable frames and optional MP4 through ffmpeg.
#pragma once
#include "glb.hpp"
#include "render.hpp"
#include <string>

namespace mk {

struct SceneObject {
    std::vector<Model> parts; // one per material, see loadGlbParts
    V3 position{0, 0, 0}; // ground contact point: x, z in scene units (y lifts the object)
    float height = 1;     // final height in scene units
    float yaw = 0;        // degrees around the vertical axis
};

struct SceneOptions {
    int w = 1280, h = 720, supersample = 2;
    double seconds = 6, fps = 30;
    double startAzimuth = 270, sweep = 360;  // camera path in degrees
    double elevation = 10, elevationSwing = 5;
    double distance = 2.65, fov = 28;         // in units of the first object's height
    double targetHeight = 0.45;
    int bakeRays = 96;                       // rays per lighting sample
    int lightmap = 1024;                     // ground light map size
    bool rug = true;
    int still = -1;                          // render only this frame when >= 0
    std::string ffmpeg = "ffmpeg";
    int crf = 16;
};

struct SceneReport {
    int frames = 0;
    double bakeSeconds = 0, renderSeconds = 0;
    bool video = false;
};

// Writes frame_0000.png ... into `dir` and `dir`.mp4 next to it when ffmpeg runs.
SceneReport renderTurntable(std::vector<SceneObject> objects, const std::string& dir, const SceneOptions& opt);

} // namespace mk
