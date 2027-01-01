// Cuts a product out of a photo with a plain background, such as a catalogue picture on white.
// No trained model: the background is measured along the border of the picture and followed inwards.
#pragma once
#include "image.hpp"
#include <string>
#include <vector>

namespace mk {

struct MaskOptions {
    double tolerance = 1; // above 1 takes more for background, below 1 less
    bool holes = true;    // background seen through the object becomes transparent too
    bool shadow = true;   // a soft shadow on the ground counts as background
};
struct MaskReport {
    double objectShare = 0;      // of the picture
    double backgroundNoise = 0;  // CIELAB distance of the background from its smooth model, median
    size_t holes = 0;            // places where the background shows through
    std::vector<std::string> warnings;
};

// Returns the picture with an alpha channel. Throws when the background is not plain.
Image cutOut(const Image& photo, const MaskOptions& opt, MaskReport* report = nullptr);

} // namespace mk
