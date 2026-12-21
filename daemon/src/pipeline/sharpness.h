// Image sharpness for focusing a lens by hand (GET /cameras/{id}/focus).
#pragma once

#include <cstdint>

namespace orion {

/// Edge energy of the middle half (width and height) of a gray image: the mean square of the
/// Laplacian after a 3x3 box blur (so sensor noise counts less), divided by the squared mean
/// brightness and scaled by 1000. Higher is sharper. Only comparable for the same scene.
double image_sharpness(const uint8_t* gray, int width, int height, int stride);

}  // namespace orion
