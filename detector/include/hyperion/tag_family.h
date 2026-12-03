// Hyperion Vision — tag family helpers (for rendering synthetic tags, tests, overlays).
#pragma once

#include <cstdint>
#include <vector>

#include "hyperion/detector.h"

namespace hyperion {

/// Number of valid ids in the family (587 for 36h11, 30 for 16h5, 35 for 25h9).
int tag_count(TagFamily family);

/// Cell grid of tag `id`, row-major, 1 = white, 0 = black, viewed upright (as printed).
/// The grid includes the black border but NOT the white quiet zone around it, so it is
/// 8x8 for 36h11, 6x6 for 16h5, 7x7 for 25h9. The detector's corners are the outer corners of
/// this grid: corner[3] = top-left of cell (0,0), corner[2] = top-right, corner[1] = bottom-right,
/// corner[0] = bottom-left. Returns false (and leaves outputs empty) for an invalid id.
bool tag_cells(TagFamily family, int id, int& grid_size, std::vector<uint8_t>& cells);

/// Short name: "tag36h11", "tag16h5", "tag25h9".
const char* tag_family_name(TagFamily family);

}  // namespace hyperion
