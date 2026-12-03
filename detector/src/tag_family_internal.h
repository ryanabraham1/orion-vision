// Internal: tag family tables copied from upstream AprilTag (codes + bit layout).
#pragma once

#include <cstdint>
#include <vector>

#include "hyperion/detector.h"

namespace hyperion::detail {

struct FamilyInfo {
  int ncodes = 0;
  int nbits = 0;
  int width_at_border = 0;
  int total_width = 0;
  bool reversed_border = false;
  int min_hamming = 0;
  const char* name = "";
  std::vector<uint64_t> codes;
  std::vector<uint32_t> bit_x, bit_y;
};

/// Process-lifetime, read-only tables (thread-safe static initialisation).
const FamilyInfo& family_info(TagFamily family);

}  // namespace hyperion::detail
