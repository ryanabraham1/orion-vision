#include "hyperion/tag_family.h"

#include "tag_family_internal.h"

extern "C" {
#include "apriltag.h"
#include "tag16h5.h"
#include "tag25h9.h"
#include "tag36h11.h"
}

namespace hyperion {
namespace detail {

namespace {
struct FamilyTables {
  FamilyInfo info[3];
  FamilyTables() {
    apriltag_family_t* fams[3] = {tag36h11_create(), tag16h5_create(), tag25h9_create()};
    for (int f = 0; f < 3; ++f) {
      apriltag_family_t* af = fams[f];
      FamilyInfo& fi = info[f];
      fi.ncodes = static_cast<int>(af->ncodes);
      fi.nbits = static_cast<int>(af->nbits);
      fi.width_at_border = af->width_at_border;
      fi.total_width = af->total_width;
      fi.reversed_border = af->reversed_border;
      fi.min_hamming = static_cast<int>(af->h);
      static const char* const kNames[3] = {"tag36h11", "tag16h5", "tag25h9"};  // = af->name
      fi.name = kNames[f];
      fi.codes.assign(af->codes, af->codes + af->ncodes);
      fi.bit_x.assign(af->bit_x, af->bit_x + af->nbits);
      fi.bit_y.assign(af->bit_y, af->bit_y + af->nbits);
    }
    tag36h11_destroy(fams[0]);
    tag16h5_destroy(fams[1]);
    tag25h9_destroy(fams[2]);
  }
};
}  // namespace

const FamilyInfo& family_info(TagFamily family) {
  static const FamilyTables tables;
  int idx = static_cast<int>(family);
  if (idx < 0 || idx > 2) idx = 0;
  return tables.info[idx];
}

}  // namespace detail

int tag_count(TagFamily family) { return detail::family_info(family).ncodes; }

const char* tag_family_name(TagFamily family) { return detail::family_info(family).name; }

bool tag_cells(TagFamily family, int id, int& grid_size, std::vector<uint8_t>& cells) {
  const detail::FamilyInfo& fi = detail::family_info(family);
  cells.clear();
  grid_size = 0;
  if (id < 0 || id >= fi.ncodes) return false;
  const int g = fi.width_at_border;
  grid_size = g;
  // Border ring is black for normal-border families; interior is filled from the code bits.
  cells.assign(static_cast<size_t>(g) * g, fi.reversed_border ? 1 : 0);
  const uint64_t code = fi.codes[id];
  for (int i = 0; i < fi.nbits; ++i) {
    const bool white = (code >> (fi.nbits - i - 1)) & 1u;
    const int bx = static_cast<int>(fi.bit_x[i]);
    const int by = static_cast<int>(fi.bit_y[i]);
    if (bx < 0 || by < 0 || bx >= g || by >= g) continue;
    cells[static_cast<size_t>(by) * g + bx] = white ? 1 : 0;
  }
  return true;
}

}  // namespace hyperion
