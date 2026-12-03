#include "check.h"
#include "hyperion/tag_family.h"
#include "scene_util.h"

using namespace hyperion;

int main() {
  CHECK(tag_count(TagFamily::Tag36h11) == 587);
  CHECK(tag_count(TagFamily::Tag16h5) == 30);
  CHECK(tag_count(TagFamily::Tag25h9) == 35);
  int g;
  std::vector<uint8_t> c;
  CHECK(tag_cells(TagFamily::Tag36h11, 0, g, c) && g == 8 && c.size() == 64);
  for (int i = 0; i < 8; ++i) {
    CHECK(c[i] == 0 && c[56 + i] == 0 && c[i * 8] == 0 && c[i * 8 + 7] == 0);  // black border
  }
  CHECK(!tag_cells(TagFamily::Tag36h11, 587, g, c) && c.empty());
  CHECK(!tag_cells(TagFamily::Tag36h11, -1, g, c));
  CHECK(tag_cells(TagFamily::Tag16h5, 3, g, c) && g == 6);
  CHECK(tag_cells(TagFamily::Tag25h9, 3, g, c) && g == 7);

  // Rendering with tag_cells upright must decode to the same id with the documented corner order
  // ([0] BL, [1] BR, [2] TR, [3] TL), for every family and both backends.
  for (auto fam : {TagFamily::Tag36h11, TagFamily::Tag16h5, TagFamily::Tag25h9}) {
    for (auto be : {DetectorBackend::Reference, DetectorBackend::Fast}) {
      DetectorConfig cfg;
      cfg.family = fam;
      cfg.backend = be;
      cfg.max_hamming = 0;
      Detector det(cfg);
      for (int id = 0; id < tag_count(fam); id += (fam == TagFamily::Tag36h11 ? 37 : 7)) {
        auto s = test::make_scene(400, 300, {{id, 200, 150, 120, 0, 0, 0, fam}});
        std::vector<Detection> out;
        det.detect(s.img.view(), out);
        CHECK_MSG(out.size() == 1 && out[0].id == id, "family %d id %d backend %s: %zu dets", (int)fam, id,
                  det.backend_name(), out.size());
        if (out.size() == 1) {
          for (int k = 0; k < 4; ++k) {
            CHECK_NEAR(out[0].corners[k][0], s.gt[0].corners[k][0], 0.3);
            CHECK_NEAR(out[0].corners[k][1], s.gt[0].corners[k][1], 0.3);
          }
          CHECK(out[0].corners[3][1] < out[0].corners[0][1]);  // TL above BL
          CHECK(out[0].corners[1][0] > out[0].corners[0][0]);  // BR right of BL
        }
      }
    }
  }
  TEST_MAIN_END();
}
