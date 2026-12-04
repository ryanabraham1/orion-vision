// Map-guided detection, daemon half: robot pose buffer and tag-hint projection.
#include "doctest.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <vector>

#include "camera/synthetic_scene.h"
#include "nt/orion_nt.h"
#include "orion/detector.h"
#include "pose/field_layout.h"
#include "pose/pose_solver.h"
#include "pose/tag_hints.h"

using namespace orion;

namespace {

const FieldLayout& layout2026() {
  static FieldLayout l = [] {
    FieldLayoutStore st("/nonexistent-orion-test-dir");
    st.load();
    auto o = st.get(FieldLayoutStore::kDefault);
    REQUIRE(o.has_value());
    return *o;
  }();
  return l;
}

/// One tag at the field origin, face towards +x, centre 1 m up.
FieldLayout one_tag_layout() {
  FieldLayout L;
  L.length_m = 16;
  L.width_m = 8;
  L.tags.push_back(FieldTag{1, Pose3{Mat3{}, {0, 0, 1.0}}, Quat{}});
  L.index[1] = 0;
  return L;
}

CameraModel pinhole() { return CameraModel::from({1000, 0, 800, 0, 1000, 600, 0, 0, 1}, {}, 1600, 1200); }

}  // namespace

TEST_CASE("PoseBuffer: interpolation, yaw unwrap, velocity extrapolation, gaps, staleness") {
  PoseBuffer b;
  CHECK_FALSE(b.at(0).has_value());
  b.add(1'000'000, {1.0, 2.0, 3.1, 1.0, 0.0, 0.5});
  b.add(1'100'000, {1.2, 2.0, -3.1, 1.0, 0.0, 0.5});   // yaw crossed +-pi
  auto p = b.at(1'050'000);
  REQUIRE(p);
  CHECK(p->x == doctest::Approx(1.1));
  CHECK(std::fabs(std::fabs(p->yaw) - M_PI) < 1e-9);   // midway across the wrap, not 0
  // Extrapolation with the newest velocity, at most 50 ms.
  p = b.at(1'140'000);
  REQUIRE(p);
  CHECK(p->x == doctest::Approx(1.2 + 1.0 * 0.04));
  CHECK(p->yaw == doctest::Approx(wrap_angle(-3.1 + 0.5 * 0.04)));
  CHECK_FALSE(b.at(1'151'000).has_value());
  // Out-of-order samples are dropped.
  b.add(1'050'000, {9, 9, 0, 0, 0, 0});
  CHECK(b.size() == 2);
  // Before the oldest sample: nothing.
  CHECK_FALSE(b.at(999'999).has_value());
  // A gap > 200 ms between samples: no interpolation across it.
  b.add(1'400'000, {2.0, 2.0, 0.0, 0, 0, 0});
  CHECK_FALSE(b.at(1'250'000).has_value());
  CHECK(b.at(1'400'000).has_value());
  // More than 1 s older than the newest sample: nothing.
  b.add(2'150'000, {2.0, 2.0, 0.0, 0, 0, 0});
  CHECK_FALSE(b.at(1'100'000).has_value());
  b.clear();
  CHECK(b.size() == 0);
  CHECK_FALSE(b.at(2'150'000).has_value());
}

TEST_CASE("hints: hand-computed pinhole case, and the hint corners solve back to the camera pose") {
  FieldLayout L = one_tag_layout();
  CameraModel cam = pinhole();
  TagHintProjector pr;
  pr.configure(&cam, &L, 0.2);
  // WPILib camera 2 m in front of the tag, at its height, looking at it (yaw pi).
  const Pose3 field_T_cam{rot_z(M_PI), {2.0, 0.0, 1.0}};
  HintParams hp;
  TagHint h[4];
  HintStats st;
  REQUIRE(pr.project(field_T_cam, hp, nullptr, 0, h, 4, &st) == 1);
  CHECK(h[0].id == 1);
  // By hand: a tag point (0, y, 1 + z) is at x_cv = y, y_cv = -z, depth 2 -> u = 800 + 500 y,
  // v = 600 - 500 z, i.e. the corners are {750, 850} x {550, 650}.
  std::set<std::pair<int, int>> want = {{750, 550}, {850, 550}, {850, 650}, {750, 650}}, got;
  for (auto& c : h[0].corners) {
    CHECK(std::fabs(c[0] - std::round(c[0])) < 1e-9);
    CHECK(std::fabs(c[1] - std::round(c[1])) < 1e-9);
    got.insert({int(std::lround(c[0])), int(std::lround(c[1]))});
  }
  CHECK(got == want);
  // Uncertainty: f * sqrt((0.1 / 2)^2 + 0.026^2).
  CHECK(h[0].uncertainty_px == doctest::Approx(1000 * std::hypot(0.05, 0.026)).epsilon(1e-5));
  // Corner ORDER matches Detection::corners: the pose solver recovers the camera from them.
  PoseSolver s;
  PoseOptions o;
  o.tag_size_m = 0.2;
  o.heading = PoseOptions::Heading::Off;
  o.max_ambiguity = 1.0;
  s.configure(&cam, &L, Pose3{}, o);
  TagIn t;
  t.id = 1;
  std::memcpy(t.corners, h[0].corners, sizeof t.corners);
  TagOut out;
  RobotPoseOut r;
  s.solve(&t, 1, std::nullopt, &out, r);
  REQUIRE(out.solved);
  CHECK(out.err_best_px < 1e-6);
  CHECK((r.field_robot.t - field_T_cam.t).norm() < 1e-6);
  CHECK(rotation_angle_between(r.field_robot.R, field_T_cam.R) < 1e-6);
}

TEST_CASE("hints: rejection rules (behind, facing away, outside, too small, allowed ids, distortion)") {
  FieldLayout L = one_tag_layout();
  CameraModel cam = pinhole();
  TagHintProjector pr;
  pr.configure(&cam, &L, 0.2);
  HintParams hp;
  TagHint h[4];
  HintStats st;
  // Tag behind the camera (camera in front of the tag, looking away from it).
  CHECK(pr.project(Pose3{rot_z(0), {2.0, 0, 1.0}}, hp, nullptr, 0, h, 4, &st) == 0);
  CHECK(st.behind == 1);
  // Camera behind the tag's face, looking at its back.
  CHECK(pr.project(Pose3{rot_z(0), {-2.0, 0, 1.0}}, hp, nullptr, 0, h, 4, &st) == 0);
  CHECK(st.facing_away == 1);
  // Grazing view (88 deg off the normal): rejected by the incidence limit (85 deg).
  {
    const double a = deg2rad(88);
    Vec3 pos{2 * std::cos(a), 2 * std::sin(a), 1.0};
    CHECK(pr.project(Pose3{rot_z(std::atan2(-pos.y, -pos.x)), pos}, hp, nullptr, 0, h, 4, &st) == 0);
    CHECK(st.facing_away == 1);
  }
  // In front, but to the side of the view (centre at u = 1700, inside the trusted radius): with no
  // margin it is outside; with the default 15 % margin it is hinted (about to enter the view).
  {
    HintParams nomargin;
    nomargin.margin_frac = 0;
    CHECK(pr.project(Pose3{rot_z(M_PI + std::atan(0.9)), {2.0, 0, 1.0}}, nomargin, nullptr, 0, h, 4, &st) == 0);
    CHECK(st.outside == 1);
  }
  // Far beyond the calibrated field of view (60 deg off axis): not trusted, no hint.
  CHECK(pr.project(Pose3{rot_z(M_PI + deg2rad(60)), {2.0, 0, 1.0}}, hp, nullptr, 0, h, 4, &st) == 0);
  CHECK(st.distortion == 1);
  // Just outside the image but within the 15 % margin: hinted (about to enter the view).
  {
    // u_centre = 800 + 1000 * tan(yaw offset); tag half-width 50 px. Put the centre at u = 1700.
    const double off = std::atan(0.9);
    REQUIRE(pr.project(Pose3{rot_z(M_PI - off), {2.0, 0, 1.0}}, hp, nullptr, 0, h, 4, &st) == 1);
    double x0 = 1e9, x1 = -1e9;
    for (auto& c : h[0].corners) x0 = std::min(x0, c[0]), x1 = std::max(x1, c[0]);
    CHECK((x0 > 1600 || x1 < 0));   // entirely outside the image
  }
  // Too small: 60 m away the 0.2 m tag is ~3 px.
  CHECK(pr.project(Pose3{rot_z(M_PI), {60.0, 0, 1.0}}, hp, nullptr, 0, h, 4, &st) == 0);
  CHECK(st.too_small == 1);
  // Allowed-id filter.
  const int other[] = {5, 7};
  CHECK(pr.project(Pose3{rot_z(M_PI), {2.0, 0, 1.0}}, hp, other, 2, h, 4, &st) == 0);
  CHECK(st.considered == 0);
  const int mine[] = {1};
  CHECK(pr.project(Pose3{rot_z(M_PI), {2.0, 0, 1.0}}, hp, mine, 1, h, 4, &st) == 1);
  // Uncertainty clamps.
  hp.pos_sigma_m = 100;
  REQUIRE(pr.project(Pose3{rot_z(M_PI), {2.0, 0, 1.0}}, hp, nullptr, 0, h, 4) == 1);
  CHECK(h[0].uncertainty_px == 200.0f);
  hp.pos_sigma_m = 0;
  hp.yaw_sigma_rad = 0;
  REQUIRE(pr.project(Pose3{rot_z(M_PI), {2.0, 0, 1.0}}, hp, nullptr, 0, h, 4) == 1);
  CHECK(h[0].uncertainty_px == 4.0f);
  // Distortion guard: a model whose high-order term folds back just outside the image. A tag
  // there must not be hinted at a wrapped-around (in-image) position.
  CameraModel wild = CameraModel::from({1000, 0, 800, 0, 1000, 600, 0, 0, 1}, {0.0, 0.0, 0, 0, -0.9}, 1600, 1200);
  TagHintProjector pw;
  pw.configure(&wild, &L, 0.2);
  int rejected = 0, hinted_inside_bad = 0;
  for (double deg = 0; deg < 75; deg += 2.5) {
    const double off = deg2rad(deg);
    HintParams q;
    int k = pw.project(Pose3{rot_z(M_PI - off), {2.0, 0, 1.0}}, q, nullptr, 0, h, 4, &st);
    rejected += st.distortion;
    if (k == 1) {
      // A hinted corner must be where the model really maps it (round trip).
      for (auto& c : h[0].corners) {
        double x, y, u, v;
        wild.undistort_normalized(c[0], c[1], x, y);
        wild.distort_project(x, y, u, v);
        if (std::hypot(u - c[0], v - c[1]) > 0.01) ++hinted_inside_bad;
      }
    }
  }
  CHECK(rejected > 0);
  CHECK(hinted_inside_bad == 0);
}

TEST_CASE("hints: projected corners match the rendered synthetic scene (ground truth)") {
  const int W = 1600, H = 1200;
  CameraModel cam = synthetic_camera_model(W, H);
  SceneParams sp;
  sp.frames = 120;
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  std::vector<uint8_t> bg = make_background(W, H, 1), img;
  TagHintProjector pr;
  pr.configure(&cam, &layout2026(), sp.tag_size_m);
  Detector det;
  std::vector<Detection> d;
  int matched = 0, unmatched_det = 0;
  double worst = 0;
  for (int k = 0; k < 120; k += 20) {
    Pose3 robot = synthetic_robot_pose(sp, k);
    render_scene(sp, cam, layout2026(), robot * r2c, k, img, bg);
    det.detect(ImageU8{img.data(), W, H, W}, d);
    TagHint h[64];
    HintParams hp;
    int n = pr.project(robot * r2c, hp, nullptr, 0, h, 64);
    for (const auto& x : d) {
      const TagHint* hh = nullptr;
      for (int i = 0; i < n; ++i)
        if (h[i].id == x.id) hh = &h[i];
      if (!hh) {
        ++unmatched_det;
        HintStats st;
        pr.project(robot * r2c, hp, &x.id, 1, h, 64, &st);
        const double side = std::hypot(x.corners[1][0] - x.corners[0][0], x.corners[1][1] - x.corners[0][1]);
        MESSAGE("unhinted detection id " << x.id << " frame " << k << " side " << side << " px: behind " << st.behind
                                         << " away " << st.facing_away << " outside " << st.outside << " small "
                                         << st.too_small << " distortion " << st.distortion);
        continue;
      }
      ++matched;
      for (int c = 0; c < 4; ++c)
        worst = std::max(worst, std::hypot(hh->corners[c][0] - x.corners[c][0], hh->corners[c][1] - x.corners[c][1]));
    }
  }
  MESSAGE("synthetic scene: " << matched << " detections matched a hint, " << unmatched_det
                              << " without one; worst corner |hint - detection| " << worst << " px");
  CHECK(matched >= 10);
  CHECK(unmatched_det == 0);
  CHECK(worst < 1.5);
}

TEST_CASE("hints: generation time for the 2026 field (report)") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  TagHintProjector pr;
  const auto t_cfg = std::chrono::steady_clock::now();
  pr.configure(&cam, &layout2026(), 0.1651);
  const double cfg_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_cfg).count();
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  SceneParams sp;
  sp.frames = 200;
  sp.scene = "sweep";
  TagHint h[128];
  std::vector<double> us;
  int total = 0;
  for (int rep = 0; rep < 20; ++rep)
    for (int k = 0; k < 200; ++k) {
      Pose3 robot = synthetic_robot_pose(sp, k);
      auto t0 = std::chrono::steady_clock::now();
      total += pr.project(robot * r2c, HintParams{}, nullptr, 0, h, 128);
      us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
  std::sort(us.begin(), us.end());
  MESSAGE("hint generation, " << layout2026().tags.size() << " tags in layout: median " << us[us.size() / 2]
                              << " us, p99 " << us[us.size() * 99 / 100] << " us, max " << us.back()
                              << " us; mean hints/frame " << double(total) / double(us.size()) << "; configure "
                              << cfg_us << " us");
  CHECK(us[us.size() / 2] < 50.0);
}
