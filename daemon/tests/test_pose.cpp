#include "doctest.h"

#include <cmath>
#include <random>

#include "camera/synthetic_scene.h"
#include "hyperion/detector.h"
#include "nt/obs_packet.h"
#include "pose/field_layout.h"
#include "pose/pose_solver.h"

using namespace hyperion;

namespace {

const FieldLayout& layout2026() {
  static FieldLayout l = [] {
    FieldLayoutStore st("/nonexistent-hyperion-test-dir");
    st.load();
    auto o = st.get(FieldLayoutStore::kDefault);
    REQUIRE(o.has_value());
    return *o;
  }();
  return l;
}

int detect_tags(const std::vector<uint8_t>& img, int w, int h, std::vector<TagIn>& out) {
  static Detector det;
  std::vector<Detection> d;
  det.detect(ImageU8{img.data(), w, h, w}, d);
  out.clear();
  for (const auto& x : d) {
    TagIn t;
    t.id = x.id;
    t.hamming = x.hamming;
    t.decision_margin = x.decision_margin;
    std::memcpy(t.corners, x.corners, sizeof t.corners);
    out.push_back(t);
  }
  std::sort(out.begin(), out.end(), [](auto& a, auto& b) { return a.id < b.id; });
  return int(out.size());
}

bool all_finite(const RobotPoseOut& r) {
  const double v[] = {r.field_robot.t.x, r.field_robot.t.y, r.field_robot.t.z, r.reproj_px, r.std_x, r.std_y, r.std_theta};
  for (double x : v)
    if (!std::isfinite(x)) return false;
  return true;
}

}  // namespace

TEST_CASE("pose: single tag camera->tag (IPPE + LM) matches truth, both solutions reported") {
  const int W = 1600, H = 1200;
  CameraModel cam = synthetic_camera_model(W, H);
  // Tag 1.8 m ahead, 0.3 m left, facing the camera rotated 25° about z (WPILib frames).
  Pose3 cam_T_tag{rot_rpy(0, 0, M_PI + deg2rad(25)), {1.8, 0.3, 0.1}};
  std::vector<uint8_t> img;
  render_single_tag(7, 0.1651, cam, cam_T_tag, img);
  std::vector<TagIn> tags;
  REQUIRE(detect_tags(img, W, H, tags) == 1);
  PoseSolver s;
  PoseOptions opt;
  s.configure(&cam, &layout2026(), Pose3{}, opt);
  TagOut out[1];
  RobotPoseOut robot;
  s.solve(tags.data(), 1, std::nullopt, out, robot);
  REQUIRE(out[0].solved);
  const Vec3 d = out[0].best.t - cam_T_tag.t;
  INFO("err " << d.norm() << " err_best " << out[0].err_best_px << " alt " << out[0].err_alt_px);
  CHECK(d.norm() < 0.01);
  CHECK(rotation_angle_between(out[0].best.R, cam_T_tag.R) < deg2rad(1.5));
  CHECK(out[0].ambiguity < 0.5);
  CHECK(out[0].err_best_px < 0.5);
  CHECK(std::isfinite(out[0].alt.t.x));
  CHECK(out[0].distance_m == doctest::Approx(cam_T_tag.t.norm()).epsilon(0.01));
}

TEST_CASE("pose: multi-tag field pose from rendered frames matches the ground truth") {
  const int W = 1600, H = 1200;
  CameraModel cam = synthetic_camera_model(W, H);
  SceneParams sp;
  sp.frames = 120;
  Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  std::vector<uint8_t> bg = make_background(W, H, 1), img;
  PoseSolver s;
  s.configure(&cam, &layout2026(), r2c, PoseOptions{});
  int valid = 0, multi = 0;
  double worst = 0;
  for (int k = 0; k < 120; k += 12) {
    Pose3 robot_truth = synthetic_robot_pose(sp, k);
    render_scene(sp, cam, layout2026(), robot_truth * r2c, k, img, bg);
    std::vector<TagIn> tags;
    int n = detect_tags(img, W, H, tags);
    std::vector<TagOut> out(size_t(std::max(1, n)));
    RobotPoseOut r;
    s.solve(tags.data(), n, std::nullopt, out.data(), r);
    CHECK(all_finite(r));
    if (!r.valid) continue;
    ++valid;
    multi += r.multi_tag;
    double e = std::hypot(r.field_robot.t.x - robot_truth.t.x, r.field_robot.t.y - robot_truth.t.y);
    worst = std::max(worst, e);
    double yaw_t, yaw_e, a, b;
    rpy_from_rot(robot_truth.R, a, b, yaw_t);
    rpy_from_rot(r.field_robot.R, a, b, yaw_e);
    CHECK(std::fabs(wrap_angle(yaw_e - yaw_t)) < deg2rad(2));
    CHECK(r.std_x > 0);
  }
  INFO("valid " << valid << " multi " << multi << " worst " << worst);
  CHECK(valid >= 8);
  CHECK(multi >= 5);
  CHECK(worst < 0.10);
}

TEST_CASE("pose: garbage corners never produce NaN or a valid pose") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  PoseSolver s;
  s.configure(&cam, &layout2026(), Pose3{}, PoseOptions{});
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> u(-5000, 5000);
  std::vector<TagIn> tags(4);
  std::vector<TagOut> out(4);
  for (int iter = 0; iter < 300; ++iter) {
    for (int i = 0; i < 4; ++i) {
      tags[size_t(i)].id = 1 + i;
      for (auto& c : tags[size_t(i)].corners) {
        c[0] = u(rng);
        c[1] = u(rng);
      }
    }
    if (iter % 50 == 0) tags[0].corners[2][0] = NAN;
    if (iter % 50 == 1) tags[1].corners[0][1] = INFINITY;
    if (iter % 50 == 2)
      for (auto& c : tags[2].corners) c[0] = c[1] = 800;   // degenerate (all one point)
    RobotPoseOut r;
    s.solve(tags.data(), 4, std::nullopt, out.data(), r);
    if (r.valid) {
      CHECK(all_finite(r));
    }
    std::vector<uint8_t> pkt;
    ObsHeader h;
    build_obs_packet(h, r, tags.data(), out.data(), 4, pkt);
    // Every f64/f32 in the robot block except the alt fields must be finite.
    for (size_t off = 40; off < 40 + 56; off += 8) {
      double v;
      std::memcpy(&v, pkt.data() + off, 8);
      CHECK(std::isfinite(v));
    }
  }
}

TEST_CASE("pose: ids not in the layout -> no robot pose, tag still reported") {
  const int W = 1600, H = 1200;
  CameraModel cam = synthetic_camera_model(W, H);
  Pose3 cam_T_tag{rot_rpy(0, 0, M_PI), {2.0, 0, 0}};
  std::vector<uint8_t> img;
  render_single_tag(400, 0.1651, cam, cam_T_tag, img);
  std::vector<TagIn> tags;
  REQUIRE(detect_tags(img, W, H, tags) == 1);
  REQUIRE(tags[0].id == 400);
  PoseSolver s;
  s.configure(&cam, &layout2026(), Pose3{}, PoseOptions{});
  TagOut out[1];
  RobotPoseOut r;
  s.solve(tags.data(), 1, std::nullopt, out, r);
  CHECK_FALSE(r.valid);
  CHECK_FALSE(out[0].in_layout);
  CHECK(out[0].solved);
}

TEST_CASE("pose: a far, nearly frontal single tag is ambiguous and flagged invalid") {
  const int W = 1600, H = 1200;
  CameraModel cam = synthetic_camera_model(W, H);
  const FieldLayout& L = layout2026();
  const FieldTag* ft = L.find(10);
  REQUIRE(ft);
  // Camera 6 m straight out in front of tag 10, looking at it.
  Pose3 field_T_cam;
  field_T_cam.R = ft->pose.R * rot_z(M_PI);
  field_T_cam.t = ft->pose * Vec3{6.0, 0, 0};
  Pose3 cam_T_tag = field_T_cam.inverse() * ft->pose;
  std::vector<uint8_t> img;
  render_single_tag(10, 0.1651, cam, cam_T_tag, img, 4);
  std::vector<TagIn> tags;
  REQUIRE(detect_tags(img, W, H, tags) == 1);
  PoseSolver s;
  PoseOptions opt;
  opt.heading = PoseOptions::Heading::Off;
  s.configure(&cam, &L, Pose3{}, opt);
  TagOut out[1];
  RobotPoseOut r;
  s.solve(tags.data(), 1, std::nullopt, out, r);
  INFO("ambiguity " << out[0].ambiguity << " reason " << r.reason);
  CHECK(out[0].ambiguity > 0.2);
  CHECK_FALSE(r.valid);
  CHECK(all_finite(r));
  // With the robot heading (gyro) the same view gives a valid, constrained pose.
  opt.heading = PoseOptions::Heading::Auto;
  s.configure(&cam, &L, Pose3{}, opt);
  double roll, pitch, yaw;
  rpy_from_rot(field_T_cam.R, roll, pitch, yaw);
  s.solve(tags.data(), 1, yaw, out, r);
  CHECK(r.valid);
  CHECK(r.heading_constrained);
  CHECK(std::hypot(r.field_robot.t.x - field_T_cam.t.x, r.field_robot.t.y - field_T_cam.t.y) < 0.15);
}

TEST_CASE("pose: robot->camera transform helper follows WPILib Rotation3d (Rz*Ry*Rx)") {
  Pose3 p = pose_from_transform_cfg(0.1, 0.2, 0.3, 0, 0, 90);
  Vec3 x = p.R * Vec3{1, 0, 0};
  CHECK(x.y == doctest::Approx(1.0));
  CHECK(p.t.z == doctest::Approx(0.3));
  Pose3 q = pose_from_transform_cfg(0, 0, 0, 0, -30, 0);   // pitched up 30° (WPILib: -pitch = up)
  Vec3 f = q.R * Vec3{1, 0, 0};
  CHECK(f.z == doctest::Approx(std::sin(deg2rad(30))));
}
