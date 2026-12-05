#include "doctest.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <random>

#include "app/json_api.h"
#include "camera/synthetic_scene.h"
#include "orion/detector.h"
#include "nt/obs_packet.h"
#include "pose/camera_model.h"
#include "pose/field_layout.h"
#include "pose/pose_solver.h"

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

// ---- synthetic geometry (no rendering): exact corner projections --------------------------------
namespace {

Pose3 cvcam_from_wpi(const Pose3& field_T_cam) { return {field_T_cam.R * kCvToWpiCam, field_T_cam.t}; }

/// True (distorted) pixel corners of a layout tag seen from `cvcam_T_field`, in detector order.
/// false if any corner is behind the camera / outside the image or the tag faces away.
bool project_tag_px(const CameraModel& cam, const FieldTag& ft, double tag_size, const Pose3& cvcam_T_field,
                    double px[4][2], int border = 2) {
  const double h = tag_size / 2.0;
  const Vec3 corner_cv[4] = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  const Pose3 field_T_cvcam = cvcam_T_field.inverse();
  if ((field_T_cvcam.t - ft.pose.t).dot(ft.pose.R.col(0)) <= 0) return false;   // faces away
  for (int i = 0; i < 4; ++i) {
    Vec3 c = cvcam_T_field * (ft.pose * (kCvToWpiTag * corner_cv[i]));
    if (c.z < 0.2) return false;
    cam.distort_project(c.x / c.z, c.y / c.z, px[i][0], px[i][1]);
    if (px[i][0] < border || px[i][1] < border || px[i][0] > cam.width - 1 - border || px[i][1] > cam.height - 1 - border)
      return false;
  }
  return true;
}

struct SynthView {
  Pose3 robot;            // field -> robot (truth)
  std::vector<TagIn> tags;  // true corners
};

/// All layout tags fully visible from `robot` with camera mount `r2c`, with exact corners.
SynthView synth_view(const CameraModel& cam, const FieldLayout& L, const Pose3& robot, const Pose3& r2c,
                     double tag_size = 0.1651, double max_dist = 6.0) {
  SynthView v;
  v.robot = robot;
  const Pose3 cvcam_T_field = cvcam_from_wpi(robot * r2c).inverse();
  for (const auto& ft : L.tags) {
    TagIn t;
    t.id = ft.id;
    t.decision_margin = 100;
    if ((ft.pose.t - (robot * r2c).t).norm() > max_dist) continue;
    if (project_tag_px(cam, ft, tag_size, cvcam_T_field, t.corners)) v.tags.push_back(t);
  }
  std::sort(v.tags.begin(), v.tags.end(), [](auto& a, auto& b) { return a.id < b.id; });
  return v;
}

/// Robot pose (grid search, cached) from which at least `want` tags are fully visible.
const SynthView& crowded_view(const CameraModel& cam, const Pose3& r2c, int want) {
  static std::map<int, SynthView> cache;
  auto it = cache.find(want);
  if (it != cache.end()) return it->second;
  const FieldLayout& L = layout2026();
  SynthView best;
  for (double x = 1.0; x < L.length_m - 1.0 && int(best.tags.size()) < want; x += 0.25)
    for (double y = 0.5; y < L.width_m - 0.5 && int(best.tags.size()) < want; y += 0.25)
      for (int k = 0; k < 24; ++k) {
        SynthView v = synth_view(cam, L, Pose3{rot_z(k * M_PI / 12), {x, y, 0}}, r2c, 0.1651, 7.5);
        if (v.tags.size() > best.tags.size()) best = v;
        if (int(best.tags.size()) >= want) break;
      }
  return cache[want] = best;
}

}  // namespace

TEST_CASE("pose: solve time for 1 / 2 / 8 tags (report)") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  const SynthView& v = crowded_view(cam, r2c, 8);
  REQUIRE(v.tags.size() >= 8);
  PoseSolver s;
  PoseOptions opt;
  opt.heading = PoseOptions::Heading::Off;
  s.configure(&cam, &layout2026(), r2c, opt);
  std::mt19937 rng(5);
  std::normal_distribution<double> nd(0, 0.3);
  for (int n : {1, 2, 8}) {
    std::vector<TagIn> tags(v.tags.begin(), v.tags.begin() + n);
    for (auto& t : tags)
      for (auto& c : t.corners) c[0] += nd(rng), c[1] += nd(rng);
    std::vector<TagOut> out(static_cast<size_t>(n));
    RobotPoseOut r;
    std::vector<double> us;
    for (int rep = 0; rep < 3000; ++rep) {
      auto t0 = std::chrono::steady_clock::now();
      s.solve(tags.data(), n, std::nullopt, out.data(), r);
      us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(us.begin(), us.end());
    MESSAGE("solve " << n << " tags: median " << us[us.size() / 2] << " us, p99 " << us[us.size() * 99 / 100]
                     << " us (valid " << r.valid << ", multi " << r.multi_tag << ", cov " << r.covariance_valid << ")");
    CHECK(r.valid);
  }
}

// ---- uncertainty: Monte Carlo on synthetic geometry ---------------------------------------------
namespace {

void planar_of(const Pose3& p, double out[3]) {
  double r, pi, y;
  rpy_from_rot(p.R, r, pi, y);
  out[0] = p.t.x;
  out[1] = p.t.y;
  out[2] = y;
}

/// Camera (= robot, identity mount) `d` m in front of tag `ft`, `alpha_deg` off its normal, at
/// the tag's height, looking at the tag centre (roll = pitch = 0).
Pose3 camera_facing(const FieldTag& ft, double d, double alpha_deg) {
  const double a = deg2rad(alpha_deg);
  Vec3 pos = ft.pose * Vec3{d * std::cos(a), d * std::sin(a), 0};
  pos.z = ft.pose.t.z;
  const Vec3 dir = ft.pose.t - pos;
  return {rot_z(std::atan2(dir.y, dir.x)), pos};
}

/// A robot pose (camera mount r2c) seeing between min_tags and max_tags tags whose mean distance
/// is in [dmin, dmax]; deterministic grid search.
SynthView find_view(const CameraModel& cam, const Pose3& r2c, int min_tags, int max_tags, double dmin, double dmax) {
  const FieldLayout& L = layout2026();
  for (double x = 1.0; x < L.length_m - 1.0; x += 0.37)
    for (double y = 0.5; y < L.width_m - 0.5; y += 0.41)
      for (int k = 0; k < 24; ++k) {
        SynthView v = synth_view(cam, L, Pose3{rot_z(k * M_PI / 12), {x, y, 0}}, r2c, 0.1651, dmax + 0.5);
        if (int(v.tags.size()) < min_tags || int(v.tags.size()) > max_tags) continue;
        double ds = 0;
        for (const auto& t : v.tags) ds += (L.find(t.id)->pose.t - (v.robot * r2c).t).norm();
        ds /= double(v.tags.size());
        if (ds >= dmin && ds <= dmax) return v;
      }
  return {};
}

struct Mc {
  std::mt19937 rng{12345};
  std::normal_distribution<double> nd{0.0, 1.0};
  std::uniform_real_distribution<double> ud{0.0, 1.0};
  /// Random corner covariance: sigmas in [lo, hi] px, random orientation.
  void random_cov(double lo, double hi, double c[3]) {
    const double s1 = lo + (hi - lo) * ud(rng), s2 = lo + (hi - lo) * ud(rng), th = M_PI * ud(rng);
    const double cs = std::cos(th), sn = std::sin(th);
    c[0] = cs * cs * s1 * s1 + sn * sn * s2 * s2;
    c[1] = cs * sn * (s1 * s1 - s2 * s2);
    c[2] = sn * sn * s1 * s1 + cs * cs * s2 * s2;
  }
  /// Sample from N(0, c + m^2 I).
  void sample(const double c[3], double m, double& dx, double& dy) {
    const double a = c[0] + m * m, b = c[1], d = c[2] + m * m;
    const double l00 = std::sqrt(a), l10 = b / l00, l11 = std::sqrt(std::max(0.0, d - l10 * l10));
    const double z0 = nd(rng), z1 = nd(rng);
    dx = l00 * z0;
    dy = l10 * z0 + l11 * z1;
  }
};

double nees(const double e[3], const double C[3][3], int dim) {
  if (dim == 2) {
    const double det = C[0][0] * C[1][1] - C[0][1] * C[1][0];
    return (C[1][1] * e[0] * e[0] - 2 * C[0][1] * e[0] * e[1] + C[0][0] * e[1] * e[1]) / det;
  }
  Mat3 M;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) M.m[i][j] = C[i][j];
  // Solve M x = e by Cramer's rule.
  const double d = M.det();
  double x[3];
  for (int c = 0; c < 3; ++c) {
    Mat3 Mc = M;
    for (int r = 0; r < 3; ++r) Mc.m[r][c] = e[r];
    x[c] = Mc.det() / d;
  }
  return e[0] * x[0] + e[1] * x[1] + e[2] * x[2];
}

struct McResult {
  double mean_nees = 0, rms_pos = 0, mean_reported_sd = 0;
  int n = 0, flips = 0, invalid = 0, no_cov = 0;
};

/// Monte Carlo: corners = truth + noise drawn from (given cov + model^2 I); the given cov is passed
/// to the solver (`give_cov`), or not (all zero -> fallback). `hetero`: 1 corner in 4 is 5x noisier.
McResult run_mc(const CameraModel& cam, const Pose3& r2c, const SynthView& v, PoseOptions opt, int trials, Mc& mc,
                bool heading, bool give_cov = true, bool hetero = false, uint32_t seed = 1) {
  mc.rng.seed(seed);
  PoseSolver s;
  s.configure(&cam, &layout2026(), r2c, opt);
  McResult res;
  double truth[3];
  planar_of(v.robot, truth);
  const int n = int(v.tags.size());
  std::vector<TagIn> tags(v.tags);
  std::vector<TagOut> out(static_cast<size_t>(n));
  double nees_sum = 0, pos2 = 0, sd_sum = 0;
  for (int t = 0; t < trials; ++t) {
    for (int k = 0; k < n; ++k) {
      for (int i = 0; i < 4; ++i) {
        double c[3];
        if (hetero) {
          const double sg = (mc.ud(mc.rng) < 0.25) ? 1.0 : 0.2;
          c[0] = c[2] = sg * sg;
          c[1] = 0;
        } else {
          mc.random_cov(0.08, 0.5, c);
        }
        double dx, dy;
        mc.sample(c, opt.model_sigma_px, dx, dy);
        tags[size_t(k)].corners[i][0] = v.tags[size_t(k)].corners[i][0] + dx;
        tags[size_t(k)].corners[i][1] = v.tags[size_t(k)].corners[i][1] + dy;
        for (int q = 0; q < 3; ++q) tags[size_t(k)].corner_cov[i][q] = give_cov ? c[q] : 0.0;
      }
    }
    std::optional<double> hd;
    if (heading) hd = truth[2] + opt.heading_sigma_rad * mc.nd(mc.rng);
    RobotPoseOut r;
    s.solve(tags.data(), n, hd, out.data(), r);
    if (!r.valid) {
      ++res.invalid;
      continue;
    }
    double est[3];
    planar_of(r.field_robot, est);
    double e[3] = {est[0] - truth[0], est[1] - truth[1], wrap_angle(est[2] - truth[2])};
    if (std::fabs(e[2]) > deg2rad(10) || std::hypot(e[0], e[1]) > 1.0) {   // wrong IPPE branch
      ++res.flips;
      continue;
    }
    pos2 += e[0] * e[0] + e[1] * e[1];
    ++res.n;
    if (!r.covariance_valid) {
      ++res.no_cov;
      continue;
    }
    nees_sum += nees(e, r.cov, heading ? 2 : 3);
    sd_sum += std::hypot(std::sqrt(r.cov[0][0]), std::sqrt(r.cov[1][1]));
  }
  const int nc = res.n - res.no_cov;
  res.mean_nees = nc > 0 ? nees_sum / nc : NAN;
  res.mean_reported_sd = nc > 0 ? sd_sum / nc : NAN;
  res.rms_pos = res.n > 0 ? std::sqrt(pos2 / res.n) : NAN;
  return res;
}

}  // namespace

TEST_CASE("pose uncertainty: NEES of the reported covariance (Monte Carlo)") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  const FieldLayout& L = layout2026();
  const FieldTag* ft = L.find(10);
  REQUIRE(ft);
  Mc mc;
  const int N = 600;
  struct Case {
    const char* name;
    SynthView v;
    Pose3 r2c;
    bool heading;
  };
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  std::vector<Case> cases;
  cases.push_back({"single near (1.5 m, 35 deg)", synth_view(cam, L, camera_facing(*ft, 1.5, 35), Pose3{}), Pose3{}, false});
  cases.push_back({"single far (4 m, 50 deg)", synth_view(cam, L, camera_facing(*ft, 4.0, 50), Pose3{}), Pose3{}, false});
  cases.push_back({"multi near", find_view(cam, r2c, 2, 4, 1.5, 3.0), r2c, false});
  cases.push_back({"multi far", find_view(cam, r2c, 2, 4, 4.5, 6.5), r2c, false});
  cases.push_back({"heading near (1.5 m, 10 deg)", synth_view(cam, L, camera_facing(*ft, 1.5, 10), Pose3{}), Pose3{}, true});
  cases.push_back({"heading far (5 m, 5 deg)", synth_view(cam, L, camera_facing(*ft, 5.0, 5), Pose3{}), Pose3{}, true});
  for (auto& c : cases) {
    // keep only the target tag in the single-tag / heading cases
    if (c.r2c.t.x == 0 && !c.v.tags.empty()) {
      std::vector<TagIn> only;
      for (auto& t : c.v.tags)
        if (t.id == 10) only.push_back(t);
      c.v.tags = only;
    }
    REQUIRE_MESSAGE(!c.v.tags.empty(), c.name);
    PoseOptions opt;
    opt.heading = c.heading ? PoseOptions::Heading::Always : PoseOptions::Heading::Off;
    opt.max_ambiguity = 1.0;   // NEES of the local covariance: keep ambiguous frames too
    McResult r = run_mc(cam, c.r2c, c.v, opt, N, mc, c.heading);
    const double dim = c.heading ? 2.0 : 3.0;
    MESSAGE(std::string(c.name) << ": tags " << c.v.tags.size() << ", mean NEES " << r.mean_nees << " (dof " << dim << "), rms pos "
                   << r.rms_pos * 1000 << " mm, mean reported sd " << r.mean_reported_sd * 1000 << " mm, n " << r.n
                   << ", flips " << r.flips << ", invalid " << r.invalid << ", no cov " << r.no_cov);
    CHECK(r.n > N * 0.9);
    CHECK(r.no_cov == 0);
    // Accept 2..4.5 for 3 dof (scaled for 2 dof).
    CHECK(r.mean_nees > 2.0 * dim / 3.0);
    CHECK(r.mean_nees < 4.5 * dim / 3.0);
  }
}

TEST_CASE("pose heading: a right heading beats the plain single-tag solve; a flipped one is rejected") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  const FieldLayout& L = layout2026();
  const FieldTag* ft = L.find(10);
  REQUIRE(ft);
  // One tag, 4.5 m away and 30° off its normal: far enough for single-tag flips.
  SynthView v = synth_view(cam, L, camera_facing(*ft, 4.5, 30), Pose3{});
  std::vector<TagIn> only;
  for (auto& t : v.tags)
    if (t.id == 10) only.push_back(t);
  REQUIRE(only.size() == 1);
  double truth[3];
  planar_of(v.robot, truth);
  PoseOptions opt;
  opt.max_ambiguity = 1.0;   // keep every plain single-tag frame for the comparison
  PoseSolver plain, gyro;
  opt.heading = PoseOptions::Heading::Off;
  plain.configure(&cam, &L, Pose3{}, opt);
  opt.heading = PoseOptions::Heading::Auto;
  gyro.configure(&cam, &L, Pose3{}, opt);
  Mc mc;
  const int N = 200;
  double e_plain2 = 0, e_gyro2 = 0, e20_sum = 0;
  int rejected_true = 0, rejected_flip = 0, rejected_20 = 0, same_as_plain = 0;
  for (int t = 0; t < N; ++t) {
    TagIn tag = only[0];
    for (int i = 0; i < 4; ++i) {
      tag.corners[i][0] += 0.5 * mc.nd(mc.rng);
      tag.corners[i][1] += 0.5 * mc.nd(mc.rng);
    }
    TagOut out[1];
    RobotPoseOut rp, rg, rf, r20;
    auto err = [&](const RobotPoseOut& r) { return std::hypot(r.field_robot.t.x - truth[0], r.field_robot.t.y - truth[1]); };
    plain.solve(&tag, 1, std::nullopt, out, rp);
    gyro.solve(&tag, 1, truth[2], out, rg);
    CHECK(rg.heading_constrained);
    rejected_true += rg.heading_rejected;
    e_plain2 += err(rp) * err(rp);
    e_gyro2 += err(rg) * err(rg);
    // A heading 180° off (unseeded / red-alliance flip): ignored, the frame solves as without it.
    gyro.solve(&tag, 1, truth[2] + M_PI, out, rf);
    rejected_flip += rf.heading_rejected;
    CHECK_FALSE(rf.heading_constrained);
    same_as_plain += err(rf) == err(rp) && rf.std_x == rp.std_x;
    // 20° off: not detectable from one tag; costs about distance * error.
    gyro.solve(&tag, 1, truth[2] + deg2rad(20), out, r20);
    rejected_20 += r20.heading_rejected;
    e20_sum += err(r20);
  }
  const double rms_plain = std::sqrt(e_plain2 / N), rms_gyro = std::sqrt(e_gyro2 / N);
  MESSAGE("4.5 m, 30 deg, 0.5 px: rms xy plain " << rms_plain << " m, gyro " << rms_gyro << " m; mean xy at 20 deg heading error "
                                               << e20_sum / N << " m; rejected: true " << rejected_true << ", flipped "
                                               << rejected_flip << ", 20 deg " << rejected_20 << " of " << N);
  CHECK(rms_gyro < 0.08);
  CHECK(rms_plain > 3 * rms_gyro);
  CHECK(rejected_true == 0);
  CHECK(rejected_flip == N);
  CHECK(same_as_plain == N);
  CHECK(rejected_20 == 0);
  CHECK(e20_sum / N > 1.0);

  // Gate disabled: the flipped heading is used (and is badly wrong).
  opt.heading_gate_rad = 0;
  gyro.configure(&cam, &L, Pose3{}, opt);
  TagOut out[1];
  RobotPoseOut r;
  gyro.solve(only.data(), 1, truth[2] + M_PI, out, r);
  CHECK(r.heading_constrained);
  CHECK_FALSE(r.heading_rejected);
}

TEST_CASE("pose heading: the yaw rate widens the heading-constrained x/y std devs") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  const FieldLayout& L = layout2026();
  const FieldTag* ft = L.find(10);
  REQUIRE(ft);
  SynthView v = synth_view(cam, L, camera_facing(*ft, 3.0, 20), Pose3{});
  std::vector<TagIn> only;
  for (auto& t : v.tags)
    if (t.id == 10) only.push_back(t);
  REQUIRE(only.size() == 1);
  double truth[3];
  planar_of(v.robot, truth);
  PoseOptions opt;
  opt.heading = PoseOptions::Heading::Auto;
  PoseSolver s;
  s.configure(&cam, &L, Pose3{}, opt);
  TagOut out[1];
  RobotPoseOut still, spin, spin_neg;
  s.solve(only.data(), 1, truth[2], out, still, 0.0);
  s.solve(only.data(), 1, truth[2], out, spin, 2 * M_PI);
  s.solve(only.data(), 1, truth[2], out, spin_neg, -2 * M_PI);
  REQUIRE(still.covariance_valid);
  REQUIRE(spin.covariance_valid);
  CHECK(spin.heading_constrained);
  // Same pose; only the uncertainty grows (one full turn per second, 10 ms stamp sigma: 3.6°).
  CHECK(spin.field_robot.t.x == still.field_robot.t.x);
  CHECK(spin.field_robot.t.y == still.field_robot.t.y);
  const double sd_still = std::hypot(still.std_x, still.std_y), sd_spin = std::hypot(spin.std_x, spin.std_y);
  MESSAGE("3 m: x/y sd still " << sd_still << " m, spinning 1 turn/s " << sd_spin << " m");
  CHECK(sd_spin > 3 * sd_still);
  CHECK(spin_neg.std_x == doctest::Approx(spin.std_x));
  CHECK(spin.std_theta == 1e3);
  // No timing term: the rate changes nothing.
  opt.heading_time_sigma_s = 0;
  s.configure(&cam, &L, Pose3{}, opt);
  RobotPoseOut a, b;
  s.solve(only.data(), 1, truth[2], out, a, 0.0);
  s.solve(only.data(), 1, truth[2], out, b, 2 * M_PI);
  CHECK(a.std_x == b.std_x);
  CHECK(a.std_y == b.std_y);
}

TEST_CASE("pose uncertainty: heterogeneous corner noise -> weighted solve beats unweighted") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  const FieldLayout& L = layout2026();
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  Mc mc;
  struct Case {
    const char* name;
    SynthView v;
    Pose3 r2c;
  };
  std::vector<Case> cases;
  SynthView single = synth_view(cam, L, camera_facing(*L.find(10), 2.0, 35), Pose3{});
  single.tags.erase(std::remove_if(single.tags.begin(), single.tags.end(), [](auto& t) { return t.id != 10; }),
                    single.tags.end());
  cases.push_back({"single 2 m", single, Pose3{}});
  cases.push_back({"multi near", find_view(cam, r2c, 2, 4, 1.5, 3.0), r2c});
  cases.push_back({"multi far", find_view(cam, r2c, 2, 4, 4.5, 6.5), r2c});
  for (auto& c : cases) {
    REQUIRE(!c.v.tags.empty());
    PoseOptions opt;
    opt.heading = PoseOptions::Heading::Off;
    opt.max_ambiguity = 1.0;
    McResult w = run_mc(cam, c.r2c, c.v, opt, 600, mc, false, true, true, 77);
    PoseOptions uo = opt;
    uo.weighted = false;
    McResult u = run_mc(cam, c.r2c, c.v, uo, 600, mc, false, true, true, 77);   // same noise draws
    MESSAGE(std::string(c.name) << ": rms position error weighted " << w.rms_pos * 1000 << " mm vs unweighted " << u.rms_pos * 1000
                   << " mm (" << (1 - w.rms_pos / u.rms_pos) * 100 << " % lower); NEES weighted " << w.mean_nees);
    CHECK(w.rms_pos < u.rms_pos);
  }
}

TEST_CASE("pose uncertainty: equal isotropic covariances -> identical to the unweighted solve") {
  // Pinhole camera (no distortion, fx == fy): isotropic pixel covariance stays isotropic.
  CameraModel cam = CameraModel::from({1150, 0, 803.5, 0, 1150, 597.5, 0, 0, 1}, {}, 1600, 1200);
  const FieldLayout& L = layout2026();
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  Mc mc;
  for (int multi = 0; multi < 2; ++multi) {
    SynthView v = multi ? find_view(cam, r2c, 2, 5, 1.5, 4.0)
                        : synth_view(cam, L, camera_facing(*L.find(10), 2.0, 30), Pose3{});
    const Pose3 mount = multi ? r2c : Pose3{};
    if (!multi)
      v.tags.erase(std::remove_if(v.tags.begin(), v.tags.end(), [](auto& t) { return t.id != 10; }), v.tags.end());
    REQUIRE(!v.tags.empty());
    PoseOptions wo;
    wo.heading = PoseOptions::Heading::Off;
    PoseOptions uo = wo;
    uo.weighted = false;
    PoseSolver sw, su;
    sw.configure(&cam, &L, mount, wo);
    su.configure(&cam, &L, mount, uo);
    double worst = 0;
    for (int t = 0; t < 50; ++t) {
      std::vector<TagIn> tags(v.tags);
      for (auto& tg : tags)
        for (int i = 0; i < 4; ++i) {
          tg.corners[i][0] += 0.4 * mc.nd(mc.rng);
          tg.corners[i][1] += 0.4 * mc.nd(mc.rng);
          tg.corner_cov[i][0] = tg.corner_cov[i][2] = 0.7 * 0.7;   // != the fallback: scale must not matter
          tg.corner_cov[i][1] = 0;
        }
      std::vector<TagOut> o1(tags.size()), o2(tags.size());
      RobotPoseOut a, b;
      sw.solve(tags.data(), int(tags.size()), std::nullopt, o1.data(), a);
      su.solve(tags.data(), int(tags.size()), std::nullopt, o2.data(), b);
      REQUIRE(a.valid == b.valid);
      if (!a.valid) continue;
      worst = std::max(worst, (a.field_robot.t - b.field_robot.t).norm());
      for (int i = 0; i < 3; ++i)   // (not rotation_angle_between: acos near 1 resolves only ~1e-8)
        for (int j = 0; j < 3; ++j) worst = std::max(worst, std::fabs(a.field_robot.R.m[i][j] - b.field_robot.R.m[i][j]));
      CHECK(a.reproj_px == doctest::Approx(b.reproj_px).epsilon(1e-9));
    }
    MESSAGE(std::string(multi ? "multi" : "single") << ": max |weighted - unweighted| = " << worst << " (m / rad)");
    // Same minimum; the two runs differ by a constant weight scale (unit weights vs f^2/sigma^2),
    // which changes rounding, and LM stops at a 1e-10 relative cost change (multi-tag: several
    // IPPE seeds, cheapest kept). Measured: ~3e-11 single, ~1e-8 multi.
    CHECK(worst < (multi ? 1e-7 : 1e-9));
  }
}

TEST_CASE("pose uncertainty: garbage corner covariances never give NaN / inf") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  const FieldLayout& L = layout2026();
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  SynthView v = find_view(cam, r2c, 2, 4, 1.5, 3.0);
  REQUIRE(!v.tags.empty());
  const double bad[][3] = {{0, 0, 0},       {NAN, 0, 1},   {INFINITY, 0, 1}, {1e300, 0, 1e300}, {-1, 0, -1},
                           {1, 5, 1},       {1e-300, 0, 1e-300}, {1, NAN, 1}, {1e9, 1e9 - 1, 1e9}, {0.04, 0, 0.04}};
  for (int heading = 0; heading < 2; ++heading)
    for (int single = 0; single < 2; ++single) {
      PoseOptions opt;
      opt.heading = heading ? PoseOptions::Heading::Always : PoseOptions::Heading::Off;
      PoseSolver s;
      s.configure(&cam, &L, r2c, opt);
      std::mt19937 rng(3);
      double truth[3];
      planar_of(v.robot, truth);
      for (int it = 0; it < 200; ++it) {
        std::vector<TagIn> tags(v.tags);
        if (single) tags.resize(1);
        for (auto& t : tags)
          for (auto& c : t.corner_cov) {
            const auto& b = bad[rng() % std::size(bad)];
            for (int q = 0; q < 3; ++q) c[q] = b[q];
          }
        std::vector<TagOut> out(tags.size());
        RobotPoseOut r;
        s.solve(tags.data(), int(tags.size()), heading ? std::optional<double>(truth[2]) : std::nullopt, out.data(), r);
        CHECK(all_finite(r));
        const double extra[] = {r.corr_xy, r.corr_xt, r.corr_yt, r.cov[0][0], r.cov[1][1], r.cov[2][2], r.cov[0][1]};
        for (double x : extra) CHECK(std::isfinite(x));
        CHECK(r.std_x >= 0.005);
        CHECK(r.std_x <= 1e3);
        ObsHeader h;
        h.flags = uint8_t(kObsPoseValid | (r.covariance_valid ? kObsCovariance : 0));
        std::vector<uint8_t> pkt;
        build_obs_packet(h, r, tags.data(), out.data(), int(tags.size()), pkt);
        for (size_t off = 96; off < 96 + 28; off += 4) {
          float f;
          std::memcpy(&f, pkt.data() + off, 4);
          CHECK(std::isfinite(f));
        }
        if (r.valid) CHECK(std::hypot(r.field_robot.t.x - truth[0], r.field_robot.t.y - truth[1]) < 0.05);
      }
    }
  double c[3];
  CHECK_FALSE(sanitize_corner_cov(bad[0], c));
  CHECK(c[0] == doctest::Approx(0.09));
  CHECK(sanitize_corner_cov(bad[9], c));
  CHECK(corner_sd_px(c) == doctest::Approx(0.2));
}

TEST_CASE("camera model: analytic distortion Jacobian matches central differences") {
  CameraModel cam = CameraModel::from({1150, 0, 803.5, 0, 1140, 597.5, 0, 0, 1},
                                      {-0.08, 0.06, 0.0005, -0.0003, -0.012, 0.01, -0.002, 0.003, 0.001, -0.002, 0.0015, 0.0007},
                                      1600, 1200);
  for (double x : {-0.6, -0.1, 0.0, 0.33})
    for (double y : {-0.45, 0.0, 0.2, 0.5}) {
      double J[2][2];
      cam.distort_jacobian(x, y, J);
      const double h = 1e-6;
      double u1, v1, u2, v2;
      cam.distort_project(x + h, y, u1, v1);
      cam.distort_project(x - h, y, u2, v2);
      CHECK(J[0][0] == doctest::Approx((u1 - u2) / (2 * h)).epsilon(1e-6));
      CHECK(J[1][0] == doctest::Approx((v1 - v2) / (2 * h)).epsilon(1e-6));
      cam.distort_project(x, y + h, u1, v1);
      cam.distort_project(x, y - h, u2, v2);
      CHECK(J[0][1] == doctest::Approx((u1 - u2) / (2 * h)).epsilon(1e-6));
      CHECK(J[1][1] == doctest::Approx((v1 - v2) / (2 * h)).epsilon(1e-6));
    }
}

// pose.weightedSolve = false must be the pre-0.3 solver bit for bit. Inputs and outputs below were
// produced by the solver at commit 72339b7 (daemon/src/pose/pose_solver.cpp before weighting),
// built standalone with the same compiler flags; camera = synthetic_camera_model(1600, 1200),
// identity robot->camera, maxAmbiguity 1, heading Off (Always for the heading case).
namespace {
struct RefTag {
  int id;
  double c[4][2];
};
struct RefCase {
  const char* name;
  int n, heading;
  double yaw;
  RefTag tags[8];
  int valid, multi, hc;
  double t[3], R[9];
  double sx, sy, st, reproj, amb;
};
const RefCase kRefCases[] = {
  {"single near", 1, 0, 0x0p+0, {{10, {{0x1.789c8c109327fp+9, 0x1.498a52ce61549p+9}, {0x1.ac5293ae5b841p+9, 0x1.4b48f94b3d636p+9}, {0x1.ac6bd28846441p+9, 0x1.0a19c8fe5e43ep+9}, {0x1.78c52e4410d61p+9, 0x1.0c357caf29768p+9}, }}, },
   1, 0, 0, {0x1.b7e2229624d8ap+3, 0x1.399d9a08afa4p+2, 0x1.1ca8880be28a7p+0}, {-0x1.a264ecbd19bcap-1, 0x1.27157bcead5ffp-1, 0x1.fbdb41d1162d8p-8, -0x1.2714fc5842bacp-1, -0x1.a26966211e63fp-1, 0x1.81432adae2bdap-9, 0x1.0705dda6fee93p-7, -0x1.0e8f8355af269p-9, 0x1.fffb7f89f6592p-1, }, 0x1.0d646028c2791p-3, 0x1.0d646028c2791p-3, 0x1.e6f37e5855cd2p-1, 0x1.33f269038c39cp-4, 0x1.3cfcf68d98992p-6},
  {"single far", 1, 0, 0x0p+0, {{10, {{0x1.8a395c781c21ap+9, 0x1.368ddaf36f33p+9}, {0x1.995158b3d687ap+9, 0x1.36ad8c34d917p+9}, {0x1.996b499eb101dp+9, 0x1.1eb3afe7c0a3p+9}, {0x1.8a6162f45a972p+9, 0x1.1f309fe77924ep+9}, }}, },
   1, 0, 0, {0x1.e24ff2d5ac3d6p+3, 0x1.c8353c9e0d05cp+2, 0x1.10d53c1955972p+0}, {-0x1.45e1ac63baeeep-1, 0x1.8ad6bd5bfd08ep-1, 0x1.b9346a13ea964p-7, -0x1.8ad42331d1216p-1, -0x1.45f149d6a25dfp-1, 0x1.fcacd0cb4aa3dp-8, 0x1.dd02dca6f3063p-7, -0x1.64b45f929601dp-8, 0x1.fff02b6c876d5p-1, }, 0x1.61a65c268ec61p+0, 0x1.61a65c268ec61p+0, 0x1.dbf4d7fd5c1f7p+1, 0x1.2df846feb5a04p-4, 0x1.bafa0aead623cp-4},
  {"heading", 1, 1, -0x1.7b664f2669e2fp+1, {{10, {{0x1.7a67a3c67aa2bp+9, 0x1.422f5cdb24dfbp+9}, {0x1.a95c0f5079ff6p+9, 0x1.42a665b092b4p+9}, {0x1.a9773db587434p+9, 0x1.12fabc70c4cc4p+9}, {0x1.7a929e74049c1p+9, 0x1.13110f85091f7p+9}, }}, },
   1, 0, 1, {0x1.cf81cc352878ep+3, 0x1.18c75c1145a04p+2, 0x1.1fb3d0291ba6fp+0}, {-0x1.f7f3dc1be450ep-1, 0x1.69ae366165edcp-3, 0x0p+0, -0x1.69ae366165edcp-3, -0x1.f7f3dc1be450ep-1, 0x0p+0, 0x0p+0, 0x0p+0, 0x1p+0, }, 0x1.7174c98871fd9p-3, 0x1.7174c98871fd9p-3, 0x1.f4p+9, 0x1.415970efb6e74p-2, 0x0p+0},
  {"multi", 2, 0, 0x0p+0, {{9, {{0x1.3df0c28e6807fp+9, 0x1.3aae1501b8a72p+9}, {0x1.5da1b69daf45ep+9, 0x1.3a70bbde25bd5p+9}, {0x1.5d831307c559ep+9, 0x1.1af08d660e6fp+9}, {0x1.3dc1c7d16dcaap+9, 0x1.1b163d7555ac7p+9}, }}, {10, {{0x1.81c9318801c01p+9, 0x1.3a7220c5e028ap+9}, {0x1.a1a51d55f12bdp+9, 0x1.3a92489420b23p+9}, {0x1.a1c092f17789fp+9, 0x1.1b0e4921d2e21p+9}, {0x1.81f3e89f31f8ep+9, 0x1.1acdc27d95cfep+9}, }}, },
   1, 1, 0, {0x1.f087928097424p+3, 0x1.00073ae7c044cp+2, 0x1.457630184f2ccp+0}, {-0x1.ff599eb9c47a1p-1, -0x1.71916023cfdebp-7, -0x1.9227b1a17826cp-5, 0x1.71750e2c31e5cp-7, -0x1.fff7a922b5c73p-1, 0x1.6a7d0ae3e8839p-12, -0x1.922951f88cf95p-5, -0x1.b4b7b3ed1e2acp-13, 0x1.ff61f56e756c9p-1, }, 0x1.c397e69b1fdf2p-5, 0x1.c397e69b1fdf2p-5, 0x1.9aa2240bc3b62p-4, 0x1.27a445f919282p-2, 0x0p+0},
};
}  // namespace

TEST_CASE("pose: weightedSolve off reproduces the pre-covariance solver exactly") {
  CameraModel cam = synthetic_camera_model(1600, 1200);
  double worst = 0;
  for (const RefCase& rc : kRefCases) {
    std::vector<TagIn> tags(size_t(rc.n));
    for (int k = 0; k < rc.n; ++k) {
      tags[size_t(k)].id = rc.tags[k].id;
      std::memcpy(tags[size_t(k)].corners, rc.tags[k].c, sizeof rc.tags[k].c);
      for (auto& c : tags[size_t(k)].corner_cov) c[0] = c[2] = 0.01 + 0.3 * k;   // must be ignored
    }
    PoseOptions o;
    o.weighted = false;
    o.heading = rc.heading ? PoseOptions::Heading::Always : PoseOptions::Heading::Off;
    o.max_ambiguity = 1.0;
    PoseSolver s;
    s.configure(&cam, &layout2026(), Pose3{}, o);
    std::vector<TagOut> out(size_t(rc.n));
    RobotPoseOut r;
    s.solve(tags.data(), rc.n, rc.heading ? std::optional<double>(rc.yaw) : std::nullopt, out.data(), r);
    INFO(rc.name);
    CHECK(int(r.valid) == rc.valid);
    CHECK(int(r.multi_tag) == rc.multi);
    CHECK(int(r.heading_constrained) == rc.hc);
    CHECK_FALSE(r.covariance_valid);
    CHECK(r.corr_xy == 0.0);
    CHECK(r.corr_xt == 0.0);
    CHECK(r.corr_yt == 0.0);
    const double got[] = {r.field_robot.t.x, r.field_robot.t.y, r.field_robot.t.z, r.std_x, r.std_y, r.std_theta,
                          r.reproj_px, r.ambiguity};
    const double want[] = {rc.t[0], rc.t[1], rc.t[2], rc.sx, rc.sy, rc.st, rc.reproj, rc.amb};
    for (size_t i = 0; i < std::size(got); ++i) {
      worst = std::max(worst, std::fabs(got[i] - want[i]));
      CHECK(got[i] == want[i]);
    }
    for (int i = 0; i < 9; ++i) {
      worst = std::max(worst, std::fabs(r.field_robot.R.m[i / 3][i % 3] - rc.R[i]));
      CHECK(r.field_robot.R.m[i / 3][i % 3] == rc.R[i]);
    }
    // ... and the wire carries no covariance.
    ObsHeader h;
    h.flags = uint8_t(kObsPoseValid | (r.covariance_valid ? kObsCovariance : 0));
    std::vector<uint8_t> pkt;
    build_obs_packet(h, r, tags.data(), out.data(), rc.n, pkt);
    CHECK(pkt[1] == kObsPoseValid);
    uint64_t corr = 0;
    std::memcpy(&corr, pkt.data() + 32, 8);
    CHECK(corr == 0u);
  }
  MESSAGE("weightedSolve off vs pre-change solver: max abs difference " << worst);
}

// The dashboard's 3D tag overlay ports CameraModel::distort_project to TypeScript
// (web/src/lib/pose3d.ts); web/src/lib/pose3d.test.ts asserts these same values.
TEST_CASE("camera model: distort_project golden values (shared with the dashboard's 3D overlay)") {
  CameraModel m = CameraModel::from({910.5, 0, 801.25, 0, 905.75, 652.5, 0, 0, 1},
                                    {-0.21, 0.09, 0.0012, -0.0007, -0.018, 0.03, -0.01, 0.004, 0.0009, -0.0004, 0.0006, 0.0002},
                                    1600, 1304);
  const double cases[][4] = {{0, 0, 801.25, 652.5},
                             {0.3, -0.2, 1066.127906108, 477.062584082},
                             {-0.55, 0.41, 345.651691834, 991.167118301},
                             {0.82, 0.6, 1427.367360008, 1110.266567510}};
  for (const auto& c : cases) {
    double u = 0, v = 0;
    m.distort_project(c[0], c[1], u, v);
    CHECK(u == doctest::Approx(c[2]).epsilon(1e-11));
    CHECK(v == doctest::Approx(c[3]).epsilon(1e-11));
  }
}

TEST_CASE("status: poseModel carries the solver's camera model and tag size, null when not calibrated") {
  CameraStatusData s;
  s.id = "cam0";
  CHECK(api::camera_status(s)["poseModel"].is_null());
  PoseModelData pm;
  pm.width = 1600;
  pm.height = 1304;
  pm.fx = 910.5;
  pm.fy = 905.75;
  pm.cx = 801.25;
  pm.cy = 652.5;
  pm.dist[0] = -0.21;
  pm.dist[11] = 0.0002;
  pm.tag_size_m = 0.1651;
  pm.max_ambiguity = 0.2;
  s.pose_model = pm;
  const json j = api::camera_status(s)["poseModel"];
  CHECK(j["width"] == 1600);
  CHECK(j["height"] == 1304);
  CHECK(j["fx"].get<double>() == 910.5);   // not rounded: the overlay projects with it
  CHECK(j["cy"].get<double>() == 652.5);
  REQUIRE(j["distCoeffs"].size() == 14);
  CHECK(j["distCoeffs"][0].get<double>() == -0.21);
  CHECK(j["distCoeffs"][11].get<double>() == 0.0002);
  CHECK(j["tagSizeM"].get<double>() == 0.1651);
  CHECK(j["maxAmbiguity"].get<double>() == 0.2);
}
