// Calibration library tests: synthetic ChArUco / chessboard views rendered through a known
// pinhole + distortion model must recover the intrinsics tightly.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <cmath>
#include <random>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

#include "orion/calib.h"

using namespace orion::calib;

namespace {

struct Cam {
  cv::Size size{1280, 960};
  cv::Mat K = (cv::Mat_<double>(3, 3) << 920.0, 0, 643.5, 0, 921.0, 478.0, 0, 0, 1);
  cv::Mat D = (cv::Mat_<double>(1, 5) << -0.11, 0.08, 0.0006, -0.0004, -0.02);
};

// Normalised undistorted ray (x, y) for every pixel of the distorted image (computed once).
const cv::Mat& ray_map(const Cam& c) {
  static cv::Mat m;
  if (!m.empty()) return m;
  std::vector<cv::Point2f> px;
  px.reserve(size_t(c.size.area()));
  for (int y = 0; y < c.size.height; ++y)
    for (int x = 0; x < c.size.width; ++x) px.emplace_back(float(x), float(y));
  std::vector<cv::Point2f> und;
  cv::undistortPoints(px, und, c.K, c.D, cv::noArray(), cv::noArray(),
                      cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-10));
  m = cv::Mat(c.size, CV_32FC2);
  for (int y = 0; y < c.size.height; ++y)
    for (int x = 0; x < c.size.width; ++x) m.at<cv::Vec2f>(y, x) = {und[size_t(y * c.size.width + x)].x, und[size_t(y * c.size.width + x)].y};
  return m;
}

// Render a planar board texture (metres -> texture px via `ppm`, origin at texture top-left)
// seen from pose (rvec, tvec) through the distorted camera. Supersampling via a 2x render.
cv::Mat render(const Cam& c, const cv::Mat& texture, double ppm, const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  // Plane z=0 in board frame: camera ray (x,y,1) hits board point (u,v) where
  // [x y 1]^T ~ [r1 r2 t] [u v 1]^T. Invert H = [r1 r2 t].
  cv::Matx33d H(R(0, 0), R(0, 1), tvec[0], R(1, 0), R(1, 1), tvec[1], R(2, 0), R(2, 1), tvec[2]);
  cv::Matx33d Hi = H.inv();
  const cv::Mat& rays = ray_map(c);
  cv::Mat mapx(c.size, CV_32F), mapy(c.size, CV_32F);
  for (int y = 0; y < c.size.height; ++y)
    for (int x = 0; x < c.size.width; ++x) {
      cv::Vec2f r = rays.at<cv::Vec2f>(y, x);
      cv::Vec3d b = Hi * cv::Vec3d(r[0], r[1], 1.0);
      if (b[2] <= 0) { mapx.at<float>(y, x) = -1; mapy.at<float>(y, x) = -1; continue; }
      mapx.at<float>(y, x) = float(b[0] / b[2] * ppm - 0.5);
      mapy.at<float>(y, x) = float(b[1] / b[2] * ppm - 0.5);
    }
  cv::Mat out;
  cv::remap(texture, out, mapx, mapy, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
            cv::Scalar(128));
  cv::Mat noisy;
  out.convertTo(noisy, CV_32F);
  cv::Mat n(noisy.size(), CV_32F);
  cv::randn(n, 0, 2.0);
  noisy += n;
  noisy.convertTo(out, CV_8U);
  return out;
}

cv::Mat charuco_texture(const Board& b, double ppm) {
  cv::aruco::CharucoBoard board(cv::Size(b.squares_x, b.squares_y), float(b.square_mm / 1000), float(b.marker_mm / 1000),
                                cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_100));
  board.setLegacyPattern(b.legacy);
  cv::Mat img;
  int w = int(std::lround(b.squares_x * b.square_mm / 1000 * ppm)), h = int(std::lround(b.squares_y * b.square_mm / 1000 * ppm));
  board.generateImage(cv::Size(w, h), img, 0, 1);
  // Blur slightly: texture is sampled with bilinear interpolation and heavy minification.
  cv::GaussianBlur(img, img, cv::Size(0, 0), 1.2);
  return img;
}

cv::Mat chess_texture(const Board& b, double ppm) {
  int nx = b.inner_x + 1, ny = b.inner_y + 1;
  double sq = b.square_mm / 1000 * ppm;
  // One-square white border so the outer corners are detectable.
  cv::Mat img(int(std::lround((ny + 2) * sq)), int(std::lround((nx + 2) * sq)), CV_8U, cv::Scalar(255));
  for (int y = 0; y < ny; ++y)
    for (int x = 0; x < nx; ++x)
      if ((x + y) % 2 == 0)
        cv::rectangle(img, cv::Point(int(std::lround((x + 1) * sq)), int(std::lround((y + 1) * sq))),
                      cv::Point(int(std::lround((x + 2) * sq)) - 1, int(std::lround((y + 2) * sq)) - 1), cv::Scalar(0), cv::FILLED);
  cv::GaussianBlur(img, img, cv::Size(0, 0), 1.2);
  return img;
}

// A spread of poses: board ~0.6-1.0 m away, tilted up to ~35 degrees, filling different areas.
std::vector<std::pair<cv::Vec3d, cv::Vec3d>> poses(double bw, double bh, int n, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(-1, 1);
  std::vector<std::pair<cv::Vec3d, cv::Vec3d>> out;
  for (int i = 0; i < n; ++i) {
    double z = 0.55 + 0.35 * (0.5 + 0.5 * u(rng));
    cv::Vec3d r(0.6 * u(rng), 0.6 * u(rng), 0.3 * u(rng));
    cv::Matx33d R;
    cv::Rodrigues(r, R);
    // Board centre position in camera frame, offset across the image.
    cv::Vec3d centre(0.45 * z * u(rng), 0.33 * z * u(rng), z);
    cv::Vec3d t = centre - R * cv::Vec3d(bw / 2, bh / 2, 0);
    out.emplace_back(r, t);
  }
  return out;
}

}  // namespace

TEST_CASE("board validation and geometry") {
  Board b;
  CHECK(b.validate().empty());
  CHECK(b.num_corners() == 35);
  CHECK(b.object_points().size() == 35);
  b.dictionary = "DICT_NOPE";
  CHECK_FALSE(b.validate().empty());
  b = Board{};
  b.marker_mm = 40;
  CHECK_FALSE(b.validate().empty());
  b = Board{};
  b.squares_x = 20;
  b.squares_y = 20;   // 200 markers > DICT_5X5_100
  CHECK_FALSE(b.validate().empty());
  Board c;
  c.type = Board::Type::Chessboard;
  CHECK(c.validate().empty());
  CHECK(c.num_corners() == 54);
  auto op = c.object_points();
  CHECK(op[1].x == doctest::Approx(0.03));
}

TEST_CASE("board SVG is true size and contains markers") {
  Board b;
  std::string svg = board_svg(b, 10);
  CHECK(svg.find("width=\"260.000mm\"") != std::string::npos);
  CHECK(svg.find("ChArUco 8x6") != std::string::npos);
  // 24 black squares + marker bits.
  CHECK(std::count(svg.begin(), svg.end(), '\n') > 200);
  b.legacy = true;
  CHECK(board_svg(b).find("legacy") != std::string::npos);
  Board c;
  c.type = Board::Type::Chessboard;
  CHECK(board_svg(c).find("Chessboard 9x6") != std::string::npos);
}

TEST_CASE("detect on garbage never throws") {
  Board b;
  cv::Mat empty;
  std::string err;
  CHECK_FALSE(detect(b, empty, &err).found);
  cv::Mat noise(480, 640, CV_8U);
  cv::randu(noise, 0, 255);
  CHECK_FALSE(detect(b, noise).found);
  cv::Mat color(10, 10, CV_8UC3);
  CHECK_FALSE(detect(b, color).found);
}

static void recover_intrinsics(Board b, const cv::Mat& tex, double ppm, double bw, double bh, unsigned seed) {
  Cam cam;
  std::vector<View> views;
  int found = 0;
  for (auto& [r, t] : poses(bw, bh, 30, seed)) {
    cv::Mat img = render(cam, tex, ppm, r, t);
    Detection d = detect(b, img);
    if (!d.found || int(d.ids.size()) < 12) continue;
    ++found;
    views.push_back({d.object_points, d.image_points});
  }
  INFO("views with board: " << found);
  REQUIRE(found >= 12);
  SolveResult res = solve(views, cam.size);
  REQUIRE(res.ok);
  INFO("rms " << res.rms << " fx " << res.camera_matrix.at<double>(0, 0) << " fy " << res.camera_matrix.at<double>(1, 1)
              << " cx " << res.camera_matrix.at<double>(0, 2) << " cy " << res.camera_matrix.at<double>(1, 2));
  CHECK(res.rms < 0.5);
  CHECK(std::fabs(res.camera_matrix.at<double>(0, 0) - 920.0) < 920.0 * 0.004);
  CHECK(std::fabs(res.camera_matrix.at<double>(1, 1) - 921.0) < 921.0 * 0.004);
  CHECK(std::fabs(res.camera_matrix.at<double>(0, 2) - 643.5) < 3.0);
  CHECK(std::fabs(res.camera_matrix.at<double>(1, 2) - 478.0) < 3.0);
  CHECK(std::fabs(res.dist_coeffs.at<double>(0) - (-0.11)) < 0.02);
  // Ray consistency over the area the board covered: undistort every observed corner with the
  // true and the recovered model and compare (in px at f). A residual common offset is a small
  // rotation, which is absorbed by extrinsics (cx/cy vs. tilt degeneracy), so it is removed.
  std::vector<cv::Point2f> all;
  for (const auto& v : views) all.insert(all.end(), v.image_points.begin(), v.image_points.end());
  std::vector<cv::Point2f> nt, nr;
  cv::undistortPoints(all, nt, cam.K, cam.D);
  cv::undistortPoints(all, nr, res.camera_matrix, res.dist_coeffs);
  cv::Point2d mean(0, 0);
  for (size_t i = 0; i < all.size(); ++i) mean += cv::Point2d(nr[i] - nt[i]) * 920.0;
  mean /= double(all.size());
  double worst = 0;
  for (size_t i = 0; i < all.size(); ++i)
    worst = std::max(worst, cv::norm(cv::Point2d(nr[i] - nt[i]) * 920.0 - mean));
  INFO("common offset " << mean << " px, worst ray difference " << worst << " px over " << all.size() << " corners");
  CHECK(cv::norm(mean) < 3.0);
  CHECK(worst < 0.5);
  CHECK(res.per_view.size() == views.size());
}

TEST_CASE("ChArUco synthetic views recover the intrinsics") {
  Board b;   // 8x6, 30/22 mm, DICT_5X5_100
  b.square_mm = 40;
  b.marker_mm = 30;
  const double ppm = 4000;   // texture px per metre
  recover_intrinsics(b, charuco_texture(b, ppm), ppm, 0.32, 0.24, 7);
}

TEST_CASE("legacy ChArUco pattern is detected only with the legacy flag") {
  Board b;
  b.squares_x = 6;   // even number of rows triggers the legacy difference
  b.squares_y = 6;
  b.square_mm = 40;
  b.marker_mm = 30;
  b.legacy = true;
  const double ppm = 4000;
  cv::Mat tex = charuco_texture(b, ppm);
  Cam cam;
  cv::Mat img = render(cam, tex, ppm, cv::Vec3d(0.1, -0.1, 0), cv::Vec3d(-0.12, -0.12, 0.6));
  Detection d = detect(b, img);
  CHECK(d.found);
  CHECK(d.ids.size() >= 20);
  Board nb = b;
  nb.legacy = false;
  Detection d2 = detect(nb, img);
  CHECK(d2.ids.size() < d.ids.size());
}

TEST_CASE("chessboard synthetic views recover the intrinsics") {
  Board b;
  b.type = Board::Type::Chessboard;
  b.square_mm = 30;
  const double ppm = 4000;
  // Texture origin is one square before the first square; shift so object point (0,0) = first inner corner.
  cv::Mat tex = chess_texture(b, ppm);
  // Inner corner (0,0) lies at texture (2 sq, 2 sq); render with the board frame offset.
  Cam cam;
  std::vector<View> views;
  const double sq = 0.03;
  for (auto& [r, t] : poses(0.3, 0.21, 22, 11)) {
    // Board frame used by render() has origin at texture (0,0); inner corner (0,0) is (2sq, 2sq).
    cv::Matx33d R;
    cv::Rodrigues(r, R);
    cv::Mat img = render(cam, tex, ppm, r, t);
    Detection d = detect(b, img);
    if (!d.found) continue;
    // Object points relative to the texture origin, for consistency with the render.
    for (auto& p : d.object_points) p += cv::Point3f(float(2 * sq), float(2 * sq), 0);
    views.push_back({d.object_points, d.image_points});
  }
  REQUIRE(views.size() >= 10);
  SolveResult res = solve(views, cam.size);
  REQUIRE(res.ok);
  INFO("rms " << res.rms << " fx " << res.camera_matrix.at<double>(0, 0));
  CHECK(res.rms < 0.5);
  CHECK(std::fabs(res.camera_matrix.at<double>(0, 0) - 920.0) < 920.0 * 0.004);
  CHECK(std::fabs(res.camera_matrix.at<double>(0, 2) - 643.5) < 3.0);
}

TEST_CASE("solver rejects an outlier view") {
  Cam cam;
  Board b;
  b.square_mm = 40;
  b.marker_mm = 30;
  auto obj = b.object_points();
  std::vector<View> views;
  std::mt19937 rng(3);
  std::normal_distribution<float> nd(0, 0.15f);
  for (auto& [r, t] : poses(0.32, 0.24, 14, 5)) {
    std::vector<cv::Point2f> img;
    cv::projectPoints(obj, r, t, cam.K, cam.D, img);
    for (auto& p : img) p += cv::Point2f(nd(rng), nd(rng));
    views.push_back({obj, img});
  }
  // Corrupt one view badly (wrong correspondences: shuffled ids).
  std::shuffle(views[3].image_points.begin(), views[3].image_points.end(), rng);
  SolveResult res = solve(views, cam.size);
  REQUIRE(res.ok);
  CHECK(res.rejected[3]);
  CHECK(res.used_views >= 12);
  CHECK(res.per_view[3] > 5.0);
  CHECK(res.rms < 0.3);
  CHECK(std::fabs(res.camera_matrix.at<double>(0, 0) - 920.0) < 3.0);
  // Too few views
  std::vector<View> few(views.begin(), views.begin() + 3);
  SolveResult r2 = solve(few, cam.size);
  CHECK_FALSE(r2.ok);
  CHECK_FALSE(r2.error.empty());
}

TEST_CASE("a view is only called rejected when the result leaves it out") {
  Cam cam;
  Board b;
  b.square_mm = 40;
  b.marker_mm = 30;
  auto obj = b.object_points();
  std::vector<View> views;
  std::mt19937 rng(3);
  std::normal_distribution<float> nd(0, 0.15f);
  for (auto& [r, t] : poses(0.32, 0.24, 5, 5)) {
    std::vector<cv::Point2f> img;
    cv::projectPoints(obj, r, t, cam.K, cam.D, img);
    for (auto& p : img) p += cv::Point2f(nd(rng), nd(rng));
    views.push_back({obj, img});
  }
  // One bad view among the minimum number of views: there are too few without it, so it stays in.
  for (auto& p : views[3].image_points) p += cv::Point2f(12 * nd(rng), 12 * nd(rng));
  SolveResult res = solve(views, cam.size);
  REQUIRE(res.ok);
  INFO("rms " << res.rms << " view 3 " << res.per_view[3]);
  CHECK(res.used_views == 5);
  CHECK(std::count(res.rejected.begin(), res.rejected.end(), true) == 0);
}

TEST_CASE("a view with only one line of corners does not spoil the solve") {
  // A board partly out of the picture can leave a single column of ChArUco corners.
  Cam cam;
  Board b;
  b.squares_x = 5;
  b.squares_y = 7;
  b.square_mm = 40;
  b.marker_mm = 30;
  auto obj = b.object_points();
  std::vector<View> views;
  std::mt19937 rng(3);
  std::normal_distribution<float> nd(0, 0.15f);
  for (auto& [r, t] : poses(0.2, 0.28, 14, 5)) {
    std::vector<cv::Point2f> img;
    cv::projectPoints(obj, r, t, cam.K, cam.D, img);
    for (auto& p : img) p += cv::Point2f(nd(rng), nd(rng));
    views.push_back({obj, img});
  }
  View line;
  for (size_t i = 0; i < obj.size(); i += 4) {   // 4 corners per row: the first column
    line.object_points.push_back(obj[i]);
    line.image_points.push_back(views[2].image_points[i]);
  }
  REQUIRE(line.object_points.size() == 6);
  Session s(b, cam.size, false);
  CHECK(int(line.object_points.size()) >= s.min_corners());   // such a view is captured
  views.push_back(line);
  SolveResult res = solve(views, cam.size);
  INFO("error: " << res.error << ", rms " << res.rms);
  REQUIRE(res.ok);
  CHECK(res.rms < 0.3);
  CHECK(std::fabs(res.camera_matrix.at<double>(0, 0) - 920.0) < 5.0);
}

TEST_CASE("session: steady + novel auto-capture, coverage, remove") {
  Board b;
  Session s(b, cv::Size(1280, 960), true);
  auto obj = b.object_points();
  Cam cam;
  std::vector<cv::Point2f> img;
  cv::projectPoints(obj, cv::Vec3d(0.1, 0.2, 0), cv::Vec3d(-0.1, -0.08, 0.6), cam.K, cam.D, img);
  Detection d;
  d.found = true;
  for (size_t i = 0; i < obj.size(); ++i) {
    d.ids.push_back(int(i));
    d.image_points.push_back(img[i]);
    d.object_points.push_back(obj[i]);
  }
  int64_t t = 10'000'000;
  bool captured = false;
  for (int k = 0; k < 4 && !captured; ++k) captured = s.feed(d, t += 33'000);
  CHECK(captured);
  CHECK(s.captures().size() == 1);
  // Same view again: not novel -> no capture.
  t += 2'000'000;
  bool again = false;
  for (int k = 0; k < 10; ++k) again |= s.feed(d, t += 33'000);
  CHECK_FALSE(again);
  CHECK(s.live().novelty < 0.25);
  // Moving board -> not steady.
  Detection moving = d;
  for (int k = 0; k < 5; ++k) {
    for (auto& p : moving.image_points) p.x += 10;
    s.feed(moving, t += 33'000);
    CHECK_FALSE(s.live().steady);
  }
  // No board.
  Detection none;
  CHECK_FALSE(s.feed(none, t += 33'000));
  CHECK_FALSE(s.live().board_found);
  CHECK_FALSE(s.capture_latest());
  s.feed(d, t += 33'000);
  CHECK(s.capture_latest());
  auto cov = s.coverage();
  double sum = 0;
  for (double c : cov) sum += c;
  CHECK(sum > 0);
  int id = s.captures().front().id;
  CHECK(s.remove(id));
  CHECK_FALSE(s.remove(id));
  CHECK(s.captures().size() == 1);
}
