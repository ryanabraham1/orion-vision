#include "orion/calib.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

namespace orion::calib {

namespace {

bool dictionary_id(const std::string& name, int& id) {
  static const std::map<std::string, int> m = {
      {"DICT_4X4_50", cv::aruco::DICT_4X4_50},       {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
      {"DICT_4X4_250", cv::aruco::DICT_4X4_250},     {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
      {"DICT_5X5_50", cv::aruco::DICT_5X5_50},       {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
      {"DICT_5X5_250", cv::aruco::DICT_5X5_250},     {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
      {"DICT_6X6_50", cv::aruco::DICT_6X6_50},       {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
      {"DICT_6X6_250", cv::aruco::DICT_6X6_250},     {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
      {"DICT_7X7_50", cv::aruco::DICT_7X7_50},       {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
      {"DICT_7X7_250", cv::aruco::DICT_7X7_250},     {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
      {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
      {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11},
  };
  auto it = m.find(name);
  if (it == m.end()) return false;
  id = it->second;
  return true;
}

cv::aruco::CharucoBoard make_charuco(const Board& b) {
  int did = cv::aruco::DICT_5X5_100;
  dictionary_id(b.dictionary, did);
  cv::aruco::CharucoBoard board(cv::Size(b.squares_x, b.squares_y), float(b.square_mm / 1000.0),
                                float(b.marker_mm / 1000.0), cv::aruco::getPredefinedDictionary(did));
  board.setLegacyPattern(b.legacy);
  return board;
}

}  // namespace

std::string Board::validate() const {
  if (type == Type::Charuco) {
    int did;
    if (!dictionary_id(dictionary, did)) return "unknown dictionary " + dictionary;
    if (squares_x < 3 || squares_y < 3 || squares_x > 40 || squares_y > 40) return "squaresX/Y must be in [3, 40]";
    if (!(square_mm > 1 && square_mm < 1000)) return "squareLengthMm out of range";
    if (!(marker_mm > 0.5 && marker_mm < square_mm)) return "markerLengthMm must be smaller than squareLengthMm";
    // Enough markers in the dictionary?
    int markers = (squares_x * squares_y) / 2;
    auto dict = cv::aruco::getPredefinedDictionary(did);
    if (markers > dict.bytesList.rows) return "board needs more markers than the dictionary has";
  } else {
    if (inner_x < 2 || inner_y < 2 || inner_x > 40 || inner_y > 40) return "innerCornersX/Y must be in [2, 40]";
    if (!(square_mm > 1 && square_mm < 1000)) return "squareLengthMm out of range";
  }
  return "";
}

int Board::num_corners() const {
  return type == Type::Charuco ? (squares_x - 1) * (squares_y - 1) : inner_x * inner_y;
}

std::vector<cv::Point3f> Board::object_points() const {
  std::vector<cv::Point3f> out;
  if (type == Type::Charuco) {
    auto board = make_charuco(*this);
    return board.getChessboardCorners();
  }
  const float s = float(square_mm / 1000.0);
  for (int y = 0; y < inner_y; ++y)
    for (int x = 0; x < inner_x; ++x) out.emplace_back(x * s, y * s, 0.f);
  return out;
}

Detection detect(const Board& b, const cv::Mat& gray, std::string* err) {
  Detection d;
  try {
    if (gray.empty() || gray.type() != CV_8UC1) {
      if (err) *err = "expected 8-bit gray image";
      return d;
    }
    if (b.type == Board::Type::Charuco) {
      auto board = make_charuco(b);
      cv::aruco::CharucoParameters cp;
      cv::aruco::DetectorParameters dp;
      dp.cornerRefinementMethod = cv::aruco::CORNER_REFINE_NONE;
      cv::aruco::CharucoDetector det(board, cp, dp);
      std::vector<cv::Point2f> corners;
      std::vector<int> ids;
      det.detectBoard(gray, corners, ids);
      if (ids.size() >= 4) {
        auto obj = board.getChessboardCorners();
        for (size_t i = 0; i < ids.size(); ++i) {
          if (ids[i] < 0 || size_t(ids[i]) >= obj.size()) continue;
          d.ids.push_back(ids[i]);
          d.image_points.push_back(corners[i]);
          d.object_points.push_back(obj[size_t(ids[i])]);
        }
        d.found = d.ids.size() >= 4;
      }
    } else {
      std::vector<cv::Point2f> corners;
      bool ok = cv::findChessboardCornersSB(gray, cv::Size(b.inner_x, b.inner_y), corners,
                                            cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_EXHAUSTIVE |
                                                cv::CALIB_CB_ACCURACY);
      if (ok && int(corners.size()) == b.inner_x * b.inner_y) {
        auto obj = b.object_points();
        for (size_t i = 0; i < corners.size(); ++i) {
          d.ids.push_back(int(i));
          d.image_points.push_back(corners[i]);
          d.object_points.push_back(obj[i]);
        }
        d.found = true;
      }
    }
  } catch (const cv::Exception& e) {
    if (err) *err = e.what();
    d = Detection{};
  }
  return d;
}

std::string board_svg(const Board& b, double margin) {
  std::ostringstream s;
  s.setf(std::ios::fixed);
  s.precision(3);
  const double sq = b.square_mm;
  int nx, ny;
  if (b.type == Board::Type::Charuco) {
    nx = b.squares_x;
    ny = b.squares_y;
  } else {
    nx = b.inner_x + 1;
    ny = b.inner_y + 1;
  }
  const double W = nx * sq + 2 * margin, H = ny * sq + 2 * margin + 8;
  s << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << W
    << "mm\" height=\"" << H << "mm\" viewBox=\"0 0 " << W << " " << H << "\">\n";
  s << "<rect x=\"0\" y=\"0\" width=\"" << W << "\" height=\"" << H << "\" fill=\"white\"/>\n";
  if (b.type == Board::Type::Chessboard) {
    for (int y = 0; y < ny; ++y)
      for (int x = 0; x < nx; ++x)
        if ((x + y) % 2 == 0)
          s << "<rect x=\"" << margin + x * sq << "\" y=\"" << margin + y * sq << "\" width=\"" << sq << "\" height=\""
            << sq << "\" fill=\"black\"/>\n";
    s << "<text x=\"" << margin << "\" y=\"" << H - 3 << "\" font-size=\"4\" font-family=\"sans-serif\">Chessboard "
      << b.inner_x << "x" << b.inner_y << " inner corners, square " << sq << " mm — print at 100% scale</text>\n";
  } else {
    auto board = make_charuco(b);
    const auto& ids = board.getIds();
    const auto& objs = board.getObjPoints();   // marker corners, metres
    std::vector<std::vector<bool>> white(size_t(ny), std::vector<bool>(size_t(nx), false));
    for (size_t m = 0; m < objs.size(); ++m) {
      cv::Point3f c(0, 0, 0);
      for (const auto& p : objs[m]) c += p;
      c *= 0.25f;
      int cx = int(c.x * 1000.0 / sq), cy = int(c.y * 1000.0 / sq);
      if (cx >= 0 && cx < nx && cy >= 0 && cy < ny) white[size_t(cy)][size_t(cx)] = true;
    }
    for (int y = 0; y < ny; ++y)
      for (int x = 0; x < nx; ++x)
        if (!white[size_t(y)][size_t(x)])
          s << "<rect x=\"" << margin + x * sq << "\" y=\"" << margin + y * sq << "\" width=\"" << sq << "\" height=\""
            << sq << "\" fill=\"black\"/>\n";
    const auto& dict = board.getDictionary();
    const int bits = dict.markerSize;
    for (size_t m = 0; m < objs.size(); ++m) {
      cv::Mat img;
      cv::aruco::generateImageMarker(dict, ids[m], bits + 2, img, 1);
      double x0 = objs[m][0].x * 1000.0, y0 = objs[m][0].y * 1000.0;
      const double cell = b.marker_mm / (bits + 2);
      for (int r = 0; r < bits + 2; ++r)
        for (int c = 0; c < bits + 2; ++c)
          if (img.at<uint8_t>(r, c) < 128)
            s << "<rect x=\"" << margin + x0 + c * cell << "\" y=\"" << margin + y0 + r * cell << "\" width=\""
              << cell + 0.01 << "\" height=\"" << cell + 0.01 << "\" fill=\"black\"/>\n";
    }
    s << "<text x=\"" << margin << "\" y=\"" << H - 3 << "\" font-size=\"4\" font-family=\"sans-serif\">ChArUco "
      << nx << "x" << ny << ", square " << sq << " mm, marker " << b.marker_mm << " mm, " << b.dictionary
      << (b.legacy ? ", legacy pattern" : "") << " — print at 100% scale</text>\n";
  }
  s << "</svg>\n";
  return s.str();
}

// Corners on a single line do not determine the board's pose; OpenCV then fails the whole solve.
static bool on_one_line(const std::vector<cv::Point3f>& pts) {
  cv::Point3f dir(0, 0, 0);
  for (const auto& p : pts)
    if (cv::norm(p - pts[0]) > cv::norm(dir)) dir = p - pts[0];
  for (const auto& p : pts)
    if (cv::norm(dir.cross(p - pts[0])) > 1e-3 * dir.dot(dir)) return false;
  return true;
}

SolveResult solve(const std::vector<View>& views, cv::Size size, const SolveOptions& opt) {
  SolveResult r;
  r.per_view.assign(views.size(), 0.0);
  r.rejected.assign(views.size(), false);
  std::vector<int> idx;
  std::vector<bool> usable(views.size(), false);
  for (size_t i = 0; i < views.size(); ++i)
    if (views[i].object_points.size() >= 6 && views[i].object_points.size() == views[i].image_points.size() &&
        !on_one_line(views[i].object_points)) {
      usable[i] = true;
      idx.push_back(int(i));
    } else {
      r.rejected[i] = true;
    }
  int flags = opt.rational_model ? cv::CALIB_RATIONAL_MODEL : 0;
  if (opt.fix_aspect) flags |= cv::CALIB_FIX_ASPECT_RATIO;
  try {
    for (int round = 0; round < 2; ++round) {
      if (int(idx.size()) < opt.min_views) {
        r.error = "need at least " + std::to_string(opt.min_views) + " usable views (have " + std::to_string(idx.size()) + ")";
        return r;
      }
      std::vector<std::vector<cv::Point3f>> obj;
      std::vector<std::vector<cv::Point2f>> img;
      for (int i : idx) {
        obj.push_back(views[size_t(i)].object_points);
        img.push_back(views[size_t(i)].image_points);
      }
      cv::Mat K = cv::Mat::eye(3, 3, CV_64F), D;
      std::vector<cv::Mat> rv, tv;
      cv::Mat std_in, std_ex, per_view;
      double rms = cv::calibrateCamera(obj, img, size, K, D, rv, tv, std_in, std_ex, per_view, flags,
                                       cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-12));
      r.camera_matrix = K;
      r.dist_coeffs = D.reshape(1, 1);
      r.rms = rms;
      std::vector<double> errs;
      for (size_t k = 0; k < idx.size(); ++k) {
        double e = per_view.at<double>(int(k));
        r.per_view[size_t(idx[k])] = e;
        errs.push_back(e);
      }
      // Errors for rejected views (reproject with solved intrinsics via solvePnP).
      for (size_t i = 0; i < views.size(); ++i) {
        if (std::find(idx.begin(), idx.end(), int(i)) != idx.end()) continue;
        if (!usable[i]) continue;
        cv::Mat rvec, tvec;
        if (cv::solvePnP(views[i].object_points, views[i].image_points, K, D, rvec, tvec)) {
          std::vector<cv::Point2f> proj;
          cv::projectPoints(views[i].object_points, rvec, tvec, K, D, proj);
          double s = 0;
          for (size_t p = 0; p < proj.size(); ++p) {
            cv::Point2f d = proj[p] - views[i].image_points[p];
            s += d.dot(d);
          }
          r.per_view[i] = std::sqrt(s / double(proj.size()));
        }
      }
      r.used_views = int(idx.size());
      if (round == 1) break;
      std::vector<double> sorted = errs;
      std::nth_element(sorted.begin(), sorted.begin() + long(sorted.size() / 2), sorted.end());
      double med = sorted[sorted.size() / 2];
      double thr = std::max(1.0, opt.outlier_factor * med);
      std::vector<int> keep;
      for (size_t k = 0; k < idx.size(); ++k)
        if (!(errs[k] > thr)) keep.push_back(idx[k]);
      if (keep.size() == idx.size() || int(keep.size()) < opt.min_views) break;
      for (size_t k = 0; k < idx.size(); ++k)
        if (errs[k] > thr) r.rejected[size_t(idx[k])] = true;
      idx = keep;
    }
    r.ok = std::isfinite(r.rms) && r.camera_matrix.at<double>(0, 0) > 0;
    if (!r.ok) r.error = "solver did not converge";
  } catch (const cv::Exception& e) {
    r.ok = false;
    r.error = std::string("calibrateCamera failed: ") + e.what();
  }
  return r;
}

// ---- session -----------------------------------------------------------------------------------

Session::Session(const Board& b, cv::Size size, bool auto_capture, int cols, int rows)
    : board_(b), size_(size), auto_(auto_capture), cols_(cols), rows_(rows), cover_(size_t(cols * rows), 0.0) {}

int Session::min_corners() const {
  return board_.type == Board::Type::Charuco ? std::max(6, board_.num_corners() / 4) : board_.num_corners();
}

std::vector<double> Session::coverage() const {
  std::vector<double> out(cover_.size());
  for (size_t i = 0; i < cover_.size(); ++i) out[i] = std::min(1.0, cover_[i] / 6.0);
  return out;
}

double Session::novelty_of(const std::vector<cv::Point2f>& pts) const {
  if (pts.empty()) return 0;
  auto cov = coverage();
  double s = 0;
  for (const auto& p : pts) {
    int cx = std::clamp(int(p.x / size_.width * cols_), 0, cols_ - 1);
    int cy = std::clamp(int(p.y / size_.height * rows_), 0, rows_ - 1);
    s += 1.0 - cov[size_t(cy * cols_ + cx)];
  }
  double n = s / double(pts.size());
  // Pose diversity: a view whose board tilt differs from every capture is novel even over
  // covered cells (needed to constrain the focal length).
  if (!captures_.empty() && pts.size() >= 4) {
    auto spread = [](const std::vector<cv::Point2f>& p) {
      cv::RotatedRect r = cv::minAreaRect(p);
      return std::min(r.size.width, r.size.height) / std::max(1.0f, std::max(r.size.width, r.size.height));
    };
    double asp = spread(pts);
    double best = 1e9;
    for (const auto& c : captures_) best = std::min(best, std::fabs(spread(c.view.image_points) - asp));
    n = std::max(n, std::min(1.0, best * 2.0));
  }
  return n;
}

void Session::add_capture(const Detection& d) {
  Capture c;
  c.id = next_id_++;
  c.view.object_points = d.object_points;
  c.view.image_points = d.image_points;
  for (const auto& p : d.image_points) {
    int cx = std::clamp(int(p.x / size_.width * cols_), 0, cols_ - 1);
    int cy = std::clamp(int(p.y / size_.height * rows_), 0, rows_ - 1);
    cover_[size_t(cy * cols_ + cx)] += 1.0;
  }
  captures_.push_back(std::move(c));
}

bool Session::feed(const Detection& d, int64_t t_us) {
  last_ = d;
  live_ = Live{};
  live_.board_found = d.found && int(d.ids.size()) >= min_corners();
  live_.corners = d.image_points;
  if (!live_.board_found) {
    steady_count_ = 0;
    prev_pts_.clear();
    prev_ids_.clear();
    return false;
  }
  // Steady: the same corners moved < 1.5 px on average since the previous detection.
  double sum = 0;
  int n = 0;
  for (size_t i = 0; i < d.ids.size(); ++i) {
    auto it = std::find(prev_ids_.begin(), prev_ids_.end(), d.ids[i]);
    if (it == prev_ids_.end()) continue;
    cv::Point2f diff = d.image_points[i] - prev_pts_[size_t(it - prev_ids_.begin())];
    sum += std::sqrt(diff.dot(diff));
    ++n;
  }
  if (n >= int(d.ids.size()) / 2 && n > 0 && sum / n < 1.5) ++steady_count_;
  else steady_count_ = 0;
  prev_pts_ = d.image_points;
  prev_ids_ = d.ids;
  live_.steady = steady_count_ >= 2;
  live_.novelty = novelty_of(d.image_points);
  if (auto_ && live_.steady && live_.novelty > 0.25 && t_us - last_capture_t_ > 1'000'000) {
    add_capture(d);
    last_capture_t_ = t_us;
    steady_count_ = 0;
    return true;
  }
  return false;
}

bool Session::capture_latest() {
  if (!(last_.found && int(last_.ids.size()) >= min_corners())) return false;
  add_capture(last_);
  return true;
}

bool Session::remove(int id) {
  auto it = std::find_if(captures_.begin(), captures_.end(), [&](const Capture& c) { return c.id == id; });
  if (it == captures_.end()) return false;
  for (const auto& p : it->view.image_points) {
    int cx = std::clamp(int(p.x / size_.width * cols_), 0, cols_ - 1);
    int cy = std::clamp(int(p.y / size_.height * rows_), 0, rows_ - 1);
    cover_[size_t(cy * cols_ + cx)] = std::max(0.0, cover_[size_t(cy * cols_ + cx)] - 1.0);
  }
  captures_.erase(it);
  return true;
}

}  // namespace orion::calib
