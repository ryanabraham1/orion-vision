#include "pipeline/calibration_service.h"

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <ctime>

#include <opencv2/core.hpp>

#include "core/fs.h"
#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"

namespace orion {

namespace {

std::string iso_now() {
  // Wall time only for display; the Pi may not know it (then 1970 -> null).
  std::time_t t = std::time(nullptr);
  if (t < 1'600'000'000) return "";
  char buf[32];
  std::tm tm;
  gmtime_r(&t, &tm);
  std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", &tm);
  return buf;
}

std::vector<double> num_array(const json& j, const char* what) {
  if (!j.is_array()) throw ConfigError(std::string(what) + " must be an array of numbers");
  std::vector<double> v;
  for (const auto& e : j) {
    if (!e.is_number()) throw ConfigError(std::string(what) + " must be an array of numbers");
    v.push_back(e.get<double>());
  }
  return v;
}

// OpenCV-style matrix object {"rows","cols","data":[...]} or a plain array.
std::vector<double> mat_data(const json& j, const char* what) {
  if (j.is_object() && j.contains("data")) return num_array(j["data"], what);
  if (j.is_array()) {
    // allow [[...],[...]] nested rows
    std::vector<double> v;
    for (const auto& e : j) {
      if (e.is_array())
        for (const auto& x : e) {
          if (!x.is_number()) throw ConfigError(std::string(what) + " must contain numbers");
          v.push_back(x.get<double>());
        }
      else if (e.is_number())
        v.push_back(e.get<double>());
      else
        throw ConfigError(std::string(what) + " must contain numbers");
    }
    return v;
  }
  throw ConfigError(std::string(what) + " missing or not a matrix");
}

int to_int_dim(const json& j, const char* what) {
  if (!j.is_number()) throw ConfigError(std::string(what) + " must be a number");
  double d = j.get<double>();
  if (!(d >= 16 && d <= 10000) || d != std::floor(d)) throw ConfigError(std::string(what) + " out of range");
  return int(d);
}

}  // namespace

std::string validate_calibration(const Calibration& c) {
  if (c.width < 16 || c.height < 16 || c.width > 10000 || c.height > 10000) return "width/height out of range";
  if (c.K.size() != 9) return "cameraMatrix must have 9 elements";
  for (double v : c.K)
    if (!std::isfinite(v)) return "cameraMatrix contains NaN/inf";
  const double fx = c.K[0], fy = c.K[4], cx = c.K[2], cy = c.K[5];
  if (!(fx > 1 && fy > 1 && fx < 1e6 && fy < 1e6)) return "focal length out of range";
  if (fx / fy > 3 || fy / fx > 3) return "fx/fy ratio implausible";
  if (!(cx > 0 && cx < c.width && cy > 0 && cy < c.height)) return "principal point outside the image";
  if (std::fabs(c.K[1]) > 1e-6 * fx * 1e3 || c.K[3] != 0 || c.K[6] != 0 || c.K[7] != 0 || c.K[8] != 1)
    return "cameraMatrix is not of the form [fx s cx; 0 fy cy; 0 0 1]";
  static const std::vector<size_t> ok_sizes = {4, 5, 8, 12, 14};
  if (std::find(ok_sizes.begin(), ok_sizes.end(), c.dist.size()) == ok_sizes.end())
    return "distCoeffs must have 4, 5, 8, 12 or 14 elements";
  for (double v : c.dist)
    if (!std::isfinite(v) || std::fabs(v) > 1e4) return "distCoeffs contains NaN/inf or absurd values";
  if (!std::isfinite(c.rms) || c.rms < 0) return "rmsErrorPx invalid";
  return "";
}

json board_to_json(const calib::Board& b) {
  if (b.type == calib::Board::Type::Charuco)
    return {{"type", "charuco"},          {"squaresX", b.squares_x},     {"squaresY", b.squares_y},
            {"squareLengthMm", b.square_mm}, {"markerLengthMm", b.marker_mm}, {"dictionary", b.dictionary},
            {"legacyPattern", b.legacy}};
  return {{"type", "chessboard"}, {"innerCornersX", b.inner_x}, {"innerCornersY", b.inner_y}, {"squareLengthMm", b.square_mm}};
}

calib::Board board_from_json(const json& j) {
  if (!j.is_object()) throw ConfigError("board must be an object");
  calib::Board b;
  auto num = [&](const char* k, double& out) {
    if (!j.contains(k)) return;
    if (!j[k].is_number()) throw ConfigError(std::string("board.") + k + " must be a number");
    out = j[k].get<double>();
  };
  auto integer = [&](const char* k, int& out) {
    if (!j.contains(k)) return;
    if (!j[k].is_number_integer()) throw ConfigError(std::string("board.") + k + " must be an integer");
    long long v = j[k].get<long long>();
    if (v < 0 || v > 1000) throw ConfigError(std::string("board.") + k + " out of range");
    out = int(v);
  };
  std::string type = "charuco";
  if (j.contains("type")) {
    if (!j["type"].is_string()) throw ConfigError("board.type must be a string");
    type = j["type"].get<std::string>();
  }
  if (type == "charuco") {
    b.type = calib::Board::Type::Charuco;
    integer("squaresX", b.squares_x);
    integer("squaresY", b.squares_y);
    num("squareLengthMm", b.square_mm);
    num("markerLengthMm", b.marker_mm);
    if (j.contains("dictionary")) {
      if (!j["dictionary"].is_string()) throw ConfigError("board.dictionary must be a string");
      b.dictionary = j["dictionary"].get<std::string>();
    }
    if (j.contains("legacyPattern")) {
      if (!j["legacyPattern"].is_boolean()) throw ConfigError("board.legacyPattern must be a boolean");
      b.legacy = j["legacyPattern"].get<bool>();
    }
  } else if (type == "chessboard") {
    b.type = calib::Board::Type::Chessboard;
    integer("innerCornersX", b.inner_x);
    integer("innerCornersY", b.inner_y);
    num("squareLengthMm", b.square_mm);
  } else {
    throw ConfigError("board.type must be \"charuco\" or \"chessboard\"");
  }
  std::string e = b.validate();
  if (!e.empty()) throw ConfigError("board: " + e);
  return b;
}

std::vector<std::string> calibration_warnings(const Calibration& c) {
  std::vector<std::string> out;
  if (c.num_views > 0 && c.num_views < 15)
    out.push_back("Made from only " + std::to_string(c.num_views) +
                  " views. The error looks low with few views even when the calibration is poor; use 25 or more that "
                  "cover the whole image");
  if (c.width * c.height < 640 * 480)
    out.push_back("Made at " + std::to_string(c.width) + "x" + std::to_string(c.height) +
                  ". Below 640x480 the corners are too coarse for an accurate calibration, and tags are lost at short range");
  if (c.rms > 1.5) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.1f", c.rms);
    out.push_back(std::string("The error is high (") + buf + " px): the board was moving, bent, or its size was entered wrong");
  }
  return out;
}

json calibration_to_json(const Calibration& c) {
  const double fx = c.K.size() == 9 ? c.K[0] : 1, fy = c.K.size() == 9 ? c.K[4] : 1;
  const double hx = c.width / (2 * fx), hy = c.height / (2 * fy);
  const double r2d = 180.0 / M_PI;
  json j = {{"camera", c.camera},
            {"width", c.width},
            {"height", c.height},
            {"createdAt", c.created_at ? json(*c.created_at) : json(nullptr)},
            {"cameraMatrix", c.K},
            {"distCoeffs", c.dist},
            {"rmsErrorPx", c.rms},
            {"perViewErrorsPx", c.per_view},
            {"numViews", c.num_views},
            {"fovDeg",
             {{"horizontal", 2 * std::atan(hx) * r2d},
              {"vertical", 2 * std::atan(hy) * r2d},
              {"diagonal", 2 * std::atan(std::sqrt(hx * hx + hy * hy)) * r2d}}},
            {"board", c.board},
            {"source", c.source},
            {"warnings", calibration_warnings(c)}};
  return j;
}

Calibration calibration_from_native(const json& j, const std::string& camera) {
  if (!j.is_object()) throw ConfigError("calibration must be a JSON object");
  Calibration c;
  c.camera = camera;
  if (!j.contains("width") || !j.contains("height")) throw ConfigError("width and height are required");
  c.width = to_int_dim(j["width"], "width");
  c.height = to_int_dim(j["height"], "height");
  if (!j.contains("cameraMatrix")) throw ConfigError("cameraMatrix is required");
  c.K = mat_data(j["cameraMatrix"], "cameraMatrix");
  if (!j.contains("distCoeffs")) throw ConfigError("distCoeffs is required");
  c.dist = mat_data(j["distCoeffs"], "distCoeffs");
  if (j.contains("rmsErrorPx") && !j["rmsErrorPx"].is_null()) {
    if (!j["rmsErrorPx"].is_number()) throw ConfigError("rmsErrorPx must be a number");
    c.rms = j["rmsErrorPx"].get<double>();
  }
  if (j.contains("perViewErrorsPx") && !j["perViewErrorsPx"].is_null()) c.per_view = num_array(j["perViewErrorsPx"], "perViewErrorsPx");
  if (j.contains("numViews") && j["numViews"].is_number_integer()) c.num_views = j["numViews"].get<int>();
  if (j.contains("createdAt") && j["createdAt"].is_string()) c.created_at = j["createdAt"].get<std::string>();
  if (j.contains("board") && j["board"].is_object()) c.board = board_to_json(board_from_json(j["board"]));
  if (j.contains("source") && j["source"].is_string() && j["source"] == "import") c.source = "import";
  std::string e = validate_calibration(c);
  if (!e.empty()) throw ConfigError(e);
  return c;
}

Calibration parse_calibration_upload(const json& j, const std::string& camera) {
  if (!j.is_object()) throw ConfigError("calibration must be a JSON object");
  // Native
  if (j.contains("cameraMatrix")) {
    Calibration c = calibration_from_native(j, camera);
    return c;
  }
  Calibration c;
  c.camera = camera;
  c.source = "import";
  c.created_at = iso_now().empty() ? std::nullopt : std::optional<std::string>(iso_now());
  if (j.contains("cameraIntrinsics") && j.contains("resolution")) {
    // PhotonVision CameraCalibrationCoefficients (2024+: distCoeffs; 2023: cameraExtrinsics).
    const json& r = j["resolution"];
    if (!r.is_object() || !r.contains("width") || !r.contains("height")) throw ConfigError("resolution.width/height required");
    c.width = to_int_dim(r["width"], "resolution.width");
    c.height = to_int_dim(r["height"], "resolution.height");
    c.K = mat_data(j["cameraIntrinsics"], "cameraIntrinsics");
    if (j.contains("distCoeffs")) c.dist = mat_data(j["distCoeffs"], "distCoeffs");
    else if (j.contains("cameraExtrinsics")) c.dist = mat_data(j["cameraExtrinsics"], "cameraExtrinsics");
    else throw ConfigError("distCoeffs missing");
    // PhotonVision pads to 8 coefficients; keep them (OpenCV order).
    if (j.contains("perViewErrors") && j["perViewErrors"].is_array()) c.per_view = num_array(j["perViewErrors"], "perViewErrors");
    if (j.contains("observations") && j["observations"].is_array()) {
      double s = 0;
      size_t n = 0;
      for (const auto& o : j["observations"]) {
        if (!o.is_object() || !o.contains("reprojectionErrors") || !o["reprojectionErrors"].is_array()) continue;
        double vs = 0;
        size_t vn = 0;
        for (const auto& e : o["reprojectionErrors"]) {
          if (!e.is_object() || !e.contains("x") || !e.contains("y") || !e["x"].is_number() || !e["y"].is_number()) continue;
          double ex = e["x"].get<double>(), ey = e["y"].get<double>();
          vs += ex * ex + ey * ey;
          ++vn;
        }
        if (vn) c.per_view.push_back(std::sqrt(vs / double(vn)));
        s += vs;
        n += vn;
      }
      if (n) c.rms = std::sqrt(s / double(n));
      c.num_views = int(j["observations"].size());
    }
  } else if (j.contains("camera_matrix") && j.contains("distortion_coefficients")) {
    // calibdb.net export
    if (!j.contains("img_size") || !j["img_size"].is_array() || j["img_size"].size() != 2)
      throw ConfigError("img_size [w, h] required");
    c.width = to_int_dim(j["img_size"][0], "img_size[0]");
    c.height = to_int_dim(j["img_size"][1], "img_size[1]");
    c.K = mat_data(j["camera_matrix"], "camera_matrix");
    c.dist = mat_data(j["distortion_coefficients"], "distortion_coefficients");
    if (j.contains("avg_reprojection_error") && j["avg_reprojection_error"].is_number())
      c.rms = j["avg_reprojection_error"].get<double>();
    if (j.contains("nr_of_frames") && j["nr_of_frames"].is_number_integer()) c.num_views = j["nr_of_frames"].get<int>();
  } else {
    throw ConfigError("unrecognised calibration format (expected Orion, PhotonVision or calibdb JSON)");
  }
  if (c.per_view.empty() && c.num_views == 0) c.num_views = 0;
  std::string e = validate_calibration(c);
  if (!e.empty()) throw ConfigError(e);
  return c;
}

// ---- store ---------------------------------------------------------------------------------------

CalibrationStore::CalibrationStore(std::string dir) : dir_(std::move(dir)) { fs::mkdirs(dir_); }

std::string CalibrationStore::path_for(const std::string& camera, int w, int h) const {
  return dir_ + "/" + camera + "/" + std::to_string(w) + "x" + std::to_string(h) + ".json";
}

std::vector<Calibration> CalibrationStore::list(const std::string& camera) const {
  std::vector<Calibration> out;
  if (!fs::safe_component(camera)) return out;
  std::lock_guard lk(mu_);
  std::string d = dir_ + "/" + camera;
  for (const auto& n : fs::list_dir(d)) {
    if (n.size() < 6 || n.substr(n.size() - 5) != ".json") continue;
    auto body = fs::read_file(d + "/" + n, 4u << 20);
    if (!body) continue;
    try {
      Calibration c = calibration_from_native(json::parse(*body), camera);
      if (n != std::to_string(c.width) + "x" + std::to_string(c.height) + ".json") continue;
      out.push_back(std::move(c));
    } catch (const std::exception& e) {
      log::warn("calibration file {}/{} is corrupt ({}); ignoring it", d, n, e.what());
      std::string bad = d + "/" + n + ".corrupt";
      ::rename((d + "/" + n).c_str(), bad.c_str());
    }
  }
  return out;
}

std::optional<Calibration> CalibrationStore::get(const std::string& camera, int width, int height) const {
  for (auto& c : list(camera))
    if (c.width == width && c.height == height) return c;
  return std::nullopt;
}

bool CalibrationStore::put(const Calibration& c, std::string& err) {
  if (!fs::safe_component(c.camera)) {
    err = "invalid camera id";
    return false;
  }
  std::lock_guard lk(mu_);
  if (!fs::mkdirs(dir_ + "/" + c.camera)) {
    err = "cannot create calibration directory";
    return false;
  }
  if (!fs::atomic_write(path_for(c.camera, c.width, c.height), calibration_to_json(c).dump(2), &err)) return false;
  gen_.fetch_add(1);
  return true;
}

bool CalibrationStore::remove(const std::string& camera, int width, int height) {
  if (!fs::safe_component(camera)) return false;
  std::lock_guard lk(mu_);
  bool ok = ::unlink(path_for(camera, width, height).c_str()) == 0;
  if (ok) gen_.fetch_add(1);
  return ok;
}

void CalibrationStore::remove_all(const std::string& camera) {
  if (!fs::safe_component(camera)) return;
  std::lock_guard lk(mu_);
  fs::remove_tree(dir_ + "/" + camera);
  gen_.fetch_add(1);
}

// ---- session -------------------------------------------------------------------------------------

CalibrationService::CalibrationService(std::string camera_id, CalibrationStore& store)
    : id_(std::move(camera_id)), store_(store) {}

CalibrationService::~CalibrationService() { cancel(); }

void CalibrationService::start(const calib::Board& board, bool auto_capture, const VideoMode& mode) {
  std::lock_guard op(op_mu_);
  cancel_locked();
  {
    std::lock_guard lk(mu_);
    board_ = board;
    mode_ = mode;
    session_ = std::make_unique<calib::Session>(board, cv::Size(mode.width, mode.height), auto_capture);
    result_.reset();
    error_.clear();
    state_ = State::Collecting;
  }
  stop_ = false;
  slot_.reopen();
  active_ = true;
  worker_ = std::thread([this] { worker(); });
  log::info("calibration session started for {} ({}x{})", id_, mode.width, mode.height);
  notify();
}

void CalibrationService::cancel() {
  std::lock_guard op(op_mu_);
  cancel_locked();
}

void CalibrationService::cancel_locked() {
  stop_ = true;
  slot_.close();
  if (worker_.joinable()) worker_.join();
  if (solver_.joinable()) solver_.join();
  slot_.clear();
  bool was = active_.exchange(false);
  if (was) notify();
}

void CalibrationService::feed(const FrameRef& gray, int64_t t_us) {
  if (!wants_frames()) return;
  Item it;
  it.gray = gray;
  it.t = t_us;
  slot_.put(std::move(it));
}

void CalibrationService::worker() {
  set_thread_name("calib-" + id_.substr(0, 9));
  set_background_priority(10);
  while (!stop_) {
    Item it;
    if (!slot_.take(it, std::chrono::milliseconds(200))) continue;
    const FrameMeta& m = it.gray->meta;
    cv::Mat img(m.height, m.width, CV_8UC1, const_cast<uint8_t*>(it.gray->pixels()), size_t(m.stride));
    calib::Board b;
    {
      std::lock_guard lk(mu_);
      b = board_;
    }
    std::string err;
    calib::Detection d = calib::detect(b, img, &err);
    it.gray.reset();
    bool captured;
    {
      std::lock_guard lk(mu_);
      if (!session_ || state_ != State::Collecting) continue;
      captured = session_->feed(d, it.t);
    }
    if (captured) log::info("calibration {}: auto-captured view", id_);
    int64_t now = mono_us();
    if (captured || now - last_notify_us_ > 200'000) {
      last_notify_us_ = now;
      notify();
    }
  }
}

bool CalibrationService::capture() {
  bool ok;
  {
    std::lock_guard lk(mu_);
    ok = session_ && state_ == State::Collecting && session_->capture_latest();
  }
  if (ok) notify();
  return ok;
}

bool CalibrationService::set_auto_capture(bool on) {
  {
    std::lock_guard lk(mu_);
    if (!session_ || state_ != State::Collecting) return false;
    session_->set_auto_capture(on);
  }
  notify();
  return true;
}

bool CalibrationService::remove_capture(int id) {
  bool ok;
  {
    std::lock_guard lk(mu_);
    ok = session_ && session_->remove(id);
    if (ok && state_ != State::Solving) state_ = State::Collecting;
  }
  if (ok) notify();
  return ok;
}

bool CalibrationService::solve(std::string& err) {
  std::lock_guard op(op_mu_);
  std::vector<calib::View> views;
  cv::Size size;
  {
    std::lock_guard lk(mu_);
    if (!session_) {
      err = "no session";
      return false;
    }
    if (state_ == State::Solving) {
      err = "already solving";
      return false;
    }
    for (const auto& c : session_->captures()) views.push_back(c.view);
    size = session_->image_size();
    if (views.size() < 5) {
      err = "need at least 5 captures (have " + std::to_string(views.size()) + ")";
      return false;
    }
    state_ = State::Solving;
  }
  if (solver_.joinable()) solver_.join();
  notify();
  solver_ = std::thread([this, views = std::move(views), size] {
    set_thread_name("calib-solve");
    set_background_priority(10);
    calib::SolveOptions opt;
    opt.rational_model = views.size() >= 15;
    calib::SolveResult r = calib::solve(views, size, opt);
    {
      std::lock_guard lk(mu_);
      if (!session_ || stop_) return;
      auto& caps = session_->captures_mut();
      for (size_t i = 0; i < caps.size() && i < r.per_view.size(); ++i) {
        caps[i].error_px = r.per_view[i];
        caps[i].rejected = r.rejected[i];
      }
      if (r.ok) {
        Calibration c;
        c.camera = id_;
        c.width = size.width;
        c.height = size.height;
        std::string iso = iso_now();
        if (!iso.empty()) c.created_at = iso;
        c.K.assign((double*)r.camera_matrix.data, (double*)r.camera_matrix.data + 9);
        c.dist.assign((double*)r.dist_coeffs.data, (double*)r.dist_coeffs.data + r.dist_coeffs.total());
        c.rms = r.rms;
        c.per_view = r.per_view;
        c.num_views = r.used_views;
        c.board = board_to_json(board_);
        std::string e = validate_calibration(c);
        if (e.empty()) {
          result_ = c;
          state_ = State::Solved;
          log::info("calibration {}: solved, RMS {:.3f} px over {} views", id_, r.rms, r.used_views);
        } else {
          error_ = "solution rejected: " + e;
          state_ = State::Failed;
        }
      } else {
        error_ = r.error;
        state_ = State::Failed;
        log::warn("calibration {}: solve failed: {}", id_, r.error);
      }
    }
    notify();
  });
  return true;
}

std::optional<Calibration> CalibrationService::accept(std::string& err) {
  std::lock_guard op(op_mu_);
  std::optional<Calibration> c;
  {
    std::lock_guard lk(mu_);
    if (!session_ || state_ != State::Solved || !result_) {
      err = "no solved calibration to accept";
      return std::nullopt;
    }
    c = result_;
  }
  if (!store_.put(*c, err)) return std::nullopt;
  log::info("calibration {}: saved {}x{}", id_, c->width, c->height);
  cancel_locked();
  return c;
}

json CalibrationService::to_json() const {
  std::lock_guard lk(mu_);
  json j;
  j["camera"] = id_;
  j["active"] = active_.load();
  j["board"] = board_to_json(board_);
  j["mode"] = orion::to_json(mode_);
  static const char* names[] = {"collecting", "solving", "solved", "failed"};
  j["state"] = names[int(state_.load())];
  j["autoCapture"] = session_ ? session_->auto_capture() : false;
  json caps = json::array();
  json cov = {{"cols", 8}, {"rows", 6}, {"cells", json::array()}};
  json live = nullptr;
  if (session_) {
    for (const auto& c : session_->captures())
      caps.push_back({{"id", c.id},
                      {"corners", c.view.image_points.size()},
                      {"reprojErrorPx", c.error_px ? json(*c.error_px) : json(nullptr)},
                      {"rejected", c.rejected}});
    cov["cols"] = session_->grid_cols();
    cov["rows"] = session_->grid_rows();
    cov["cells"] = session_->coverage();
    const auto& l = session_->live();
    json corners = json::array();
    for (const auto& p : l.corners) corners.push_back({p.x, p.y});
    live = {{"boardFound", l.board_found}, {"corners", corners}, {"steady", l.steady}, {"novelty", l.novelty}};
  }
  j["captures"] = caps;
  j["coverage"] = cov;
  j["live"] = live;
  j["result"] = result_ ? calibration_to_json(*result_) : json(nullptr);
  j["error"] = error_.empty() ? json(nullptr) : json(error_);
  return j;
}

void CalibrationService::notify() {
  if (on_change_) on_change_();
}

}  // namespace orion
