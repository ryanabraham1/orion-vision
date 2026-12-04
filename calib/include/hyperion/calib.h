// Hyperion Vision — camera calibration library (OpenCV): ChArUco (default, incl. the legacy
// pattern) and chessboard detection, live session logic (steady + novel auto-capture, coverage
// grid), solver with outlier rejection and per-view errors, printable board SVG.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace hyperion::calib {

struct Board {
  enum class Type { Charuco, Chessboard } type = Type::Charuco;
  // ChArUco
  int squares_x = 8, squares_y = 6;
  double square_mm = 30.0, marker_mm = 22.0;
  std::string dictionary = "DICT_5X5_100";
  bool legacy = false;            // OpenCV < 4.6 / calib.io "legacy" ChArUco layout
  // Chessboard (inner corners)
  int inner_x = 9, inner_y = 6;

  /// Validates dimensions / dictionary; returns "" or an error message.
  std::string validate() const;
  /// All board corner object points (mm -> metres), indexed by corner id.
  std::vector<cv::Point3f> object_points() const;
  int num_corners() const;
};

struct Detection {
  bool found = false;
  std::vector<int> ids;                    // corner ids (ChArUco ids; 0..n-1 for chessboard)
  std::vector<cv::Point2f> image_points;
  std::vector<cv::Point3f> object_points;
};

/// Detect the board in an 8-bit gray image. Never throws.
Detection detect(const Board& b, const cv::Mat& gray, std::string* err = nullptr);

/// Printable board as SVG (true size in mm, 1 user unit = 1 mm), including a caption.
std::string board_svg(const Board& b, double margin_mm = 10.0);

struct View {
  std::vector<cv::Point3f> object_points;
  std::vector<cv::Point2f> image_points;
};

struct SolveOptions {
  bool rational_model = false;      // 8 coefficients instead of 5
  double outlier_factor = 3.0;      // reject views with error > factor * median (and > 1 px)
  int min_views = 5;
  bool fix_aspect = false;
};

struct SolveResult {
  bool ok = false;
  std::string error;
  cv::Mat camera_matrix;            // 3x3 CV_64F
  cv::Mat dist_coeffs;              // 1xN CV_64F
  double rms = 0;
  std::vector<double> per_view;     // RMS per view (px), for every input view
  std::vector<bool> rejected;       // per input view
  int used_views = 0;
};

SolveResult solve(const std::vector<View>& views, cv::Size image_size, const SolveOptions& opt = {});

/// Live session logic (no threads, no I/O): feed detections, it decides when to auto-capture and
/// maintains the coverage grid.
class Session {
 public:
  Session(const Board& b, cv::Size image_size, bool auto_capture, int grid_cols = 8, int grid_rows = 6);
  struct Live {
    bool board_found = false;
    std::vector<cv::Point2f> corners;
    bool steady = false;
    double novelty = 0;
  };
  /// Feed one detection (time in µs). Returns true if it was auto-captured.
  bool feed(const Detection& d, int64_t t_us);
  /// Manual capture of the most recent detection; false if no board visible.
  bool capture_latest();
  bool remove(int capture_id);
  const Live& live() const { return live_; }
  struct Capture {
    int id;
    View view;
    std::optional<double> error_px;
    bool rejected = false;
  };
  const std::vector<Capture>& captures() const { return captures_; }
  std::vector<Capture>& captures_mut() { return captures_; }
  std::vector<double> coverage() const;   // row-major grid, 0..1
  int grid_cols() const { return cols_; }
  int grid_rows() const { return rows_; }
  const Board& board() const { return board_; }
  cv::Size image_size() const { return size_; }
  bool auto_capture() const { return auto_; }
  /// Turns automatic capture on or off mid-session (captures so far are kept).
  void set_auto_capture(bool on) { auto_ = on; }
  /// Minimum corners for a usable view.
  int min_corners() const;

 private:
  void add_capture(const Detection& d);
  double novelty_of(const std::vector<cv::Point2f>& pts) const;
  Board board_;
  cv::Size size_;
  bool auto_;
  int cols_, rows_;
  std::vector<double> cover_;     // accumulated corner counts per cell
  std::vector<Capture> captures_;
  Detection last_;
  std::vector<cv::Point2f> prev_pts_;
  std::vector<int> prev_ids_;
  int steady_count_ = 0;
  int64_t last_capture_t_ = -10'000'000;
  int next_id_ = 1;
  Live live_;
};

}  // namespace hyperion::calib
