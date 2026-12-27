// Orion Vision robot library — simulation of Orion coprocessors for robot simulation, in the
// spirit of PhotonVision's VisionSystemSim / PhotonCameraSim / SimCameraProperties.
//
//   // Robot.h
//   orion::OrionVisionSim m_visionSim;
//
//   void Robot::SimulationInit() {
//     m_visionSim.AddAprilTags(frc::AprilTagFieldLayout::LoadField(frc::AprilTagField::kDefaultField));
//     m_visionSim.AddCamera("front", kRobotToFront, orion::SimCameraProperties::ThriftyCam());
//   }
//   void Robot::SimulationPeriodic() {
//     m_visionSim.Update(m_drivetrainSim.GetPose());   // the TRUE pose, not the estimate
//   }
//
// Update() publishes exactly what oriond would publish on NetworkTables: `orion.obs.v1` packets
// with realistic frame timing, per-stage latency, dropped frames, corner noise, motion blur,
// single-tag ambiguity and the propagated covariance, so the same OrionCamera code runs in
// simulation and on the robot. It also publishes the true camera pose and the intrinsics so a
// dashboard can render what each camera sees (docs/SIMULATION.md).
//
// The pose solve follows daemon/src/pose/pose_solver.cpp (multi-tag, single-tag with ambiguity,
// heading-constrained, validity rules, std-dev clamps); it is a simulation of that solver, not a
// copy, so numbers agree statistically, not bit for bit.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "orion/ObservationPacket.h"
#include "orion/OrionVersion.h"
#include "orion/WpilibCompat.h"

namespace orion {

/// Everything about a simulated camera and its Orion pipeline that changes what robot code sees:
/// lens and resolution, frame rate, exposure, the latency of every stage, detection noise and
/// the limits of what the detector finds. Setters return *this so they chain:
///
///   auto props = orion::SimCameraProperties::ThriftyCam().SetCornerNoisePx(0.4);
///
/// Latency model (milliseconds; each stage drawn per frame from a normal distribution with the
/// given standard deviation, never below 20 % of its mean):
///
///   capture (mid-exposure) ─ exposure/2 + transfer ─► frame in memory ─ decode + detect + pose ─►
///   published on the coprocessor ─ network ─► visible to robot code
///
/// `latency_us` in the packet is capture → published, as oriond reports it; the network delay
/// comes on top. Detection takes detectMs + detectPerTagMs · tags. The pipeline never queues: a
/// frame that is ready while the previous one is still being processed waits in a one-frame slot
/// and is replaced by the next one (counted as dropped), the latest-value hand-off oriond uses.
struct SimCameraProperties {
  // Lens (pinhole + OpenCV distortion k1 k2 p1 p2 k3).
  int width = 1600;
  int height = 1304;
  double fx = 1000, fy = 1000, cx = 800, cy = 652;
  std::array<double, 5> distortion{};
  /// The coprocessor has a calibration for this mode (CALIBRATED flag). OrionCamera's default
  /// filter rejects observations of an uncalibrated camera.
  bool calibrated = true;

  // Timing (ms).
  double fps = 60;
  double exposureMs = 1.0;
  double transferMs = 4.0, transferStdMs = 0.3;   ///< readout + USB: mid-exposure → in memory
  double decodeMs = 3.0, decodeStdMs = 0.3;       ///< MJPEG luma decode (0 for GREY / YUYV)
  double detectMs = 6.0, detectStdMs = 1.0;       ///< AprilTag detection, no tags in view
  double detectPerTagMs = 0.25;
  double poseMs = 0.3;                            ///< pose solve + publish
  double networkMs = 0.6, networkStdMs = 0.3;     ///< coprocessor → robot, not in latency_us
  double frameDropProbability = 0;                ///< USB hiccup / decode error

  // Detection.
  double cornerNoisePx = 0.3;           ///< 1-sigma per axis
  double minTagAreaPx = 150;            ///< smallest quad (px²) the detector finds
  double maxViewAngleDeg = 75;          ///< angle between tag normal and line of sight
  double maxDetectDistanceM = 1e9;
  double tagMissProbability = 0;        ///< a findable tag missed in a frame
  double motionBlurNoiseFactor = 0.1;   ///< extra noise = factor · corner travel during exposure
  double maxMotionBlurPx = 12;          ///< tag lost when a corner travels more than this
  double edgeMarginPx = 2;              ///< corners must be this far inside the image

  // ---- presets ----

  /// ThriftyCam (OV OG02B1B) at its native 1600x1304, 60 fps, MJPEG, ~77° horizontal lens, on
  /// an Orange Pi 5: about 14 ms capture → publish (docs/ARCHITECTURE.md budget).
  static SimCameraProperties ThriftyCam() { return {}; }
  /// ThriftyCam at 1600x1200, 60 fps.
  static SimCameraProperties ThriftyCam1600x1200() {
    return SimCameraProperties{}.SetResolution(1600, 1200);
  }
  /// ThriftyCam at 800x600 (binned), 100 fps: lower latency, shorter range.
  static SimCameraProperties ThriftyCam800x600() {
    SimCameraProperties p;
    p.SetResolution(800, 600).SetFovHorizontalDeg(77.3).SetFps(100);
    p.decodeMs = 1.0;
    p.decodeStdMs = 0.1;
    p.detectMs = 2.0;
    p.detectStdMs = 0.4;
    p.minTagAreaPx = 80;
    return p;
  }
  /// A generic 1280x720 USB webcam, MJPEG at 30 fps, long auto exposure (more blur). Rolling-
  /// shutter skew is not simulated.
  static SimCameraProperties UsbWebcam720p() {
    SimCameraProperties p;
    p.SetResolution(1280, 720).SetFovDiagonalDeg(78).SetFps(30);
    p.exposureMs = 8;
    p.transferMs = 12;
    p.transferStdMs = 2;
    p.decodeMs = 2.5;
    p.detectMs = 5;
    p.cornerNoisePx = 0.5;
    p.motionBlurNoiseFactor = 0.15;
    p.maxMotionBlurPx = 10;
    return p;
  }
  /// No noise, no latency, no drops, no blur: for checking geometry and robot logic.
  static SimCameraProperties Perfect() {
    SimCameraProperties p;
    p.exposureMs = p.transferMs = p.transferStdMs = p.decodeMs = p.decodeStdMs = 0;
    p.detectMs = p.detectStdMs = p.detectPerTagMs = p.poseMs = p.networkMs = p.networkStdMs = 0;
    p.cornerNoisePx = 0;
    p.motionBlurNoiseFactor = 0;
    p.maxMotionBlurPx = 1e9;
    return p;
  }

  // ---- setters (chainable) ----

  /// Image size; keeps the focal length and centres the principal point.
  SimCameraProperties& SetResolution(int w, int h) {
    width = w;
    height = h;
    cx = w / 2.0;
    cy = h / 2.0;
    return *this;
  }
  /// Ideal centred pinhole, square pixels, no distortion, for the diagonal field of view.
  SimCameraProperties& SetFovDiagonalDeg(double deg) {
    fx = fy = (std::hypot(width, height) / 2.0) / std::tan(deg * kDegToRad / 2.0);
    cx = width / 2.0;
    cy = height / 2.0;
    distortion = {};
    return *this;
  }
  SimCameraProperties& SetFovHorizontalDeg(double deg) {
    fx = fy = (width / 2.0) / std::tan(deg * kDegToRad / 2.0);
    cx = width / 2.0;
    cy = height / 2.0;
    distortion = {};
    return *this;
  }
  /// Full calibration, e.g. copied from the camera's calibration on the Orion dashboard.
  SimCameraProperties& SetCalibration(int w, int h, double fx_, double fy_, double cx_,
                                      double cy_, std::array<double, 5> dist = {}) {
    width = w;
    height = h;
    fx = fx_;
    fy = fy_;
    cx = cx_;
    cy = cy_;
    distortion = dist;
    return *this;
  }
  SimCameraProperties& SetFps(double f) {
    fps = f;
    return *this;
  }
  SimCameraProperties& SetCornerNoisePx(double sigma) {
    cornerNoisePx = sigma;
    return *this;
  }

  double FovHorizontalDeg() const { return 2 * std::atan(width / (2 * fx)) / kDegToRad; }
  double FovVerticalDeg() const { return 2 * std::atan(height / (2 * fy)) / kDegToRad; }
  /// Mean capture → publish latency with `tags` tags in view (what oriond would report).
  double MeanLatencyMs(int tags) const {
    return exposureMs / 2 + transferMs + decodeMs + detectMs + detectPerTagMs * tags + poseMs;
  }

  /// Projects a point in the WPILib camera frame (x out of the lens, y left, z up) to raw
  /// (distorted) pixels; nullopt if it is behind the camera, or so far off axis that the
  /// distortion polynomial has turned around (it would map the point back into the image).
  std::optional<std::array<double, 2>> Project(double x, double y, double z) const {
    if (!(x > 1e-6)) return std::nullopt;
    const double xn = -y / x, yn = -z / x, r2 = xn * xn + yn * yn;
    const auto& d = distortion;
    if (!DistortionInvertible(r2)) return std::nullopt;
    const double radial = 1 + r2 * (d[0] + r2 * (d[1] + r2 * d[4]));
    const double xd = xn * radial + 2 * d[2] * xn * yn + d[3] * (r2 + 2 * xn * xn);
    const double yd = yn * radial + d[2] * (r2 + 2 * yn * yn) + 2 * d[3] * xn * yn;
    return std::array<double, 2>{fx * xd + cx, fy * yd + cy};
  }

  static constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

 private:
  /// The distorted radius still grows with the undistorted one everywhere from the axis out to r² = `r2`.
  bool DistortionInvertible(double r2) const {
    const double k1 = distortion[0], k2 = distortion[1], k3 = distortion[4];
    if (k1 == 0 && k2 == 0 && k3 == 0) return true;
    // d(r·radial)/dr as a function of s = r²; its minimum is at an end or where its derivative is 0.
    const auto slope = [&](double s) { return 1 + s * (3 * k1 + s * (5 * k2 + s * 7 * k3)); };
    if (!(slope(r2) > 0)) return false;
    const double a = 21 * k3, b = 10 * k2, c = 3 * k1;
    double roots[2] = {-1, -1};
    if (a == 0) {
      if (b != 0) roots[0] = -c / b;
    } else if (const double disc = b * b - 4 * a * c; disc >= 0) {
      roots[0] = (-b + std::sqrt(disc)) / (2 * a);
      roots[1] = (-b - std::sqrt(disc)) / (2 * a);
    }
    for (double s : roots)
      if (s > 0 && s < r2 && !(slope(s) > 0)) return false;
    return true;
  }
};

/// One simulated frame as it reached robot code: the packet published on
/// /orion/<cam>/observation plus the ground truth behind it.
struct SimFrame {
  std::string camera;
  uint32_t frameSeq = 0;
  un::second_t captureTime{0};           ///< true capture time (mid-exposure), robot time base
  un::second_t publishedCaptureTime{0};  ///< as written in the packet (incl. time-sync error)
  un::second_t latency{0};               ///< capture → publish, as reported in the packet
  un::second_t arrivalTime{0};           ///< when it reached robot code (publish + network)
  geo::Pose3d trueRobotPose;
  geo::Pose3d cameraPose;                ///< true field → camera at capture time
  std::optional<geo::Pose3d> estimatedRobotPose;  ///< the published pose, if POSE_VALID
  std::vector<int> tagIds;               ///< detected tags, sorted
  ObservationPacket packet;
  std::vector<uint8_t> bytes;            ///< the encoded packet
};

namespace simdetail {

using Mat3 = std::array<double, 9>;  // row-major
using Vec3 = std::array<double, 3>;

inline double Dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Mat3 MatMul(const Mat3& a, const Mat3& b) {
  Mat3 c{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      c[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
  return c;
}
inline Vec3 MatVec(const Mat3& a, const Vec3& v) {
  return {a[0] * v[0] + a[1] * v[1] + a[2] * v[2], a[3] * v[0] + a[4] * v[1] + a[5] * v[2],
          a[6] * v[0] + a[7] * v[1] + a[8] * v[2]};
}
inline Mat3 Transpose(const Mat3& a) { return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]}; }
inline Mat3 QuatToMat(double w, double x, double y, double z) {
  const double n = std::sqrt(w * w + x * x + y * y + z * z);
  w /= n; x /= n; y /= n; z /= n;
  return {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
          2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
          2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
}
/// Rotation matrix → unit quaternion {w, x, y, z}, w ≥ 0.
inline std::array<double, 4> MatToQuat(const Mat3& m) {
  double w, x, y, z;
  const double tr = m[0] + m[4] + m[8];
  if (tr > 0) {
    const double s = std::sqrt(tr + 1.0) * 2;
    w = 0.25 * s; x = (m[7] - m[5]) / s; y = (m[2] - m[6]) / s; z = (m[3] - m[1]) / s;
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const double s = std::sqrt(1.0 + m[0] - m[4] - m[8]) * 2;
    w = (m[7] - m[5]) / s; x = 0.25 * s; y = (m[1] + m[3]) / s; z = (m[2] + m[6]) / s;
  } else if (m[4] > m[8]) {
    const double s = std::sqrt(1.0 + m[4] - m[0] - m[8]) * 2;
    w = (m[2] - m[6]) / s; x = (m[1] + m[3]) / s; y = 0.25 * s; z = (m[5] + m[7]) / s;
  } else {
    const double s = std::sqrt(1.0 + m[8] - m[0] - m[4]) * 2;
    w = (m[3] - m[1]) / s; x = (m[2] + m[6]) / s; y = (m[5] + m[7]) / s; z = 0.25 * s;
  }
  double n = std::sqrt(w * w + x * x + y * y + z * z);
  if (w < 0) n = -n;
  return {w / n, x / n, y / n, z / n};
}
/// Rodrigues: rotation by |w| about w.
inline Mat3 ExpSo3(double wx, double wy, double wz) {
  const double th2 = wx * wx + wy * wy + wz * wz, th = std::sqrt(th2);
  double a, b;
  if (th < 1e-8) {
    a = 1 - th2 / 6;
    b = 0.5 - th2 / 24;
  } else {
    a = std::sin(th) / th;
    b = (1 - std::cos(th)) / th2;
  }
  return {1 - b * (wy * wy + wz * wz), -a * wz + b * wx * wy, a * wy + b * wx * wz,
          a * wz + b * wx * wy, 1 - b * (wx * wx + wz * wz), -a * wx + b * wy * wz,
          -a * wy + b * wx * wz, a * wx + b * wy * wz, 1 - b * (wx * wx + wy * wy)};
}
inline Mat3 RotZ(double yaw) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c, -s, 0, s, c, 0, 0, 0, 1};
}
/// Angle of the rotation aᵀb.
inline double AngleBetween(const Mat3& a, const Mat3& b) {
  const Mat3 d = MatMul(Transpose(a), b);
  return std::acos(std::clamp((d[0] + d[4] + d[8] - 1) / 2, -1.0, 1.0));
}

/// Rigid transform: p_parent = R p_child + t.
struct Rt {
  Mat3 r{1, 0, 0, 0, 1, 0, 0, 0, 1};
  Vec3 t{};

  static Rt Of(const geo::Translation3d& tr, const geo::Rotation3d& rot) {
    const auto& q = rot.GetQuaternion();
    return {QuatToMat(q.W(), q.X(), q.Y(), q.Z()), {tr.X().value(), tr.Y().value(), tr.Z().value()}};
  }
  static Rt Of(const geo::Pose3d& p) { return Of(p.Translation(), p.Rotation()); }
  static Rt Of(const geo::Transform3d& p) { return Of(p.Translation(), p.Rotation()); }
  geo::Pose3d ToPose3d() const {
    const auto q = MatToQuat(r);
    return geo::Pose3d{geo::Translation3d{un::meter_t{t[0]}, un::meter_t{t[1]}, un::meter_t{t[2]}},
                       geo::Rotation3d{geo::Quaternion{q[0], q[1], q[2], q[3]}}};
  }
  Rt operator*(const Rt& o) const {
    const Vec3 v = MatVec(r, o.t);
    return {MatMul(r, o.r), {v[0] + t[0], v[1] + t[1], v[2] + t[2]}};
  }
  Rt Inverse() const {
    const Mat3 rt = Transpose(r);
    const Vec3 ti = MatVec(rt, t);
    return {rt, {-ti[0], -ti[1], -ti[2]}};
  }
  Vec3 Apply(const Vec3& p) const {
    const Vec3 v = MatVec(r, p);
    return {v[0] + t[0], v[1] + t[1], v[2] + t[2]};
  }
  Vec3 ApplyInverse(const Vec3& p) const {
    const Vec3 d{p[0] - t[0], p[1] - t[1], p[2] - t[2]};
    return {r[0] * d[0] + r[3] * d[1] + r[6] * d[2], r[1] * d[0] + r[4] * d[1] + r[7] * d[2],
            r[2] * d[0] + r[5] * d[1] + r[8] * d[2]};
  }
  double Yaw() const { return std::atan2(r[3], r[0]); }
  /// exp(w) applied on the parent side of the rotation, translation shifted by d.
  Rt Perturbed(const double* q, int n) const {
    Rt o = *this;
    o.t[0] += q[0];
    o.t[1] += q[1];
    o.t[2] += q[2];
    if (n == 6) o.r = MatMul(ExpSo3(q[3], q[4], q[5]), r);
    return o;
  }
};

/// Linear interpolation of the translation, slerp of the rotation.
inline Rt Interpolate(const Rt& a, const Rt& b, double f) {
  auto qa = MatToQuat(a.r), qb = MatToQuat(b.r);
  double d = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
  if (d < 0) {
    for (double& v : qb) v = -v;
    d = -d;
  }
  std::array<double, 4> q;
  if (d > 0.9995) {
    for (int i = 0; i < 4; ++i) q[i] = qa[i] + f * (qb[i] - qa[i]);
  } else {
    const double th = std::acos(d), s = std::sin(th);
    const double wa = std::sin((1 - f) * th) / s, wb = std::sin(f * th) / s;
    for (int i = 0; i < 4; ++i) q[i] = wa * qa[i] + wb * qb[i];
  }
  Rt o;
  o.r = QuatToMat(q[0], q[1], q[2], q[3]);
  for (int i = 0; i < 3; ++i) o.t[i] = a.t[i] + f * (b.t[i] - a.t[i]);
  return o;
}

/// Solves A x = b for a small dense system (partial pivoting). False if singular.
inline bool Solve(std::vector<double> a, std::vector<double> b, int n, double* x) {
  for (int c = 0; c < n; ++c) {
    int piv = c;
    for (int i = c + 1; i < n; ++i)
      if (std::abs(a[i * n + c]) > std::abs(a[piv * n + c])) piv = i;
    if (!(std::abs(a[piv * n + c]) > 1e-300)) return false;
    if (piv != c) {
      for (int k = 0; k < n; ++k) std::swap(a[c * n + k], a[piv * n + k]);
      std::swap(b[c], b[piv]);
    }
    for (int i = c + 1; i < n; ++i) {
      const double f = a[i * n + c] / a[c * n + c];
      for (int k = c; k < n; ++k) a[i * n + k] -= f * a[c * n + k];
      b[i] -= f * b[c];
    }
  }
  for (int i = n - 1; i >= 0; --i) {
    double s = b[i];
    for (int k = i + 1; k < n; ++k) s -= a[i * n + k] * x[k];
    x[i] = s / a[i * n + i];
    if (!std::isfinite(x[i])) return false;
  }
  return true;
}

/// r(p) for p of size n; fills m residuals; false if p is invalid (a point behind the camera).
using Residuals = std::function<bool(const double* p, double* r)>;

/// J at p (numerical, m x n row-major) and r(p). False if an evaluation fails.
inline bool Jacobian(const Residuals& f, const double* p, int n, int m, std::vector<double>& jac,
                     std::vector<double>& r) {
  r.assign(m, 0);
  if (!f(p, r.data())) return false;
  jac.assign(size_t(m) * n, 0);
  std::vector<double> q(p, p + n), rh(m);
  for (int j = 0; j < n; ++j) {
    double h = 1e-7 * std::max(1.0, std::abs(p[j]));
    q[j] = p[j] + h;
    if (!f(q.data(), rh.data())) {
      q[j] = p[j] - h;
      if (!f(q.data(), rh.data())) return false;
      h = -h;
    }
    for (int i = 0; i < m; ++i) jac[size_t(i) * n + j] = (rh[i] - r[i]) / h;
    q[j] = p[j];
  }
  return true;
}

inline void Normal(const std::vector<double>& jac, const std::vector<double>& r, int n, int m,
                   std::vector<double>& a, std::vector<double>& g) {
  a.assign(size_t(n) * n, 0);
  g.assign(n, 0);
  for (int i = 0; i < m; ++i) {
    const double* row = &jac[size_t(i) * n];
    for (int j = 0; j < n; ++j) {
      g[j] += row[j] * r[i];
      for (int k = j; k < n; ++k) a[j * n + k] += row[j] * row[k];
    }
  }
  for (int j = 0; j < n; ++j)
    for (int k = 0; k < j; ++k) a[j * n + k] = a[k * n + j];
}

/// Levenberg-Marquardt on |r(p)|², p updated in place. Returns the final cost (inf if invalid).
inline double LevenbergMarquardt(const Residuals& f, double* p, int n, int m, int maxIter) {
  std::vector<double> jac, r, a, g, rn(m), pn(n), d(n);
  r.assign(m, 0);
  if (!f(p, r.data())) return INFINITY;
  double cost = 0;
  for (double v : r) cost += v * v;
  double lambda = 1e-3;
  for (int it = 0; it < maxIter; ++it) {
    std::vector<double> rr;
    if (!Jacobian(f, p, n, m, jac, rr)) break;
    Normal(jac, r, n, m, a, g);
    bool accepted = false;
    double step = 0;
    for (int tries = 0; tries < 10 && !accepted; ++tries) {
      std::vector<double> ad = a, ng(n);
      for (int i = 0; i < n; ++i) {
        ad[i * n + i] += lambda * a[i * n + i] + 1e-12;
        ng[i] = -g[i];
      }
      if (!Solve(ad, ng, n, d.data())) {
        lambda *= 10;
        continue;
      }
      for (int i = 0; i < n; ++i) pn[i] = p[i] + d[i];
      if (f(pn.data(), rn.data())) {
        double c = 0;
        for (double v : rn) c += v * v;
        if (c < cost) {
          const double improvement = cost - c;
          std::copy(pn.begin(), pn.end(), p);
          r = rn;
          step = 0;
          for (double v : d) step += v * v;
          step = std::sqrt(step);
          cost = c;
          lambda = std::max(lambda * 0.3, 1e-9);
          accepted = true;
          if (improvement <= 1e-14 * std::max(cost, 1e-300)) return cost;
          continue;
        }
      }
      lambda *= 10;
    }
    if (!accepted || step < 1e-12) break;
  }
  return cost;
}

/// σ² (JᵀJ)⁻¹ at p, χ²-inflated (never shrunk). Empty if singular.
inline std::vector<double> Covariance(const Residuals& f, int n, int m, double sigma) {
  std::vector<double> p(n, 0.0), jac, r, a, g;
  if (!Jacobian(f, p.data(), n, m, jac, r)) return {};
  Normal(jac, r, n, m, a, g);
  std::vector<double> inv(size_t(n) * n);
  for (int c = 0; c < n; ++c) {
    std::vector<double> e(n, 0.0), col(n);
    e[c] = 1;
    if (!Solve(a, e, n, col.data())) return {};
    for (int i = 0; i < n; ++i) inv[i * n + c] = col[i];
  }
  double chi2 = 0;
  for (double v : r) chi2 += v * v / (sigma * sigma);
  const int dof = m - n;
  const double scale = dof > 0 ? std::max(1.0, chi2 / dof) : 1.0;
  for (double& v : inv) v *= sigma * sigma * scale;
  return inv;
}

/// Coprocessor pose options (daemon defaults, docs/API.md Settings pose.*).
struct PoseOptions {
  double tagSizeM = 0.1651;
  bool multiTag = true;
  enum class Heading { kOff, kAuto, kAlways } heading = Heading::kAuto;
  double maxAmbiguity = 0.2;
  double maxTagDistanceM = 8.0;
  double modelSigmaPx = 0.25;
  double headingSigmaRad = 0.5 * SimCameraProperties::kDegToRad;
};

struct FrameInput {
  Rt robotAtCapture, robotAtExposureStart, robotAtExposureEnd, robotToCamera;
  const std::map<int, Rt>* tags = nullptr;
  FieldExtent field{NAN, NAN, false};
  double headingYaw = NAN;  ///< robot yaw at capture from the robot's published heading
};

struct Detection {
  int id = 0;
  std::array<double, 8> corners{};
  double areaPx = 0, distanceM = 0, sigmaPx = 0;
};

struct FrameOutput {
  ObservationPacket packet;
  std::vector<Detection> detections;
  Rt fieldToCamera;
};

inline double QuadArea(const double* c) {
  double s = 0;
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    s += c[2 * i] * c[2 * j + 1] - c[2 * j] * c[2 * i + 1];
  }
  return std::abs(s) / 2;
}

/// Corners in the WPILib tag frame (x out of the face, z up), in detector order as seen by the
/// camera: bottom-left, bottom-right, top-right, top-left.
inline std::array<Vec3, 4> TagCorners(double size) {
  const double h = size / 2;
  return {Vec3{0, -h, -h}, Vec3{0, h, -h}, Vec3{0, h, h}, Vec3{0, -h, h}};
}

/// Mirrors the tag normal about the line of sight: the start of the other IPPE solution.
inline Rt Flip(const Rt& camToTag) {
  const Vec3 n{camToTag.r[0], camToTag.r[3], camToTag.r[6]};
  const double len = std::sqrt(Dot(camToTag.t, camToTag.t));
  const Vec3 v{-camToTag.t[0] / len, -camToTag.t[1] / len, -camToTag.t[2] / len};
  const double nv = Dot(n, v);
  const Vec3 m{2 * nv * v[0] - n[0], 2 * nv * v[1] - n[1], 2 * nv * v[2] - n[2]};
  const Vec3 ax{n[1] * m[2] - n[2] * m[1], n[2] * m[0] - n[0] * m[2], n[0] * m[1] - n[1] * m[0]};
  const double s = std::sqrt(Dot(ax, ax));
  if (s < 1e-12) return camToTag;
  const double ang = std::atan2(s, Dot(n, m));
  Rt o = camToTag;
  o.r = MatMul(ExpSo3(ax[0] / s * ang, ax[1] / s * ang, ax[2] / s * ang), camToTag.r);
  return o;
}

class Pipeline {
 public:
  Pipeline(const SimCameraProperties& props, const PoseOptions& opt) : P{props}, O{opt} {}

  FrameOutput Process(const FrameInput& in, std::mt19937_64& rng) const {
    FrameOutput out;
    const Rt cam = in.robotAtCapture * in.robotToCamera;
    const Rt camStart = in.robotAtExposureStart * in.robotToCamera;
    const Rt camEnd = in.robotAtExposureEnd * in.robotToCamera;
    out.fieldToCamera = cam;
    const auto local = TagCorners(O.tagSizeM);
    const double cosMax = std::cos(P.maxViewAngleDeg * SimCameraProperties::kDegToRad);
    const double mg = P.edgeMarginPx;
    std::normal_distribution<double> gauss{0.0, 1.0};
    std::uniform_real_distribution<double> uni{0.0, 1.0};

    // ---- 1. detection ----
    for (const auto& [id, tag] : *in.tags) {
      const Vec3 toCam{cam.t[0] - tag.t[0], cam.t[1] - tag.t[1], cam.t[2] - tag.t[2]};
      const double dist = std::sqrt(Dot(toCam, toCam));
      if (!(dist > 1e-6) || dist > P.maxDetectDistanceM) continue;
      const Vec3 normal{tag.r[0], tag.r[3], tag.r[6]};
      if (Dot(normal, toCam) / dist < cosMax) continue;
      std::array<double, 8> px{};
      double blur = 0;
      bool ok = true;
      for (int i = 0; i < 4 && ok; ++i) {
        const Vec3 pf = tag.Apply(local[i]);
        const Vec3 pc = cam.ApplyInverse(pf);
        const auto uv = P.Project(pc[0], pc[1], pc[2]);
        if (!uv || (*uv)[0] < mg || (*uv)[1] < mg || (*uv)[0] > P.width - mg ||
            (*uv)[1] > P.height - mg) {
          ok = false;
          break;
        }
        px[2 * i] = (*uv)[0];
        px[2 * i + 1] = (*uv)[1];
        const Vec3 a = camStart.ApplyInverse(pf), b = camEnd.ApplyInverse(pf);
        const auto ua = P.Project(a[0], a[1], a[2]), ub = P.Project(b[0], b[1], b[2]);
        if (ua && ub) blur = std::max(blur, std::hypot((*ua)[0] - (*ub)[0], (*ua)[1] - (*ub)[1]));
      }
      if (!ok || QuadArea(px.data()) < P.minTagAreaPx || blur > P.maxMotionBlurPx) continue;
      if (P.tagMissProbability > 0 && uni(rng) < P.tagMissProbability) continue;
      Detection d;
      d.id = id;
      d.distanceM = dist;
      d.sigmaPx = std::hypot(P.cornerNoisePx, P.motionBlurNoiseFactor * blur);
      for (int k = 0; k < 8; ++k) d.corners[k] = px[k] + (d.sigmaPx > 0 ? gauss(rng) * d.sigmaPx : 0.0);
      d.areaPx = QuadArea(d.corners.data());
      out.detections.push_back(d);
    }

    ObservationPacket& p = out.packet;
    p.imageWidth = P.width;
    p.imageHeight = P.height;
    p.exposureUs = static_cast<uint32_t>(std::lround(P.exposureMs * 1000));
    p.flags = P.calibrated ? ObservationPacket::kFlagCalibrated : 0;
    p.altX = p.altY = p.altYaw = NAN;
    p.robotPose[3] = 1;  // identity rotation when there is no pose
    const size_t nt = out.detections.size();
    p.tags.resize(nt);

    // ---- 2. per-tag solves: best and alternative (IPPE + LM on the coprocessor) ----
    std::vector<Rt> best(nt), alt(nt);
    for (size_t k = 0; k < nt; ++k) {
      const Detection& d = out.detections[k];
      const Rt truth = cam.Inverse() * in.tags->at(d.id);
      Rt b = RefineTag(local, d.corners, truth);
      double eb = TagRms(local, d.corners, b);
      const Rt flipped = Flip(truth);
      Rt a = RefineTag(local, d.corners, flipped);
      double ea = TagRms(local, d.corners, a);
      if (AngleBetween(a.r, b.r) < SimCameraProperties::kDegToRad) {
        // No second minimum (close, strongly perspective view): the flipped start slid into the
        // best solution, so the alternative is the unrefined flipped pose.
        a = flipped;
        ea = TagRms(local, d.corners, a);
      }
      if (ea < eb) {  // the noise made the mirrored solution fit better: a real pose flip
        std::swap(a, b);
        std::swap(ea, eb);
      }
      best[k] = b;
      alt[k] = a;
      PacketTag& t = p.tags[k];
      t.id = d.id;
      t.hamming = 0;
      t.flags = ObservationPacket::kTagFlagInLayout;
      t.decisionMargin = static_cast<float>(std::min(250.0, 30 + 1.5 * std::sqrt(d.areaPx)));
      for (int i = 0; i < 8; ++i) t.corners[i] = static_cast<float>(d.corners[i]);
      t.areaPx = static_cast<float>(d.areaPx);
      t.ambiguity = static_cast<float>(std::clamp(eb / std::max(ea, 1e-9), 0.0, 1.0));
      Fill(t.best, b);
      t.bestReprojErrorPx = static_cast<float>(eb);
      Fill(t.alt, a);
      t.altReprojErrorPx = static_cast<float>(ea);
    }

    // ---- 3. robot pose ----
    std::vector<size_t> used;
    for (size_t k = 0; k < nt; ++k)
      if (out.detections[k].distanceM <= O.maxTagDistanceM) used.push_back(k);
    if (used.empty()) return out;
    const bool multi = used.size() >= 2 && O.multiTag;
    const bool useHeading = !std::isnan(in.headingYaw) &&
                            (O.heading == PoseOptions::Heading::kAlways ||
                             (O.heading == PoseOptions::Heading::kAuto && !multi));
    if (!useHeading && !multi && used.size() > 1) {  // multi-tag off: the largest tag
      size_t k = used[0];
      for (size_t u : used)
        if (p.tags[u].areaPx > p.tags[k].areaPx) k = u;
      used = {k};
    }
    std::vector<Vec3> obj;
    std::vector<std::array<double, 2>> img;
    double sigma2 = 0, distSum = 0, areaSum = 0;
    for (size_t u : used) {
      const Detection& d = out.detections[u];
      const Rt& tag = in.tags->at(d.id);
      for (int i = 0; i < 4; ++i) {
        obj.push_back(tag.Apply(local[i]));
        img.push_back({d.corners[2 * i], d.corners[2 * i + 1]});
      }
      sigma2 += d.sigmaPx * d.sigmaPx;
      distSum += d.distanceM;
      areaSum += d.areaPx;
    }
    const int nu = static_cast<int>(used.size());
    // Per-corner sigma the coprocessor assumes: the detector's edge-fit sigma (the noise added
    // here; the daemon's 0.3 px fallback when there is none) plus the model term.
    const double fitVar = sigma2 > 0 ? sigma2 / nu : 0.09;
    const double cornerSigma = std::sqrt(fitVar + O.modelSigmaPx * O.modelSigmaPx);

    Rt robot;
    std::optional<std::array<double, 9>> cov;
    bool multiTag = false, headingConstrained = false;
    double ambiguity = 0;
    if (useHeading) {
      Rt init;
      init.r = RotZ(in.headingYaw);
      init.t = in.robotAtCapture.t;
      robot = SolveRobot(in.robotToCamera, obj, img, init, 3);
      headingConstrained = true;
      multiTag = nu >= 2;
      cov = HeadingCovariance(in.robotToCamera, obj, img, robot, cornerSigma);
    } else if (multi) {
      robot = SolveRobot(in.robotToCamera, obj, img, in.robotAtCapture, 6);
      multiTag = true;
      cov = RobotCovariance(in.robotToCamera, obj, img, robot, cornerSigma);
    } else {
      const size_t k = used[0];
      const Rt& tag = in.tags->at(p.tags[k].id);
      const Rt rcInv = in.robotToCamera.Inverse();
      robot = tag * best[k].Inverse() * rcInv;
      const Rt altRobot = tag * alt[k].Inverse() * rcInv;
      p.altX = static_cast<float>(altRobot.t[0]);
      p.altY = static_cast<float>(altRobot.t[1]);
      p.altYaw = static_cast<float>(altRobot.Yaw());
      ambiguity = p.tags[k].ambiguity;
      cov = RobotCovariance(in.robotToCamera, obj, img, robot, cornerSigma);
    }
    for (size_t u : used) p.tags[u].flags |= ObservationPacket::kTagFlagUsed;

    const double rms = RobotRms(in.robotToCamera, obj, img, robot);
    p.reprojErrorPx = static_cast<float>(rms);
    p.ambiguity = static_cast<float>(ambiguity);
    p.avgTagDistanceM = static_cast<float>(distSum / nu);
    p.tagAreaFraction = static_cast<float>(areaSum / (double(P.width) * P.height));
    p.numTagsUsed = nu;
    const auto q = MatToQuat(robot.r);
    for (int i = 0; i < 3; ++i) p.robotPose[i] = robot.t[i];
    for (int i = 0; i < 4; ++i) p.robotPose[3 + i] = q[i];

    // ---- 4. std devs (daemon rules) ----
    const bool single = !multiTag && !headingConstrained;
    bool covOk = false;
    if (cov) {
      const auto& c = *cov;
      const double amb = single ? 1 + 10 * ambiguity : 1;
      const double sx = std::sqrt(c[0]), sy = std::sqrt(c[4]), st = std::sqrt(c[8]);
      const double stdX = std::clamp(sx * amb, 0.005, 1e3), stdY = std::clamp(sy * amb, 0.005, 1e3);
      const double stdT = headingConstrained ? 1e3 : std::clamp(st * amb, 0.005, 1e3);
      const double cxy = std::clamp(c[1] / (sx * sy), -1.0, 1.0);
      const double cxt = headingConstrained ? 0 : std::clamp(c[2] / (sx * st), -1.0, 1.0);
      const double cyt = headingConstrained ? 0 : std::clamp(c[5] / (sy * st), -1.0, 1.0);
      if (std::isfinite(stdX + stdY + stdT + cxy + cxt + cyt)) {
        covOk = true;
        p.stdX = static_cast<float>(stdX);
        p.stdY = static_cast<float>(stdY);
        p.stdTheta = static_cast<float>(stdT);
        p.corrXY = static_cast<int16_t>(std::lround(cxy * 32767));
        p.corrXTheta = static_cast<int16_t>(std::lround(cxt * 32767));
        p.corrYTheta = static_cast<int16_t>(std::lround(cyt * 32767));
      }
    }
    if (!covOk) {  // the daemon's distance heuristic
      const double d2 = std::pow(std::max(distSum / nu, 0.3), 2);
      double xy, th;
      if (multiTag) {
        xy = 0.01 * d2 / nu + 0.01;
        th = 0.02 * d2 / nu + 0.01;
      } else {
        xy = (0.04 * d2 + 0.02) * (1 + 10 * ambiguity);
        th = 0.5 + 0.2 * d2;
      }
      if (headingConstrained) th = 1e3;
      xy *= 1 + std::max(0.0, rms - 1) * 0.5;
      p.stdX = p.stdY = static_cast<float>(std::clamp(xy, 0.005, 1e3));
      p.stdTheta = static_cast<float>(std::clamp(th, 0.005, 1e3));
    }

    // ---- 5. validity ----
    bool valid = std::isfinite(robot.t[0] + robot.t[1] + robot.t[2] + rms);
    if (single && ambiguity > O.maxAmbiguity) {
      valid = false;
    } else if (rms > 20) {
      valid = false;
    } else if (!std::isnan(in.field.lengthM)) {
      const auto& t = robot.t;
      const double x = t[0] + (in.field.centered ? in.field.lengthM / 2 : 0);
      const double y = t[1] + (in.field.centered ? in.field.widthM / 2 : 0);
      if (x < -2 || y < -2 || x > in.field.lengthM + 2 || y > in.field.widthM + 2 ||
          t[2] < -2 || t[2] > 4)
        valid = false;
    }
    if (valid) p.flags |= ObservationPacket::kFlagPoseValid;
    if (multiTag) p.flags |= ObservationPacket::kFlagMultiTag;
    if (headingConstrained) p.flags |= ObservationPacket::kFlagHeadingConstrained;
    if (covOk) p.flags |= ObservationPacket::kFlagCovariance;
    return out;
  }

 private:
  using Obj = std::vector<Vec3>;
  using Img = std::vector<std::array<double, 2>>;

  static void Fill(float* dst, const Rt& camToTag) {
    const auto q = MatToQuat(camToTag.r);
    for (int i = 0; i < 3; ++i) dst[i] = static_cast<float>(camToTag.t[i]);
    for (int i = 0; i < 4; ++i) dst[3 + i] = static_cast<float>(q[i]);
  }

  Rt RefineTag(const std::array<Vec3, 4>& local, const std::array<double, 8>& c, const Rt& init) const {
    double p[6] = {};
    LevenbergMarquardt(
        [&](const double* q, double* r) {
          const Rt pose = init.Perturbed(q, 6);
          for (int i = 0; i < 4; ++i) {
            const Vec3 pc = pose.Apply(local[i]);
            const auto uv = P.Project(pc[0], pc[1], pc[2]);
            if (!uv) return false;
            r[2 * i] = (*uv)[0] - c[2 * i];
            r[2 * i + 1] = (*uv)[1] - c[2 * i + 1];
          }
          return true;
        },
        p, 6, 8, 10);
    return init.Perturbed(p, 6);
  }

  double TagRms(const std::array<Vec3, 4>& local, const std::array<double, 8>& c, const Rt& pose) const {
    double s = 0;
    for (int i = 0; i < 4; ++i) {
      const Vec3 pc = pose.Apply(local[i]);
      const auto uv = P.Project(pc[0], pc[1], pc[2]);
      if (!uv) return 1e6;
      s += std::pow((*uv)[0] - c[2 * i], 2) + std::pow((*uv)[1] - c[2 * i + 1], 2);
    }
    return std::sqrt(s / 4);
  }

  bool Res(const Rt& rc, const Obj& obj, const Img& img, const Rt& robot, double* r) const {
    const Rt cam = robot * rc;
    for (size_t i = 0; i < obj.size(); ++i) {
      const Vec3 pc = cam.ApplyInverse(obj[i]);
      const auto uv = P.Project(pc[0], pc[1], pc[2]);
      if (!uv) return false;
      r[2 * i] = (*uv)[0] - img[i][0];
      r[2 * i + 1] = (*uv)[1] - img[i][1];
    }
    return true;
  }

  double RobotRms(const Rt& rc, const Obj& obj, const Img& img, const Rt& robot) const {
    std::vector<double> r(2 * obj.size());
    if (!Res(rc, obj, img, robot, r.data())) return INFINITY;
    double s = 0;
    for (double v : r) s += v * v;
    return std::sqrt(s / obj.size());
  }

  /// n = 6: full pose; n = 3: translation only (rotation fixed, heading-constrained).
  Rt SolveRobot(const Rt& rc, const Obj& obj, const Img& img, const Rt& init, int n) const {
    double p[6] = {};
    LevenbergMarquardt(
        [&](const double* q, double* r) { return Res(rc, obj, img, init.Perturbed(q, n), r); }, p,
        n, static_cast<int>(2 * obj.size()), 30);
    return init.Perturbed(p, n);
  }

  /// Planar (x, y, yaw) covariance of the robot pose: all six dof, marginalised.
  std::optional<std::array<double, 9>> RobotCovariance(const Rt& rc, const Obj& obj, const Img& img,
                                                       const Rt& robot, double sigma) const {
    const auto c = Covariance(
        [&](const double* q, double* r) { return Res(rc, obj, img, robot.Perturbed(q, 6), r); }, 6,
        static_cast<int>(2 * obj.size()), sigma);
    if (c.empty()) return std::nullopt;
    const int idx[3] = {0, 1, 5};
    std::array<double, 9> out;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) out[3 * i + j] = c[idx[i] * 6 + idx[j]];
    return ValidCov(out) ? std::optional{out} : std::nullopt;
  }

  /// Heading-constrained: x/y from the translation solve plus the gyro error pushed through.
  std::optional<std::array<double, 9>> HeadingCovariance(const Rt& rc, const Obj& obj, const Img& img,
                                                         const Rt& robot, double sigma) const {
    const auto c = Covariance(
        [&](const double* q, double* r) { return Res(rc, obj, img, robot.Perturbed(q, 3), r); }, 3,
        static_cast<int>(2 * obj.size()), sigma);
    if (c.empty()) return std::nullopt;
    const double dpsi = 1e-4;
    Rt nudged = robot;
    nudged.r = MatMul(RotZ(dpsi), robot.r);
    const Rt moved = SolveRobot(rc, obj, img, nudged, 3);
    const double gx = (moved.t[0] - robot.t[0]) / dpsi, gy = (moved.t[1] - robot.t[1]) / dpsi;
    const double sh2 = O.headingSigmaRad * O.headingSigmaRad;
    std::array<double, 9> out{};
    out[0] = c[0] + gx * gx * sh2;
    out[1] = out[3] = c[1] + gx * gy * sh2;
    out[4] = c[4] + gy * gy * sh2;
    out[8] = 1e6;
    return ValidCov(out) ? std::optional{out} : std::nullopt;
  }

  static bool ValidCov(const std::array<double, 9>& c) {
    for (double v : c)
      if (!std::isfinite(v)) return false;
    return c[0] > 0 && c[4] > 0 && c[8] > 0 && c[0] * c[4] > c[1] * c[1];
  }

  const SimCameraProperties& P;
  const PoseOptions& O;
};

}  // namespace simdetail

/// One simulated Orion camera: frame timing, per-stage latency, detection and the pose solve,
/// published on the same NetworkTables topics as a real coprocessor. Create it with
/// OrionVisionSim::AddCamera.
class OrionCameraSim {
 public:
  using HeadingMode = simdetail::PoseOptions::Heading;

  const std::string& GetName() const { return m_name; }
  /// The live properties; changes take effect from the next frame.
  SimCameraProperties& Properties() { return m_props; }
  const SimCameraProperties& Properties() const { return m_props; }

  /// Moves the camera (a camera on a turret or elevator, or trying another CAD position).
  void SetRobotToCamera(const geo::Transform3d& robotToCamera) {
    m_robotToCamera = robotToCamera;
    m_rc = simdetail::Rt::Of(robotToCamera);
    PublishMount();
  }
  const geo::Transform3d& GetRobotToCamera() const { return m_robotToCamera; }

  /// Unplugs (false) or plugs in (true) the camera: no frames while unplugged.
  void SetEnabled(bool enabled) {
    m_enabled = enabled;
    if (m_nt) m_connectedPub.Set(enabled);
    if (!enabled) {
      m_pending.clear();
      m_haveNext = false;
    }
  }
  bool IsEnabled() const { return m_enabled; }

  /// Makes the noise and the latency jitter repeatable.
  void SetSeed(uint64_t seed) { m_rng.seed(seed); }

  // Coprocessor pose options (daemon defaults; set them like the camera's settings on the
  // Orion dashboard).
  void SetMultiTag(bool on) { m_opt.multiTag = on; }
  void SetHeadingMode(HeadingMode mode) { m_opt.heading = mode; }
  /// Single-tag poses more ambiguous than this are published without POSE_VALID (0.2).
  void SetMaxAmbiguity(double v) { m_opt.maxAmbiguity = v; }
  /// Tags farther than this are reported but not used for the robot pose (8 m).
  void SetMaxTagDistance(un::meter_t d) { m_opt.maxTagDistanceM = d.value(); }
  /// Model error added to every corner's sigma in the covariance (0.25 px).
  void SetModelSigmaPx(double px) { m_opt.modelSigmaPx = px; }
  /// Gyro heading uncertainty in the heading-constrained covariance (0.5°).
  void SetHeadingSigma(un::degree_t d) { m_opt.headingSigmaRad = un::radian_t{d}.value(); }

  /// Called for every frame when it reaches robot code.
  void AddFrameListener(std::function<void(const SimFrame&)> listener) {
    m_listeners.push_back(std::move(listener));
  }
  /// The newest frame that reached robot code.
  const std::optional<SimFrame>& GetLastFrame() const { return m_lastFrame; }
  /// Frames the sensor captured (frame_seq counts these).
  uint64_t GetFramesCaptured() const { return m_captured; }
  /// Captured frames that were never published (drops, and frames replaced while busy).
  uint64_t GetFramesDropped() const { return m_dropped; }
  uint64_t GetFramesPublished() const { return m_published; }

  /// Field → camera pose for a robot pose.
  geo::Pose3d GetCameraPose(const geo::Pose3d& robotPose) const {
    return robotPose.TransformBy(m_robotToCamera);
  }

  /// Ground-truth visibility: ids of the tags the camera would detect from `robotPose` (no
  /// noise, no random misses, no motion blur). Useful for testing camera placement.
  std::vector<int> VisibleTags(const geo::Pose3d& robotPose, const std::map<int, geo::Pose3d>& tags) const {
    std::map<int, simdetail::Rt> rt;
    for (const auto& [id, pose] : tags) rt[id] = simdetail::Rt::Of(pose);
    simdetail::FrameInput in;
    in.robotAtCapture = in.robotAtExposureStart = in.robotAtExposureEnd = simdetail::Rt::Of(robotPose);
    in.robotToCamera = m_rc;
    in.tags = &rt;
    SimCameraProperties p = m_props;
    p.cornerNoisePx = 0;
    p.tagMissProbability = 0;
    std::mt19937_64 rng{1};
    auto out = simdetail::Pipeline{p, m_opt}.Process(in, rng);
    std::vector<int> ids;
    for (const auto& d : out.detections) ids.push_back(d.id);
    return ids;
  }

  OrionCameraSim(std::optional<ntc::NetworkTableInstance> inst, std::string_view name,
                 const geo::Transform3d& robotToCamera, const SimCameraProperties& props)
      : m_name{name}, m_props{props} {
    std::random_device rd;
    m_rng.seed((uint64_t(rd()) << 32) ^ rd());
    if (inst) {
      m_nt = true;
      auto t = inst->GetTable("orion")->GetSubTable(name);
      m_observationPub = t->GetRawTopic("observation")
                             .Publish("orion.obs.v1",
                                      {.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
      m_posePub = t->GetStructTopic<geo::Pose3d>("pose").Publish();
      m_cameraPosePub = t->GetStructTopic<geo::Pose3d>("camera_pose").Publish();
      m_cameraInfoPub = t->GetDoubleArrayTopic("camera_info").Publish();
      m_mountPub = t->GetDoubleArrayTopic("sim/robot_to_camera").Publish();
      m_tagIdsPub = t->GetIntegerArrayTopic("tag_ids").Publish();
      m_fpsPub = t->GetDoubleTopic("fps").Publish();
      m_latencyPub = t->GetDoubleTopic("latency_ms").Publish();
      m_connectedPub = t->GetBooleanTopic("connected").Publish();
      m_connectedPub.Set(true);
    }
    SetRobotToCamera(robotToCamera);
  }

  ~OrionCameraSim() {
    if (m_nt) m_connectedPub.Set(false);
  }
  OrionCameraSim(const OrionCameraSim&) = delete;
  OrionCameraSim& operator=(const OrionCameraSim&) = delete;

  // Internal: called by OrionVisionSim.
  void SetTagSize(double meters) { m_opt.tagSizeM = meters; }
  // Internal: one simulation step (called by OrionVisionSim::Update).
  void Step(int64_t nowUs, const std::function<simdetail::Rt(int64_t)>& poseAt,
            const std::function<double(int64_t)>& headingAt, const std::map<int, simdetail::Rt>& tags,
            const FieldExtent& field, bool timeSynced, double syncErrorStdUs) {
    if (!m_enabled) return;
    const auto& P = m_props;
    const int64_t periodUs = std::max<int64_t>(1, std::llround(1e6 / P.fps));
    if (!m_haveNext) {
      m_nextCaptureUs = nowUs;
      m_haveNext = true;
    }
    const int64_t halfExpUs = std::llround(P.exposureMs * 500);
    const int64_t meanReadyOffsetUs = halfExpUs + std::llround(P.transferMs * 1000);
    std::uniform_real_distribution<double> uni{0.0, 1.0};
    std::normal_distribution<double> gauss{0.0, 1.0};
    while (m_nextCaptureUs <= nowUs) {
      const int64_t tcap = m_nextCaptureUs;
      m_nextCaptureUs += periodUs;
      ++m_captured;
      const uint32_t seq = ++m_frameSeq;
      if (P.frameDropProbability > 0 && uni(m_rng) < P.frameDropProbability) {
        ++m_dropped;
        continue;
      }
      const int64_t readyUs = tcap + halfExpUs + Us(Sample(P.transferMs, P.transferStdMs));
      const int64_t startUs = std::max(readyUs, m_busyUntilUs);
      if (startUs > readyUs && startUs >= tcap + periodUs + meanReadyOffsetUs) {
        // Still busy when the next frame is ready: replaced in the latest-frame slot.
        ++m_dropped;
        continue;
      }
      simdetail::FrameInput in;
      in.robotAtCapture = poseAt(tcap);
      in.robotAtExposureStart = poseAt(tcap - halfExpUs);
      in.robotAtExposureEnd = poseAt(tcap + halfExpUs);
      in.robotToCamera = m_rc;
      in.tags = &tags;
      in.field = field;
      in.headingYaw = timeSynced ? headingAt(tcap) : NAN;
      simdetail::FrameOutput fo = simdetail::Pipeline{P, m_opt}.Process(in, m_rng);
      const int nTags = static_cast<int>(fo.packet.tags.size());
      const double procMs = Sample(P.decodeMs, P.decodeStdMs) + Sample(P.detectMs, P.detectStdMs) +
                            P.detectPerTagMs * nTags + P.poseMs;
      const int64_t publishUs = startUs + Us(procMs);
      m_busyUntilUs = publishUs;
      const int64_t arrivalUs =
          std::max(publishUs + Us(Sample(P.networkMs, P.networkStdMs)), m_lastArrivalUs);
      m_lastArrivalUs = arrivalUs;
      // An unsynchronised clock is another time base. Behind the robot's, not ahead of it: NetworkTables
      // drops values older than the topic's newest, so once synchronised the stamps could not go back.
      int64_t stamp = timeSynced ? tcap + (syncErrorStdUs > 0 ? std::llround(gauss(m_rng) * syncErrorStdUs) : 0)
                                 : tcap - 7'300'000;
      stamp = std::max(stamp, m_lastStampUs + 1);
      m_lastStampUs = stamp;
      if (m_lastFpsUs != kNever) {
        const double inst = 1e6 / double(std::max<int64_t>(1, publishUs - m_lastFpsUs));
        m_fps = m_fps == 0 ? inst : 0.9 * m_fps + 0.1 * inst;
      }
      m_lastFpsUs = publishUs;

      ObservationPacket& p = fo.packet;
      p.frameSeq = seq;
      p.captureTimeUs = stamp;
      p.latencyUs = static_cast<uint32_t>(publishUs - tcap);
      p.fps = static_cast<float>(m_fps);
      if (timeSynced) p.flags |= ObservationPacket::kFlagTimeSynced;

      SimFrame f;
      f.camera = m_name;
      f.frameSeq = seq;
      f.captureTime = un::microsecond_t{double(tcap)};
      f.publishedCaptureTime = un::microsecond_t{double(stamp)};
      f.latency = un::microsecond_t{double(p.latencyUs)};
      f.arrivalTime = un::microsecond_t{double(arrivalUs)};
      f.trueRobotPose = in.robotAtCapture.ToPose3d();
      f.cameraPose = fo.fieldToCamera.ToPose3d();
      if (p.PoseValid()) {
        const double* r = p.robotPose;
        f.estimatedRobotPose = geo::Pose3d{
            geo::Translation3d{un::meter_t{r[0]}, un::meter_t{r[1]}, un::meter_t{r[2]}},
            geo::Rotation3d{geo::Quaternion{r[3], r[4], r[5], r[6]}}};
      }
      for (const auto& t : p.tags) f.tagIds.push_back(t.id);
      f.bytes = p.Encode();
      f.packet = std::move(p);
      m_pending.push_back({arrivalUs, stamp, std::move(f)});
    }
    while (!m_pending.empty() && m_pending.front().arrivalUs <= nowUs) {
      Publish(m_pending.front());
      m_pending.pop_front();
    }
    if (m_nt && (m_lastInfoUs == kNever || nowUs - m_lastInfoUs >= 1'000'000)) {
      m_lastInfoUs = nowUs;
      const auto& d = P.distortion;
      const double info[11] = {double(P.width), double(P.height), P.fx, P.fy, P.cx, P.cy,
                               d[0], d[1], d[2], d[3], d[4]};
      m_cameraInfoPub.Set(info);
      PublishMount();
    }
  }

 private:
  struct Pending {
    int64_t arrivalUs;
    int64_t stampUs;
    SimFrame frame;
  };
  static constexpr int64_t kNever = INT64_MIN;

  static int64_t Us(double ms) { return std::llround(ms * 1000); }
  double Sample(double mean, double std) {
    std::normal_distribution<double> g{0.0, 1.0};
    const double v = mean + (std > 0 ? g(m_rng) * std : 0.0);
    return std::max(v, 0.2 * mean);
  }

  void PublishMount() {
    if (!m_nt) return;
    const auto& q = m_robotToCamera.Rotation().GetQuaternion();
    const double v[7] = {m_robotToCamera.X().value(), m_robotToCamera.Y().value(),
                         m_robotToCamera.Z().value(), q.W(), q.X(), q.Y(), q.Z()};
    m_mountPub.Set(v);
  }

  void Publish(const Pending& pe) {
    const SimFrame& f = pe.frame;
    ++m_published;
    if (m_nt) {
      const int64_t ts = NtFromMicros(pe.stampUs);
      m_observationPub.Set(f.bytes, ts);
      m_cameraPosePub.Set(f.cameraPose, ts);
      if (f.estimatedRobotPose) m_posePub.Set(*f.estimatedRobotPose, ts);
      std::vector<int64_t> ids(f.tagIds.begin(), f.tagIds.end());
      m_tagIdsPub.Set(ids, ts);
      m_fpsPub.Set(m_fps);
      m_latencyPub.Set(f.latency.value() * 1e3);
    }
    for (const auto& l : m_listeners) l(f);
    m_lastFrame = f;
  }

  std::string m_name;
  SimCameraProperties m_props;
  simdetail::PoseOptions m_opt;
  geo::Transform3d m_robotToCamera;
  simdetail::Rt m_rc;
  std::mt19937_64 m_rng;
  bool m_enabled = true;

  bool m_haveNext = false;
  int64_t m_nextCaptureUs = 0;
  int64_t m_busyUntilUs = kNever;
  int64_t m_lastArrivalUs = kNever;
  int64_t m_lastStampUs = kNever + 1;
  int64_t m_lastFpsUs = kNever;
  int64_t m_lastInfoUs = kNever;
  double m_fps = 0;
  uint32_t m_frameSeq = 0;
  uint64_t m_captured = 0, m_dropped = 0, m_published = 0;
  std::deque<Pending> m_pending;
  std::optional<SimFrame> m_lastFrame;
  std::vector<std::function<void(const SimFrame&)>> m_listeners;

  bool m_nt = false;
  ntc::RawPublisher m_observationPub;
  ntc::StructPublisher<geo::Pose3d> m_posePub;
  ntc::StructPublisher<geo::Pose3d> m_cameraPosePub;
  ntc::DoubleArrayPublisher m_cameraInfoPub;
  ntc::DoubleArrayPublisher m_mountPub;
  ntc::IntegerArrayPublisher m_tagIdsPub;
  ntc::DoublePublisher m_fpsPub;
  ntc::DoublePublisher m_latencyPub;
  ntc::BooleanPublisher m_connectedPub;
};

/// Simulates Orion coprocessors for robot simulation (see the top of this file). Give it the
/// field's tags, the cameras (robot → camera transforms, e.g. from CAD) and, every loop, the
/// robot's TRUE pose.
///
/// Heading-constrained solving works like on the robot: when robot code publishes its gyro
/// heading through OrionRobotState::SetHeading, the simulated coprocessor uses it.
class OrionVisionSim {
 public:
  /// Publishes on the default NetworkTables instance.
  OrionVisionSim() : OrionVisionSim{ntc::NetworkTableInstance::GetDefault()} {}

  /// `inst` = nullopt runs without NetworkTables (read frames with AddFrameListener).
  explicit OrionVisionSim(std::optional<ntc::NetworkTableInstance> inst) : m_inst{inst} {
    if (inst) {
      m_headingSub = inst->GetDoubleArrayTopic("/orion/robot/heading")
                         .Subscribe({}, {.pollStorage = 100, .sendAll = true, .keepDuplicates = true});
      m_activePub = inst->GetBooleanTopic("/orion/sim/active").Publish();
      m_activePub.Set(true);
      // Describes itself like a coprocessor, so OrionAlerts works in simulation.
      auto device = inst->GetTable("orion/devices/sim");
      m_deviceNamePub = device->GetStringTopic("name").Publish();
      m_deviceVersionPub = device->GetStringTopic("version").Publish();
      m_deviceProtocolPub = device->GetIntegerTopic("protocol").Publish();
      m_deviceHeartbeatPub = device->GetIntegerTopic("heartbeat").Publish();
      m_deviceCamerasPub = device->GetStringArrayTopic("cameras").Publish();
      m_deviceNamePub.Set("simulation");
      m_deviceVersionPub.Set("simulation");
      m_deviceProtocolPub.Set(kProtocolVersion);
    }
  }
  ~OrionVisionSim() {
    if (m_inst) m_activePub.Set(false);
  }
  OrionVisionSim(const OrionVisionSim&) = delete;
  OrionVisionSim& operator=(const OrionVisionSim&) = delete;

  // ---- field ----

  /// Adds every tag of a frc::AprilTagFieldLayout (any type with GetTags() → {ID, pose} and
  /// GetFieldLength() / GetFieldWidth(), or a WPILib 2027 wpi::fields::Field) and uses its size for the "pose outside field" check.
  template <typename Layout>
  void AddAprilTags(const Layout& layout) {
    for (const auto& t : layout.GetTags()) AddTag(t.ID, TagPoseIn(layout, t));
    const FieldExtent e = ExtentOf(layout);
    SetFieldSize(un::meter_t{e.lengthM}, un::meter_t{e.widthM}, e.centered);
  }
  void AddTag(int id, const geo::Pose3d& fieldToTag) {
    m_tags[id] = simdetail::Rt::Of(fieldToTag);
    m_tagPoses[id] = fieldToTag;
  }
  void RemoveTag(int id) {
    m_tags.erase(id);
    m_tagPoses.erase(id);
  }
  void ClearTags() {
    m_tags.clear();
    m_tagPoses.clear();
  }
  const std::map<int, geo::Pose3d>& GetTags() const { return m_tagPoses; }
  /// Black-square edge length (FRC 36h11: 6.5 in = 0.1651 m).
  void SetTagSize(un::meter_t size) {
    m_tagSizeM = size.value();
    for (auto& [name, cam] : m_cameras) cam->SetTagSize(m_tagSizeM);
  }
  /// Field size for the coprocessor's "pose outside field" check. `centered`: the origin is the
  /// field centre (WPILib 2027), not a corner.
  void SetFieldSize(un::meter_t length, un::meter_t width, bool centered = false) {
    m_field = {length.value(), width.value(), centered};
  }

  // ---- cameras ----

  /// Adds a camera. `name` must match the OrionCamera nickname in robot code. `robotToCamera`:
  /// camera pose in the robot frame (x forward, y left, z up from the floor under the robot
  /// centre); the camera looks along its +x (pitch down = positive pitch).
  OrionCameraSim& AddCamera(std::string_view name, const geo::Transform3d& robotToCamera,
                            const SimCameraProperties& props = SimCameraProperties::ThriftyCam()) {
    if (auto* existing = GetCamera(name)) {
      existing->SetRobotToCamera(robotToCamera);
      return *existing;
    }
    auto& cam = m_cameras[std::string{name}];
    cam = std::make_unique<OrionCameraSim>(m_inst, name, robotToCamera, props);
    cam->SetTagSize(m_tagSizeM);
    return *cam;
  }
  OrionCameraSim* GetCamera(std::string_view name) {
    auto it = m_cameras.find(std::string{name});
    return it == m_cameras.end() ? nullptr : it->second.get();
  }
  /// Moves a camera (turret, elevator) or tries another mounting position.
  void AdjustCamera(std::string_view name, const geo::Transform3d& robotToCamera) {
    if (auto* c = GetCamera(name)) c->SetRobotToCamera(robotToCamera);
  }
  void RemoveCamera(std::string_view name) { m_cameras.erase(std::string{name}); }

  // ---- time sync ----

  /// Whether the simulated coprocessor clock is synchronised with the robot (TIME_SYNCED). While
  /// false, packets carry another time base and OrionCamera's default filter drops them.
  void SetTimeSynced(bool synced) { m_timeSynced = synced; }
  /// Error of the coprocessor's clock offset estimate (1 sigma; default 0.1 ms).
  void SetTimeSyncError(un::millisecond_t stdDev) { m_syncErrorStdUs = stdDev.value() * 1000; }

  // ---- step ----

  /// Call every loop from SimulationPeriodic with the robot's TRUE pose.
  void Update(const geo::Pose2d& robotPose) { Update(geo::Pose3d{robotPose}); }
  void Update(const geo::Pose3d& robotPose) { Update(robotPose, NowMicros()); }
  /// Advances to `nowMicros` (robot time base, µs) with the robot at `robotPose`. Times must
  /// not go backwards.
  void Update(const geo::Pose3d& robotPose, int64_t nowMicros) {
    m_poses.push_back({nowMicros, simdetail::Rt::Of(robotPose)});
    while (m_poses.size() > 2 && m_poses.front().first < nowMicros - 2'000'000) m_poses.pop_front();
    ReadHeadings(nowMicros);
    const auto poseAt = [this](int64_t t) { return PoseAt(t); };
    const auto headingAt = [this](int64_t t) { return HeadingAt(t); };
    for (auto& [name, cam] : m_cameras)
      cam->Step(nowMicros, poseAt, headingAt, m_tags, m_field, m_timeSynced,
                m_syncErrorStdUs);
    if (m_inst && (m_heartbeat == 0 || nowMicros - m_heartbeatUs >= 1'000'000)) {
      m_heartbeatUs = nowMicros;
      std::vector<std::string> names;
      for (const auto& [name, cam] : m_cameras) names.push_back(name);
      m_deviceCamerasPub.Set(names);
      m_deviceHeartbeatPub.Set(++m_heartbeat);
    }
  }
  /// Forgets the pose history (call after teleporting the simulated robot).
  void ResetPoseHistory() { m_poses.clear(); }

  /// The true robot pose at a time (interpolated from the poses given to Update).
  std::optional<geo::Pose3d> GetRobotPose(un::second_t t) const {
    if (m_poses.empty()) return std::nullopt;
    return PoseAt(static_cast<int64_t>(un::microsecond_t{t}.value())).ToPose3d();
  }

  /// Robot yaw at a time from the robot's published /orion/robot/heading (oriond's rule:
  /// interpolate, extrapolate at most 50 ms past the newest sample); NaN when unknown.
  double HeadingAt(int64_t tUs) const {
    const Heading* prev = nullptr;
    for (const auto& s : m_headings) {
      if (s.tUs >= tUs) {
        if (!prev) return s.tUs - tUs <= 50'000 ? s.yaw : NAN;
        const double f = double(tUs - prev->tUs) / double(std::max<int64_t>(1, s.tUs - prev->tUs));
        return prev->yaw + f * std::remainder(s.yaw - prev->yaw, 2 * 3.14159265358979323846);
      }
      prev = &s;
    }
    if (prev && tUs - prev->tUs <= 50'000) return prev->yaw + prev->rate * (tUs - prev->tUs) * 1e-6;
    return NAN;
  }

 private:
  struct Heading {
    int64_t tUs;
    double yaw, rate;
  };

  simdetail::Rt PoseAt(int64_t tUs) const {
    const std::pair<int64_t, simdetail::Rt>* prev = nullptr;
    for (const auto& s : m_poses) {
      if (s.first >= tUs) {
        if (!prev || s.first == tUs) return s.second;
        const double f = double(tUs - prev->first) / double(s.first - prev->first);
        return simdetail::Interpolate(prev->second, s.second, f);
      }
      prev = &s;
    }
    return m_poses.back().second;
  }

  void ReadHeadings(int64_t nowUs) {
    if (!m_inst) return;
    for (const auto& v : m_headingSub.ReadQueue()) {
      if (!v.value.empty()) m_headings.push_back({MicrosFromNt(v.time), v.value[0], v.value.size() >= 2 ? v.value[1] : 0.0});
    }
    while (!m_headings.empty() && m_headings.front().tUs < nowUs - 1'000'000) m_headings.pop_front();
  }

  std::optional<ntc::NetworkTableInstance> m_inst;
  std::map<std::string, std::unique_ptr<OrionCameraSim>, std::less<>> m_cameras;
  std::map<int, simdetail::Rt> m_tags;
  std::map<int, geo::Pose3d> m_tagPoses;
  double m_tagSizeM = 0.1651;
  FieldExtent m_field{NAN, NAN, false};
  bool m_timeSynced = true;
  double m_syncErrorStdUs = 100;
  std::deque<std::pair<int64_t, simdetail::Rt>> m_poses;
  std::deque<Heading> m_headings;
  ntc::DoubleArraySubscriber m_headingSub;
  ntc::BooleanPublisher m_activePub;
  ntc::StringPublisher m_deviceNamePub, m_deviceVersionPub;
  ntc::IntegerPublisher m_deviceProtocolPub, m_deviceHeartbeatPub;
  ntc::StringArrayPublisher m_deviceCamerasPub;
  int64_t m_heartbeat = 0, m_heartbeatUs = 0;
};

}  // namespace orion
