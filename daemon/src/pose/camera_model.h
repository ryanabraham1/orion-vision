// Pinhole + OpenCV distortion model (k1,k2,p1,p2[,k3[,k4,k5,k6[,s1,s2,s3,s4[,tx,ty]]]]).
#pragma once

#include <array>
#include <vector>

namespace orion {

struct CameraModel {
  double fx = 1000, fy = 1000, cx = 800, cy = 600;
  std::array<double, 14> d{};   // zero-padded OpenCV order
  int width = 0, height = 0;
  bool has_tilt = false;

  static CameraModel from(const std::vector<double>& K9, const std::vector<double>& dist, int w, int h);

  /// Raw (distorted) pixel -> undistorted normalized image coordinates (iterative inverse).
  void undistort_normalized(double u, double v, double& xn, double& yn) const;
  /// Normalized (undistorted) -> distorted pixel.
  void distort_project(double xn, double yn, double& u, double& v) const;
  /// Analytic Jacobian of distort_project at (xn, yn): J = d(u, v) / d(xn, yn).
  void distort_jacobian(double xn, double yn, double J[2][2]) const;
  /// Pixel error scale: 1 normalized unit ≈ f pixels.
  double focal() const { return 0.5 * (fx + fy); }
};

}  // namespace orion
