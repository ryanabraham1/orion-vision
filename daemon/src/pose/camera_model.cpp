#include "pose/camera_model.h"

#include <cmath>

namespace orion {

CameraModel CameraModel::from(const std::vector<double>& K, const std::vector<double>& dist, int w, int h) {
  CameraModel m;
  if (K.size() == 9) {
    m.fx = K[0];
    m.fy = K[4];
    m.cx = K[2];
    m.cy = K[5];
  }
  for (size_t i = 0; i < dist.size() && i < 14; ++i) m.d[i] = dist[i];
  m.has_tilt = m.d[12] != 0 || m.d[13] != 0;
  m.width = w;
  m.height = h;
  return m;
}

void CameraModel::distort_project(double x, double y, double& u, double& v) const {
  const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4], k4 = d[5], k5 = d[6], k6 = d[7];
  const double s1 = d[8], s2 = d[9], s3 = d[10], s4 = d[11];
  double r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
  double radial = (1 + k1 * r2 + k2 * r4 + k3 * r6) / (1 + k4 * r2 + k5 * r4 + k6 * r6);
  double xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x) + s1 * r2 + s2 * r4;
  double yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y + s3 * r2 + s4 * r4;
  u = fx * xd + cx;
  v = fy * yd + cy;
}

void CameraModel::distort_jacobian(double x, double y, double J[2][2]) const {
  const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4], k4 = d[5], k5 = d[6], k6 = d[7];
  const double s1 = d[8], s2 = d[9], s3 = d[10], s4 = d[11];
  const double r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
  const double num = 1 + k1 * r2 + k2 * r4 + k3 * r6, den = 1 + k4 * r2 + k5 * r4 + k6 * r6;
  const double radial = num / den;
  const double dnum = k1 + 2 * k2 * r2 + 3 * k3 * r4, dden = k4 + 2 * k5 * r2 + 3 * k6 * r4;
  const double dR = (dnum * den - num * dden) / (den * den);   // d radial / d r2
  const double dxdx = radial + 2 * x * x * dR + 2 * p1 * y + 6 * p2 * x + 2 * s1 * x + 4 * s2 * r2 * x;
  const double dxdy = 2 * x * y * dR + 2 * p1 * x + 2 * p2 * y + 2 * s1 * y + 4 * s2 * r2 * y;
  const double dydx = 2 * x * y * dR + 2 * p1 * x + 2 * p2 * y + 2 * s3 * x + 4 * s4 * r2 * x;
  const double dydy = radial + 2 * y * y * dR + 6 * p1 * y + 2 * p2 * x + 2 * s3 * y + 4 * s4 * r2 * y;
  J[0][0] = fx * dxdx;
  J[0][1] = fx * dxdy;
  J[1][0] = fy * dydx;
  J[1][1] = fy * dydy;
}

void CameraModel::undistort_normalized(double u, double v, double& xn, double& yn) const {
  const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4], k4 = d[5], k5 = d[6], k6 = d[7];
  const double s1 = d[8], s2 = d[9], s3 = d[10], s4 = d[11];
  const double x0 = (u - cx) / fx, y0 = (v - cy) / fy;
  double x = x0, y = y0;
  // Same fixed-point iteration as cv::undistortPoints, run to convergence.
  for (int it = 0; it < 30; ++it) {
    double r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
    double icdist = (1 + k4 * r2 + k5 * r4 + k6 * r6) / (1 + k1 * r2 + k2 * r4 + k3 * r6);
    if (!(icdist > 0) || !std::isfinite(icdist)) {
      x = x0;
      y = y0;
      break;
    }
    double dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x) + s1 * r2 + s2 * r4;
    double dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y + s3 * r2 + s4 * r4;
    double nx = (x0 - dx) * icdist, ny = (y0 - dy) * icdist;
    double ch = std::fabs(nx - x) + std::fabs(ny - y);
    x = nx;
    y = ny;
    if (ch < 1e-12) break;
  }
  xn = x;
  yn = y;
}

}  // namespace orion
