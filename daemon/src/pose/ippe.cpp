// Port of OpenCV calib3d/src/ippe.cpp (IPPE by Toby Collins; OpenCV is Apache-2.0). Only the
// square-target path, rewritten for fixed-size types so it never allocates.
#include "pose/ippe.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hyperion {

namespace {

// Rotation that takes unit vector a to the +z axis (rotateVec2ZAxis).
Mat3 rotate_vec_to_z(double ax, double ay, double az) {
  double n = std::sqrt(ax * ax + ay * ay + az * az);
  ax /= n;
  ay /= n;
  az /= n;
  double c = az;
  Mat3 R;
  if (std::fabs(1.0 + c) < std::numeric_limits<float>::epsilon()) {
    R = Mat3::from_rows({1, 0, 0}, {0, 1, 0}, {0, 0, -1});
  } else {
    double d = 1.0 / (1.0 + c);
    double ax2 = ax * ax, ay2 = ay * ay, axay = ax * ay;
    R = Mat3::from_rows({-ax2 * d + 1.0, -axay * d, -ax}, {-axay * d, -ay2 * d + 1.0, -ay},
                        {ax, ay, 1.0 - (ax2 + ay2) * d});
  }
  return R;
}

bool compute_rotations(double j00, double j01, double j10, double j11, double p, double q, Mat3& R1, Mat3& R2) {
  Mat3 Rv = rotate_vec_to_z(p, q, 1).transposed();
  double rv00 = Rv.m[0][0], rv01 = Rv.m[0][1], rv02 = Rv.m[0][2];
  double rv10 = Rv.m[1][0], rv11 = Rv.m[1][1], rv12 = Rv.m[1][2];
  double rv20 = Rv.m[2][0], rv21 = Rv.m[2][1], rv22 = Rv.m[2][2];

  double b00 = rv00 - p * rv20, b01 = rv01 - p * rv21, b10 = rv10 - q * rv20, b11 = rv11 - q * rv21;
  double det = b00 * b11 - b01 * b10;
  if (std::fabs(det) < 1e-15) return false;
  double dtinv = 1.0 / det;
  double binv00 = dtinv * b11, binv01 = -dtinv * b01, binv10 = -dtinv * b10, binv11 = dtinv * b00;

  double a00 = binv00 * j00 + binv01 * j10;
  double a01 = binv00 * j01 + binv01 * j11;
  double a10 = binv10 * j00 + binv11 * j10;
  double a11 = binv10 * j01 + binv11 * j11;

  double ata00 = a00 * a00 + a01 * a01;
  double ata01 = a00 * a10 + a01 * a11;
  double ata11 = a10 * a10 + a11 * a11;
  double gamma2 = 0.5 * (ata00 + ata11 + std::sqrt((ata00 - ata11) * (ata00 - ata11) + 4.0 * ata01 * ata01));
  if (!(gamma2 > 0)) return false;
  double gamma = std::sqrt(gamma2);
  if (std::fabs(gamma) < std::numeric_limits<float>::epsilon()) return false;

  double r00 = a00 / gamma, r01 = a01 / gamma, r10 = a10 / gamma, r11 = a11 / gamma;
  double b0 = std::sqrt(std::max(0.0, -r00 * r00 - r10 * r10 + 1));
  double b1 = std::sqrt(std::max(0.0, -r01 * r01 - r11 * r11 + 1));
  double sp = (-r00 * r01 - r10 * r11);
  if (sp < 0) b1 = -b1;

  double c0 = b1 * r10 - b0 * r11, c1 = b0 * r01 - b1 * r00, c2 = r00 * r11 - r01 * r10;
  const double rv[3][3] = {{rv00, rv01, rv02}, {rv10, rv11, rv12}, {rv20, rv21, rv22}};
  for (int i = 0; i < 3; ++i) {
    R1.m[i][0] = r00 * rv[i][0] + r10 * rv[i][1] + b0 * rv[i][2];
    R1.m[i][1] = r01 * rv[i][0] + r11 * rv[i][1] + b1 * rv[i][2];
    R1.m[i][2] = c0 * rv[i][0] + c1 * rv[i][1] + c2 * rv[i][2];
    R2.m[i][0] = r00 * rv[i][0] + r10 * rv[i][1] - b0 * rv[i][2];
    R2.m[i][1] = r01 * rv[i][0] + r11 * rv[i][1] - b1 * rv[i][2];
    R2.m[i][2] = -c0 * rv[i][0] - c1 * rv[i][1] + c2 * rv[i][2];
  }
  return true;
}

bool compute_translation(const double obj[4][2], const double img[4][2], const Mat3& R, Vec3& t) {
  const int n = 4;
  double ATA00 = n, ATA02 = 0, ATA11 = n, ATA12 = 0, ATA20 = 0, ATA21 = 0, ATA22 = 0;
  double ATb0 = 0, ATb1 = 0, ATb2 = 0;
  for (int i = 0; i < n; ++i) {
    double rx = R.m[0][0] * obj[i][0] + R.m[0][1] * obj[i][1];
    double ry = R.m[1][0] * obj[i][0] + R.m[1][1] * obj[i][1];
    double rz = R.m[2][0] * obj[i][0] + R.m[2][1] * obj[i][1];
    double a2 = -img[i][0], b2 = -img[i][1];
    ATA02 += a2;
    ATA12 += b2;
    ATA20 += a2;
    ATA21 += b2;
    ATA22 += a2 * a2 + b2 * b2;
    double bx = -a2 * rz - rx, by = -b2 * rz - ry;
    ATb0 += bx;
    ATb1 += by;
    ATb2 += a2 * bx + b2 * by;
  }
  double det = ATA00 * ATA11 * ATA22 - ATA00 * ATA12 * ATA21 - ATA02 * ATA11 * ATA20;
  if (std::fabs(det) < 1e-18) return false;
  double di = 1.0 / det;
  double S00 = ATA11 * ATA22 - ATA12 * ATA21, S01 = ATA02 * ATA21, S02 = -ATA02 * ATA11;
  double S10 = ATA12 * ATA20, S11 = ATA00 * ATA22 - ATA02 * ATA20, S12 = -ATA00 * ATA12;
  double S20 = -ATA11 * ATA20, S21 = -ATA00 * ATA21, S22 = ATA00 * ATA11;
  t = {di * (S00 * ATb0 + S01 * ATb1 + S02 * ATb2), di * (S10 * ATb0 + S11 * ATb1 + S12 * ATb2),
       di * (S20 * ATb0 + S21 * ATb1 + S22 * ATb2)};
  return true;
}

bool homography_from_square(const double pts[4][2], double h, double H[3][3]) {
  double p1x = -pts[0][0], p1y = -pts[0][1], p2x = -pts[1][0], p2y = -pts[1][1];
  double p3x = -pts[2][0], p3y = -pts[2][1], p4x = -pts[3][0], p4y = -pts[3][1];
  double det = h * (p1x * p2y - p2x * p1y - p1x * p4y + p2x * p3y - p3x * p2y + p4x * p1y + p3x * p4y - p4x * p3y);
  if (std::fabs(det) < 1e-12) return false;
  double di = -1 / det;
  H[0][0] = di * (p1x * p3x * p2y - p2x * p3x * p1y - p1x * p4x * p2y + p2x * p4x * p1y - p1x * p3x * p4y +
                  p1x * p4x * p3y + p2x * p3x * p4y - p2x * p4x * p3y);
  H[0][1] = di * (p1x * p2x * p3y - p1x * p3x * p2y - p1x * p2x * p4y + p2x * p4x * p1y + p1x * p3x * p4y -
                  p3x * p4x * p1y - p2x * p4x * p3y + p3x * p4x * p2y);
  H[0][2] = di * h *
            (p1x * p2x * p3y - p2x * p3x * p1y - p1x * p2x * p4y + p1x * p4x * p2y - p1x * p4x * p3y + p3x * p4x * p1y +
             p2x * p3x * p4y - p3x * p4x * p2y);
  H[1][0] = di * (p1x * p2y * p3y - p2x * p1y * p3y - p1x * p2y * p4y + p2x * p1y * p4y - p3x * p1y * p4y +
                  p4x * p1y * p3y + p3x * p2y * p4y - p4x * p2y * p3y);
  H[1][1] = di * (p2x * p1y * p3y - p3x * p1y * p2y - p1x * p2y * p4y + p4x * p1y * p2y + p1x * p3y * p4y -
                  p4x * p1y * p3y - p2x * p3y * p4y + p3x * p2y * p4y);
  H[1][2] = di * h *
            (p1x * p2y * p3y - p3x * p1y * p2y - p2x * p1y * p4y + p4x * p1y * p2y - p1x * p3y * p4y + p3x * p1y * p4y +
             p2x * p3y * p4y - p4x * p2y * p3y);
  H[2][0] = -di * (p1x * p3y - p3x * p1y - p1x * p4y - p2x * p3y + p3x * p2y + p4x * p1y + p2x * p4y - p4x * p2y);
  H[2][1] = di * (p1x * p2y - p2x * p1y - p1x * p3y + p3x * p1y + p2x * p4y - p4x * p2y - p3x * p4y + p4x * p3y);
  H[2][2] = 1.0;
  return true;
}

}  // namespace

double reproj_rms(const Pose3& P, const Vec3* obj, const double (*img)[2], int n) {
  double s = 0;
  for (int i = 0; i < n; ++i) {
    Vec3 c = P * obj[i];
    if (c.z <= 1e-9) return 1e9;
    double dx = c.x / c.z - img[i][0], dy = c.y / c.z - img[i][1];
    s += dx * dx + dy * dy;
  }
  return std::sqrt(s / n);
}

bool ippe_square(const double img[4][2], double tag_size, Pose3& best, double& err_best, Pose3& alt, double& err_alt) {
  for (int i = 0; i < 4; ++i)
    if (!std::isfinite(img[i][0]) || !std::isfinite(img[i][1])) return false;
  const double h = tag_size / 2.0;
  const double obj2[4][2] = {{-h, h}, {h, h}, {h, -h}, {-h, -h}};
  const Vec3 obj3[4] = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  double H[3][3];
  if (!homography_from_square(img, h, H)) return false;
  double j00 = H[0][0] - H[2][0] * H[0][2];
  double j01 = H[0][1] - H[2][1] * H[0][2];
  double j10 = H[1][0] - H[2][0] * H[1][2];
  double j11 = H[1][1] - H[2][1] * H[1][2];
  Mat3 Ra, Rb;
  if (!compute_rotations(j00, j01, j10, j11, H[0][2], H[1][2], Ra, Rb)) return false;
  Vec3 ta, tb;
  if (!compute_translation(obj2, img, Ra, ta) || !compute_translation(obj2, img, Rb, tb)) return false;
  Pose3 A{Ra, ta}, B{Rb, tb};
  double ea = reproj_rms(A, obj3, img, 4), eb = reproj_rms(B, obj3, img, 4);
  if (!std::isfinite(ea) || !std::isfinite(eb)) return false;
  if (ea <= eb) {
    best = A; err_best = ea; alt = B; err_alt = eb;
  } else {
    best = B; err_best = eb; alt = A; err_alt = ea;
  }
  return true;
}

}  // namespace hyperion
