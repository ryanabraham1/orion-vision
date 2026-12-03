#include "pose/geometry.h"

#include <algorithm>

namespace hyperion {

// Camera: wpi.x = cv.z (forward), wpi.y = -cv.x (left), wpi.z = -cv.y (up).
const Mat3 kCvToWpiCam = Mat3::from_rows({0, 0, 1}, {-1, 0, 0}, {0, -1, 0});
// Tag: OpenCV tag frame x = viewer's right, y = down, z = into the tag. WPILib tag frame x = out of
// the face (toward viewer), z = up, y = z × x = viewer's right.
//   wpi.x = -cv.z, wpi.y = cv.x, wpi.z = -cv.y
const Mat3 kCvToWpiTag = Mat3::from_rows({0, 0, -1}, {1, 0, 0}, {0, -1, 0});

Mat3 rot_x(double a) {
  double c = std::cos(a), s = std::sin(a);
  return Mat3::from_rows({1, 0, 0}, {0, c, -s}, {0, s, c});
}
Mat3 rot_y(double a) {
  double c = std::cos(a), s = std::sin(a);
  return Mat3::from_rows({c, 0, s}, {0, 1, 0}, {-s, 0, c});
}
Mat3 rot_z(double a) {
  double c = std::cos(a), s = std::sin(a);
  return Mat3::from_rows({c, -s, 0}, {s, c, 0}, {0, 0, 1});
}
Mat3 rot_rpy(double roll, double pitch, double yaw) { return rot_z(yaw) * rot_y(pitch) * rot_x(roll); }

void rpy_from_rot(const Mat3& R, double& roll, double& pitch, double& yaw) {
  // Via quaternion, matching WPILib Rotation3d::X()/Y()/Z().
  Quat q = quat_from_rot(R);
  double w = q.w, x = q.x, y = q.y, z = q.z;
  double cxcy = 1.0 - 2.0 * (x * x + y * y);
  double sxcy = 2.0 * (w * x + y * z);
  double cy_sq = cxcy * cxcy + sxcy * sxcy;
  roll = cy_sq > 1e-20 ? std::atan2(sxcy, cxcy) : 0.0;
  double ratio = 2.0 * (w * y - z * x);
  pitch = std::abs(ratio) >= 1.0 ? std::copysign(M_PI / 2, ratio) : std::asin(ratio);
  double cycz = 1.0 - 2.0 * (y * y + z * z);
  double cysz = 2.0 * (w * z + x * y);
  double cy_sq2 = cycz * cycz + cysz * cysz;
  yaw = cy_sq2 > 1e-20 ? std::atan2(cysz, cycz) : std::atan2(2.0 * w * z, w * w - z * z);
}

Quat quat_from_rot(const Mat3& R) {
  const auto& m = R.m;
  double tr = m[0][0] + m[1][1] + m[2][2];
  Quat q;
  if (tr > 0) {
    double s = 0.5 / std::sqrt(tr + 1.0);
    q.w = 0.25 / s;
    q.x = (m[2][1] - m[1][2]) * s;
    q.y = (m[0][2] - m[2][0]) * s;
    q.z = (m[1][0] - m[0][1]) * s;
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    double s = 2.0 * std::sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]);
    q.w = (m[2][1] - m[1][2]) / s;
    q.x = 0.25 * s;
    q.y = (m[0][1] + m[1][0]) / s;
    q.z = (m[0][2] + m[2][0]) / s;
  } else if (m[1][1] > m[2][2]) {
    double s = 2.0 * std::sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]);
    q.w = (m[0][2] - m[2][0]) / s;
    q.x = (m[0][1] + m[1][0]) / s;
    q.y = 0.25 * s;
    q.z = (m[1][2] + m[2][1]) / s;
  } else {
    double s = 2.0 * std::sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]);
    q.w = (m[1][0] - m[0][1]) / s;
    q.x = (m[0][2] + m[2][0]) / s;
    q.y = (m[1][2] + m[2][1]) / s;
    q.z = 0.25 * s;
  }
  double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n > 0) {
    q.w /= n; q.x /= n; q.y /= n; q.z /= n;
  }
  if (q.w < 0) {   // canonical: w >= 0
    q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z;
  }
  return q;
}

Mat3 rot_from_quat(const Quat& qi) {
  double n = std::sqrt(qi.w * qi.w + qi.x * qi.x + qi.y * qi.y + qi.z * qi.z);
  Quat q = n > 0 ? Quat{qi.w / n, qi.x / n, qi.y / n, qi.z / n} : Quat{};
  double w = q.w, x = q.x, y = q.y, z = q.z;
  return Mat3::from_rows({1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                         {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                         {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)});
}

Mat3 rot_from_rvec(const Vec3& r) {
  double th = r.norm();
  if (th < 1e-12) {
    // first order
    return Mat3::from_rows({1, -r.z, r.y}, {r.z, 1, -r.x}, {-r.y, r.x, 1});
  }
  Vec3 k = r * (1.0 / th);
  double c = std::cos(th), s = std::sin(th), v = 1 - c;
  return Mat3::from_rows({k.x * k.x * v + c, k.x * k.y * v - k.z * s, k.x * k.z * v + k.y * s},
                         {k.y * k.x * v + k.z * s, k.y * k.y * v + c, k.y * k.z * v - k.x * s},
                         {k.z * k.x * v - k.y * s, k.z * k.y * v + k.x * s, k.z * k.z * v + c});
}

Vec3 rvec_from_rot(const Mat3& R) {
  Quat q = quat_from_rot(R);
  double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  if (s < 1e-12) return {2 * q.x, 2 * q.y, 2 * q.z};
  double th = 2.0 * std::atan2(s, q.w);
  return Vec3{q.x, q.y, q.z} * (th / s);
}

Mat3 orthonormalize(const Mat3& R) {
  Vec3 a = R.col(0).normalized();
  Vec3 b = R.col(1);
  b = (b - a * a.dot(b)).normalized();
  Vec3 c = a.cross(b);
  return Mat3::from_cols(a, b, c);
}

Pose3 cv_cam_tag_to_wpi(const Pose3& p) {
  // p maps tag(cv) -> cam(cv). wpi: p_camw = C p_camcv; p_tagcv = T^-1 p_tagw.
  Pose3 out;
  out.R = kCvToWpiCam * p.R * kCvToWpiTag.transposed();
  out.t = kCvToWpiCam * p.t;
  return out;
}

Pose3 cv_camera_pose_to_wpi(const Pose3& field_T_cvcam) {
  // p_field = R p_cvcam + t; p_cvcam = C^T p_wpicam
  return {field_T_cvcam.R * kCvToWpiCam.transposed(), field_T_cvcam.t};
}

double deg2rad(double d) { return d * M_PI / 180.0; }
double rad2deg(double r) { return r * 180.0 / M_PI; }
double wrap_angle(double a) {
  a = std::fmod(a + M_PI, 2 * M_PI);
  if (a <= 0) a += 2 * M_PI;
  return a - M_PI;
}
double rotation_angle_between(const Mat3& a, const Mat3& b) {
  Mat3 d = a.transposed() * b;
  double c = std::clamp((d.m[0][0] + d.m[1][1] + d.m[2][2] - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(c);
}

}  // namespace hyperion
