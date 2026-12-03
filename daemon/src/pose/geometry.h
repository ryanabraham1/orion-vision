// Small fixed-size 3D geometry (no allocation). Conventions:
//  * WPILib frames (NWU): +x forward, +y left, +z up. Rotation3d(roll, pitch, yaw) is the extrinsic
//    X-Y-Z rotation R = Rz(yaw) * Ry(pitch) * Rx(roll).
//  * OpenCV optical camera frame (internal only): +x right, +y down, +z out of the lens.
//  * OpenCV tag frame (internal only): +x right, +y down (as seen by a viewer facing the tag),
//    +z into the tag. WPILib tag frame: +x out of the visible face, +z up, +y = the right-hand
//    side of a viewer facing the tag.
#pragma once

#include <cmath>

namespace hyperion {

struct Vec3 {
  double x = 0, y = 0, z = 0;
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  Vec3 operator-() const { return {-x, -y, -z}; }
  double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
  double norm() const { return std::sqrt(dot(*this)); }
  Vec3 normalized() const {
    double n = norm();
    return n > 0 ? *this * (1.0 / n) : *this;
  }
};

struct Mat3 {
  double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  static Mat3 identity() { return {}; }
  static Mat3 from_rows(const Vec3& a, const Vec3& b, const Vec3& c) {
    Mat3 r;
    r.m[0][0] = a.x; r.m[0][1] = a.y; r.m[0][2] = a.z;
    r.m[1][0] = b.x; r.m[1][1] = b.y; r.m[1][2] = b.z;
    r.m[2][0] = c.x; r.m[2][1] = c.y; r.m[2][2] = c.z;
    return r;
  }
  static Mat3 from_cols(const Vec3& a, const Vec3& b, const Vec3& c) { return from_rows(a, b, c).transposed(); }
  Vec3 operator*(const Vec3& v) const {
    return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
  }
  Mat3 operator*(const Mat3& o) const {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
    return r;
  }
  Mat3 transposed() const {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) r.m[i][j] = m[j][i];
    return r;
  }
  Vec3 col(int j) const { return {m[0][j], m[1][j], m[2][j]}; }
  double det() const {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  }
};

struct Quat {
  double w = 1, x = 0, y = 0, z = 0;
};

Mat3 rot_x(double a);
Mat3 rot_y(double a);
Mat3 rot_z(double a);
/// WPILib Rotation3d(roll, pitch, yaw) in radians.
Mat3 rot_rpy(double roll, double pitch, double yaw);
/// Inverse of rot_rpy (WPILib getX/getY/getZ semantics).
void rpy_from_rot(const Mat3& R, double& roll, double& pitch, double& yaw);
Quat quat_from_rot(const Mat3& R);
Mat3 rot_from_quat(const Quat& q);
/// Rodrigues vector <-> rotation matrix.
Mat3 rot_from_rvec(const Vec3& r);
Vec3 rvec_from_rot(const Mat3& R);
/// Re-orthonormalise (SVD-free: Gram-Schmidt on columns).
Mat3 orthonormalize(const Mat3& R);

/// Rigid transform: p_parent = R * p_child + t ("pose of child in parent").
struct Pose3 {
  Mat3 R;
  Vec3 t;
  Vec3 operator*(const Vec3& p) const { return R * p + t; }
  Pose3 operator*(const Pose3& o) const { return {R * o.R, R * o.t + t}; }
  Pose3 inverse() const {
    Mat3 Rt = R.transposed();
    return {Rt, -(Rt * t)};
  }
};

/// Frame change matrices (constant): p_wpi = kCvToWpiCam * p_cv for camera frames, and
/// p_wpi = kCvToWpiTag * p_cv for tag frames.
extern const Mat3 kCvToWpiCam;
extern const Mat3 kCvToWpiTag;

/// Convert a camera->tag transform expressed in OpenCV frames (camera optical, tag OpenCV) to
/// WPILib frames (camera NWU, tag WPILib).
Pose3 cv_cam_tag_to_wpi(const Pose3& cv_cam_T_tag);
/// field->camera (WPILib) from a field->camera-optical pose.
Pose3 cv_camera_pose_to_wpi(const Pose3& field_T_cvcam);

double deg2rad(double d);
double rad2deg(double r);
/// Wrap to (-pi, pi].
double wrap_angle(double a);
/// Geodesic angle between two rotations (radians).
double rotation_angle_between(const Mat3& a, const Mat3& b);

}  // namespace hyperion
