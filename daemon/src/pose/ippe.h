// IPPE-square (Collins & Bartoli, "Infinitesimal Plane-based Pose Estimation", IJCV 2014).
// Allocation-free port of OpenCV's calib3d/src/ippe.cpp (solveSquare path).
#pragma once

#include "pose/geometry.h"

namespace hyperion {

/// Object points (OpenCV tag frame, z = 0): 0 = (-s/2, s/2), 1 = (s/2, s/2), 2 = (s/2, -s/2),
/// 3 = (-s/2, -s/2) — i.e. bottom-left, bottom-right, top-right, top-left, matching the detector's
/// corner order. `img` are undistorted normalized image coordinates in that order.
/// Returns both solutions (tag -> camera, OpenCV frames) sorted by reprojection error (normalized
/// units, RMS over the 4 corners). Returns false for degenerate input.
bool ippe_square(const double img[4][2], double tag_size, Pose3& best, double& err_best, Pose3& alt, double& err_alt);

/// RMS reprojection error (normalized units) of `obj` (n points) through pose P against `img`.
double reproj_rms(const Pose3& P, const Vec3* obj, const double (*img)[2], int n);

}  // namespace hyperion
