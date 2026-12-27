// Orion Vision robot library — object detections (docs/OBJECT_DETECTION.md).
//
//   for (const auto& frame : intake.ReadObjectFrames()) {
//     for (const auto& obj : frame.objects) {
//       if (!obj.PositionValid()) continue;
//       geo::Translation3d robotRelative = obj.robotToObject;
//     }
//   }
//
// An OrionObjectFrame is everything one `orion.objects.v1` packet carries; an OrionObject is one
// detection in it. Timestamps are capture times in the FPGA time base, like OrionObservation.
#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "orion/ObjectsPacket.h"
#include "orion/OrionObjectSolver.h"
#include "orion/WpilibCompat.h"

namespace orion {

/// Robot pose at a given FPGA time, or nullopt when the history does not reach that far:
///   [&](un::second_t t) { return poseEstimator.SampleAt(t); }
using OrionPoseLookup = std::function<std::optional<geo::Pose2d>(un::second_t)>;

/// One detected object.
struct OrionObject {
  int classId = 0;  ///< index into the model's labels
  /// Label of the class, or "class N" while the label list is unknown.
  std::string label;
  double confidence = 0;  ///< 0..1
  /// Stable while the camera that sent it keeps tracking the object; never 0. Not shared between
  /// cameras: use OrionObjectTracker for that.
  uint32_t trackId = 0;
  int ageFrames = 0;  ///< results the camera's track has been seen in
  double x1 = 0, y1 = 0, x2 = 0, y2 = 0;  ///< bounding box, raw image pixels, x1 < x2, y1 < y2
  uint8_t flags = 0;  ///< ObjectsPacket::kObjectFlag*
  /// Box centre and edge midpoints in undistorted normalized image coordinates (see
  /// docs/NT_SCHEMA.md); NaN unless BearingValid().
  double ncx = 0, ncy = 0, nx1 = 0, ny1 = 0, nx2 = 0, ny2 = 0;
  /// Object centre in the robot frame (origin on the floor at the robot centre, x forward,
  /// y left, z up), as solved by the coprocessor. NaN unless PositionValid().
  geo::Translation3d robotToObject;
  /// 1-sigma uncertainty of the camera → object distance; NaN unless PositionValid().
  un::meter_t rangeStd{0};
  /// The camera of the frame (focal length, image size, mounting): the inputs Solve() needs.
  OrionObjectSolver::Camera camera;

  /// Yaw() / Elevation() and the angular sizes are valid (the camera is calibrated).
  bool BearingValid() const { return flags & ObjectsPacket::kObjectFlagBearingValid; }
  /// robotToObject, rangeStd and Distance() are valid.
  bool PositionValid() const { return flags & ObjectsPacket::kObjectFlagPositionValid; }
  /// The box touches the image border: the object is partly out of view.
  bool Clipped() const { return flags & ObjectsPacket::kObjectFlagClipped; }
  /// The ground-plane solve contributed to the position.
  bool UsedGroundPlane() const { return flags & ObjectsPacket::kObjectFlagGround; }
  /// The known-size solve contributed to the position.
  bool UsedSize() const { return flags & ObjectsPacket::kObjectFlagSize; }
  /// No geometry is known for the class: the position is the point on the floor under the
  /// bottom edge of the box, not the object's centre.
  bool FloorContact() const { return flags & ObjectsPacket::kObjectFlagFloorContact; }

  /// Box centre in raw image pixels.
  geo::Translation2d Center() const {
    return {un::meter_t{(x1 + x2) / 2.0}, un::meter_t{(y1 + y2) / 2.0}};
  }
  /// Box area in pixels.
  double AreaPx() const { return (x2 - x1) * (y2 - y1); }

  /// Horizontal bearing of the box centre in the camera frame: positive = left
  /// (counter-clockwise, like every WPILib angle). NaN unless BearingValid().
  un::radian_t Yaw() const {
    return un::radian_t{BearingValid() ? OrionObjectSolver::Yaw(ncx) : std::nan("")};
  }
  /// Elevation of the box centre in the camera frame: positive = up. NaN unless BearingValid().
  un::radian_t Elevation() const {
    return un::radian_t{BearingValid() ? OrionObjectSolver::Elevation(ncx, ncy) : std::nan("")};
  }
  /// Angle the box spans left to right. NaN unless BearingValid().
  un::radian_t AngularWidth() const {
    return un::radian_t{BearingValid() ? OrionObjectSolver::AngularWidth(SolverBox()) : std::nan("")};
  }
  /// Angle the box spans top to bottom. NaN unless BearingValid().
  un::radian_t AngularHeight() const {
    return un::radian_t{BearingValid() ? OrionObjectSolver::AngularHeight(SolverBox()) : std::nan("")};
  }
  /// Straight-line camera → object distance. NaN unless PositionValid().
  un::meter_t Distance() const {
    const double dx = robotToObject.X().value() - camera.t[0];
    const double dy = robotToObject.Y().value() - camera.t[1];
    const double dz = robotToObject.Z().value() - camera.t[2];
    return un::meter_t{std::sqrt(dx * dx + dy * dy + dz * dz)};
  }

  /// Position on the field (frame of the selected field layout). `robotPoseAtCapture` must be the robot
  /// pose at the frame's timestamp (poseEstimator.SampleAt(frame.timestamp)), not the current
  /// one. NaN unless PositionValid().
  geo::Translation3d FieldPosition(const geo::Pose2d& robotPoseAtCapture) const {
    return ToField(robotToObject, robotPoseAtCapture);
  }
  geo::Translation3d FieldPosition(const geo::Pose3d& robotPoseAtCapture) const {
    return robotPoseAtCapture.Translation() +
           robotToObject.RotateBy(robotPoseAtCapture.Rotation());
  }

  /// Redoes the 3D solve with your own class geometry (docs/OBJECT_DETECTION.md, "3D position").
  /// nullopt when no position can be solved (no calibration, ray too flat, out of range, …).
  std::optional<ObjectSolution> Solve(const ObjectGeometry& geometry,
                                      SolveMode mode = SolveMode::kAuto) const {
    return OrionObjectSolver::Solve(SolverBox(), camera, geometry, mode).ToSolution();
  }
  /// The same with another robot → camera transform (a camera on a mechanism, a corrected
  /// mounting).
  std::optional<ObjectSolution> Solve(const ObjectGeometry& geometry, SolveMode mode,
                                      const geo::Transform3d& robotToCamera) const {
    return OrionObjectSolver::Solve(SolverBox(), camera.With(robotToCamera), geometry, mode)
        .ToSolution();
  }

  /// The solver's view of the bounding box.
  OrionObjectSolver::Box SolverBox() const {
    return {x1, y1, x2, y2, ncx, ncy, nx1, ny1, nx2, ny2};
  }

  /// field = robotPose ∘ position:  x_f = X + cos θ · rx − sin θ · ry,
  ///                                y_f = Y + sin θ · rx + cos θ · ry,  z_f = rz.
  static geo::Translation3d ToField(const geo::Translation3d& robotRelative,
                                    const geo::Pose2d& robotPose) {
    const double c = robotPose.Rotation().Cos(), s = robotPose.Rotation().Sin();
    const double rx = robotRelative.X().value(), ry = robotRelative.Y().value();
    return {un::meter_t{robotPose.X().value() + c * rx - s * ry},
            un::meter_t{robotPose.Y().value() + s * rx + c * ry}, robotRelative.Z()};
  }

  static OrionObject From(const PacketObject& p, const OrionObjectSolver::Camera& camera,
                          std::span<const std::string> classes) {
    OrionObject o;
    o.classId = p.classId;
    if (static_cast<size_t>(p.classId) < classes.size() && !classes[p.classId].empty()) {
      o.label = classes[p.classId];
    } else {
      o.label = "class " + std::to_string(p.classId);
    }
    o.confidence = p.confidence;
    o.trackId = p.trackId;
    o.ageFrames = p.ageFrames;
    o.x1 = p.x1;
    o.y1 = p.y1;
    o.x2 = p.x2;
    o.y2 = p.y2;
    o.flags = p.flags;
    o.ncx = p.ncx;
    o.ncy = p.ncy;
    o.nx1 = p.nx1;
    o.ny1 = p.ny1;
    o.nx2 = p.nx2;
    o.ny2 = p.ny2;
    o.robotToObject =
        geo::Translation3d{un::meter_t{p.rx}, un::meter_t{p.ry}, un::meter_t{p.rz}};
    o.rangeStd = un::meter_t{p.rangeStdM};
    o.camera = camera;
    return o;
  }
};

/// Everything the object detector found in one camera frame. Published for every frame the NPU
/// processed, also when it found nothing.
struct OrionObjectFrame {
  std::string camera;
  /// Capture time (middle of the exposure) in the robot's FPGA time base.
  un::second_t timestamp{0};
  /// Camera frame the detections belong to (same counter as OrionObservation::frameSeq). Gaps
  /// are normal: the object detector skips the frames it has no time for.
  uint32_t frameSeq = 0;
  un::second_t latency{0};  ///< capture-to-publish latency on the coprocessor
  un::second_t inferenceTime{0};  ///< time the NPU spent on this frame
  bool timeSynced = false;
  bool calibrated = false;  ///< bearings are valid and positions may be
  int imageWidth = 0;
  int imageHeight = 0;
  double fps = 0;  ///< measured object-detection result rate
  double focalPx = 0;  ///< (fx + fy) / 2 of the calibration; 0 when not calibrated
  /// The robot → camera transform the coprocessor used for the positions.
  geo::Transform3d robotToCamera;
  uint32_t modelHash = 0;  ///< changes when another model is selected
  std::vector<OrionObject> objects;  ///< highest confidence first

  bool HasObjects() const { return !objects.empty(); }

  /// The most confident object, or nullptr if there is none. The pointer is into `objects`.
  const OrionObject* Best() const { return objects.empty() ? nullptr : &objects.front(); }
  /// The most confident object of a class, or nullptr.
  const OrionObject* Best(int classId) const {
    for (const OrionObject& o : objects) {
      if (o.classId == classId) return &o;
    }
    return nullptr;
  }
  const OrionObject* Best(std::string_view label) const {
    for (const OrionObject& o : objects) {
      if (o.label == label) return &o;
    }
    return nullptr;
  }

  /// The objects of one class, highest confidence first.
  std::vector<OrionObject> ObjectsOfClass(int classId) const {
    std::vector<OrionObject> out;
    for (const OrionObject& o : objects) {
      if (o.classId == classId) out.push_back(o);
    }
    return out;
  }
  std::vector<OrionObject> ObjectsOfClass(std::string_view label) const {
    std::vector<OrionObject> out;
    for (const OrionObject& o : objects) {
      if (o.label == label) out.push_back(o);
    }
    return out;
  }

  /// Field positions of the objects that have a valid position, in the order of `objects`,
  /// using the robot pose at the capture time.
  std::vector<geo::Translation3d> FieldPositions(const geo::Pose2d& robotPoseAtCapture) const {
    std::vector<geo::Translation3d> out;
    out.reserve(objects.size());
    for (const OrionObject& o : objects) {
      if (o.PositionValid()) out.push_back(o.FieldPosition(robotPoseAtCapture));
    }
    return out;
  }
  /// The same with the pose looked up at `timestamp`. Empty when the lookup has no pose for
  /// that time.
  std::vector<geo::Translation3d> FieldPositions(const OrionPoseLookup& poseAt) const {
    const std::optional<geo::Pose2d> pose = poseAt(timestamp);
    return pose ? FieldPositions(*pose) : std::vector<geo::Translation3d>{};
  }

  /// The camera as the solver sees it.
  OrionObjectSolver::Camera SolverCamera() const {
    return OrionObjectSolver::Camera::From(focalPx, imageWidth, imageHeight, robotToCamera);
  }

  /// @param classes labels of the model, index = class id (may be empty)
  static OrionObjectFrame From(std::string_view camera, const ObjectsPacket& p,
                               int64_t ntTimestampUs, std::span<const std::string> classes = {}) {
    OrionObjectFrame f;
    f.camera = camera;
    int64_t us = p.captureTimeUs != 0 ? p.captureTimeUs : ntTimestampUs;
    f.timestamp = un::microsecond_t{static_cast<double>(us)};
    f.frameSeq = p.frameSeq;
    f.latency = un::microsecond_t{static_cast<double>(p.latencyUs)};
    f.inferenceTime = un::microsecond_t{static_cast<double>(p.inferenceUs)};
    f.timeSynced = p.TimeSynced();
    f.calibrated = p.Calibrated();
    f.imageWidth = p.imageWidth;
    f.imageHeight = p.imageHeight;
    f.fps = p.fps;
    f.focalPx = p.focalPx;
    const float* r = p.robotToCamera;
    f.robotToCamera = geo::Transform3d{
        geo::Translation3d{un::meter_t{r[0]}, un::meter_t{r[1]}, un::meter_t{r[2]}},
        geo::Rotation3d{geo::Quaternion{r[3], r[4], r[5], r[6]}}};
    f.modelHash = p.modelHash;
    // The objects carry the transform exactly as it was sent (not re-normalized), so a re-solve
    // reproduces the coprocessor's numbers.
    OrionObjectSolver::Camera cam;
    cam.focalPx = p.focalPx;
    cam.imageWidth = p.imageWidth;
    cam.imageHeight = p.imageHeight;
    for (int i = 0; i < 3; ++i) cam.t[i] = r[i];
    for (int i = 0; i < 4; ++i) cam.q[i] = r[3 + i];
    f.objects.reserve(p.objects.size());
    for (const PacketObject& o : p.objects) {
      f.objects.push_back(OrionObject::From(o, cam, classes));
    }
    return f;
  }
};

}  // namespace orion
