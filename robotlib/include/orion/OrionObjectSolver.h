// Orion Vision robot library — the object 3D solve of docs/OBJECT_DETECTION.md ("3D position").
//
// The same solve oriond runs before it publishes a detection, so robot code can redo it with its
// own class geometry or camera mounting (OrionObject::Solve). The arithmetic is on plain doubles
// and needs no NetworkTables, so it can be unit tested on its own; the constants and validity
// limits are the ones of the specification and must not be changed on one side only.
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

#include "orion/ObjectsPacket.h"
#include "orion/WpilibCompat.h"

namespace orion {

/// What is known about the real object of a class. Every field is optional; with none the solve
/// gives the floor-contact point under the bottom edge of the box.
struct ObjectGeometry {
  std::optional<un::meter_t> width;  ///< real width as the camera sees it (a ball: its diameter)
  std::optional<un::meter_t> height;  ///< real height
  /// Height of the object's centre above the floor. Unset: height / 2 (the object rests on the
  /// floor) when the height is known.
  std::optional<un::meter_t> centerHeight;

  /// No geometry: floor contact.
  static ObjectGeometry None() { return {}; }
  /// A ball of the given diameter resting on the floor.
  static ObjectGeometry Sphere(un::meter_t diameter) {
    return {diameter, diameter, diameter / 2.0};
  }
  /// An object of the given apparent width and height resting on the floor.
  static ObjectGeometry OnFloor(un::meter_t width, un::meter_t height) {
    return {width, height, height / 2.0};
  }
  /// Only the height of the object's centre above the floor is known (ground-plane solve only).
  static ObjectGeometry AtHeight(un::meter_t centerHeight) {
    return {std::nullopt, std::nullopt, centerHeight};
  }
  /// The same size with the centre at another height (an object on a shelf, a ball in the air
  /// when used with SolveMode::kSize).
  ObjectGeometry WithCenterHeight(un::meter_t h) const { return {width, height, h}; }
};

/// Which measurement the solve uses (`solve` in the camera's object-detection settings).
enum class SolveMode {
  kAuto,  ///< ground plane and known size, fused by their variances
  kGround,  ///< ground plane only (floor contact when the centre height is unknown)
  kSize,  ///< known size only
  kOff  ///< bearings only, no position
};

/// A solved position.
struct ObjectSolution {
  geo::Translation3d robotToObject;  ///< object centre (or floor contact point) in the robot frame
  un::meter_t rangeStd{0};  ///< 1-sigma uncertainty of the camera → object distance
  un::meter_t distance{0};  ///< camera → object distance
  bool usedGroundPlane = false;
  bool usedSize = false;
  bool floorContact = false;  ///< the position is the floor point under the box, not the centre
};

class OrionObjectSolver {
 public:
  static constexpr double kDeg = std::numbers::pi / 180.0;
  static constexpr double kMinDepressionRad = 2.0 * kDeg;
  static constexpr double kMaxRangeM = 20.0;
  static constexpr double kCenterNoisePx = 1.5;
  static constexpr double kCenterNoiseFrac = 0.03;
  static constexpr double kMountSigmaRad = 0.5 * kDeg;
  static constexpr double kSizeNoisePx = 2.0;
  static constexpr double kSizeNoiseFrac = 0.06;
  static constexpr double kClipMarginPx = 1.0;
  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

  /// The camera a detection was made with: what the `orion.objects.v1` header carries.
  struct Camera {
    double focalPx = 0;  ///< (fx + fy) / 2; 0 = not calibrated
    int imageWidth = 0;
    int imageHeight = 0;
    double t[3] = {0, 0, 0};  ///< robot → camera translation, metres
    double q[4] = {1, 0, 0, 0};  ///< robot → camera rotation: qw qx qy qz

    static Camera From(double focalPx, int imageWidth, int imageHeight,
                       const geo::Transform3d& robotToCamera) {
      Camera c;
      c.focalPx = focalPx;
      c.imageWidth = imageWidth;
      c.imageHeight = imageHeight;
      return c.With(robotToCamera);
    }
    /// The same camera mounted somewhere else.
    Camera With(const geo::Transform3d& robotToCamera) const {
      Camera c = *this;
      const auto& rq = robotToCamera.Rotation().GetQuaternion();
      c.t[0] = robotToCamera.X().value();
      c.t[1] = robotToCamera.Y().value();
      c.t[2] = robotToCamera.Z().value();
      c.q[0] = rq.W();
      c.q[1] = rq.X();
      c.q[2] = rq.Y();
      c.q[3] = rq.Z();
      return c;
    }
  };

  /// One bounding box: raw pixels and undistorted normalized coordinates (docs/NT_SCHEMA.md).
  struct Box {
    double x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    double ncx = 0, ncy = 0, nx1 = 0, ny1 = 0, nx2 = 0, ny2 = 0;
  };

  struct Result {
    /// ObjectsPacket::kObjectFlag* bits, exactly as oriond would publish them.
    uint8_t flags = 0;
    double yaw = kNaN;  ///< rad, positive = left; NaN without a bearing
    double elevation = kNaN;  ///< rad, positive = up; NaN without a bearing
    double position[3] = {kNaN, kNaN, kNaN};  ///< robot → object, metres; NaN without a position
    double rangeStd = kNaN;
    double distance = kNaN;  ///< camera → object, metres

    bool BearingValid() const { return flags & ObjectsPacket::kObjectFlagBearingValid; }
    bool PositionValid() const { return flags & ObjectsPacket::kObjectFlagPositionValid; }

    std::optional<ObjectSolution> ToSolution() const {
      if (!PositionValid()) return std::nullopt;
      ObjectSolution s;
      s.robotToObject = geo::Translation3d{un::meter_t{position[0]}, un::meter_t{position[1]},
                                           un::meter_t{position[2]}};
      s.rangeStd = un::meter_t{rangeStd};
      s.distance = un::meter_t{distance};
      s.usedGroundPlane = flags & ObjectsPacket::kObjectFlagGround;
      s.usedSize = flags & ObjectsPacket::kObjectFlagSize;
      s.floorContact = flags & ObjectsPacket::kObjectFlagFloorContact;
      return s;
    }
  };

  /// Bearing of the box centre: positive = left (counter-clockwise, like every WPILib angle).
  static double Yaw(double ncx) { return std::atan2(-ncx, 1.0); }
  /// Elevation of the box centre: positive = up.
  static double Elevation(double ncx, double ncy) {
    return std::atan2(-ncy, std::sqrt(1.0 + ncx * ncx));
  }
  /// Angle between the rays through the left and right edge midpoints.
  static double AngularWidth(const Box& b) {
    const double l[3] = {1, -b.nx1, -b.ncy}, r[3] = {1, -b.nx2, -b.ncy};
    return Angle(l, r);
  }
  /// Angle between the rays through the top and bottom edge midpoints.
  static double AngularHeight(const Box& b) {
    const double t[3] = {1, -b.ncx, -b.ny1}, bt[3] = {1, -b.ncx, -b.ny2};
    return Angle(t, bt);
  }

  /// The solve. Follows docs/OBJECT_DETECTION.md step by step.
  static Result Solve(const Box& o, const Camera& cam, const ObjectGeometry& geometry,
                      SolveMode mode) {
    using P = ObjectsPacket;
    Result out;
    const bool clipX = o.x1 <= kClipMarginPx || o.x2 >= cam.imageWidth - kClipMarginPx;
    const bool clipY = o.y1 <= kClipMarginPx || o.y2 >= cam.imageHeight - kClipMarginPx;
    if (clipX || clipY) out.flags |= P::kObjectFlagClipped;
    // No calibration (or a detection published without normalized coordinates): no bearing.
    if (!(cam.focalPx > 0) || !HasBearing(o)) return out;
    out.flags |= P::kObjectFlagBearingValid;
    out.yaw = Yaw(o.ncx);
    out.elevation = Elevation(o.ncx, o.ncy);
    if (mode == SolveMode::kOff) return out;

    double R[3][3];
    RotationMatrix(cam.q, R);
    const double* p = cam.t;
    const double c[3] = {1, -o.ncx, -o.ncy};
    double u[3];
    RotateUnit(R, c, u);
    const double thW = AngularWidth(o);
    const double thH = AngularHeight(o);
    const double sigPhi = std::sqrt(
        Sq(std::max(kCenterNoisePx / cam.focalPx, kCenterNoiseFrac * thH)) + Sq(kMountSigmaRad));

    const bool hasW = geometry.width.has_value(), hasH = geometry.height.has_value();
    const double W = hasW ? geometry.width->value() : 0.0;
    const double H = hasH ? geometry.height->value() : 0.0;
    const bool hasCenter = geometry.centerHeight.has_value() || hasH;
    const double h = geometry.centerHeight ? geometry.centerHeight->value() : H / 2.0;
    const bool noGeometry = !hasW && !hasH && !geometry.centerHeight;

    Range ground, size;
    if (mode == SolveMode::kAuto || mode == SolveMode::kGround) {
      if (noGeometry || (mode == SolveMode::kGround && !hasCenter)) {
        // Floor contact: the bottom ray on the floor z = 0.
        const double b[3] = {1, -o.ncx, -o.ny2};
        double ub[3];
        RotateUnit(R, b, ub);
        const Range g = Plane(p, ub, 0.0, sigPhi);
        if (g.valid) {
          SetPosition(out, p, ub, g);
          out.flags |= P::kObjectFlagPositionValid | P::kObjectFlagGround |
                       P::kObjectFlagFloorContact;
        }
        return out;
      }
      if (hasCenter) ground = Plane(p, u, h, sigPhi);
    }
    if (mode == SolveMode::kAuto || mode == SolveMode::kSize) {
      double sum = 0, sig = 0;
      int n = 0;
      if (hasW && !clipX && thW > 0) {
        sum += W / (2.0 * std::tan(thW / 2.0));
        sig = std::max(sig, std::max(kSizeNoisePx / (cam.focalPx * thW), kSizeNoiseFrac));
        ++n;
      }
      if (hasH && !clipY && thH > 0) {
        sum += H / (2.0 * std::tan(thH / 2.0));
        sig = std::max(sig, std::max(kSizeNoisePx / (cam.focalPx * thH), kSizeNoiseFrac));
        ++n;
      }
      if (n > 0) {
        const double rs = sum / n;
        if (rs > 0 && rs <= kMaxRangeM) size = {true, rs, rs * sig};
      }
    }

    Range fused;
    if (ground.valid && size.valid) {
      const double wg = 1.0 / Sq(ground.sigma), ws = 1.0 / Sq(size.sigma);
      fused = {true, (ground.range * wg + size.range * ws) / (wg + ws), std::sqrt(1.0 / (wg + ws))};
      out.flags |= P::kObjectFlagGround | P::kObjectFlagSize;
    } else if (ground.valid) {
      fused = ground;
      out.flags |= P::kObjectFlagGround;
    } else if (size.valid) {
      fused = size;
      out.flags |= P::kObjectFlagSize;
    } else {
      return out;
    }
    SetPosition(out, p, u, fused);
    out.flags |= P::kObjectFlagPositionValid;
    return out;
  }

  /// Where a point given in the robot frame appears in the camera's image, for an ideal pinhole
  /// camera with the principal point at the image centre (the packet carries neither the
  /// principal point nor the distortion, so this is good to a few percent of the image size).
  struct Projection {
    bool inFront = false;  ///< the point is in front of the lens; u, v are meaningless otherwise
    double u = 0, v = 0;  ///< pixels
    double range = 0;  ///< camera → point distance, metres
  };
  static Projection Project(const Camera& cam, double rx, double ry, double rz) {
    double R[3][3];
    RotationMatrix(cam.q, R);
    const double d[3] = {rx - cam.t[0], ry - cam.t[1], rz - cam.t[2]};
    // Camera frame = Rᵀ · d.
    const double x = R[0][0] * d[0] + R[1][0] * d[1] + R[2][0] * d[2];
    const double y = R[0][1] * d[0] + R[1][1] * d[1] + R[2][1] * d[2];
    const double z = R[0][2] * d[0] + R[1][2] * d[1] + R[2][2] * d[2];
    Projection pr;
    pr.range = std::sqrt(x * x + y * y + z * z);
    pr.inFront = x > 1e-6;
    if (pr.inFront) {
      pr.u = cam.imageWidth / 2.0 + cam.focalPx * (-y / x);
      pr.v = cam.imageHeight / 2.0 + cam.focalPx * (-z / x);
    }
    return pr;
  }

 private:
  struct Range {
    bool valid = false;
    double range = 0;
    double sigma = 0;
  };

  static double Sq(double v) { return v * v; }
  static bool HasBearing(const Box& b) {
    return std::isfinite(b.ncx) && std::isfinite(b.ncy) && std::isfinite(b.nx1) &&
           std::isfinite(b.ny1) && std::isfinite(b.nx2) && std::isfinite(b.ny2);
  }
  static double Norm(const double v[3]) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  }
  static double Angle(const double a[3], const double b[3]) {
    const double c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (Norm(a) * Norm(b));
    return std::acos(std::max(-1.0, std::min(1.0, c)));
  }
  static void RotationMatrix(const double q[4], double R[3][3]) {
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    const bool ok = n > 0;  // a zero quaternion is the identity, as in Rotation3d
    const double w = ok ? q[0] / n : 1.0, x = ok ? q[1] / n : 0.0, y = ok ? q[2] / n : 0.0,
                 z = ok ? q[3] / n : 0.0;
    R[0][0] = 1 - 2 * (y * y + z * z);
    R[0][1] = 2 * (x * y - w * z);
    R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);
    R[1][1] = 1 - 2 * (x * x + z * z);
    R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);
    R[2][1] = 2 * (y * z + w * x);
    R[2][2] = 1 - 2 * (x * x + y * y);
  }
  /// out = unit vector of R · d.
  static void RotateUnit(const double R[3][3], const double d[3], double out[3]) {
    for (int i = 0; i < 3; ++i) out[i] = R[i][0] * d[0] + R[i][1] * d[1] + R[i][2] * d[2];
    const double n = Norm(out);
    for (int i = 0; i < 3; ++i) out[i] /= n;
  }
  /// Intersects the ray p + s·u (u unit) with the horizontal plane z = h.
  static Range Plane(const double p[3], const double u[3], double h, double sigPhi) {
    if (std::abs(u[2]) < std::sin(kMinDepressionRad)) return {};
    const double s = (h - p[2]) / u[2];
    if (!(s > 0) || s > kMaxRangeM) return {};
    return {true, s, s * std::sqrt(std::max(0.0, 1.0 - u[2] * u[2])) / std::abs(u[2]) * sigPhi};
  }
  static void SetPosition(Result& out, const double p[3], const double u[3], const Range& r) {
    for (int i = 0; i < 3; ++i) out.position[i] = p[i] + r.range * u[i];
    out.rangeStd = r.sigma;
    out.distance = r.range;
  }
};

}  // namespace orion
