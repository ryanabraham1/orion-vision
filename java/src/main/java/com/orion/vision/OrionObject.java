package com.orion.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.List;
import java.util.Optional;

/**
 * One object found by the neural-network detector (docs/OBJECT_DETECTION.md).
 *
 * @param classId index into the model's labels
 * @param label label of the class, or {@code "class N"} while the label list is unknown
 * @param confidence 0..1
 * @param trackId stable while the camera that sent it keeps tracking the object; never 0. Not
 *     shared between cameras: use {@link OrionObjectTracker} for that
 * @param ageFrames results the camera's track has been seen in
 * @param x1 bounding box, raw image pixels ({@code x1 < x2}, {@code y1 < y2})
 * @param flags {@code ObjectsPacket.OBJECT_FLAG_*}; use the accessors
 * @param ncx box centre and edge midpoints in undistorted normalized image coordinates (see
 *     docs/NT_SCHEMA.md); NaN unless {@link #bearingValid()}
 * @param robotToObject object centre in the robot frame (origin on the floor at the robot centre,
 *     x forward, y left, z up), as solved by the coprocessor. NaN unless {@link #positionValid()}
 * @param rangeStdMeters 1-sigma uncertainty of the camera → object distance; NaN unless {@link
 *     #positionValid()}
 * @param camera the camera of the frame (focal length, image size, mounting): the inputs {@link
 *     #solve} needs
 */
public record OrionObject(
    int classId,
    String label,
    double confidence,
    long trackId,
    int ageFrames,
    double x1,
    double y1,
    double x2,
    double y2,
    int flags,
    double ncx,
    double ncy,
    double nx1,
    double ny1,
    double nx2,
    double ny2,
    Translation3d robotToObject,
    double rangeStdMeters,
    OrionObjectSolver.Camera camera) {

  /** Builds an object from its wire form. {@code classes} may be empty. */
  public static OrionObject from(
      ObjectsPacket.Detection p, OrionObjectSolver.Camera camera, List<String> classes) {
    String label =
        p.classId < classes.size() && !classes.get(p.classId).isEmpty()
            ? classes.get(p.classId)
            : "class " + p.classId;
    return new OrionObject(
        p.classId,
        label,
        p.confidence,
        p.trackId,
        p.ageFrames,
        p.x1,
        p.y1,
        p.x2,
        p.y2,
        p.flags,
        p.ncx,
        p.ncy,
        p.nx1,
        p.ny1,
        p.nx2,
        p.ny2,
        new Translation3d(p.rx, p.ry, p.rz),
        p.rangeStdM,
        camera);
  }

  /** The yaw, elevation and angular sizes are valid (the camera is calibrated). */
  public boolean bearingValid() {
    return (flags & ObjectsPacket.OBJECT_FLAG_BEARING_VALID) != 0;
  }

  /** {@link #robotToObject}, {@link #rangeStdMeters} and {@link #distanceMeters()} are valid. */
  public boolean positionValid() {
    return (flags & ObjectsPacket.OBJECT_FLAG_POSITION_VALID) != 0;
  }

  /** The box touches the image border: the object is partly out of view. */
  public boolean clipped() {
    return (flags & ObjectsPacket.OBJECT_FLAG_CLIPPED) != 0;
  }

  /** The ground-plane solve contributed to the position. */
  public boolean usedGroundPlane() {
    return (flags & ObjectsPacket.OBJECT_FLAG_GROUND) != 0;
  }

  /** The known-size solve contributed to the position. */
  public boolean usedSize() {
    return (flags & ObjectsPacket.OBJECT_FLAG_SIZE) != 0;
  }

  /**
   * No geometry is known for the class: the position is the point on the floor under the bottom
   * edge of the box, not the object's centre.
   */
  public boolean floorContact() {
    return (flags & ObjectsPacket.OBJECT_FLAG_FLOOR_CONTACT) != 0;
  }

  /** Box centre in raw image pixels. */
  public Translation2d center() {
    return new Translation2d((x1 + x2) / 2.0, (y1 + y2) / 2.0);
  }

  /** Box area in pixels. */
  public double areaPx() {
    return (x2 - x1) * (y2 - y1);
  }

  /**
   * Horizontal bearing of the box centre in the camera frame: positive = left (counter-clockwise,
   * like every WPILib angle). NaN unless {@link #bearingValid()}.
   */
  public double yawRadians() {
    return bearingValid() ? OrionObjectSolver.yaw(ncx) : Double.NaN;
  }

  /**
   * Elevation of the box centre in the camera frame: positive = up. NaN unless {@link
   * #bearingValid()}.
   */
  public double elevationRadians() {
    return bearingValid() ? OrionObjectSolver.elevation(ncx, ncy) : Double.NaN;
  }

  /** Angle the box spans left to right. NaN unless {@link #bearingValid()}. */
  public double angularWidthRadians() {
    return bearingValid() ? OrionObjectSolver.angularWidth(solverBox()) : Double.NaN;
  }

  /** Angle the box spans top to bottom. NaN unless {@link #bearingValid()}. */
  public double angularHeightRadians() {
    return bearingValid() ? OrionObjectSolver.angularHeight(solverBox()) : Double.NaN;
  }

  /** Straight-line camera → object distance in metres. NaN unless {@link #positionValid()}. */
  public double distanceMeters() {
    double dx = robotToObject.getX() - camera.tx();
    double dy = robotToObject.getY() - camera.ty();
    double dz = robotToObject.getZ() - camera.tz();
    return Math.sqrt(dx * dx + dy * dy + dz * dz);
  }

  /**
   * Position on the field (WPILib blue-origin frame). {@code robotPoseAtCapture} must be the robot
   * pose at the frame's timestamp ({@code poseEstimator.sampleAt(frame.timestampSeconds())}), not
   * the current one. NaN unless {@link #positionValid()}.
   */
  public Translation3d fieldPosition(Pose2d robotPoseAtCapture) {
    return toField(robotToObject, robotPoseAtCapture);
  }

  /** The same with a 3D robot pose. */
  public Translation3d fieldPosition(Pose3d robotPoseAtCapture) {
    return robotPoseAtCapture
        .getTranslation()
        .plus(robotToObject.rotateBy(robotPoseAtCapture.getRotation()));
  }

  /**
   * Redoes the 3D solve with your own class geometry (docs/OBJECT_DETECTION.md, "3D position").
   *
   * @return the position, or empty when none can be solved (no calibration, ray too flat, out of
   *     range, …)
   */
  public Optional<ObjectSolution> solve(ObjectGeometry geometry, SolveMode mode) {
    return OrionObjectSolver.solve(solverBox(), camera, geometry, mode).toSolution();
  }

  /** {@link #solve(ObjectGeometry, SolveMode)} with {@link SolveMode#AUTO}. */
  public Optional<ObjectSolution> solve(ObjectGeometry geometry) {
    return solve(geometry, SolveMode.AUTO);
  }

  /**
   * The same with another robot → camera transform (a camera on a mechanism, a corrected
   * mounting).
   */
  public Optional<ObjectSolution> solve(
      ObjectGeometry geometry, SolveMode mode, Transform3d robotToCamera) {
    return OrionObjectSolver.solve(solverBox(), camera.with(robotToCamera), geometry, mode)
        .toSolution();
  }

  /** The solver's view of the bounding box. */
  public OrionObjectSolver.Box solverBox() {
    return new OrionObjectSolver.Box(x1, y1, x2, y2, ncx, ncy, nx1, ny1, nx2, ny2);
  }

  /**
   * field = robotPose ∘ position: {@code x_f = X + cos θ · rx − sin θ · ry}, {@code y_f = Y + sin
   * θ · rx + cos θ · ry}, {@code z_f = rz}.
   */
  public static Translation3d toField(Translation3d robotRelative, Pose2d robotPose) {
    double c = robotPose.getRotation().getCos();
    double s = robotPose.getRotation().getSin();
    double rx = robotRelative.getX();
    double ry = robotRelative.getY();
    return new Translation3d(
        robotPose.getX() + c * rx - s * ry, robotPose.getY() + s * rx + c * ry, robotRelative.getZ());
  }
}
