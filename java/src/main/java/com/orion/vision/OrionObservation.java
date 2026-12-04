package com.orion.vision;

import edu.wpi.first.math.MatBuilder;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import java.util.List;

/**
 * Everything Orion measured from one camera frame.
 *
 * @param camera camera nickname
 * @param timestampSeconds capture time (middle of the exposure) in the robot's FPGA time base —
 *     pass this straight to {@code addVisionMeasurement}
 * @param frameSeq frame counter; gaps mean frames were dropped
 * @param latencySeconds capture-to-publish latency measured on the coprocessor
 * @param timeSynced whether the coprocessor clock was synchronised to the robot when captured
 * @param poseValid whether {@link #robotPose} is usable
 * @param multiTag pose solved from two or more tags
 * @param headingConstrained pose solved with the robot's gyro heading as a constraint
 * @param calibrated the camera has a calibration for the resolution in use
 * @param robotPose field-relative robot pose (WPILib blue-origin field frame), or null
 * @param altRobotPose2d the other single-tag solution projected to the floor, or null
 * @param reprojErrorPx RMS reprojection error of the pose
 * @param ambiguity 0 (certain) … 1 (two equally good solutions); 0 for multi-tag
 * @param avgTagDistanceMeters mean camera-to-tag distance of the tags used
 * @param tagAreaFraction fraction of the image covered by tags
 * @param stdDevs suggested measurement standard deviations (x m, y m, heading rad)
 * @param tags every tag seen in the frame, sorted by id
 * @param covarianceValid the std devs and correlations are a covariance propagated from the
 *     per-corner uncertainty of the detections (field frame), not the distance heuristic
 * @param corrXY correlation (-1..1) of the x and y errors; 0 unless covarianceValid
 * @param corrXTheta correlation of the x and heading errors; 0 unless covarianceValid
 * @param corrYTheta correlation of the y and heading errors; 0 unless covarianceValid
 */
public record OrionObservation(
    String camera,
    double timestampSeconds,
    long frameSeq,
    double latencySeconds,
    boolean timeSynced,
    boolean poseValid,
    boolean multiTag,
    boolean headingConstrained,
    boolean calibrated,
    Pose3d robotPose,
    Pose2d altRobotPose2d,
    double reprojErrorPx,
    double ambiguity,
    double avgTagDistanceMeters,
    double tagAreaFraction,
    Matrix<N3, N1> stdDevs,
    int tagsUsed,
    double fps,
    List<OrionTag> tags,
    boolean covarianceValid,
    double corrXY,
    double corrXTheta,
    double corrYTheta) {

  /**
   * Builds an observation from a decoded packet.
   *
   * @param ntTimestampUs the NetworkTables timestamp of the value (server time base). It is
   *     preferred over the timestamp inside the packet only if they disagree by a tiny amount;
   *     both are the capture time.
   */
  static OrionObservation from(String camera, ObservationPacket p, long ntTimestampUs) {
    long us = p.captureTimeUs != 0 ? p.captureTimeUs : ntTimestampUs;
    Pose3d pose = null;
    Pose2d alt = null;
    if (p.poseValid()) {
      double[] r = p.robotPose;
      pose =
          new Pose3d(
              new Translation3d(r[0], r[1], r[2]),
              new Rotation3d(new Quaternion(r[3], r[4], r[5], r[6])));
      if (!Float.isNaN(p.altX) && !Float.isNaN(p.altYaw)) {
        alt = new Pose2d(p.altX, p.altY, new Rotation2d(p.altYaw));
      }
    }
    OrionTag[] tags = new OrionTag[p.tags.length];
    for (int i = 0; i < tags.length; i++) {
      tags[i] = OrionTag.from(p.tags[i]);
    }
    return new OrionObservation(
        camera,
        us * 1e-6,
        p.frameSeq,
        p.latencyUs * 1e-6,
        p.timeSynced(),
        p.poseValid(),
        p.multiTag(),
        p.headingConstrained(),
        p.calibrated(),
        pose,
        alt,
        p.reprojErrorPx,
        p.ambiguity,
        p.avgTagDistanceM,
        p.tagAreaFraction,
        VecBuilder.fill(p.stdX, p.stdY, p.stdTheta),
        p.numTagsUsed,
        p.fps,
        List.of(tags),
        p.covariance(),
        p.covariance() ? corr(p.corrXY) : 0.0,
        p.covariance() ? corr(p.corrXTheta) : 0.0,
        p.covariance() ? corr(p.corrYTheta) : 0.0);
  }

  private static double corr(short v) {
    return Math.max(-1.0, Math.min(1.0, v / 32767.0));
  }

  /**
   * 3x3 covariance of the planar pose (x m, y m, heading rad) in the field frame, built from the
   * std devs and correlations: cov(a, b) = corr_ab * std_a * std_b. Diagonal (std devs squared)
   * when {@link #covarianceValid} is false.
   */
  public Matrix<N3, N3> covariance() {
    double sx = stdDevs.get(0, 0);
    double sy = stdDevs.get(1, 0);
    double st = stdDevs.get(2, 0);
    double cxy = covarianceValid ? corrXY : 0.0;
    double cxt = covarianceValid ? corrXTheta : 0.0;
    double cyt = covarianceValid ? corrYTheta : 0.0;
    double xy = cxy * sx * sy;
    double xt = cxt * sx * st;
    double yt = cyt * sy * st;
    return MatBuilder.fill(
        N3.instance, N3.instance, sx * sx, xy, xt, xy, sy * sy, yt, xt, yt, st * st);
  }

  /** The robot pose projected onto the floor, or null if there is no valid pose. */
  public Pose2d robotPose2d() {
    return robotPose == null ? null : robotPose.toPose2d();
  }

  public boolean hasTags() {
    return !tags.isEmpty();
  }
}
