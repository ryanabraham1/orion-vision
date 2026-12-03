package com.hyperion.vision;

import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;

/** One AprilTag seen in a frame. */
public record HyperionTag(
    int id,
    int hamming,
    double decisionMargin,
    Translation2d[] corners,
    double areaPx,
    double ambiguity,
    boolean usedInPose,
    boolean inFieldLayout,
    Transform3d cameraToTag,
    double reprojErrorPx,
    Transform3d altCameraToTag,
    double altReprojErrorPx) {

  static HyperionTag from(ObservationPacket.Tag t) {
    Translation2d[] corners = new Translation2d[4];
    for (int i = 0; i < 4; i++) {
      corners[i] = new Translation2d(t.corners[2 * i], t.corners[2 * i + 1]);
    }
    return new HyperionTag(
        t.id,
        t.hamming,
        t.decisionMargin,
        corners,
        t.areaPx,
        t.ambiguity,
        (t.flags & ObservationPacket.TAG_FLAG_USED) != 0,
        (t.flags & ObservationPacket.TAG_FLAG_IN_LAYOUT) != 0,
        transform(t.best),
        t.bestReprojErrorPx,
        transform(t.alt),
        t.altReprojErrorPx);
  }

  private static Transform3d transform(float[] v) {
    if (Float.isNaN(v[0]) || Float.isNaN(v[3])) {
      return null;
    }
    return new Transform3d(
        new Translation3d(v[0], v[1], v[2]),
        new Rotation3d(new Quaternion(v[3], v[4], v[5], v[6])));
  }

  /** Straight-line distance from the camera to the tag centre in metres (NaN if unknown). */
  public double distanceMeters() {
    return cameraToTag == null ? Double.NaN : cameraToTag.getTranslation().getNorm();
  }
}
