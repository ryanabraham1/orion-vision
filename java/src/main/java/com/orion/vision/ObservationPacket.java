package com.orion.vision;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * Decoder for the {@code orion.obs.v1} binary packet (see docs/NT_SCHEMA.md). Pure Java, no
 * WPILib dependency, so it can be unit tested anywhere.
 */
public final class ObservationPacket {
  public static final int VERSION = 1;
  public static final int HEADER_BYTES = 40;
  public static final int POSE_BYTES = 100;
  public static final int TAG_BYTES = 112;

  public static final int FLAG_TIME_SYNCED = 1;
  public static final int FLAG_POSE_VALID = 1 << 1;
  public static final int FLAG_MULTI_TAG = 1 << 2;
  public static final int FLAG_HEADING_CONSTRAINED = 1 << 3;
  public static final int FLAG_CALIBRATED = 1 << 4;
  /**
   * std_x / std_y / std_theta and the corr fields are the measurement covariance propagated from
   * the per-corner uncertainty (clear: distance heuristic, correlations 0).
   */
  public static final int FLAG_COVARIANCE = 1 << 5;

  public static final int TAG_FLAG_USED = 1;
  public static final int TAG_FLAG_IN_LAYOUT = 1 << 1;

  /** One tag as it appears on the wire. */
  public static final class Tag {
    public int id;
    public int hamming;
    public int flags;
    public float decisionMargin;
    /** x0,y0 … x3,y3 in raw image pixels. */
    public final float[] corners = new float[8];
    public float areaPx;
    public float ambiguity;
    /** Camera → tag, best solution: translation xyz then quaternion wxyz (WPILib convention). */
    public final float[] best = new float[7];
    public float bestReprojErrorPx;
    public final float[] alt = new float[7];
    public float altReprojErrorPx;
  }

  public int flags;
  public long frameSeq;
  public long captureTimeUs;
  public long latencyUs;
  public long exposureUs;
  public int imageWidth;
  public int imageHeight;
  public float fps;
  /**
   * Correlations of the robot pose errors x 32767 (x-y, x-theta, y-theta); 0 unless {@link
   * #covariance()}. These bytes were reserved (= 0) before 0.3, so old packets decode as 0.
   */
  public short corrXY;
  public short corrXTheta;
  public short corrYTheta;

  /** Field → robot: x, y, z, qw, qx, qy, qz. */
  public final double[] robotPose = new double[7];
  public float reprojErrorPx;
  public float ambiguity;
  public float avgTagDistanceM;
  public float tagAreaFraction;
  public float stdX;
  public float stdY;
  public float stdTheta;
  public float altX;
  public float altY;
  public float altYaw;
  public int numTagsUsed;

  public Tag[] tags = new Tag[0];

  /**
   * Decodes a packet.
   *
   * @return the decoded packet, or null if the payload is malformed or of an unknown version.
   */
  public static ObservationPacket decode(byte[] data) {
    if (data == null || data.length < HEADER_BYTES + POSE_BYTES) {
      return null;
    }
    ByteBuffer b = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
    if ((b.get() & 0xFF) != VERSION) {
      return null;
    }
    ObservationPacket p = new ObservationPacket();
    p.flags = b.get() & 0xFF;
    int numTags = b.getShort() & 0xFFFF;
    if (data.length != HEADER_BYTES + POSE_BYTES + TAG_BYTES * numTags) {
      return null;
    }
    p.frameSeq = b.getInt() & 0xFFFFFFFFL;
    p.captureTimeUs = b.getLong();
    p.latencyUs = b.getInt() & 0xFFFFFFFFL;
    p.exposureUs = b.getInt() & 0xFFFFFFFFL;
    p.imageWidth = b.getShort() & 0xFFFF;
    p.imageHeight = b.getShort() & 0xFFFF;
    p.fps = b.getFloat();
    p.corrXY = b.getShort();
    p.corrXTheta = b.getShort();
    p.corrYTheta = b.getShort();
    b.getShort();

    for (int i = 0; i < 7; i++) {
      p.robotPose[i] = b.getDouble();
    }
    p.reprojErrorPx = b.getFloat();
    p.ambiguity = b.getFloat();
    p.avgTagDistanceM = b.getFloat();
    p.tagAreaFraction = b.getFloat();
    p.stdX = b.getFloat();
    p.stdY = b.getFloat();
    p.stdTheta = b.getFloat();
    p.altX = b.getFloat();
    p.altY = b.getFloat();
    p.altYaw = b.getFloat();
    p.numTagsUsed = b.getShort() & 0xFFFF;
    b.getShort();

    p.tags = new Tag[numTags];
    for (int t = 0; t < numTags; t++) {
      Tag tag = new Tag();
      tag.id = b.getShort();
      tag.hamming = b.get() & 0xFF;
      tag.flags = b.get() & 0xFF;
      tag.decisionMargin = b.getFloat();
      for (int i = 0; i < 8; i++) {
        tag.corners[i] = b.getFloat();
      }
      tag.areaPx = b.getFloat();
      tag.ambiguity = b.getFloat();
      for (int i = 0; i < 7; i++) {
        tag.best[i] = b.getFloat();
      }
      tag.bestReprojErrorPx = b.getFloat();
      for (int i = 0; i < 7; i++) {
        tag.alt[i] = b.getFloat();
      }
      tag.altReprojErrorPx = b.getFloat();
      p.tags[t] = tag;
    }
    return p;
  }

  public boolean timeSynced() {
    return (flags & FLAG_TIME_SYNCED) != 0;
  }

  public boolean poseValid() {
    return (flags & FLAG_POSE_VALID) != 0;
  }

  public boolean multiTag() {
    return (flags & FLAG_MULTI_TAG) != 0;
  }

  public boolean headingConstrained() {
    return (flags & FLAG_HEADING_CONSTRAINED) != 0;
  }

  public boolean calibrated() {
    return (flags & FLAG_CALIBRATED) != 0;
  }

  public boolean covariance() {
    return (flags & FLAG_COVARIANCE) != 0;
  }
}
