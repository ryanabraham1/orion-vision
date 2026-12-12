package com.orion.vision;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * Decoder for the {@code orion.objects.v1} binary packet (see docs/NT_SCHEMA.md). Pure Java, no
 * WPILib dependency, so it can be unit tested anywhere.
 */
public final class ObjectsPacket {
  public static final int VERSION = 1;
  public static final int HEADER_BYTES = 72;
  public static final int OBJECT_BYTES = 72;

  public static final int FLAG_TIME_SYNCED = 1;
  public static final int FLAG_CALIBRATED = 1 << 1;

  public static final int OBJECT_FLAG_BEARING_VALID = 1;
  public static final int OBJECT_FLAG_POSITION_VALID = 1 << 1;
  public static final int OBJECT_FLAG_CLIPPED = 1 << 2;
  public static final int OBJECT_FLAG_GROUND = 1 << 3;
  public static final int OBJECT_FLAG_SIZE = 1 << 4;
  public static final int OBJECT_FLAG_FLOOR_CONTACT = 1 << 5;

  /**
   * One object as it appears on the wire. Fields that are not valid are NaN (n* without {@link
   * #OBJECT_FLAG_BEARING_VALID}; r* and rangeStdM without {@link #OBJECT_FLAG_POSITION_VALID}).
   */
  public static final class Detection {
    public int classId;
    public int flags;
    public long trackId;
    public float confidence;
    /** Bounding box, raw image pixels. */
    public float x1;
    public float y1;
    public float x2;
    public float y2;
    /** Box centre, undistorted normalized image coordinates. */
    public float ncx;
    public float ncy;
    /** x of the left-edge midpoint, y of the top-edge midpoint. */
    public float nx1;
    public float ny1;
    /** x of the right-edge midpoint, y of the bottom-edge midpoint. */
    public float nx2;
    public float ny2;
    /** Robot → object, metres. */
    public float rx;
    public float ry;
    public float rz;
    public float rangeStdM;
    public int ageFrames;
  }

  public int flags;
  public long frameSeq;
  public long captureTimeUs;
  public long latencyUs;
  public long inferenceUs;
  public int imageWidth;
  public int imageHeight;
  public float fps;
  /** (fx + fy) / 2; 0 when not calibrated. */
  public float focalPx;
  /** Robot → camera: x, y, z, qw, qx, qy, qz. */
  public final float[] robotToCamera = new float[7];
  public long modelHash;

  /** Sorted by confidence, highest first. */
  public Detection[] objects = new Detection[0];

  /**
   * Decodes a packet.
   *
   * @return the decoded packet, or null if the payload is malformed or of an unknown version.
   */
  public static ObjectsPacket decode(byte[] data) {
    if (data == null || data.length < HEADER_BYTES) {
      return null;
    }
    ByteBuffer b = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
    if ((b.get() & 0xFF) != VERSION) {
      return null;
    }
    ObjectsPacket p = new ObjectsPacket();
    p.flags = b.get() & 0xFF;
    int numObjects = b.getShort() & 0xFFFF;
    if (data.length != HEADER_BYTES + OBJECT_BYTES * numObjects) {
      return null;
    }
    p.frameSeq = b.getInt() & 0xFFFFFFFFL;
    p.captureTimeUs = b.getLong();
    p.latencyUs = b.getInt() & 0xFFFFFFFFL;
    p.inferenceUs = b.getInt() & 0xFFFFFFFFL;
    p.imageWidth = b.getShort() & 0xFFFF;
    p.imageHeight = b.getShort() & 0xFFFF;
    p.fps = b.getFloat();
    p.focalPx = b.getFloat();
    for (int i = 0; i < 7; i++) {
      p.robotToCamera[i] = b.getFloat();
    }
    p.modelHash = b.getInt() & 0xFFFFFFFFL;
    b.getInt();

    p.objects = new Detection[numObjects];
    for (int i = 0; i < numObjects; i++) {
      Detection o = new Detection();
      o.classId = b.getShort() & 0xFFFF;
      o.flags = b.get() & 0xFF;
      b.get();
      o.trackId = b.getInt() & 0xFFFFFFFFL;
      o.confidence = b.getFloat();
      o.x1 = b.getFloat();
      o.y1 = b.getFloat();
      o.x2 = b.getFloat();
      o.y2 = b.getFloat();
      o.ncx = b.getFloat();
      o.ncy = b.getFloat();
      o.nx1 = b.getFloat();
      o.ny1 = b.getFloat();
      o.nx2 = b.getFloat();
      o.ny2 = b.getFloat();
      o.rx = b.getFloat();
      o.ry = b.getFloat();
      o.rz = b.getFloat();
      o.rangeStdM = b.getFloat();
      o.ageFrames = b.getShort() & 0xFFFF;
      b.getShort();
      p.objects[i] = o;
    }
    return p;
  }

  public boolean timeSynced() {
    return (flags & FLAG_TIME_SYNCED) != 0;
  }

  public boolean calibrated() {
    return (flags & FLAG_CALIBRATED) != 0;
  }
}
