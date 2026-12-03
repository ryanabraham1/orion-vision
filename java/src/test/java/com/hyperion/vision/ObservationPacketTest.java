package com.hyperion.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

class ObservationPacketTest {
  /** Builds a packet field by field exactly as docs/NT_SCHEMA.md lays it out. */
  static byte[] build(int numTags, int flags) {
    ByteBuffer b =
        ByteBuffer.allocate(40 + 100 + 112 * numTags).order(ByteOrder.LITTLE_ENDIAN);
    b.put((byte) 1).put((byte) flags).putShort((short) numTags);
    b.putInt(0xF0000001); // frame_seq > 2^31 to check unsigned handling
    b.putLong(123_456_789_012L);
    b.putInt(9_500).putInt(800);
    b.putShort((short) 1600).putShort((short) 1304);
    b.putFloat(59.94f).putInt(0).putInt(0);
    assertEquals(40, b.position());

    b.putDouble(1.5).putDouble(2.5).putDouble(0.01);
    b.putDouble(Math.cos(0.25)).putDouble(0).putDouble(0).putDouble(Math.sin(0.25)); // yaw 0.5
    b.putFloat(0.31f).putFloat(0.05f).putFloat(3.2f).putFloat(0.012f);
    b.putFloat(0.02f).putFloat(0.03f).putFloat(0.04f);
    b.putFloat(1.6f).putFloat(2.4f).putFloat(0.6f);
    b.putShort((short) numTags).putShort((short) 0);
    assertEquals(140, b.position());

    for (int t = 0; t < numTags; t++) {
      int start = b.position();
      b.putShort((short) (7 + t)).put((byte) 1).put((byte) 3);
      b.putFloat(88.5f);
      for (int i = 0; i < 8; i++) {
        b.putFloat(100f + i + t);
      }
      b.putFloat(4200f).putFloat(0.1f);
      b.putFloat(2f).putFloat(-0.5f).putFloat(0.25f);
      b.putFloat(1f).putFloat(0f).putFloat(0f).putFloat(0f);
      b.putFloat(0.2f);
      b.putFloat(2.1f).putFloat(-0.4f).putFloat(0.3f);
      b.putFloat(0f).putFloat(0f).putFloat(0f).putFloat(1f);
      b.putFloat(1.9f);
      assertEquals(112, b.position() - start);
    }
    return b.array();
  }

  @Test
  void decodesEveryField() {
    int flags =
        ObservationPacket.FLAG_TIME_SYNCED
            | ObservationPacket.FLAG_POSE_VALID
            | ObservationPacket.FLAG_MULTI_TAG
            | ObservationPacket.FLAG_CALIBRATED;
    ObservationPacket p = ObservationPacket.decode(build(2, flags));
    assertNotNull(p);
    assertTrue(p.timeSynced());
    assertTrue(p.poseValid());
    assertTrue(p.multiTag());
    assertTrue(p.calibrated());
    assertFalse(p.headingConstrained());
    assertEquals(0xF0000001L, p.frameSeq);
    assertEquals(123_456_789_012L, p.captureTimeUs);
    assertEquals(9_500, p.latencyUs);
    assertEquals(800, p.exposureUs);
    assertEquals(1600, p.imageWidth);
    assertEquals(1304, p.imageHeight);
    assertEquals(59.94f, p.fps);
    assertEquals(1.5, p.robotPose[0]);
    assertEquals(2.5, p.robotPose[1]);
    assertEquals(Math.sin(0.25), p.robotPose[6]);
    assertEquals(0.31f, p.reprojErrorPx);
    assertEquals(0.04f, p.stdTheta);
    assertEquals(0.6f, p.altYaw);
    assertEquals(2, p.numTagsUsed);
    assertEquals(2, p.tags.length);
    assertEquals(8, p.tags[1].id);
    assertEquals(1, p.tags[1].hamming);
    assertEquals(3, p.tags[1].flags);
    assertEquals(88.5f, p.tags[1].decisionMargin);
    assertEquals(108f, p.tags[1].corners[7]);
    assertEquals(4200f, p.tags[0].areaPx);
    assertEquals(-0.5f, p.tags[0].best[1]);
    assertEquals(1f, p.tags[0].best[3]);
    assertEquals(0.2f, p.tags[0].bestReprojErrorPx);
    assertEquals(1f, p.tags[0].alt[6]);
    assertEquals(1.9f, p.tags[0].altReprojErrorPx);
  }

  @Test
  void rejectsMalformedPayloads() {
    assertNull(ObservationPacket.decode(null));
    assertNull(ObservationPacket.decode(new byte[10]));
    byte[] ok = build(1, 0);
    byte[] truncated = java.util.Arrays.copyOf(ok, ok.length - 1);
    assertNull(ObservationPacket.decode(truncated));
    byte[] wrongVersion = ok.clone();
    wrongVersion[0] = 2;
    assertNull(ObservationPacket.decode(wrongVersion));
    assertNotNull(ObservationPacket.decode(build(0, 0)));
  }

  @Test
  void convertsToWpilibTypes() {
    int flags = ObservationPacket.FLAG_TIME_SYNCED | ObservationPacket.FLAG_POSE_VALID;
    ObservationPacket p = ObservationPacket.decode(build(1, flags));
    HyperionObservation o = HyperionObservation.from("front", p, 5);
    assertEquals(123456.789012, o.timestampSeconds(), 1e-9);
    assertEquals(0.0095, o.latencySeconds(), 1e-9);
    assertEquals(1.5, o.robotPose().getX(), 1e-12);
    assertEquals(0.5, o.robotPose().getRotation().getZ(), 1e-9);
    assertEquals(0.5, o.robotPose2d().getRotation().getRadians(), 1e-9);
    assertEquals(0.6, o.altRobotPose2d().getRotation().getRadians(), 1e-6);
    assertEquals(0.03, o.stdDevs().get(1, 0), 1e-6);
    HyperionTag tag = o.tags().get(0);
    assertEquals(7, tag.id());
    assertTrue(tag.usedInPose());
    assertTrue(tag.inFieldLayout());
    assertEquals(2.0, tag.cameraToTag().getX(), 1e-6);
    assertEquals(Math.sqrt(4 + 0.25 + 0.0625), tag.distanceMeters(), 1e-6);
    assertEquals(107.0, tag.corners()[3].getY(), 1e-6);

    HyperionObservation none =
        HyperionObservation.from("front", ObservationPacket.decode(build(0, 0)), 5);
    assertNull(none.robotPose());
    assertNull(none.robotPose2d());
    assertFalse(none.hasTags());
  }
}
