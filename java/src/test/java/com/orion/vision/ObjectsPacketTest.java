package com.orion.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import org.junit.jupiter.api.Test;

/** The {@code orion.objects.v1} decoder and the 3D solve, against docs/testdata. */
class ObjectsPacketTest {
  static final double DEG = Math.PI / 180.0;

  /** docs/testdata/objects_v1_golden.json, found from the repository root. */
  static JsonNode golden() {
    Path dir = Path.of("").toAbsolutePath();
    while (dir != null) {
      Path file = dir.resolve("docs/testdata/objects_v1_golden.json");
      if (Files.isRegularFile(file)) {
        try {
          return new ObjectMapper().readTree(file.toFile());
        } catch (IOException e) {
          throw new AssertionError(e);
        }
      }
      dir = dir.getParent();
    }
    throw new AssertionError("docs/testdata/objects_v1_golden.json not found");
  }

  static byte[] fromHex(String hex) {
    byte[] out = new byte[hex.length() / 2];
    for (int i = 0; i < out.length; i++) {
      out[i] = (byte) Integer.parseInt(hex.substring(2 * i, 2 * i + 2), 16);
    }
    return out;
  }

  static OptionalDouble opt(JsonNode v) {
    return v.isNull() ? OptionalDouble.empty() : OptionalDouble.of(v.doubleValue());
  }

  /** value == expected within tol, where a JSON null means "not valid" (NaN). */
  static void assertMatches(JsonNode expected, double value, double tol, String what) {
    if (expected.isNull()) {
      assertTrue(Double.isNaN(value), what);
    } else {
      assertEquals(expected.doubleValue(), value, tol, what);
    }
  }

  static boolean bit(int flags, int mask) {
    return (flags & mask) != 0;
  }

  /**
   * Every case of the golden file: the packet decodes to the stated header and objects, and a
   * re-solve with the case's geometry and mode reproduces the reference implementation.
   */
  @Test
  void goldenVectors() {
    JsonNode golden = golden();
    int cases = 0;
    int objects = 0;
    int positions = 0;
    for (JsonNode c : golden.get("cases")) {
      cases++;
      String name = c.get("name").asText();
      ObjectsPacket p = ObjectsPacket.decode(fromHex(c.get("packetHex").asText()));
      assertNotNull(p, name);
      JsonNode h = c.get("header");
      assertEquals(h.get("flags").asInt(), p.flags, name);
      assertEquals(h.get("frameSeq").asLong(), p.frameSeq, name);
      assertEquals(h.get("captureTimeUs").asLong(), p.captureTimeUs, name);
      assertEquals(h.get("latencyUs").asLong(), p.latencyUs, name);
      assertEquals(h.get("inferenceUs").asLong(), p.inferenceUs, name);
      assertEquals(h.get("imageWidth").asInt(), p.imageWidth, name);
      assertEquals(h.get("imageHeight").asInt(), p.imageHeight, name);
      assertEquals((float) h.get("fps").doubleValue(), p.fps, name);
      assertEquals((float) h.get("focalPx").doubleValue(), p.focalPx, name);
      for (int i = 0; i < 7; i++) {
        assertEquals((float) h.get("r2c").get(i).doubleValue(), p.robotToCamera[i], name);
      }
      assertEquals(h.get("modelHash").asLong(), p.modelHash, name);
      assertEquals(c.get("objects").size(), p.objects.length, name);

      OrionObjectFrame frame = OrionObjectFrame.from("intake", p, 5, List.of("fuel"));
      assertEquals("intake", frame.camera());
      assertEquals(h.get("captureTimeUs").asLong() * 1e-6, frame.timestampSeconds(), 1e-9);
      assertEquals(0.03125, frame.latencySeconds(), 1e-12);
      assertEquals(0.0184, frame.inferenceSeconds(), 1e-12);
      assertEquals(h.get("frameSeq").asLong(), frame.frameSeq());
      assertEquals(h.get("modelHash").asLong(), frame.modelHash());
      assertTrue(frame.timeSynced());
      assertEquals(!name.equals("not_calibrated"), frame.calibrated(), name);
      assertEquals(1600, frame.imageWidth());
      assertEquals(1304, frame.imageHeight());
      assertEquals(58.5, frame.fps(), 1e-6);
      assertEquals(h.get("focalPx").doubleValue(), frame.focalPx(), 1e-6);
      assertEquals(h.get("r2c").get(0).doubleValue(), frame.robotToCamera().getX(), 1e-9);
      assertEquals(h.get("r2c").get(2).doubleValue(), frame.robotToCamera().getZ(), 1e-9);
      assertEquals(
          h.get("r2c").get(3).doubleValue(),
          frame.robotToCamera().getRotation().getQuaternion().getW(),
          1e-6);
      assertEquals(
          h.get("r2c").get(6).doubleValue(),
          frame.robotToCamera().getRotation().getQuaternion().getZ(),
          1e-6);
      assertEquals(!frame.objects().isEmpty(), frame.hasObjects());
      assertEquals(frame.objects().isEmpty(), frame.best().isEmpty());

      SolveMode mode = SolveMode.valueOf(c.get("solve").asText().toUpperCase());
      for (int i = 0; i < frame.objects().size(); i++) {
        objects++;
        String what = name + " object " + i;
        JsonNode e = c.get("objects").get(i);
        ObjectsPacket.Detection po = p.objects[i];
        OrionObject o = frame.objects().get(i);
        // Per-object fields.
        assertEquals(e.get("classId").asInt(), o.classId(), what);
        assertEquals("fuel", o.label(), what);
        assertEquals(e.get("trackId").asLong(), o.trackId(), what);
        assertEquals(e.get("ageFrames").asInt(), o.ageFrames(), what);
        assertEquals((float) e.get("confidence").doubleValue(), po.confidence, what);
        assertEquals(e.get("confidence").doubleValue(), o.confidence(), 1e-9, what);
        assertEquals((float) e.get("box").get(0).doubleValue(), po.x1, what);
        assertEquals((float) e.get("box").get(1).doubleValue(), po.y1, what);
        assertEquals((float) e.get("box").get(2).doubleValue(), po.x2, what);
        assertEquals((float) e.get("box").get(3).doubleValue(), po.y2, what);
        assertEquals(
            (e.get("box").get(0).doubleValue() + e.get("box").get(2).doubleValue()) / 2,
            o.center().getX(),
            1e-9,
            what);
        assertEquals((o.x2() - o.x1()) * (o.y2() - o.y1()), o.areaPx(), 1e-9, what);
        // Fields that are not valid are NaN on the wire, and stay NaN.
        int flags = e.get("flags").asInt();
        boolean bearing = bit(flags, ObjectsPacket.OBJECT_FLAG_BEARING_VALID);
        boolean position = bit(flags, ObjectsPacket.OBJECT_FLAG_POSITION_VALID);
        assertEquals(flags, po.flags, what); // what oriond published == the reference re-solve
        assertEquals(!bearing, Float.isNaN(po.ncx), what);
        assertEquals(!bearing, Float.isNaN(po.ny2), what);
        assertEquals(!position, Float.isNaN(po.rx), what);
        assertEquals(!position, Float.isNaN(po.rangeStdM), what);
        assertEquals(bearing, o.bearingValid(), what);
        assertEquals(position, o.positionValid(), what);
        assertEquals(bit(flags, ObjectsPacket.OBJECT_FLAG_CLIPPED), o.clipped(), what);
        assertEquals(bit(flags, ObjectsPacket.OBJECT_FLAG_GROUND), o.usedGroundPlane(), what);
        assertEquals(bit(flags, ObjectsPacket.OBJECT_FLAG_SIZE), o.usedSize(), what);
        assertEquals(bit(flags, ObjectsPacket.OBJECT_FLAG_FLOOR_CONTACT), o.floorContact(), what);
        // The published values (float32, solved by "oriond" from the exact inputs).
        assertMatches(e.get("yawRad"), o.yawRadians(), 1e-6, what);
        assertMatches(e.get("elevationRad"), o.elevationRadians(), 1e-6, what);
        assertEquals(!bearing, Double.isNaN(o.angularWidthRadians()), what);
        assertEquals(!bearing, Double.isNaN(o.angularHeightRadians()), what);
        if (position) {
          positions++;
          assertEquals(e.get("robot").get(0).doubleValue(), o.robotToObject().getX(), 1e-3, what);
          assertEquals(e.get("robot").get(1).doubleValue(), o.robotToObject().getY(), 1e-3, what);
          assertEquals(e.get("robot").get(2).doubleValue(), o.robotToObject().getZ(), 1e-3, what);
          assertEquals(e.get("rangeStdM").doubleValue(), o.rangeStdMeters(), 1e-3, what);
          assertEquals(e.get("distanceM").doubleValue(), o.distanceMeters(), 1e-3, what);
        } else {
          assertTrue(Double.isNaN(o.robotToObject().getX()), what);
          assertTrue(Double.isNaN(o.rangeStdMeters()), what);
          assertTrue(Double.isNaN(o.distanceMeters()), what);
        }

        // Re-solve from the packet with the case's geometry and mode.
        JsonNode gj = e.get("geometry");
        ObjectGeometry g =
            new ObjectGeometry(
                opt(gj.get("widthM")), opt(gj.get("heightM")), opt(gj.get("centerHeightM")));
        OrionObjectSolver.Result r = OrionObjectSolver.solve(o.solverBox(), o.camera(), g, mode);
        assertEquals(flags, r.flags(), what);
        assertMatches(e.get("yawRad"), r.yawRadians(), 1e-4, what);
        assertMatches(e.get("elevationRad"), r.elevationRadians(), 1e-4, what);
        boolean hasPosition = !e.get("robot").isNull();
        assertEquals(hasPosition, r.positionValid(), what);
        if (hasPosition) {
          assertEquals(e.get("robot").get(0).doubleValue(), r.x(), 1e-4, what);
          assertEquals(e.get("robot").get(1).doubleValue(), r.y(), 1e-4, what);
          assertEquals(e.get("robot").get(2).doubleValue(), r.z(), 1e-4, what);
        } else {
          assertTrue(Double.isNaN(r.x()) && Double.isNaN(r.y()) && Double.isNaN(r.z()), what);
        }
        assertMatches(e.get("rangeStdM"), r.rangeStdMeters(), 1e-4, what);
        assertMatches(e.get("distanceM"), r.distanceMeters(), 1e-4, what);
        // The same through the object.
        Optional<ObjectSolution> s = o.solve(g, mode);
        assertEquals(hasPosition, s.isPresent(), what);
        if (hasPosition) {
          ObjectSolution sol = s.get();
          assertEquals(e.get("robot").get(0).doubleValue(), sol.robotToObject().getX(), 1e-4, what);
          assertEquals(e.get("robot").get(1).doubleValue(), sol.robotToObject().getY(), 1e-4, what);
          assertEquals(e.get("robot").get(2).doubleValue(), sol.robotToObject().getZ(), 1e-4, what);
          assertEquals(e.get("rangeStdM").doubleValue(), sol.rangeStdMeters(), 1e-4, what);
          assertEquals(e.get("distanceM").doubleValue(), sol.distanceMeters(), 1e-4, what);
          assertEquals(bit(flags, ObjectsPacket.OBJECT_FLAG_GROUND), sol.usedGroundPlane(), what);
          assertEquals(bit(flags, ObjectsPacket.OBJECT_FLAG_SIZE), sol.usedSize(), what);
          assertEquals(
              bit(flags, ObjectsPacket.OBJECT_FLAG_FLOOR_CONTACT), sol.floorContact(), what);
          // The frame's Transform3d (quaternion normalized by WPILib) gives the same answer.
          Optional<ObjectSolution> s2 = o.solve(g, mode, frame.robotToCamera());
          assertTrue(s2.isPresent(), what);
          assertEquals(
              0.0, s2.get().robotToObject().getDistance(sol.robotToObject()), 1e-6, what);
          if (mode == SolveMode.AUTO) {
            assertEquals(sol, o.solve(g).get(), what);
          }
        }
        // SolveMode.OFF never gives a position.
        assertTrue(o.solve(g, SolveMode.OFF).isEmpty(), what);
      }
    }
    assertEquals(9, cases);
    assertEquals(12, objects);
    assertTrue(positions >= 9);
  }

  /** fieldTransform of the golden file: field = robotPose ∘ position. */
  @Test
  void fieldPosition() {
    JsonNode ft = golden().get("fieldTransform");
    Pose2d pose =
        new Pose2d(
            ft.get("robotPose").get(0).doubleValue(),
            ft.get("robotPose").get(1).doubleValue(),
            Rotation2d.fromDegrees(ft.get("robotPose").get(2).doubleValue()));
    Translation3d robot =
        new Translation3d(
            ft.get("robot").get(0).doubleValue(),
            ft.get("robot").get(1).doubleValue(),
            ft.get("robot").get(2).doubleValue());
    OrionObject o = object(ObjectsPacket.OBJECT_FLAG_POSITION_VALID, robot);
    Translation3d f2 = o.fieldPosition(pose);
    Translation3d f3 = o.fieldPosition(new Pose3d(pose));
    for (Translation3d f : List.of(f2, f3)) {
      assertEquals(ft.get("field").get(0).doubleValue(), f.getX(), 1e-9);
      assertEquals(ft.get("field").get(1).doubleValue(), f.getY(), 1e-9);
      assertEquals(ft.get("field").get(2).doubleValue(), f.getZ(), 1e-9);
    }
    // The first object of the frame has no position.
    OrionObjectFrame frame =
        new OrionObjectFrame(
            "intake", 12.5, 1, 0, 0, true, true, 1600, 1304, 60, 1150, new Transform3d(), 1,
            List.of(object(0, new Translation3d(Double.NaN, Double.NaN, Double.NaN)), o));
    assertEquals(1, frame.fieldPositions(pose).size());
    double[] asked = {0};
    List<Translation3d> viaLookup =
        frame.fieldPositions(
            t -> {
              asked[0] = t;
              return Optional.of(pose);
            });
    assertEquals(12.5, asked[0]);
    assertEquals(1, viaLookup.size());
    assertEquals(ft.get("field").get(0).doubleValue(), viaLookup.get(0).getX(), 1e-9);
    assertTrue(frame.fieldPositions(t -> Optional.empty()).isEmpty());
  }

  static OrionObject object(int flags, Translation3d robotToObject) {
    return new OrionObject(
        0, "fuel", 0.9, 1, 1, 0, 0, 0, 0, flags, 0, 0, 0, 0, 0, 0, robotToObject, 0.05,
        OrionObjectSolver.Camera.of(1150, 1600, 1304, new Transform3d()));
  }

  /** Builds an objects packet field by field exactly as docs/NT_SCHEMA.md lays it out. */
  static byte[] build(int numObjects, int flags, int seq, long captureUs) {
    ByteBuffer b = ByteBuffer.allocate(72 + 72 * numObjects).order(ByteOrder.LITTLE_ENDIAN);
    b.put((byte) 1).put((byte) flags).putShort((short) numObjects);
    b.putInt(seq).putLong(captureUs);
    b.putInt((int) 4_000_000_000L).putInt((int) 3_000_000_000L); // > 2^31: unsigned handling
    b.putShort((short) 65535).putShort((short) 40000);
    b.putFloat(29.5f).putFloat(900f);
    b.putFloat(0.25f).putFloat(-0.125f).putFloat(0.75f);
    b.putFloat(1f).putFloat(0f).putFloat(0f).putFloat(0f);
    b.putInt(0xDEADBEEF).putInt(0);
    assertEquals(72, b.position());
    for (int i = 0; i < numObjects; i++) {
      int start = b.position();
      boolean valid = i % 2 == 0;
      b.putShort((short) (i == 0 ? 65535 : i)).put((byte) (valid ? 0x1B : 0x04)).put((byte) 0);
      b.putInt(0xF0000000 + i).putFloat(0.5f);
      b.putFloat(10f).putFloat(20f).putFloat(110f).putFloat(220f);
      for (float n : new float[] {0.1f, -0.2f, 0.05f, -0.3f, 0.15f, -0.1f}) {
        b.putFloat(valid ? n : Float.NaN);
      }
      b.putFloat(valid ? 2f : Float.NaN);
      b.putFloat(valid ? -0.5f : Float.NaN);
      b.putFloat(valid ? 0.25f : Float.NaN);
      b.putFloat(valid ? 0.125f : Float.NaN);
      b.putShort((short) 65535).putShort((short) 0);
      assertEquals(72, b.position() - start);
    }
    return b.array();
  }

  @Test
  void decodesEveryField() {
    int flags = ObjectsPacket.FLAG_TIME_SYNCED | ObjectsPacket.FLAG_CALIBRATED;
    ObjectsPacket p = ObjectsPacket.decode(build(3, flags, 0xF0000001, -5));
    assertNotNull(p);
    assertTrue(p.timeSynced());
    assertTrue(p.calibrated());
    assertEquals(0xF0000001L, p.frameSeq);
    assertEquals(-5, p.captureTimeUs);
    assertEquals(4_000_000_000L, p.latencyUs);
    assertEquals(3_000_000_000L, p.inferenceUs);
    assertEquals(65535, p.imageWidth);
    assertEquals(40000, p.imageHeight);
    assertEquals(29.5f, p.fps);
    assertEquals(900f, p.focalPx);
    assertEquals(0.25f, p.robotToCamera[0]);
    assertEquals(-0.125f, p.robotToCamera[1]);
    assertEquals(1f, p.robotToCamera[3]);
    assertEquals(0xDEADBEEFL, p.modelHash);
    assertEquals(3, p.objects.length);
    assertEquals(65535, p.objects[0].classId);
    assertEquals(1, p.objects[1].classId);
    assertEquals(0x1B, p.objects[0].flags);
    assertEquals(0x04, p.objects[1].flags);
    assertEquals(0xF0000002L, p.objects[2].trackId);
    assertEquals(65535, p.objects[2].ageFrames);
    assertEquals(10f, p.objects[0].x1);
    assertEquals(220f, p.objects[0].y2);
    assertEquals(0.1f, p.objects[0].ncx);
    assertEquals(-0.1f, p.objects[0].ny2);
    assertEquals(2f, p.objects[0].rx);
    assertEquals(0.25f, p.objects[0].rz);
    assertEquals(0.125f, p.objects[0].rangeStdM);
    assertTrue(Float.isNaN(p.objects[1].ncx));
    assertTrue(Float.isNaN(p.objects[1].rx));
    assertTrue(Float.isNaN(p.objects[1].rangeStdM));

    // Labels: from the class list when it covers the id, "class N" otherwise.
    OrionObjectFrame f = OrionObjectFrame.from("intake", p, 0, List.of("fuel", "note"));
    assertEquals("class 65535", f.objects().get(0).label());
    assertEquals("note", f.objects().get(1).label());
    assertEquals("class 2", f.objects().get(2).label());
    assertEquals(0xF0000002L, f.objects().get(2).trackId());
    assertEquals(f.objects().get(0), f.best().get());
    assertEquals(f.objects().get(1), f.best(1).get());
    assertEquals(f.objects().get(1), f.best("note").get());
    assertTrue(f.best(7).isEmpty());
    assertTrue(f.best("fuel").isEmpty());
    assertEquals(1, f.objectsOfClass(1).size());
    assertEquals(1, f.objectsOfClass("note").size());
    assertEquals(1, f.objectsOfClass("class 2").size());
    assertTrue(f.objectsOfClass(9).isEmpty());
    assertTrue(f.objects().get(1).clipped());
    assertFalse(f.objects().get(1).bearingValid());
    assertTrue(Double.isNaN(f.objects().get(1).yawRadians()));
    double ncx = 0.1f; // as decoded: float32 widened to double
    double ncy = -0.2f;
    assertEquals(Math.atan2(-ncx, 1.0), f.objects().get(0).yawRadians(), 1e-12);
    assertEquals(
        Math.atan2(-ncy, Math.sqrt(1.0 + ncx * ncx)), f.objects().get(0).elevationRadians(), 1e-12);
    // A zero capture time falls back to the NetworkTables timestamp, as for observations.
    ObjectsPacket zero = ObjectsPacket.decode(build(0, 0, 1, 0));
    assertEquals(
        2.5, OrionObjectFrame.from("intake", zero, 2_500_000, List.of()).timestampSeconds(), 1e-12);
  }

  @Test
  void rejectsMalformedPayloads() {
    assertNull(ObjectsPacket.decode(null));
    assertNull(ObjectsPacket.decode(new byte[0]));
    byte[] small = new byte[71];
    small[0] = 1;
    assertNull(ObjectsPacket.decode(small));
    byte[] ok = build(3, 0, 1, 1);
    assertNotNull(ObjectsPacket.decode(ok));
    assertNull(ObjectsPacket.decode(java.util.Arrays.copyOf(ok, ok.length - 1)));
    assertNull(ObjectsPacket.decode(java.util.Arrays.copyOf(ok, ok.length + 1)));
    // num_objects says 3, 2 present.
    assertNull(ObjectsPacket.decode(java.util.Arrays.copyOf(ok, ok.length - 72)));
    byte[] wrongVersion = ok.clone();
    wrongVersion[0] = 2;
    assertNull(ObjectsPacket.decode(wrongVersion));
    byte[] versionZero = ok.clone();
    versionZero[0] = 0;
    assertNull(ObjectsPacket.decode(versionZero));
    // An observation packet is not an objects packet.
    assertNull(ObjectsPacket.decode(ObservationPacketTest.build(0, 0)));
    assertNotNull(ObjectsPacket.decode(build(0, 0, 1, 1)));
    assertNotNull(ObjectsPacket.decode(build(64, 0, 1, 1)));
  }

  /** solve() beyond the golden vectors: the overload with another mounting, and the limits. */
  @Test
  void solveLimitsAndOverloads() {
    Transform3d mount =
        new Transform3d(new Translation3d(0.3, 0.0, 0.5), new Rotation3d(0, 20 * DEG, 0));
    OrionObjectSolver.Camera cam = OrionObjectSolver.Camera.of(1000.0, 1280, 800, mount);
    // An object straight ahead on the optical axis: the ray meets z = 0.1 at 0.4 / sin(20°).
    OrionObject o = boxed(600, 360, 680, 440, 0.04, cam);
    double range = 0.4 / Math.sin(20 * DEG);
    ObjectSolution g = o.solve(ObjectGeometry.atHeight(0.1)).get();
    assertEquals(range, g.distanceMeters(), 1e-9);
    assertEquals(0.3 + range * Math.cos(20 * DEG), g.robotToObject().getX(), 1e-9);
    assertEquals(0.0, g.robotToObject().getY(), 1e-9);
    assertEquals(0.1, g.robotToObject().getZ(), 1e-9);
    assertTrue(g.usedGroundPlane() && !g.usedSize() && !g.floorContact());
    double thH = 2 * Math.atan(0.04);
    double sigPhi =
        Math.sqrt(Math.pow(Math.max(1.5 / 1000.0, 0.03 * thH), 2) + Math.pow(0.5 * DEG, 2));
    assertEquals(
        range * Math.cos(20 * DEG) / Math.sin(20 * DEG) * sigPhi, g.rangeStdMeters(), 1e-9);
    // The same box with the camera moved 0.5 m forward and 0.4 m up: twice the range.
    Transform3d higher = new Transform3d(new Translation3d(0.8, 0.0, 0.9), mount.getRotation());
    ObjectSolution g2 = o.solve(ObjectGeometry.atHeight(0.1), SolveMode.AUTO, higher).get();
    assertEquals(2 * range, g2.distanceMeters(), 1e-9);
    assertEquals(0.8 + 2 * range * Math.cos(20 * DEG), g2.robotToObject().getX(), 1e-9);
    // Known size: a 0.2 m ball spanning 2·atan(0.04) is 0.2 / 0.08 = 2.5 m away, wherever it is.
    ObjectSolution s = o.solve(ObjectGeometry.sphere(0.2), SolveMode.SIZE).get();
    assertEquals(2.5, s.distanceMeters(), 1e-9);
    assertEquals(2.5 * 0.06, s.rangeStdMeters(), 1e-9); // 2 / (1000 · 0.08) = 0.025 < 0.06
    assertTrue(s.usedSize() && !s.usedGroundPlane());
    // sphere(d) rests on the floor: width = height = d, centre at d / 2.
    ObjectGeometry ball = ObjectGeometry.sphere(0.2);
    assertEquals(0.2, ball.widthMeters().getAsDouble());
    assertEquals(0.2, ball.heightMeters().getAsDouble());
    assertEquals(0.1, ball.centerHeightMeters().getAsDouble());
    assertEquals(0.5, ball.withCenterHeight(0.5).centerHeightMeters().getAsDouble());
    assertEquals(0.15, ObjectGeometry.onFloor(0.4, 0.3).centerHeightMeters().getAsDouble());
    // No geometry: floor contact through the bottom edge, flagged.
    ObjectSolution fc = o.solve(ObjectGeometry.none()).get();
    assertTrue(fc.floorContact() && fc.usedGroundPlane() && !fc.usedSize());
    assertEquals(0.0, fc.robotToObject().getZ(), 1e-12);
    // ... but not in size mode, which has nothing to work with.
    assertTrue(o.solve(ObjectGeometry.none(), SolveMode.SIZE).isEmpty());
    // A ray flatter than 2° gives no ground-plane distance; 2.1° does.
    assertTrue(solveAtPitch(o, 1.9).isEmpty());
    assertTrue(solveAtPitch(o, 2.1).isPresent());
    assertTrue(solveAtPitch(o, -20).isEmpty()); // looking up: the plane is behind the ray
    // Further than 20 m is rejected.
    assertTrue(boxed(600, 360, 680, 440, 0.004, cam).solve(ball, SolveMode.SIZE).isEmpty()); // 25 m
    assertTrue(boxed(600, 360, 680, 440, 0.0051, cam).solve(ball, SolveMode.SIZE).isPresent());
    // A box on the left border: the width is not used, the height still is.
    OrionObject clipped = boxed(0.5, 360, 680, 440, 0.04, cam);
    ObjectGeometry widthOnly =
        new ObjectGeometry(OptionalDouble.of(0.2), OptionalDouble.empty(), OptionalDouble.empty());
    assertTrue(clipped.solve(widthOnly, SolveMode.SIZE).isEmpty());
    ObjectGeometry both =
        new ObjectGeometry(OptionalDouble.of(0.2), OptionalDouble.of(0.4), OptionalDouble.empty());
    assertEquals(5.0, clipped.solve(both, SolveMode.SIZE).get().distanceMeters(), 1e-9);
    // Not calibrated: nothing.
    OrionObjectSolver.Camera uncal = OrionObjectSolver.Camera.of(0.0, 1280, 800, mount);
    OrionObject u = boxed(600, 360, 680, 440, 0.04, uncal);
    assertTrue(u.solve(ball).isEmpty());
    assertEquals(0, OrionObjectSolver.solve(u.solverBox(), uncal, ball, SolveMode.AUTO).flags());
  }

  /** A centred box whose edges are at ±n in normalized coordinates. */
  static OrionObject boxed(
      double x1, double y1, double x2, double y2, double n, OrionObjectSolver.Camera cam) {
    return new OrionObject(
        0, "fuel", 0.9, 1, 1, x1, y1, x2, y2, ObjectsPacket.OBJECT_FLAG_BEARING_VALID,
        0, 0, -n, -n, n, n, new Translation3d(Double.NaN, Double.NaN, Double.NaN), Double.NaN, cam);
  }

  static Optional<ObjectSolution> solveAtPitch(OrionObject o, double pitchDeg) {
    Transform3d m =
        new Transform3d(new Translation3d(0.3, 0.0, 0.5), new Rotation3d(0, pitchDeg * DEG, 0));
    return o.solve(ObjectGeometry.atHeight(0.1), SolveMode.GROUND, m);
  }
}
