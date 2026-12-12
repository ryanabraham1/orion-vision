package com.orion.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class OrionObjectTrackerTest {
  static final double DEG = Math.PI / 180.0;
  static final Translation3d FUEL = new Translation3d(3.0, 1.5, 0.075);
  /** The object is 2 m straight ahead. */
  static final Pose2d POSE = pose(1.0, 1.5, 0);

  record Seen(String label, int classId, Translation3d field, double rangeStd) {
    Seen(String label, int classId, Translation3d field) {
      this(label, classId, field, 0.05);
    }
  }

  static Pose2d pose(double x, double y, double deg) {
    return new Pose2d(x, y, Rotation2d.fromDegrees(deg));
  }

  static Translation3d t3(double x, double y, double z) {
    return new Translation3d(x, y, z);
  }

  /** Field → robot frame. */
  static Translation3d toRobot(Pose2d pose, Translation3d field) {
    double c = pose.getRotation().getCos();
    double s = pose.getRotation().getSin();
    double dx = field.getX() - pose.getX();
    double dy = field.getY() - pose.getY();
    return new Translation3d(c * dx + s * dy, -s * dx + c * dy, field.getZ());
  }

  static OrionObjectFrame frame(String camera, double t, Pose2d pose, Seen... seen) {
    return frame(camera, t, pose, 0, 42, true, 1150, seen);
  }

  /**
   * A frame of a camera pitched 20° down at (0.3, 0, 0.5) on the robot (yawDeg about z), seeing
   * the given objects at their true field positions.
   */
  static OrionObjectFrame frame(
      String camera,
      double t,
      Pose2d pose,
      double yawDeg,
      long model,
      boolean timeSynced,
      double focalPx,
      Seen... seen) {
    Transform3d r2c =
        new Transform3d(t3(0.3, 0, 0.5), new Rotation3d(0, 20 * DEG, yawDeg * DEG));
    OrionObjectSolver.Camera cam = OrionObjectSolver.Camera.of(focalPx, 1600, 1304, r2c);
    List<OrionObject> objects = new ArrayList<>();
    for (Seen s : seen) {
      objects.add(
          new OrionObject(
              s.classId(), s.label(), 0.9, 1, 1, 0, 0, 0, 0,
              ObjectsPacket.OBJECT_FLAG_BEARING_VALID | ObjectsPacket.OBJECT_FLAG_POSITION_VALID,
              0, 0, 0, 0, 0, 0, toRobot(pose, s.field()), s.rangeStd(), cam));
    }
    return new OrionObjectFrame(
        camera, t, 1, 0.03, 0.018, timeSynced, true, 1600, 1304, 60, focalPx, r2c, model, objects);
  }

  @Test
  void associatesAcrossFrames() {
    // The robot moves and turns; noisy positions fuse to one track.
    OrionObjectTracker tracker = new OrionObjectTracker();
    double[][] noise = {{0.02, -0.01}, {-0.02, 0.02}, {0.01, 0.01}, {-0.01, -0.02}, {0.0, 0.0}};
    double firstStd = 0;
    for (int i = 0; i < 5; i++) {
      Pose2d moving = pose(1.0 + 0.05 * i, 1.5 - 0.02 * i, 3.0 * i);
      OrionObjectFrame f =
          frame(
              "intake", 10.0 + 0.02 * i, moving,
              new Seen("fuel", 0, t3(3.0 + noise[i][0], 1.5 + noise[i][1], 0.075)));
      assertTrue(tracker.update(f, moving));
      assertEquals(1, tracker.tracks().size());
      if (i == 0) {
        firstStd = tracker.tracks().get(0).positionStdMeters();
      }
    }
    OrionObjectTracker.Track tr = tracker.tracks().get(0);
    assertEquals(1, tr.id());
    assertEquals(0, tr.classId());
    assertEquals("fuel", tr.label());
    assertEquals(5, tr.hits());
    assertEquals(0, tr.misses());
    assertEquals(3.0, tr.position().getX(), 0.02);
    assertEquals(1.5, tr.position().getY(), 0.02);
    assertEquals(0.075, tr.position().getZ(), 1e-9);
    assertEquals(tr.x(), tr.position().getX());
    assertEquals(0.05, firstStd, 1e-12);
    assertTrue(tr.positionStdMeters() < firstStd && tr.positionStdMeters() > 0.01);
    assertEquals(10.0, tr.firstSeenSeconds(), 1e-12);
    assertEquals(10.08, tr.lastSeenSeconds(), 1e-12);
    assertEquals(42, tr.modelHash());

    // Inverse-variance weighting: a precise detection outweighs a vague track.
    OrionObjectTracker t2 = new OrionObjectTracker();
    t2.update(frame("a", 1.0, POSE, new Seen("fuel", 0, t3(3.0, 1.5, 0.0), 0.2)), POSE);
    t2.update(frame("a", 1.0, POSE, new Seen("fuel", 0, t3(3.3, 1.5, 0.3), 0.1)), POSE);
    assertEquals(1, t2.tracks().size());
    assertEquals(3.0 + 0.3 * 0.8, t2.tracks().get(0).x(), 1e-9); // weights 25 : 100
    assertEquals(0.3 * 0.8, t2.tracks().get(0).z(), 1e-9);
    assertEquals(Math.sqrt(1.0 / 125.0), t2.tracks().get(0).positionStdMeters(), 1e-9);

    // The gate grows with the detection's rangeStd: 0.3 + 2·0.05 = 0.4 m.
    OrionObjectTracker t3 = new OrionObjectTracker();
    t3.update(frame("a", 1.0, POSE, new Seen("fuel", 0, t3(3.0, 1.5, 0))), POSE);
    t3.update(frame("a", 1.0, POSE, new Seen("fuel", 0, t3(3.39, 1.5, 0))), POSE);
    assertEquals(1, t3.tracks().size());
    t3.update(frame("a", 1.0, POSE, new Seen("fuel", 0, t3(3.7, 1.5, 0))), POSE); // 0.5 m off
    assertEquals(2, t3.tracks().size());
  }

  @Test
  void twoCamerasFuseToOneTrack() {
    // Different mountings, different robot poses at their capture times.
    OrionObjectTracker tracker = new OrionObjectTracker();
    Pose2d poseA = pose(1.0, 1.5, 10);
    Pose2d poseB = pose(1.02, 1.5, 12);
    Seen a = new Seen("fuel", 0, t3(3.02, 1.49, 0.075));
    Seen b = new Seen("fuel", 0, t3(2.98, 1.51, 0.075));
    assertTrue(tracker.update(frame("left", 5.000, poseA, 15, 42, true, 1150, a), poseA));
    assertTrue(tracker.update(frame("right", 5.004, poseB, -15, 42, true, 1150, b), poseB));
    assertEquals(1, tracker.tracks().size());
    assertEquals(2, tracker.tracks().get(0).hits());
    assertEquals(3.0, tracker.tracks().get(0).x(), 0.005);
    assertEquals(1.5, tracker.tracks().get(0).y(), 0.005);
    // An older frame of the other camera arriving late is still fused, and time does not go back.
    Seen late = new Seen("fuel", 0, FUEL);
    assertTrue(tracker.update(frame("left", 5.002, poseA, 15, 42, true, 1150, late), poseA));
    assertEquals(1, tracker.tracks().size());
    assertEquals(3, tracker.tracks().get(0).hits());
    assertEquals(5.004, tracker.tracks().get(0).lastSeenSeconds(), 1e-12);
  }

  @Test
  void expiresTracksNotSeen() {
    // maxAge is 1 s; dropped by update and by prune.
    OrionObjectTracker tracker = new OrionObjectTracker();
    Pose2d away = pose(1.0, 1.5, 180); // looking the other way: no negative evidence
    tracker.update(frame("intake", 20.0, POSE, new Seen("fuel", 0, FUEL)), POSE);
    tracker.update(frame("intake", 20.9, away), away);
    assertEquals(1, tracker.tracks().size());
    assertEquals(0, tracker.tracks().get(0).misses());
    tracker.prune(21.0);
    assertEquals(1, tracker.tracks().size());
    tracker.prune(21.01);
    assertTrue(tracker.tracks().isEmpty());
    tracker.update(frame("intake", 30.0, POSE, new Seen("fuel", 0, FUEL)), POSE);
    assertEquals(2, tracker.tracks().get(0).id()); // ids are not reused
    tracker.update(frame("intake", 31.2, away), away);
    assertTrue(tracker.tracks().isEmpty());
    // A configurable age.
    OrionObjectTracker.Config cfg = new OrionObjectTracker.Config();
    cfg.maxAgeSeconds = 0.2;
    OrionObjectTracker quick = new OrionObjectTracker(cfg);
    quick.update(frame("intake", 1.0, POSE, new Seen("fuel", 0, FUEL)), POSE);
    quick.prune(1.19);
    assertEquals(1, quick.tracks().size());
    quick.prune(1.21);
    assertTrue(quick.tracks().isEmpty());
  }

  @Test
  void negativeEvidenceRemovesTracks() {
    // The camera looks straight at the track and sees nothing, three times.
    OrionObjectTracker tracker = new OrionObjectTracker();
    Seen fuel = new Seen("fuel", 0, FUEL);
    tracker.update(frame("intake", 40.00, POSE, fuel), POSE);
    tracker.update(frame("intake", 40.02, POSE), POSE);
    tracker.update(frame("intake", 40.04, POSE), POSE);
    assertEquals(1, tracker.tracks().size());
    assertEquals(2, tracker.tracks().get(0).misses());
    // A detection resets the count.
    tracker.update(frame("intake", 40.06, POSE, fuel), POSE);
    assertEquals(0, tracker.tracks().get(0).misses());
    tracker.update(frame("intake", 40.08, POSE), POSE);
    tracker.update(frame("intake", 40.10, POSE), POSE);
    assertEquals(1, tracker.tracks().size());
    tracker.update(frame("intake", 40.12, POSE), POSE);
    assertTrue(tracker.tracks().isEmpty()); // gone after 0.06 s, long before maxAge

    // Frames that cannot show the object do not count: out of view, too far, another model, a
    // frame older than the last detection, a camera without calibration.
    tracker.update(frame("intake", 50.0, POSE, fuel), POSE);
    Pose2d away = pose(1.0, 1.5, 90);
    Pose2d farPose = pose(-1.5, 1.5, 0); // 4.5 m away
    for (int i = 1; i <= 4; i++) {
      double t = 50.0 + 0.01 * i;
      tracker.update(frame("intake", t, away), away);
      tracker.update(frame("intake", t, farPose), farPose);
      tracker.update(frame("other", t, POSE, 0, 7, true, 1150), POSE);
      tracker.update(frame("intake", 49.9, POSE), POSE);
      tracker.update(frame("intake", t, POSE, 0, 42, true, 0), POSE);
    }
    assertEquals(1, tracker.tracks().size());
    assertEquals(0, tracker.tracks().get(0).misses());
    // A detection of another class in the frame does not stand in for the missing one.
    for (int i = 1; i <= 3; i++) {
      tracker.update(
          frame("intake", 50.1 + 0.01 * i, POSE, new Seen("note", 1, t3(3.0, 1.55, 0.02))), POSE);
    }
    assertEquals(1, tracker.tracks().size());
    assertEquals("note", tracker.tracks().get(0).label());
    // The miss count is configurable, and 0 turns negative evidence off.
    OrionObjectTracker.Config cfg = new OrionObjectTracker.Config();
    cfg.maxMisses = 1;
    OrionObjectTracker strict = new OrionObjectTracker(cfg);
    strict.update(frame("intake", 1.00, POSE, fuel), POSE);
    strict.update(frame("intake", 1.02, POSE), POSE);
    assertTrue(strict.tracks().isEmpty());
    OrionObjectTracker lenient = new OrionObjectTracker();
    lenient.getConfig().maxMisses = 0;
    lenient.update(frame("intake", 1.00, POSE, fuel), POSE);
    for (int i = 1; i <= 10; i++) {
      lenient.update(frame("intake", 1.0 + 0.02 * i, POSE), POSE);
    }
    assertEquals(1, lenient.tracks().size());
  }

  @Test
  void closeObjectsStaySeparate() {
    // Different classes 5 cm apart; and two of the same class, as long as one frame shows both.
    OrionObjectTracker tracker = new OrionObjectTracker();
    Translation3d note = t3(3.05, 1.5, 0.02);
    Translation3d fuel2 = t3(3.0, 1.7, 0.075);
    for (int i = 0; i < 4; i++) {
      tracker.update(
          frame(
              "intake", 60.0 + 0.02 * i, POSE,
              new Seen("fuel", 0, FUEL), new Seen("note", 1, note), new Seen("fuel", 0, fuel2)),
          POSE);
    }
    List<OrionObjectTracker.Track> tr = tracker.tracks();
    assertEquals(3, tr.size());
    assertEquals("fuel", tr.get(0).label());
    assertEquals("note", tr.get(1).label());
    assertEquals("fuel", tr.get(2).label());
    assertEquals(0, tr.get(0).classId());
    assertEquals(1, tr.get(1).classId());
    for (OrionObjectTracker.Track t : tr) {
      assertEquals(4, t.hits());
    }
    assertEquals(3.0, tr.get(0).x(), 1e-9);
    assertEquals(3.05, tr.get(1).x(), 1e-9);
    assertEquals(1.7, tr.get(2).y(), 1e-9);
    assertEquals(2, tracker.tracks("fuel").size());
    assertEquals(1, tracker.tracks("note").size());
    assertTrue(tracker.tracks("robot").isEmpty());
    // Nearest to the robot, by class and overall.
    Pose2d here = pose(3.0, 2.5, 0);
    assertEquals(3, tracker.nearest(here, "fuel").get().id());
    assertEquals(2, tracker.nearest(here, "note").get().id());
    assertEquals(3, tracker.nearest(here).get().id());
    assertTrue(tracker.nearest(here, "robot").isEmpty());
    tracker.clear();
    assertTrue(tracker.tracks().isEmpty());
    assertTrue(tracker.nearest(here).isEmpty());
  }

  @Test
  void ignoresWhatItCannotUse() {
    // Frames without time sync (unless opted in), objects without a position, frames for which
    // the pose history has no pose.
    OrionObjectTracker tracker = new OrionObjectTracker();
    Seen fuel = new Seen("fuel", 0, FUEL);
    OrionObjectFrame unsynced = frame("intake", 70.0, POSE, 0, 42, false, 1150, fuel);
    assertFalse(tracker.update(unsynced, POSE));
    assertFalse(tracker.update(unsynced, t -> Optional.of(POSE)));
    assertTrue(tracker.tracks().isEmpty());
    OrionObjectTracker optIn = new OrionObjectTracker();
    optIn.getConfig().requireTimeSync = false;
    assertTrue(optIn.update(unsynced, POSE));
    assertEquals(1, optIn.tracks().size());

    OrionObjectSolver.Camera cam = OrionObjectSolver.Camera.of(1150, 1600, 1304, new Transform3d());
    OrionObject bearingOnly =
        new OrionObject(
            0, "fuel", 0.9, 1, 1, 0, 0, 0, 0, ObjectsPacket.OBJECT_FLAG_BEARING_VALID,
            0, 0, 0, 0, 0, 0, t3(Double.NaN, Double.NaN, Double.NaN), Double.NaN, cam);
    OrionObjectFrame f =
        new OrionObjectFrame(
            "intake", 70.0, 1, 0, 0, true, true, 1600, 1304, 60, 1150, new Transform3d(), 42,
            List.of(bearingOnly));
    assertTrue(tracker.update(f, POSE));
    assertTrue(tracker.tracks().isEmpty());

    double[] asked = {0};
    OrionObjectFrame good = frame("intake", 71.5, POSE, fuel);
    assertFalse(
        tracker.update(
            good,
            t -> {
              asked[0] = t;
              return Optional.empty();
            }));
    assertEquals(71.5, asked[0]);
    assertTrue(tracker.tracks().isEmpty());
    assertTrue(tracker.update(good, t -> Optional.of(POSE)));
    assertEquals(1, tracker.tracks().size());
    assertEquals(3.0, tracker.tracks().get(0).x(), 1e-9);
  }

  @Test
  void deterministic() {
    List<double[]> a = run();
    List<double[]> b = run();
    assertFalse(a.isEmpty());
    assertEquals(a.size(), b.size());
    for (int i = 0; i < a.size(); i++) {
      assertEquals(java.util.Arrays.toString(a.get(i)), java.util.Arrays.toString(b.get(i)));
    }
  }

  private static List<double[]> run() {
    OrionObjectTracker tracker = new OrionObjectTracker();
    for (int i = 0; i < 20; i++) {
      Pose2d moving = pose(1.0 + 0.01 * i, 1.5, 2.0 * i);
      List<Seen> seen = new ArrayList<>();
      for (int k = 0; k < 6; k++) {
        if ((i + k) % 5 != 0) {
          seen.add(
              new Seen("fuel", 0, t3(2.5 + 0.25 * k, 1.2 + 0.07 * ((i * 7 + k * 3) % 5), 0.075)));
        }
      }
      tracker.update(
          frame(i % 2 == 1 ? "left" : "right", 80.0 + 0.01 * i, moving, seen.toArray(new Seen[0])),
          moving);
    }
    List<double[]> out = new ArrayList<>();
    for (OrionObjectTracker.Track tr : tracker.tracks()) {
      out.add(new double[] {tr.id(), tr.hits(), tr.x(), tr.y(), tr.z(), tr.positionStdMeters()});
    }
    return out;
  }
}
