package com.orion.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

/**
 * Everything the object detector found in one camera frame. Published for every frame the NPU
 * processed, also when it found nothing.
 *
 * @param camera camera nickname
 * @param timestampSeconds capture time (middle of the exposure) in the robot's FPGA time base
 * @param frameSeq camera frame the detections belong to (same counter as {@link
 *     OrionObservation#frameSeq}). Gaps are normal: the object detector skips the frames it has
 *     no time for
 * @param latencySeconds capture-to-publish latency measured on the coprocessor
 * @param inferenceSeconds time the NPU spent on this frame
 * @param timeSynced whether the coprocessor clock was synchronised to the robot when captured
 * @param calibrated the camera has a calibration: bearings are valid and positions may be
 * @param fps measured object-detection result rate
 * @param focalPx (fx + fy) / 2 of the calibration; 0 when not calibrated
 * @param robotToCamera the robot → camera transform the coprocessor used for the positions
 * @param modelHash changes when another model is selected
 * @param objects the detections, highest confidence first
 */
public record OrionObjectFrame(
    String camera,
    double timestampSeconds,
    long frameSeq,
    double latencySeconds,
    double inferenceSeconds,
    boolean timeSynced,
    boolean calibrated,
    int imageWidth,
    int imageHeight,
    double fps,
    double focalPx,
    Transform3d robotToCamera,
    long modelHash,
    List<OrionObject> objects) {

  /**
   * Builds a frame from a decoded packet.
   *
   * @param ntTimestampUs the NetworkTables timestamp of the value, used only when the packet
   *     carries no capture time
   * @param classes labels of the model, index = class id (may be empty)
   */
  public static OrionObjectFrame from(
      String camera, ObjectsPacket p, long ntTimestampUs, List<String> classes) {
    long us = p.captureTimeUs != 0 ? p.captureTimeUs : ntTimestampUs;
    float[] r = p.robotToCamera;
    Transform3d robotToCamera =
        new Transform3d(
            new Translation3d(r[0], r[1], r[2]),
            new Rotation3d(new Quaternion(r[3], r[4], r[5], r[6])));
    // The objects carry the transform exactly as it was sent (not re-normalized), so a re-solve
    // reproduces the coprocessor's numbers.
    OrionObjectSolver.Camera cam =
        new OrionObjectSolver.Camera(
            p.focalPx, p.imageWidth, p.imageHeight, r[0], r[1], r[2], r[3], r[4], r[5], r[6]);
    OrionObject[] objects = new OrionObject[p.objects.length];
    for (int i = 0; i < objects.length; i++) {
      objects[i] = OrionObject.from(p.objects[i], cam, classes);
    }
    return new OrionObjectFrame(
        camera,
        us * 1e-6,
        p.frameSeq,
        p.latencyUs * 1e-6,
        p.inferenceUs * 1e-6,
        p.timeSynced(),
        p.calibrated(),
        p.imageWidth,
        p.imageHeight,
        p.fps,
        p.focalPx,
        robotToCamera,
        p.modelHash,
        List.of(objects));
  }

  public boolean hasObjects() {
    return !objects.isEmpty();
  }

  /** The most confident object, if there is one. */
  public Optional<OrionObject> best() {
    return objects.isEmpty() ? Optional.empty() : Optional.of(objects.get(0));
  }

  /** The most confident object of a class, if there is one. */
  public Optional<OrionObject> best(int classId) {
    for (OrionObject o : objects) {
      if (o.classId() == classId) {
        return Optional.of(o);
      }
    }
    return Optional.empty();
  }

  /** The most confident object with a label, if there is one. */
  public Optional<OrionObject> best(String label) {
    for (OrionObject o : objects) {
      if (o.label().equals(label)) {
        return Optional.of(o);
      }
    }
    return Optional.empty();
  }

  /** The objects of one class, highest confidence first. */
  public List<OrionObject> objectsOfClass(int classId) {
    List<OrionObject> out = new ArrayList<>();
    for (OrionObject o : objects) {
      if (o.classId() == classId) {
        out.add(o);
      }
    }
    return out;
  }

  /** The objects with a label, highest confidence first. */
  public List<OrionObject> objectsOfClass(String label) {
    List<OrionObject> out = new ArrayList<>();
    for (OrionObject o : objects) {
      if (o.label().equals(label)) {
        out.add(o);
      }
    }
    return out;
  }

  /**
   * Field positions of the objects that have a valid position, in the order of {@link #objects},
   * using the robot pose at the capture time.
   */
  public List<Translation3d> fieldPositions(Pose2d robotPoseAtCapture) {
    List<Translation3d> out = new ArrayList<>(objects.size());
    for (OrionObject o : objects) {
      if (o.positionValid()) {
        out.add(o.fieldPosition(robotPoseAtCapture));
      }
    }
    return out;
  }

  /**
   * The same with the pose looked up at {@link #timestampSeconds}: pass {@code
   * poseEstimator::sampleAt}. Empty when the lookup has no pose for that time.
   */
  public List<Translation3d> fieldPositions(DoubleFunction<Optional<Pose2d>> poseAt) {
    Optional<Pose2d> pose = poseAt.apply(timestampSeconds);
    return pose.isPresent() ? fieldPositions(pose.get()) : List.of();
  }

  /** The camera as the solver sees it. */
  public OrionObjectSolver.Camera solverCamera() {
    return OrionObjectSolver.Camera.of(focalPx, imageWidth, imageHeight, robotToCamera);
  }
}
