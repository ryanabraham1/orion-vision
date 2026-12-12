package com.orion.vision;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawSubscriber;
import edu.wpi.first.networktables.StringArraySubscriber;
import edu.wpi.first.networktables.TimestampedRaw;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Predicate;

/**
 * Robot-side handle for one Orion camera.
 *
 * <pre>{@code
 * OrionCamera front = new OrionCamera("front");
 *
 * // in periodic():
 * for (OrionObservation obs : front.readObservations()) {
 *   poseEstimator.addVisionMeasurement(
 *       obs.robotPose2d(), obs.timestampSeconds(), obs.stdDevs());
 * }
 * }</pre>
 *
 * <p>{@link #readObservations()} returns every frame since the last call (nothing is lost between
 * robot loops, even at 60 fps) and, by default, only frames that carry a valid, time-synchronised
 * pose. Timestamps are capture times in the FPGA time base.
 *
 * <p>Object detections (docs/OBJECT_DETECTION.md) come through the same handle: {@link
 * #readObjectFrames()}.
 */
public class OrionCamera {
  /** Default acceptance test: valid pose, synchronised clock, calibrated camera. */
  public static final Predicate<OrionObservation> DEFAULT_FILTER =
      o -> o.poseValid() && o.timeSynced() && o.calibrated();

  private final String name;
  private final NetworkTable table;
  private final RawSubscriber observationSub;
  private final BooleanSubscriber connectedSub;
  private final DoubleSubscriber fpsSub;
  private final DoubleSubscriber latencySub;
  private final DoubleArrayPublisher robotToCameraPub;

  private Predicate<OrionObservation> filter = DEFAULT_FILTER;
  private OrionObservation latest;
  private long lastFrameSeq = -1;
  private long droppedFrames;
  private long malformedPackets;

  // Object detection; subscribed on first use (see ensureObjectSubscriptions).
  private RawSubscriber objectsSub;
  private StringArraySubscriber objectClassesSub;
  private long objectClassesChange;
  private List<String> objectClasses = List.of();
  private OrionObjectFrame latestObjects;
  private long malformedObjectPackets;

  public OrionCamera(String name) {
    this(NetworkTableInstance.getDefault(), name);
  }

  public OrionCamera(NetworkTableInstance inst, String name) {
    this.name = name;
    table = inst.getTable("orion").getSubTable(name);
    observationSub =
        table
            .getRawTopic("observation")
            .subscribe(
                "orion.obs.v1",
                new byte[0],
                PubSubOption.sendAll(true),
                PubSubOption.keepDuplicates(true),
                PubSubOption.pollStorage(40),
                PubSubOption.periodic(0.005));
    connectedSub = table.getBooleanTopic("connected").subscribe(false);
    fpsSub = table.getDoubleTopic("fps").subscribe(0.0);
    latencySub = table.getDoubleTopic("latency_ms").subscribe(0.0);
    robotToCameraPub = table.getDoubleArrayTopic("robot_to_camera").publish();
  }

  public String getName() {
    return name;
  }

  /**
   * Makes robot code the source of truth for where the camera is mounted (overrides the value
   * entered in the dashboard). Call once at start-up, or again if the camera is on a mechanism.
   */
  public void setRobotToCamera(Transform3d robotToCamera) {
    var q = robotToCamera.getRotation().getQuaternion();
    robotToCameraPub.set(
        new double[] {
          robotToCamera.getX(), robotToCamera.getY(), robotToCamera.getZ(),
          q.getW(), q.getX(), q.getY(), q.getZ()
        });
  }

  /** Replaces the acceptance filter used by {@link #readObservations()}. */
  public void setFilter(Predicate<OrionObservation> filter) {
    this.filter = filter;
  }

  /**
   * Returns every accepted observation received since the previous call, oldest first. Call
   * exactly once per robot loop.
   */
  public List<OrionObservation> readObservations() {
    List<OrionObservation> out = new ArrayList<>();
    for (OrionObservation o : readAll()) {
      if (filter.test(o)) {
        out.add(o);
      }
    }
    return out;
  }

  /**
   * Returns every frame received since the previous call, including frames with no tags or no
   * valid pose. Use either this or {@link #readObservations()}, not both — they share a queue.
   */
  public List<OrionObservation> readAll() {
    TimestampedRaw[] queue = observationSub.readQueue();
    List<OrionObservation> out = new ArrayList<>(queue.length);
    for (TimestampedRaw raw : queue) {
      ObservationPacket packet = ObservationPacket.decode(raw.value);
      if (packet == null) {
        malformedPackets++;
        continue;
      }
      if (lastFrameSeq >= 0 && packet.frameSeq > lastFrameSeq + 1) {
        droppedFrames += packet.frameSeq - lastFrameSeq - 1;
      }
      lastFrameSeq = packet.frameSeq;
      OrionObservation o = OrionObservation.from(name, packet, raw.timestamp);
      latest = o;
      out.add(o);
    }
    return out;
  }

  /** The most recent frame seen by a read call (may have no pose), or null before the first. */
  public OrionObservation getLatest() {
    return latest;
  }

  /**
   * Returns every object-detection frame received since the previous call, oldest first,
   * including frames in which nothing was detected (so robot code can tell "nothing there" from
   * "no data"). Call once per robot loop. Frames are not filtered: check {@link
   * OrionObjectFrame#timeSynced} before using a timestamp and {@link OrionObject#positionValid}
   * before using a position.
   *
   * <p>The first call subscribes to the object topics, so it returns nothing; frames arrive from
   * the next loop on.
   */
  public List<OrionObjectFrame> readObjectFrames() {
    ensureObjectSubscriptions();
    TimestampedRaw[] queue = objectsSub.readQueue();
    if (queue.length == 0) {
      return List.of();
    }
    refreshObjectClasses();
    List<OrionObjectFrame> out = new ArrayList<>(queue.length);
    for (TimestampedRaw raw : queue) {
      ObjectsPacket packet = ObjectsPacket.decode(raw.value);
      if (packet == null) {
        malformedObjectPackets++;
        continue;
      }
      OrionObjectFrame frame = OrionObjectFrame.from(name, packet, raw.timestamp, objectClasses);
      latestObjects = frame;
      out.add(frame);
    }
    return out;
  }

  /**
   * The most recent frame returned by {@link #readObjectFrames()} (may hold no objects), or null
   * before the first.
   */
  public OrionObjectFrame getLatestObjectFrame() {
    return latestObjects;
  }

  /**
   * Labels of the object-detection model running on this camera, index = class id. Empty until
   * the coprocessor has published them (or while object detection is off).
   */
  public List<String> getObjectClasses() {
    ensureObjectSubscriptions();
    refreshObjectClasses();
    return objectClasses;
  }

  /** Object packets that failed to decode (a non-zero value means a version mismatch). */
  public long getMalformedObjectPackets() {
    return malformedObjectPackets;
  }

  // The object topics are subscribed on first use, not in the constructor. A subscription with
  // sendAll and a 40-value poll queue makes ntcore copy and keep every published packet (up to
  // 4.7 kB each at 64 objects) until somebody reads the queue; a team that runs object detection
  // for the dashboard only, or not at all, should not pay for that on the robot. The price of
  // being lazy is that the first readObjectFrames() call returns nothing.
  private void ensureObjectSubscriptions() {
    if (objectsSub != null) {
      return;
    }
    objectsSub =
        table
            .getRawTopic("objects")
            .subscribe(
                "orion.objects.v1",
                new byte[0],
                PubSubOption.sendAll(true),
                PubSubOption.keepDuplicates(true),
                PubSubOption.pollStorage(40),
                PubSubOption.periodic(0.005));
    objectClassesSub = table.getStringArrayTopic("object_classes").subscribe(new String[0]);
  }

  // The labels change only when another model is selected: re-read them only then.
  private void refreshObjectClasses() {
    long change = objectClassesSub.getLastChange();
    if (change == objectClassesChange) {
      return;
    }
    objectClassesChange = change;
    objectClasses = List.of(objectClassesSub.get());
  }

  /** True while the coprocessor reports that the camera is delivering frames. */
  public boolean isConnected() {
    return connectedSub.get();
  }

  /** Frames per second the coprocessor is processing. */
  public double getFps() {
    return fpsSub.get();
  }

  /** Capture-to-publish latency reported by the coprocessor, in milliseconds. */
  public double getLatencyMs() {
    return latencySub.get();
  }

  /** Frames that were captured but never reached robot code. */
  public long getDroppedFrames() {
    return droppedFrames;
  }

  /** Packets that failed to decode (a non-zero value means a version mismatch). */
  public long getMalformedPackets() {
    return malformedPackets;
  }
}
