package com.hyperion.vision;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawSubscriber;
import edu.wpi.first.networktables.TimestampedRaw;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Predicate;

/**
 * Robot-side handle for one Hyperion camera.
 *
 * <pre>{@code
 * HyperionCamera front = new HyperionCamera("front");
 *
 * // in periodic():
 * for (HyperionObservation obs : front.readObservations()) {
 *   poseEstimator.addVisionMeasurement(
 *       obs.robotPose2d(), obs.timestampSeconds(), obs.stdDevs());
 * }
 * }</pre>
 *
 * <p>{@link #readObservations()} returns every frame since the last call (nothing is lost between
 * robot loops, even at 60 fps) and, by default, only frames that carry a valid, time-synchronised
 * pose. Timestamps are capture times in the FPGA time base.
 */
public class HyperionCamera {
  /** Default acceptance test: valid pose, synchronised clock, calibrated camera. */
  public static final Predicate<HyperionObservation> DEFAULT_FILTER =
      o -> o.poseValid() && o.timeSynced() && o.calibrated();

  private final String name;
  private final RawSubscriber observationSub;
  private final BooleanSubscriber connectedSub;
  private final DoubleSubscriber fpsSub;
  private final DoubleSubscriber latencySub;
  private final DoubleArrayPublisher robotToCameraPub;

  private Predicate<HyperionObservation> filter = DEFAULT_FILTER;
  private HyperionObservation latest;
  private long lastFrameSeq = -1;
  private long droppedFrames;
  private long malformedPackets;

  public HyperionCamera(String name) {
    this(NetworkTableInstance.getDefault(), name);
  }

  public HyperionCamera(NetworkTableInstance inst, String name) {
    this.name = name;
    NetworkTable table = inst.getTable("hyperion").getSubTable(name);
    observationSub =
        table
            .getRawTopic("observation")
            .subscribe(
                "hyperion.obs.v1",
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
  public void setFilter(Predicate<HyperionObservation> filter) {
    this.filter = filter;
  }

  /**
   * Returns every accepted observation received since the previous call, oldest first. Call
   * exactly once per robot loop.
   */
  public List<HyperionObservation> readObservations() {
    List<HyperionObservation> out = new ArrayList<>();
    for (HyperionObservation o : readAll()) {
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
  public List<HyperionObservation> readAll() {
    TimestampedRaw[] queue = observationSub.readQueue();
    List<HyperionObservation> out = new ArrayList<>(queue.length);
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
      HyperionObservation o = HyperionObservation.from(name, packet, raw.timestamp);
      latest = o;
      out.add(o);
    }
    return out;
  }

  /** The most recent frame seen by a read call (may have no pose), or null before the first. */
  public HyperionObservation getLatest() {
    return latest;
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
