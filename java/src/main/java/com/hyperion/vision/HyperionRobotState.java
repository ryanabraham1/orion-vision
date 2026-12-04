package com.hyperion.vision;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;

/**
 * Publishes the robot state Hyperion uses: gyro heading (for heading-constrained pose solving),
 * enabled state and match name (for automatic, log-synchronised recording).
 *
 * <pre>{@code
 * HyperionRobotState hyperion = new HyperionRobotState();
 *
 * // every loop (ideally from the odometry thread, right when the gyro is sampled):
 * hyperion.setHeading(gyro.getRotation2d(), gyroYawRateRadPerSec);
 * hyperion.setEnabled(DriverStation.isEnabled());
 * }</pre>
 */
public class HyperionRobotState {
  private final NetworkTableInstance inst;
  private final DoubleArrayPublisher headingPub;
  private final BooleanPublisher enabledPub;
  private final StringPublisher matchPub;
  private final StringPublisher alliancePub;
  private final BooleanPublisher recordPub;
  private final IntegerArrayPublisher allowedIdsPub;

  public HyperionRobotState() {
    this(NetworkTableInstance.getDefault());
  }

  public HyperionRobotState(NetworkTableInstance inst) {
    this.inst = inst;
    NetworkTable robot = inst.getTable("hyperion").getSubTable("robot");
    NetworkTable control = inst.getTable("hyperion").getSubTable("control");
    headingPub =
        robot
            .getDoubleArrayTopic("heading")
            .publish(
                PubSubOption.sendAll(true),
                PubSubOption.keepDuplicates(true),
                PubSubOption.periodic(0.005));
    enabledPub = robot.getBooleanTopic("enabled").publish();
    matchPub = robot.getStringTopic("match").publish();
    alliancePub = robot.getStringTopic("alliance").publish();
    recordPub = control.getBooleanTopic("record").publish();
    allowedIdsPub = control.getIntegerArrayTopic("allowed_tag_ids").publish();
    HyperionTimeServer.start();
    enabledPub.set(false);
    matchPub.set("");
    alliancePub.set("");
    recordPub.set(false);
  }

  /**
   * Publishes the field-relative gyro heading, timestamped now. Call as close as possible to the
   * moment the gyro was read.
   *
   * @param yaw field-relative heading (the same convention as your pose estimator)
   * @param yawRateRadPerSec angular velocity, counter-clockwise positive
   */
  public void setHeading(Rotation2d yaw, double yawRateRadPerSec) {
    setHeading(yaw, yawRateRadPerSec, NetworkTablesJNI.now());
  }

  /**
   * Publishes a heading sample taken at a known time.
   *
   * @param timestampMicros FPGA timestamp of the gyro sample in microseconds
   */
  public void setHeading(Rotation2d yaw, double yawRateRadPerSec, long timestampMicros) {
    headingPub.set(new double[] {yaw.getRadians(), yawRateRadPerSec}, timestampMicros);
    // ntcore only forwards server-side values every 100 ms unless flushed.
    inst.flush();
  }

  /** Publishes whether the robot is enabled (drives automatic recording). */
  public void setEnabled(boolean enabled) {
    enabledPub.set(enabled);
  }

  /** Publishes a match label such as {@code "2027casj_qm42"}; used to name recordings. */
  public void setMatch(String match) {
    matchPub.set(match == null ? "" : match);
  }

  /** Publishes the alliance: {@code "red"}, {@code "blue"} or {@code ""}. */
  public void setAlliance(String alliance) {
    alliancePub.set(alliance == null ? "" : alliance);
  }

  /** Requests (or stops requesting) a recording from robot code. */
  public void setRecording(boolean record) {
    recordPub.set(record);
  }

  /** Restricts detection to these tag ids on every camera; an empty array allows all tags. */
  public void setAllowedTagIds(long... ids) {
    allowedIdsPub.set(ids);
  }
}
