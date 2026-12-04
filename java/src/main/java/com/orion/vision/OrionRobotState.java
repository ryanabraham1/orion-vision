package com.orion.vision;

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
 * Publishes the robot state Orion uses: gyro heading (for heading-constrained pose solving),
 * enabled state and match name (for automatic, log-synchronised recording).
 *
 * <pre>{@code
 * OrionRobotState orion = new OrionRobotState();
 *
 * // every loop (ideally from the odometry thread, right when the gyro is sampled):
 * orion.setHeading(gyro.getRotation2d(), gyroYawRateRadPerSec);
 * orion.setEnabled(DriverStation.isEnabled());
 * orion.setFmsAttached(DriverStation.isFMSAttached());
 * }</pre>
 */
public class OrionRobotState {
  private final NetworkTableInstance inst;
  private final DoubleArrayPublisher headingPub;
  private final BooleanPublisher enabledPub;
  private final StringPublisher matchPub;
  private final StringPublisher alliancePub;
  private final BooleanPublisher recordPub;
  private final BooleanPublisher fmsPub;
  private final IntegerArrayPublisher allowedIdsPub;

  public OrionRobotState() {
    this(NetworkTableInstance.getDefault());
  }

  public OrionRobotState(NetworkTableInstance inst) {
    this.inst = inst;
    NetworkTable robot = inst.getTable("orion").getSubTable("robot");
    NetworkTable control = inst.getTable("orion").getSubTable("control");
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
    OrionTimeServer.start();
    enabledPub.set(false);
    matchPub.set("");
    alliancePub.set("");
    recordPub.set(false);
    fmsPub = robot.getBooleanTopic("fms_attached").publish();
    fmsPub.set(false);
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
  /**
   * Publishes whether the robot is connected to a field ({@code DriverStation.isFMSAttached()}).
   * While true, the coprocessor limits its dashboard traffic to the competition bandwidth budget.
   */
  public void setFmsAttached(boolean attached) {
    fmsPub.set(attached);
  }

  public void setRecording(boolean record) {
    recordPub.set(record);
  }

  /** Restricts detection to these tag ids on every camera; an empty array allows all tags. */
  public void setAllowedTagIds(long... ids) {
    allowedIdsPub.set(ids);
  }
}
