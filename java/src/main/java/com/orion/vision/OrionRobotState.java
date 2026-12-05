package com.orion.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.IntegerArrayPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import java.time.Year;
import java.time.ZoneOffset;
import java.util.Optional;

/**
 * Publishes the robot state Orion uses: gyro heading (for heading-constrained pose solving),
 * enabled state and match name (for automatic, log-synchronised recording).
 *
 * <pre>{@code
 * OrionRobotState orion = new OrionRobotState();
 *
 * // every loop (ideally from the odometry thread, right when the gyro is sampled):
 * orion.setHeading(gyro.getRotation2d(), gyroYawRateRadPerSec);
 * orion.setPose(poseEstimator.getEstimatedPosition(), fieldRelativeSpeeds);
 * orion.updateFromDriverStation(); // enabled, FMS attached, alliance, match label
 * }</pre>
 */
public class OrionRobotState {
  private final NetworkTableInstance inst;
  private final DoubleArrayPublisher headingPub;
  private final DoubleArrayPublisher posePub;
  private final BooleanPublisher enabledPub;
  private final StringPublisher matchPub;
  private final StringPublisher alliancePub;
  private final BooleanPublisher recordPub;
  private final BooleanPublisher fmsPub;
  private final IntegerArrayPublisher allowedIdsPub;
  // Last published strings, and the DriverStation inputs of the last computed match label.
  private String match = "";
  private String alliance = "";
  private DriverStation.MatchType dsType = DriverStation.MatchType.None;
  private int dsNumber = 0;
  private String dsEvent = "";
  private String dsLabel = "";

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
    posePub =
        robot
            .getDoubleArrayTopic("pose")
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

  /**
   * Publishes the robot's fused pose estimate (WPILib blue-origin field frame) and its
   * FIELD-relative velocity, timestamped now. Orion only uses it to predict where tags will appear
   * in the next frames (map-guided detection); it never enters the pose solve, so a wrong pose
   * costs detection time, not accuracy. Publish it every loop next to {@link #setHeading}.
   */
  public void setPose(Pose2d pose, ChassisSpeeds fieldRelativeSpeeds) {
    setPose(pose, fieldRelativeSpeeds, NetworkTablesJNI.now());
  }

  /** As above, for a robot that is not moving (or whose velocity is unknown): zero velocity. */
  public void setPose(Pose2d pose) {
    setPose(pose, new ChassisSpeeds(), NetworkTablesJNI.now());
  }

  /** As above with zero velocity, valid at a known FPGA time (microseconds). */
  public void setPose(Pose2d pose, long timestampMicros) {
    setPose(pose, new ChassisSpeeds(), timestampMicros);
  }

  /**
   * Publishes a pose estimate valid at a known time, e.g. the timestamp of the odometry update
   * that produced it. Timestamps must not go backwards: NetworkTables drops a value older than the
   * topic's current one.
   *
   * @param timestampMicros FPGA timestamp in microseconds
   */
  public void setPose(Pose2d pose, ChassisSpeeds fieldRelativeSpeeds, long timestampMicros) {
    posePub.set(
        new double[] {
          pose.getX(),
          pose.getY(),
          pose.getRotation().getRadians(),
          fieldRelativeSpeeds.vxMetersPerSecond,
          fieldRelativeSpeeds.vyMetersPerSecond,
          fieldRelativeSpeeds.omegaRadiansPerSecond
        },
        timestampMicros);
    // Same reason as setHeading: a late pose makes the prediction extrapolate further.
    inst.flush();
  }

  /**
   * Publishes everything Orion reads from the DriverStation: enabled, FMS attached, alliance
   * ({@code "red"} / {@code "blue"} / {@code ""}) and the match label ({@link #matchLabel}, {@code
   * ""} outside a match). Call once per robot loop. The strings are only republished when they
   * change.
   */
  public void updateFromDriverStation() {
    enabledPub.set(DriverStation.isEnabled());
    fmsPub.set(DriverStation.isFMSAttached());
    Optional<DriverStation.Alliance> a = DriverStation.getAlliance();
    String newAlliance = a.isEmpty() ? "" : a.get() == DriverStation.Alliance.Red ? "red" : "blue";
    if (!newAlliance.equals(alliance)) {
      setAlliance(newAlliance);
    }
    DriverStation.MatchType type = DriverStation.getMatchType();
    int number = DriverStation.getMatchNumber();
    String event = DriverStation.getEventName();
    if (type != dsType || number != dsNumber || !event.equals(dsEvent)) {
      dsLabel = matchLabel(currentYear(), event, type, number);
      dsType = type;
      dsNumber = number;
      dsEvent = event;
    }
    if (!dsLabel.equals(match)) {
      setMatch(dsLabel);
    }
  }

  /**
   * The match label published on {@code /orion/robot/match}: {@code
   * "<year><event>_<type><number>"} with the event code lower-cased, e.g. {@code "2027casj_qm42"}
   * (the event part is The Blue Alliance event key). Type codes: practice {@code "p"},
   * qualification {@code "qm"} (as on The Blue Alliance), elimination {@code "e"} (WPILib reports
   * one elimination type for the whole playoff bracket and finals, so the TBA {@code "sf"} / {@code
   * "f"} levels cannot be told apart). {@code ""} when there is no match (type none or match number
   * 0). The year is left out when unknown (&lt;= 0), the event part when there is no event name.
   */
  public static String matchLabel(
      int year, String eventName, DriverStation.MatchType type, int matchNumber) {
    String code =
        switch (type == null ? DriverStation.MatchType.None : type) {
          case Practice -> "p";
          case Qualification -> "qm";
          case Elimination -> "e";
          default -> null;
        };
    if (code == null || matchNumber <= 0) {
      return "";
    }
    StringBuilder event = new StringBuilder();
    if (eventName != null) {
      for (char c : eventName.toCharArray()) {
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) {
          event.append(Character.toLowerCase(c));
        }
      }
    }
    String label = event.isEmpty() ? "" : (year > 0 ? Integer.toString(year) : "") + event + "_";
    return label + code + matchNumber;
  }

  /**
   * The calendar year (UTC) from the system clock, which the Driver Station sets on the robot; 0
   * if the clock is clearly unset.
   */
  private static int currentYear() {
    int y = Year.now(ZoneOffset.UTC).getValue();
    return y >= 2020 ? y : 0;
  }

  /** Publishes whether the robot is enabled (drives automatic recording). */
  public void setEnabled(boolean enabled) {
    enabledPub.set(enabled);
  }

  /** Publishes a match label such as {@code "2027casj_qm42"}; used to name recordings. */
  public void setMatch(String match) {
    this.match = match == null ? "" : match;
    matchPub.set(this.match);
  }

  /** Publishes the alliance: {@code "red"}, {@code "blue"} or {@code ""}. */
  public void setAlliance(String alliance) {
    this.alliance = alliance == null ? "" : alliance;
    alliancePub.set(this.alliance);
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
