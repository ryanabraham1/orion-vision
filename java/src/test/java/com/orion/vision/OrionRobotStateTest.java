package com.orion.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.wpilibj.DriverStation.MatchType;
import org.junit.jupiter.api.Test;

/** docs/NT_SCHEMA.md /orion/robot/match: {@code "<year><event>_<type><number>"}, "" outside a match. */
class OrionRobotStateTest {
  @Test
  void matchLabelFollowsTheSchema() {
    assertEquals("2027casj_qm42", OrionRobotState.matchLabel(2027, "CASJ", MatchType.Qualification, 42));
    assertEquals("2026casj_p3", OrionRobotState.matchLabel(2026, "casj", MatchType.Practice, 3));
    assertEquals("2026casj_e13", OrionRobotState.matchLabel(2026, "CASJ", MatchType.Elimination, 13));
  }

  @Test
  void matchLabelIsEmptyOutsideAMatch() {
    assertEquals("", OrionRobotState.matchLabel(2026, "CASJ", MatchType.None, 5));
    assertEquals("", OrionRobotState.matchLabel(2026, "CASJ", MatchType.Qualification, 0));
    assertEquals("", OrionRobotState.matchLabel(2026, "CASJ", MatchType.Qualification, -1));
    assertEquals("", OrionRobotState.matchLabel(2026, "CASJ", null, 5));
  }

  @Test
  void matchLabelDropsUnknownParts() {
    assertEquals("casj_qm7", OrionRobotState.matchLabel(0, "CASJ", MatchType.Qualification, 7));
    assertEquals("qm7", OrionRobotState.matchLabel(2026, "", MatchType.Qualification, 7));
    assertEquals("qm7", OrionRobotState.matchLabel(2026, null, MatchType.Qualification, 7));
    // Only [a-z0-9] of the event name: the label is a file-name component on the coprocessor.
    assertEquals(
        "2026casj_qm7", OrionRobotState.matchLabel(2026, " Ca-SJ/.. ", MatchType.Qualification, 7));
  }
}
