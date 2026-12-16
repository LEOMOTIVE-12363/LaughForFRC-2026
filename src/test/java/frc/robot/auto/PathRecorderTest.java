package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import org.junit.jupiter.api.Test;

/** 录制时长上限和回放等速余量之间的关系。 */
class PathRecorderTest {

  @Test
  void recordingCapLeavesRoomForOneFullSpinUpWait() {
    // 录满上限的录像，回放时再等一次最长的到速，也要能放进 15 秒的自动阶段
    assertTrue(
        PathRecorder.kMaxRecordSeconds + Constants.Dumper.kRecordedSpinUpTimeoutSec <= 15.0,
        "录满上限的录像加上一次等速会超出自动阶段");
  }

  @Test
  void recordingCapTracksSpinUpTimeout() {
    // 上限跟着等速余量走：调大 kRecordedSpinUpTimeoutSec，能录的时长自动缩短
    assertEquals(
        15.0 - Constants.Dumper.kRecordedSpinUpTimeoutSec, PathRecorder.kMaxRecordSeconds, 1e-9);
    assertTrue(PathRecorder.kMaxRecordSeconds > 0.0, "等速余量不能吃掉整个自动阶段");
  }
}
