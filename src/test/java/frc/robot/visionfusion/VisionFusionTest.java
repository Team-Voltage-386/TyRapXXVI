package frc.robot.visionfusion;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc.robot.visionfusion.FusionCameraInputs.Seed;
import frc.robot.visionfusion.FusionCameraInputs.TagObservation;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

class VisionFusionTest {
  @Test
  void replayGroupsTagsAndKeepsSeedsAtCaptureTime() {
    var inputs = new FusionCameraInputsAutoLogged();
    inputs.robotToCamera = TagFusionEstimatorTest.MOUNTS[1];
    inputs.tagObservations =
        new TagObservation[] {
          new TagObservation(1, 3, 0, 1, 2, 3, 4, 5, 6, 7),
          new TagObservation(1, 4, 8, 9, 10, 11, 12, 13, 14, 15),
          new TagObservation(2, 5, 16, 17, 18, 19, 20, 21, 22, 23)
        };
    List<CameraFrame> frames = new ArrayList<>();
    assertFalse(inputs.appendFrames(1, frames));
    assertTrue(frames.isEmpty());
    inputs.cameraMatrix = new double[] {900, 0, 640, 0, 900, 400, 0, 0, 1};
    var seed = new Pose2d(2, 3, Rotation2d.fromDegrees(20));
    inputs.seeds = new Seed[] {new Seed(2, seed)};
    var table = new LogTable(100);
    inputs.toLog(table);
    var replay = new FusionCameraInputsAutoLogged();
    replay.fromLog(table);
    assertTrue(replay.appendFrames(1, frames));
    assertEquals(2, frames.size());
    assertEquals(1, frames.get(0).cameraIndex());
    assertEquals(inputs.robotToCamera, frames.get(0).robotToCamera());
    assertEquals(2, frames.get(0).tags().size());
    assertArrayEquals(
        new double[] {8, 9, 10, 11, 12, 13, 14, 15}, frames.get(0).tags().get(1).corners());
    assertNull(frames.get(0).seedPose());
    assertEquals(2, frames.get(1).timestamp());
    assertEquals(seed, frames.get(1).seedPose());
  }

  private SwerveModulePosition[] positions(double distance) {
    var samples = new SwerveModulePosition[4];
    for (int i = 0; i < samples.length; i++) {
      samples[i] = new SwerveModulePosition(distance, Rotation2d.kZero);
    }
    return samples;
  }

  @Test
  void fieldResetKeepsRawWheelHistoryContinuous() {
    var kinematics =
        new SwerveDriveKinematics(
            new Translation2d(.3, .3), new Translation2d(.3, -.3),
            new Translation2d(-.3, .3), new Translation2d(-.3, -.3));
    var fusion =
        new VisionFusion(
            kinematics,
            Rotation2d.kZero,
            positions(0),
            TagFusionEstimatorTest.layout(),
            new FusionConfig(),
            new CameraConfig("front", TagFusionEstimatorTest.MOUNTS[0]));
    fusion.updateWithTime(1, Rotation2d.kZero, positions(0));
    fusion.updateWithTime(1.1, Rotation2d.kZero, positions(1));
    fusion.resetPose(new Pose2d(3, 2, Rotation2d.fromDegrees(90)));
    fusion.updateWithTime(1.2, Rotation2d.kZero, positions(2));
    assertEquals(3, fusion.getPose().getX(), 1e-9);
    assertEquals(3, fusion.getPose().getY(), 1e-9);
    assertEquals(2, fusion.getWheelOdometryPose().getX(), 1e-9);
    assertEquals(.5, fusion.estimator().sampleOdometry(1.05).orElseThrow().getX(), 1e-9);
  }
}
