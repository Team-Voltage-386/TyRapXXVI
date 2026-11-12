package frc.robot.subsystems.vision.fusion;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.Random;
import org.junit.jupiter.api.Test;

/** Checks that the calibration solve recovers mounting errors put in on purpose. */
class CameraCalibratorTest {

  @Test
  void recoversMountsFromASpinAndADrive() {
    AprilTagFieldLayout layout = TagFusionEstimatorTest.layout();
    Transform3d[] nominal = TagFusionEstimatorTest.MOUNTS;
    // Every camera is turned a different way, and one is also 2 cm out of place.
    Transform3d[] truth = new Transform3d[nominal.length];
    double[][] turns = {{0.5, -1.0, 1.5}, {-0.8, 0.6, -1.2}, {0.3, 1.1, 0.9}, {-0.4, -0.7, -1.6}};
    for (int i = 0; i < nominal.length; i++) {
      truth[i] =
          new Transform3d(
              nominal[i].getTranslation().plus(new Translation3d(i == 1 ? 0.02 : 0.0, 0.0, 0.0)),
              nominal[i]
                  .getRotation()
                  .plus(
                      new Rotation3d(
                          Math.toRadians(turns[i][0]),
                          Math.toRadians(turns[i][1]),
                          Math.toRadians(turns[i][2]))));
    }

    FusionConfig config = new FusionConfig();
    config.tagSigmaMeters = 0.005;
    config.tagTwistSigmaRad = Math.toRadians(0.2);
    CameraCalibrator calibrator = new CameraCalibrator(layout, nominal, config);
    Random random = new Random(11);

    // The odometry frame is offset and turned from the field frame, as it always is.
    Pose2d odometryOrigin = new Pose2d(4.0, 3.5, Rotation2d.fromDegrees(20));
    double t = 0;
    for (int step = 0; step < 900; step++) {
      t += 0.02;
      Pose2d odometry;
      if (step < 300) {
        odometry = new Pose2d(0, 0, Rotation2d.fromDegrees(step * 1.5));
      } else if (step < 600) {
        odometry = new Pose2d(0, 0, Rotation2d.fromDegrees(450 - (step - 300) * 1.5));
      } else if (step < 750) {
        odometry = new Pose2d((step - 600) * 0.01, 0, Rotation2d.kZero);
      } else {
        odometry = new Pose2d(1.5, 0, Rotation2d.fromDegrees((step - 750) * 1.5));
      }
      Pose2d robot = odometryOrigin.plus(odometry.minus(new Pose2d()));
      for (int c = 0; c < nominal.length; c++) {
        calibrator.addSample(
            TagFusionEstimatorTest.render(layout, c, t, robot, truth[c], nominal[c], 0.5, random),
            odometry);
      }
    }

    // Start the solve from a deliberately rough idea of where the odometry origin is.
    CameraCalibrator.Result result =
        calibrator.solve(new Pose2d(4.1, 3.4, Rotation2d.fromDegrees(22)));
    assertNotNull(result);
    assertTrue(result.rmsAfterPx() < 1.0, "rms " + result.rmsAfterPx());
    for (int i = 0; i < nominal.length; i++) {
      Rotation3d error = result.mounts()[i].getRotation().minus(truth[i].getRotation());
      double angle = Math.min(error.getAngle(), 2 * Math.PI - error.getAngle());
      assertEquals(0.0, Math.toDegrees(angle), 0.15, "camera " + i + " orientation");
      assertEquals(
          0.0,
          result.mounts()[i].getTranslation().getDistance(truth[i].getTranslation()),
          0.01,
          "camera " + i + " position");
    }
    assertEquals(0.0, result.gyroScaleError(), 0.001);
    assertEquals(0.0, result.wheelScaleError(), 0.005);
  }
}
