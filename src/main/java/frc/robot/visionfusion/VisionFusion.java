package frc.robot.visionfusion;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import java.util.Collection;
import java.util.List;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;

/** Swerve integration. Feed every drive sample, then one batch of frames per robot loop. */
public final class VisionFusion implements FusionSink {
  final AprilTagFieldLayout layout;
  final FusionConfig config;
  final CameraConfig[] cameras;
  private final SwerveDriveOdometry rawOdometry;
  private final TagFusionEstimator estimator;
  Consumer<List<CameraFrame>> frameListener;

  public VisionFusion(
      SwerveDriveKinematics kinematics,
      Rotation2d gyro,
      SwerveModulePosition[] positions,
      AprilTagFieldLayout layout,
      FusionConfig config,
      CameraConfig... cameras) {
    this.layout = layout;
    this.config = config;
    this.cameras = cameras.clone();
    rawOdometry = new SwerveDriveOdometry(kinematics, gyro, positions);
    estimator = new TagFusionEstimator(layout, cameras.length, config);
  }

  public void updateWithTime(double timestamp, Rotation2d gyro, SwerveModulePosition[] positions) {
    estimator.addOdometry(timestamp, rawOdometry.update(gyro, positions));
  }

  public Pose2d getPose() {
    return estimator.getPose();
  }

  /** Reset the field estimate while keeping the continuous odometry history for delayed frames. */
  public void resetPose(Pose2d pose) {
    estimator.resetPose(pose);
  }

  public Pose2d getWheelOdometryPose() {
    return rawOdometry.getPoseMeters();
  }

  public TagFusionEstimator estimator() {
    return estimator;
  }

  @Override
  public void setPriorityTags(Collection<Integer> tagIds) {
    estimator.setPriorityTags(tagIds);
  }

  @Override
  public FusionResult addVisionFrames(List<CameraFrame> frames) {
    if (frameListener != null) frameListener.accept(frames);
    FusionResult result = estimator.update(frames);
    Logger.recordOutput("Vision/Fusion/Status", result.status().toString());
    Logger.recordOutput("Vision/Fusion/TagCount", result.tagCount());
    Logger.recordOutput("Vision/Fusion/CameraCount", result.cameraCount());
    Logger.recordOutput("Vision/Fusion/Chi2PerDof", result.chi2PerDof());
    Logger.recordOutput("Vision/Fusion/ReprojectionRmsPx", result.reprojectionRmsPx());
    Logger.recordOutput("Vision/Fusion/PositionSigmaMeters", result.positionSigmaMeters());
    Logger.recordOutput("Vision/Fusion/HeadingSigmaDeg", Math.toDegrees(result.headingSigmaRad()));

    return result;
  }

  public void logOdometry() {
    Logger.recordOutput("Odometry/FusedPose", estimator.getPose());
    Logger.recordOutput("Odometry/WheelsOnly", rawOdometry.getPoseMeters());
    for (int i = 0; i < cameras.length; i++) {
      double[] correction = estimator.getMountCorrection(i);
      Logger.recordOutput(
          "Vision/Fusion/MountCorrectionDeg/" + cameras[i].cameraName,
          new double[] {
            Math.toDegrees(correction[0]),
            Math.toDegrees(correction[1]),
            Math.toDegrees(correction[2])
          });
    }
  }
}
