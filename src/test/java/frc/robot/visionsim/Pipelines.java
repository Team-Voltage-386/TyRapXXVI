package frc.robot.visionsim;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVision.CameraConfig;
import frc.robot.subsystems.vision.fusion.CameraFrame;
import frc.robot.subsystems.vision.fusion.FusionConfig;
import frc.robot.subsystems.vision.fusion.FusionResult;
import frc.robot.subsystems.vision.fusion.FusionSink;
import frc.robot.subsystems.vision.fusion.TagFusionEstimator;
import java.util.ArrayList;
import java.util.Collection;
import java.util.List;

/**
 * The localization pipelines under comparison. Each is the robot's real code (the {@link Vision}
 * subsystem and its PhotonVision IO) wired to an estimator the way {@code Drive} wires it.
 */
public final class Pipelines {

  private Pipelines() {}

  /** A complete localization pipeline: odometry in, camera frames in, pose out. */
  public interface Pipeline {
    String name();

    void resetPose(Pose2d pose);

    void addOdometry(SimWorld.OdometrySample sample);

    /** Runs once per robot loop, after the loop's odometry samples have been added. */
    void periodic();

    Pose2d getPose();
  }

  private static VisionIO[] ios(CameraConfig[] cameras) {
    VisionIO[] io = new VisionIO[cameras.length];
    for (int i = 0; i < cameras.length; i++) {
      io[i] = new VisionIOPhotonVision(cameras[i]);
    }
    return io;
  }

  /**
   * The pipeline the robot has been running: every camera solves for its own robot pose, and each
   * pose is fed to WPILib's SwerveDrivePoseEstimator with a standard deviation that grows with the
   * square of tag distance.
   */
  public static class Legacy implements Pipeline {
    private final String name;
    private final SwerveDrivePoseEstimator estimator;
    private final Vision vision;
    private SimWorld.OdometrySample last;

    /**
     * @param stdDevScale multiplies the legacy standard deviations; 1 is the robot's current tuning
     */
    public Legacy(String name, SimWorld world, CameraConfig[] cameras, double stdDevScale) {
      this.name = name;
      estimator =
          new SwerveDrivePoseEstimator(
              world.kinematics(), world.gyro(), world.modulePositions(), new Pose2d());
      vision = new Vision(estimator::addVisionMeasurement, ios(cameras));
      vision.setLegacyStdDevScale(stdDevScale);
    }

    @Override
    public String name() {
      return name;
    }

    @Override
    public void resetPose(Pose2d pose) {
      estimator.resetPosition(last.gyro(), last.modules(), pose);
    }

    @Override
    public void addOdometry(SimWorld.OdometrySample sample) {
      last = sample;
      estimator.updateWithTime(sample.timestamp(), sample.gyro(), sample.modules());
    }

    @Override
    public void periodic() {
      vision.periodic();
    }

    @Override
    public Pose2d getPose() {
      return estimator.getEstimatedPosition();
    }
  }

  /** Wall-clock cost of every fused update that had frames to process, nanoseconds. */
  public static final List<Long> UPDATE_NANOS = new ArrayList<>();

  /** Corner-level fusion of all cameras. */
  public static class Fused implements Pipeline, FusionSink {
    private final String name;
    private final SwerveDriveOdometry odometry;
    public final TagFusionEstimator estimator;
    private final Vision vision;
    public final List<FusionResult> results = new ArrayList<>();

    /** "camera:tag" for everything in the most recent batch of frames. */
    public final List<String> lastSeenTags = new ArrayList<>();

    /** Every frame handed to the estimator, if recording is on (used by calibration). */
    public List<CameraFrame> recordedFrames = null;

    public Fused(
        String name,
        SimWorld world,
        AprilTagFieldLayout layout,
        CameraConfig[] cameras,
        FusionConfig config) {
      this.name = name;
      odometry =
          new SwerveDriveOdometry(
              world.kinematics(), world.gyro(), world.modulePositions(), new Pose2d());
      estimator = new TagFusionEstimator(layout, cameras.length, config);
      vision = new Vision((pose, time, stdDevs) -> {}, this, ios(cameras));
    }

    @Override
    public String name() {
      return name;
    }

    @Override
    public void resetPose(Pose2d pose) {
      estimator.resetPose(pose);
    }

    @Override
    public void addOdometry(SimWorld.OdometrySample sample) {
      estimator.addOdometry(sample.timestamp(), odometry.update(sample.gyro(), sample.modules()));
    }

    /** The wheel-only odometry pose (arbitrary origin), as fed to the estimator. */
    public Pose2d wheelOdometry() {
      return odometry.getPoseMeters();
    }

    @Override
    public void periodic() {
      vision.periodic();
    }

    @Override
    public Pose2d getPose() {
      return estimator.getPose();
    }

    @Override
    public FusionResult addVisionFrames(List<CameraFrame> frames) {
      if (!frames.isEmpty()) {
        lastSeenTags.clear();
        for (CameraFrame frame : frames) {
          for (CameraFrame.Tag tag : frame.tags()) {
            lastSeenTags.add(frame.cameraIndex() + ":" + tag.id());
          }
        }
      }
      if (recordedFrames != null) {
        recordedFrames.addAll(frames);
      }
      long begin = System.nanoTime();
      FusionResult result = estimator.update(frames);
      if (!frames.isEmpty()) {
        UPDATE_NANOS.add(System.nanoTime() - begin);
      }
      results.add(result);
      return result;
    }

    @Override
    public void setPriorityTags(Collection<Integer> tagIds) {
      estimator.setPriorityTags(tagIds);
    }

    public Vision vision() {
      return vision;
    }
  }
}
