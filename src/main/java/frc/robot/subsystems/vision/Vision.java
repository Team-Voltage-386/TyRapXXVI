package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.jr.VisionConstants;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.fusion.CameraFrame;
import frc.robot.subsystems.vision.fusion.CameraIntrinsics;
import frc.robot.subsystems.vision.fusion.FusionResult;
import frc.robot.subsystems.vision.fusion.FusionSink;
import frc.robot.util.TuningUtil;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedList;
import java.util.List;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;

public class Vision extends SubsystemBase {

  private final VisionConsumer consumer;
  private final FusionSink fusionSink;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;
  private final Alert[] uncalibratedAlerts;
  protected int timeSinceValid = 0;
  protected double xDistanceMeters = 0.0;
  protected double yDistanceMeters = 0.0;
  protected double zThetaDeg = 0.0;
  protected boolean climbing = false;
  protected boolean preferHub = false;

  TuningUtil lineStdDev = new TuningUtil("Tuning/Vision/linearStdDev", 0.2);
  TuningUtil angleStdDev = new TuningUtil("Tuning/Vision/angularStdDev", 0.3);

  private Consumer<List<CameraFrame>> frameListener;

  /**
   * Registers something that wants to see every raw camera frame (the calibration routine); null
   * to remove it.
   */
  public void setFrameListener(Consumer<List<CameraFrame>> listener) {
    frameListener = listener;
  }

  private double legacyStdDevScale = 1.0;

  /**
   * Multiplies every standard deviation the legacy pipeline reports: above 1 trusts the cameras
   * less, below 1 more. Exists so the two ends of that trade-off can be compared side by side.
   */
  public void setLegacyStdDevScale(double scale) {
    legacyStdDevScale = scale;
  }

  /** Legacy pipeline only: each camera's own pose estimate is handed to the consumer. */
  public Vision(VisionConsumer consumer, VisionIO... io) {
    this(consumer, null, io);
  }

  /**
   * @param consumer receives each camera's own pose estimate (the legacy pipeline)
   * @param fusionSink receives the raw tag corners from all cameras for joint fusion; may be null
   * @param io one per camera
   */
  public Vision(VisionConsumer consumer, FusionSink fusionSink, VisionIO... io) {
    this.consumer = consumer;
    this.fusionSink = fusionSink;
    this.io = io;

    // Initialize inputs
    this.inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < inputs.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    // Initialize disconnected alerts
    this.disconnectedAlerts = new Alert[io.length];
    this.uncalibratedAlerts = new Alert[io.length];
    for (int i = 0; i < inputs.length; i++) {
      uncalibratedAlerts[i] =
          new Alert(
              "Vision camera "
                  + i
                  + " reports no lens calibration; corner-level fusion is ignoring it.",
              AlertType.kWarning);
      disconnectedAlerts[i] =
          new Alert("Vision camera " + i + " is disconnected.", AlertType.kWarning);
    }

    timeSinceValid = 0;
  }

  /**
   * Returns the X angle to the best target, which can be used for simple servoing with vision.
   *
   * @param cameraIndex The index of the camera to use.
   */
  public Rotation2d getTargetXAngle(int cameraIndex) {
    return inputs[cameraIndex].latestTargetObservation.tx();
  }

  @Override
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs("Vision/Camera" + i, inputs[i]);
    }

    // Initialize logging values
    List<Pose3d> allTagPoses = new LinkedList<>();
    List<Pose3d> allRobotPoses = new LinkedList<>();
    List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
    List<Pose3d> allRobotPosesRejected = new LinkedList<>();

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      // Update disconnected alert
      disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

      // Initialize logging values
      List<Pose3d> tagPoses = new LinkedList<>();
      List<Pose3d> robotPoses = new LinkedList<>();
      List<Pose3d> robotPosesAccepted = new LinkedList<>();
      List<Pose3d> robotPosesRejected = new LinkedList<>();

      // Add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = VisionConstants.aprilTagLayout.getTagPose(tagId);
        tagPose.ifPresent(tagPoses::add);
      }

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {
        // Check whether to reject pose
        boolean rejectPose =
            observation.tagCount() == 0 // Must have at least one tag
                || (!observation.useCamera()
                    && climbing) // reject pose if we are positioning for climb and camera doesnt
                // see climb tags
                || (!observation.favorHubTags() && preferHub)
                || (observation.tagCount() == 1
                    && observation.ambiguity() > VisionConstants.maxAmbiguity)
                // Cannot be high ambiguity
                || Math.abs(observation.pose().getZ())
                    > VisionConstants.maxZError // Must have realistic Z coordinate

                // Must be within the field boundaries
                || observation.pose().getX() < 0.0
                || observation.pose().getX() > VisionConstants.aprilTagLayout.getFieldLength()
                || observation.pose().getY() < 0.0
                || observation.pose().getY() > VisionConstants.aprilTagLayout.getFieldWidth();

        // Add pose to log
        robotPoses.add(observation.pose());
        if (rejectPose) {
          robotPosesRejected.add(observation.pose());
        } else {
          robotPosesAccepted.add(observation.pose());
        }

        // Skip if rejected
        if (rejectPose) {
          continue;
        }

        // Calculate standard deviations
        double stdDevFactor =
            Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
        double linearStdDev = lineStdDev.getValue() * stdDevFactor * legacyStdDevScale;
        double angularStdDev = angleStdDev.getValue() * stdDevFactor * legacyStdDevScale;
        if (observation.type() == PoseObservationType.MEGATAG_2) {
          linearStdDev *= VisionConstants.linearStdDevMegatag2Factor;
          angularStdDev *= VisionConstants.angularStdDevMegatag2Factor;
        }
        double[] stdDevFactors = VisionConstants.cameraStdDevFactors;
        if (cameraIndex < stdDevFactors.length) {
          linearStdDev *= stdDevFactors[cameraIndex];
          angularStdDev *= stdDevFactors[cameraIndex];
        }

        // Send vision observation
        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }

      // Log camera data
      Logger.recordOutput(
          "Vision/Camera" + cameraIndex + "/TagPoses", tagPoses.toArray(new Pose3d[0]));
      Logger.recordOutput(
          "Vision/Camera" + cameraIndex + "/RobotPoses", robotPoses.toArray(new Pose3d[0]));
      Logger.recordOutput(
          "Vision/Camera" + cameraIndex + "/RobotPosesAccepted",
          robotPosesAccepted.toArray(new Pose3d[0]));
      Logger.recordOutput(
          "Vision/Camera" + cameraIndex + "/RobotPosesRejected",
          robotPosesRejected.toArray(new Pose3d[0]));
      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data
    Logger.recordOutput(
        "Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[allTagPoses.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesAccepted",
        allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesRejected",
        allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));

    fuseRawObservations();

    if (allTagPoses.size() == 0) {
      timeSinceValid++;
    } else {
      for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
        if (inputs[cameraIndex].latestTargetObservation.is3dValid()) {
          xDistanceMeters = inputs[cameraIndex].latestTargetObservation.tagPose().getX();
          yDistanceMeters = inputs[cameraIndex].latestTargetObservation.tagPose().getY();
          zThetaDeg = inputs[cameraIndex].latestTargetObservation.zThetaDeg();
          zThetaDeg += 180;
          if (zThetaDeg > 180) {
            zThetaDeg -= 360;
          }
          Logger.recordOutput("Vision/Summary/ZThetaDeg", zThetaDeg);
          timeSinceValid = 0;
          break;
        }
      }
    }
  }

  /**
   * Corner-level fusion: regroups the logged tag observations into frames and hands all cameras'
   * frames to the estimator together.
   */
  private void fuseRawObservations() {
    if (fusionSink == null && frameListener == null) {
      return;
    }
    List<CameraFrame> frames = new ArrayList<>();
    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      var in = inputs[cameraIndex];
      CameraIntrinsics intrinsics = CameraIntrinsics.fromArrays(in.cameraMatrix, in.distCoeffs);
      // A camera that sees tags but reports no calibration cannot be fused: without its lens
      // model, corner pixels mean nothing. Say so loudly; the legacy pipeline is unaffected.
      uncalibratedAlerts[cameraIndex].set(intrinsics == null && in.tagObservations.length > 0);
      if (intrinsics == null || in.tagObservations.length == 0) {
        continue;
      }
      // Observations arrive in time order, so tags from one frame are adjacent.
      int start = 0;
      while (start < in.tagObservations.length) {
        double timestamp = in.tagObservations[start].timestamp();
        List<CameraFrame.Tag> tags = new ArrayList<>();
        int end = start;
        while (end < in.tagObservations.length
            && in.tagObservations[end].timestamp() == timestamp) {
          var o = in.tagObservations[end++];
          tags.add(
              new CameraFrame.Tag(
                  o.tagId(),
                  new double[] {o.x0(), o.y0(), o.x1(), o.y1(), o.x2(), o.y2(), o.x3(), o.y3()}));
        }
        // The coprocessor's own estimate for this frame is only a starting point for the solve
        // when the robot does not yet know where it is.
        Pose2d seed = null;
        for (var observation : in.poseObservations) {
          if (observation.timestamp() == timestamp) {
            seed = observation.pose().toPose2d();
          }
        }
        frames.add(
            new CameraFrame(cameraIndex, timestamp, in.robotToCamera, intrinsics, tags, seed));
        start = end;
      }
    }
    if (frameListener != null) {
      frameListener.accept(frames);
    }
    FusionResult result = fusionSink == null ? null : fusionSink.addVisionFrames(frames);
    if (result != null) {
      Logger.recordOutput("Vision/Fusion/Status", result.status().toString());
      Logger.recordOutput("Vision/Fusion/TagCount", result.tagCount());
      Logger.recordOutput("Vision/Fusion/CameraCount", result.cameraCount());
      Logger.recordOutput("Vision/Fusion/Chi2PerDof", result.chi2PerDof());
      Logger.recordOutput("Vision/Fusion/ReprojectionRmsPx", result.reprojectionRmsPx());
      Logger.recordOutput("Vision/Fusion/PositionSigmaMeters", result.positionSigmaMeters());
      Logger.recordOutput(
          "Vision/Fusion/HeadingSigmaDeg", Math.toDegrees(result.headingSigmaRad()));
    }
  }

  /**
   * Positions the robot relative to the given tags while they are in view (fused pipeline only).
   * Use this while driving up to whatever the tags are mounted on; clear it afterwards.
   */
  public void setPriorityTags(int... tagIds) {
    if (fusionSink != null) {
      fusionSink.setPriorityTags(Arrays.stream(tagIds).boxed().toList());
    }
  }

  public void clearPriorityTags() {
    setPriorityTags();
  }

  /** Command form of {@link #setPriorityTags}. */
  public Command prioritizeTags(int... tagIds) {
    return new InstantCommand(() -> setPriorityTags(tagIds));
  }

  public Command clearPriorityTagsCommand() {
    return new InstantCommand(this::clearPriorityTags);
  }

  private void setPreferHub(boolean prefer) {
    preferHub = prefer;
    if (prefer) {
      setPriorityTags(VisionIOPhotonVision.hubTags);
    } else {
      clearPriorityTags();
    }
  }

  public Command preferHubTagsOn() {
    return new InstantCommand(() -> setPreferHub(true));
  }

  public Command preferHubTagsOff() {
    return new InstantCommand(() -> setPreferHub(false));
  }

  public Command toggleHubTags() {
    return new InstantCommand(() -> setPreferHub(!preferHub));
  }

  public int getTimeSinceValid() {
    return timeSinceValid;
  }

  public double getxDistanceMeters() {
    return xDistanceMeters;
  }

  public double getyDistanceMeters() {
    return yDistanceMeters;
  }

  public double getFilteredYawDegrees() {
    return zThetaDeg;
  }

  public double getYawAngleDegrees() {
    return zThetaDeg;
  }

  @FunctionalInterface
  public interface VisionConsumer {

    void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
