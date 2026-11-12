package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import org.littletonrobotics.junction.AutoLog;

public interface VisionIO {

  @AutoLog
  class VisionIOInputs {

    public boolean connected = false;
    public TargetObservation latestTargetObservation =
        new TargetObservation(new Rotation2d(), new Rotation2d(), false, new Pose3d(), 0.0);
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public int[] tagIds = new int[0];

    // Raw data for corner-level fusion. Logged, so a match can be replayed through a retuned
    // estimator.
    /** Every tag seen in every frame since the last loop, with its corners in the image. */
    public TagObservation[] tagObservations = new TagObservation[0];

    /** Row-major 3x3 camera matrix; empty until the coprocessor reports a calibration. */
    public double[] cameraMatrix = new double[0];

    /** OpenCV distortion coefficients. */
    public double[] distCoeffs = new double[0];

    /** Where the code believes the camera is mounted. */
    public Transform3d robotToCamera = new Transform3d();
  }

  /** Represents the angle to a simple target, not used for pose estimation. */
  record TargetObservation(
      Rotation2d tx, Rotation2d ty, boolean is3dValid, Pose3d tagPose, double zThetaDeg) {}

  /** Represents a robot pose sample used for pose estimation. */
  record PoseObservation(
      double timestamp,
      Pose3d pose,
      double ambiguity,
      int tagCount,
      double averageTagDistance,
      boolean useCamera,
      boolean favorHubTags,
      PoseObservationType type) {}

  /**
   * One tag in one frame: its four corners in pixels, in PhotonVision's detected-corner order
   * (looking at the tag: bottom-left, bottom-right, top-right, top-left).
   */
  record TagObservation(
      double timestamp,
      int tagId,
      double x0,
      double y0,
      double x1,
      double y1,
      double x2,
      double y2,
      double x3,
      double y3) {}

  enum PoseObservationType {
    MEGATAG_1,
    MEGATAG_2,
    PHOTONVISION
  }

  default void updateInputs(VisionIOInputs inputs) {}
}
