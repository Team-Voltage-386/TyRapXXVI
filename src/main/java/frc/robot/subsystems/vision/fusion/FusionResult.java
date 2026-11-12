package frc.robot.subsystems.vision.fusion;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * What one call to {@link TagFusionEstimator#update} did, for logging and tuning.
 *
 * @param status what happened to the frames
 * @param timestamp the time the solve refers to, seconds
 * @param pose the estimate at that time (after the update, if one was applied)
 * @param tagCount tag detections used, summed over cameras
 * @param cameraCount cameras that contributed
 * @param chi2PerDof how well the detections fit, 1 being exactly as well as the noise model
 *     predicts
 * @param reprojectionRmsPx RMS corner residual after the solve, pixels
 * @param positionSigmaMeters 1-sigma position uncertainty after the update
 * @param headingSigmaRad 1-sigma heading uncertainty after the update
 */
public record FusionResult(
    Status status,
    double timestamp,
    Pose2d pose,
    int tagCount,
    int cameraCount,
    double chi2PerDof,
    double reprojectionRmsPx,
    double positionSigmaMeters,
    double headingSigmaRad) {

  public enum Status {
    /** No usable detections. */
    NO_DATA,
    /** Detections were consistent with the estimate and were fused in. */
    FUSED,
    /** Detections did not fit well, even on their own; fused in with reduced trust. */
    FUSED_DOWNWEIGHTED,
    /**
     * The cameras agree with each other but not with the estimate. Held back until it happens
     * several times in a row.
     */
    DISAGREEMENT_PENDING,
    /** A persistent disagreement was resolved in the cameras' favor (slip, collision, startup). */
    RELOCALIZED,
    /** Detections were unusable and were discarded. */
    REJECTED
  }

  public boolean applied() {
    return status == Status.FUSED
        || status == Status.FUSED_DOWNWEIGHTED
        || status == Status.RELOCALIZED;
  }
}
