package frc.robot.subsystems.vision.fusion;

/**
 * Noise model and thresholds for {@link TagFusionEstimator}.
 *
 * <p>These are physical quantities, not gains. Each one answers "how wrong can this be?", and the
 * estimator works out from them how far to trust each camera, tag and wheel. Set them to honest
 * values for the robot and field at hand; do not tune them to make the pose look smooth.
 */
public class FusionConfig {

  // --- Measurement noise -----------------------------------------------------------------------

  /** Random error of a detected tag corner, pixels (1 sigma). */
  public double cornerSigmaPx = 0.7;

  /**
   * How far a tag may be from where the layout says it is, meters (1 sigma). About 0.01 for a
   * welded competition field; 0.03 or more for a practice field built with a tape measure.
   */
  public double tagSigmaMeters = 0.02;

  /**
   * How far a tag may be twisted from the orientation the layout gives it, radians (1 sigma).
   * About 0.3 degrees for a welded field, 1.5 for a hand-built one.
   */
  public double tagTwistSigmaRad = Math.toRadians(1.0);

  /**
   * Placement error assumed for priority tags. The robot is being positioned relative to these, so
   * by definition they are where they are.
   */
  public double priorityTagSigmaMeters = 0.003;

  /**
   * While any priority tag is in view, the information from every other tag is multiplied by this.
   * 1 leaves them alone, 0 ignores them entirely.
   */
  public double nonPriorityWeight = 0.1;

  /**
   * Priority tags flickering in and out of view must not re-open the estimate every time; after
   * one re-anchoring, wait this long before another.
   */
  public double priorityReanchorHoldoffSeconds = 1.0;

  /**
   * A tag's placement error is the same in every frame, so it does not average away the way pixel
   * noise does. This multiplies its variance to stop the filter from counting the same wrong tag as
   * fresh evidence 30 times a second.
   */
  public double tagErrorRepeatFactor = 1.0;

  /** Tags farther than this from the camera are ignored, meters. */
  public double maxTagDistanceMeters = 7.0;

  /** Huber threshold on a corner residual, in sigmas. */
  public double huberSigmas = 2.5;

  // --- Camera mounting -------------------------------------------------------------------------

  /**
   * How far each camera's true orientation may be from its configured one, radians (1 sigma, per
   * axis). The estimator carries a correction per camera and refines it while driving. Roughly 1
   * degree for a mount measured from CAD, 0.3 degree after running the calibration routine.
   */
  public double mountSigmaRad = Math.toRadians(1.0);

  /** Allows the mount corrections to keep adapting slowly, radians per sqrt(second). */
  public double mountDriftRadPerSqrtSec = Math.toRadians(0.01);

  // --- Odometry --------------------------------------------------------------------------------

  /** Wheel odometry error as a fraction of distance driven. */
  public double odometrySigmaPerMeter = 0.03;

  /** Position random walk when stationary, meters per sqrt(second). Keeps the filter awake. */
  public double positionDriftMetersPerSqrtSec = 0.003;

  /** Gyro error as a fraction of angle turned. */
  public double headingSigmaPerRadian = 0.003;

  /** Gyro drift, radians per sqrt(second). */
  public double headingDriftRadPerSqrtSec = Math.toRadians(0.02);

  // --- Consistency checks ----------------------------------------------------------------------

  /**
   * If the cameras and the current estimate disagree by more than this (chi-squared per degree of
   * freedom), something is wrong with one of them.
   */
  public double consistencyGate = 2.5;

  /**
   * How many updates in a row the cameras must agree with each other but not with the estimate
   * before the estimate is declared wrong (wheel slip, a collision) and replaced.
   */
  public int slipConfirmUpdates = 3;

  /** Frames that fit this badly even on their own are discarded. */
  public double rejectGate = 30.0;

  /** Above this position uncertainty the robot is considered lost, meters. */
  public double lostSigmaMeters = 1.0;

  /** Uncertainty assumed after an explicit pose reset. */
  public double resetSigmaMeters = 0.05;

  public double resetSigmaRad = Math.toRadians(2.0);

  /** Seconds of odometry history kept for matching late camera frames. */
  public double historySeconds = 1.5;
}
