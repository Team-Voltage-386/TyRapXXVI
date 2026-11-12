package frc.robot.subsystems.vision.fusion;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.robot.subsystems.vision.fusion.FusionResult.Status;
import java.util.ArrayList;
import java.util.Collection;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;

/**
 * Field pose estimator that fuses wheel odometry with raw AprilTag corner detections from any
 * number of cameras.
 *
 * <h2>Why not fuse per-camera poses?</h2>
 *
 * The usual pipeline lets each camera solve for its own robot pose and feeds those poses to a
 * filter one at a time. That throws information away twice. A camera looking at one or two distant
 * tags knows its bearing to them precisely and its range and heading poorly, but once that is
 * squeezed into "a pose plus a standard deviation" the filter can no longer tell which part to
 * believe. And when two cameras are mounted slightly differently from what the code thinks, their
 * poses disagree by a constant offset, and a filter fed alternately from each is dragged back and
 * forth for ever.
 *
 * <p>Here every detected corner is a measurement of one shared state, and all cameras are solved
 * together:
 *
 * <ul>
 *   <li>The robot pose (x, y, heading). The robot is assumed to be level on the floor, which is
 *       what makes even a single tag informative.
 *   <li>A small orientation correction for each camera. These absorb mounting error. They are
 *       learned whenever two cameras, or one camera and the odometry, disagree in a way a mounting
 *       error would explain, and once learned the cameras stop disagreeing.
 * </ul>
 *
 * <p>Each update is a maximum-a-posteriori solve: minimize the reprojection error of every corner
 * plus the distance from the odometry prediction, each weighted by how uncertain it is. In
 * Kalman-filter terms this is an iterated EKF update with the corners as the measurement. The
 * estimator is therefore stiff when it is confident (stationary, well localized: new frames barely
 * move it, so no jitter) and fast when it is not (after driving, slipping or being hit: the
 * odometry prediction is uncertain, so the cameras take over within a frame or two). That
 * behaviour comes from the noise model in {@link FusionConfig}, not from a hand-tuned gain.
 *
 * <p>Cameras need not be synchronized. Frames taken at different times are tied together with the
 * wheel odometry between their timestamps.
 *
 * <p>This class has no dependency on the HAL, NetworkTables or PhotonVision and can be exercised in
 * a plain unit test.
 */
public class TagFusionEstimator {

  private static final double MIN_DEPTH = 0.05;
  private static final double TAG_HALF_DIAGONAL = FusionMath.TAG_SIZE_METERS / Math.sqrt(2);

  private final FusionConfig cfg;
  private final int cameraCount;
  private final int n;
  private final Map<Integer, double[]> tagCorners = new HashMap<>();
  private final double fieldLength;
  private final double fieldWidth;

  private final TimeInterpolatableBuffer<Pose2d> odometryBuffer;
  private boolean hasOdometry = false;
  private Pose2d latestOdometry = new Pose2d();
  private double latestOdometryTime = 0.0;

  /** State: x, y, heading, then (rx, ry, rz) for each camera. */
  private final double[] state;

  private double[][] cov;

  /** Odometry reading at the moment the state refers to. */
  private Pose2d odometryAtState = new Pose2d();

  private double stateTime = 0.0;

  private int disagreementCount = 0;
  private Set<Integer> priorityTags = Set.of();
  private boolean priorityWasVisible = false;
  private double lastPriorityChange = Double.NEGATIVE_INFINITY;

  // Scratch for the solve currently in progress.
  private int frameCount;
  private int[] frameCamera;
  private double[] frameDx;
  private double[] frameDy;
  private double[] frameDtheta;
  private double[][] frameBaseRot;
  private double[][] frameRot;
  private double[] frameCamX;
  private double[] frameCamY;
  private double[] frameCamZ;
  private int cornerCount;
  private int[] cornerFrame;
  private double[] cornerPx;
  private double[] cornerPy;
  private double[] cornerPz;
  private double[] cornerMx;
  private double[] cornerMy;
  private double[] cornerInvSigma;
  private double[] cornerInvSigmaCommon;
  private double[] cornerInvSigmaCommonVertical;
  private double lastRawSumSqPx;
  private double[] cornerFocal;
  private final double[] projection = new double[2];

  /**
   * @param layout where the tags are
   * @param cameraCount number of cameras; frames must use indices below this
   * @param config noise model; read on every update, so it may be adjusted while running
   */
  public TagFusionEstimator(AprilTagFieldLayout layout, int cameraCount, FusionConfig config) {
    this.cfg = config;
    this.cameraCount = cameraCount;
    this.n = 3 + 3 * cameraCount;
    this.fieldLength = layout.getFieldLength();
    this.fieldWidth = layout.getFieldWidth();
    for (AprilTag tag : layout.getTags()) {
      layout
          .getTagPose(tag.ID)
          .ifPresent(pose -> tagCorners.put(tag.ID, FusionMath.tagCorners(pose)));
    }
    odometryBuffer = TimeInterpolatableBuffer.createBuffer(config.historySeconds);
    state = new double[n];
    cov = new double[n][n];
    // Until told otherwise the robot could be anywhere.
    cov[0][0] = 100.0;
    cov[1][1] = 100.0;
    cov[2][2] = Math.PI * Math.PI;
    for (int i = 3; i < n; i++) {
      cov[i][i] = cfg.mountSigmaRad * cfg.mountSigmaRad;
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Odometry and pose access
  // ---------------------------------------------------------------------------------------------

  /**
   * Records a wheel-odometry sample. Call this for every odometry update, in time order.
   *
   * @param timestamp seconds
   * @param odometryPose pose from wheel encoders and gyro alone, with no vision correction; only
   *     its changes matter, so its origin is arbitrary
   */
  public void addOdometry(double timestamp, Pose2d odometryPose) {
    if (!hasOdometry) {
      hasOdometry = true;
      odometryAtState = odometryPose;
      stateTime = timestamp;
    }
    odometryBuffer.addSample(timestamp, odometryPose);
    latestOdometry = odometryPose;
    latestOdometryTime = timestamp;
  }

  /** Current best estimate of the robot's field pose. */
  public Pose2d getPose() {
    return statePose().plus(new Transform2d(odometryAtState, latestOdometry));
  }

  /** Estimated field pose at a past time, if it is still in the history. */
  public Optional<Pose2d> sampleAt(double timestamp) {
    if (!hasOdometry || timestamp < latestOdometryTime - cfg.historySeconds) {
      return Optional.empty();
    }
    return odometryBuffer
        .getSample(timestamp)
        .map(odom -> statePose().plus(new Transform2d(odometryAtState, odom)));
  }

  /** The raw wheel-odometry reading at a past time, if it is still in the history. */
  public Optional<Pose2d> sampleOdometry(double timestamp) {
    if (!hasOdometry || timestamp < latestOdometryTime - cfg.historySeconds) {
      return Optional.empty();
    }
    return odometryBuffer.getSample(timestamp);
  }

  /** Forces the estimate to a known pose, for example at the start of autonomous. */
  public void resetPose(Pose2d pose) {
    state[0] = pose.getX();
    state[1] = pose.getY();
    state[2] = pose.getRotation().getRadians();
    odometryAtState = latestOdometry;
    stateTime = latestOdometryTime;
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < n; j++) {
        cov[i][j] = 0.0;
        cov[j][i] = 0.0;
      }
    }
    cov[0][0] = cfg.resetSigmaMeters * cfg.resetSigmaMeters;
    cov[1][1] = cov[0][0];
    cov[2][2] = cfg.resetSigmaRad * cfg.resetSigmaRad;
    disagreementCount = 0;
  }

  /** 1-sigma position uncertainty, meters. */
  public double getPositionSigma() {
    return Math.sqrt(cov[0][0] + cov[1][1]);
  }

  /** 1-sigma heading uncertainty, radians. */
  public double getHeadingSigma() {
    return Math.sqrt(cov[2][2]);
  }

  /** True once the estimate has been pinned down by tags or an explicit reset. */
  public boolean isLocalized() {
    return getPositionSigma() < cfg.lostSigmaMeters;
  }

  /**
   * The orientation correction learned for a camera: a rotation vector in the camera's own frame
   * (x forward, y left, z up), radians.
   */
  public double[] getMountCorrection(int cameraIndex) {
    int o = 3 + 3 * cameraIndex;
    return new double[] {state[o], state[o + 1], state[o + 2]};
  }

  /** 1-sigma uncertainty of a camera's orientation correction, radians per axis. */
  public double[] getMountCorrectionSigma(int cameraIndex) {
    int o = 3 + 3 * cameraIndex;
    return new double[] {
      Math.sqrt(cov[o][o]), Math.sqrt(cov[o + 1][o + 1]), Math.sqrt(cov[o + 2][o + 2])
    };
  }

  /**
   * Chooses tags to position against. While any of them is in view they are treated as exactly
   * where the layout says, and all other tags are down-weighted by {@link
   * FusionConfig#nonPriorityWeight}. The effect is that the pose becomes accurate relative to
   * those tags, which is what matters when driving up to whatever they are mounted on.
   *
   * @param tagIds the tags to favor; empty to treat all tags alike
   */
  public void setPriorityTags(Collection<Integer> tagIds) {
    Set<Integer> next = Set.copyOf(tagIds);
    if (next.equals(priorityTags)) {
      return;
    }
    priorityTags = next;
  }

  public Set<Integer> getPriorityTags() {
    return priorityTags;
  }

  private Pose2d statePose() {
    return new Pose2d(state[0], state[1], new Rotation2d(state[2]));
  }

  // ---------------------------------------------------------------------------------------------
  // Time update
  // ---------------------------------------------------------------------------------------------

  private void propagateTo(double timestamp) {
    if (!hasOdometry || timestamp <= stateTime) {
      return;
    }
    Optional<Pose2d> sample = odometryBuffer.getSample(timestamp);
    if (sample.isEmpty()) {
      return;
    }
    Pose2d before = statePose();
    Transform2d delta = new Transform2d(odometryAtState, sample.get());
    Pose2d after = before.plus(delta);
    double dt = timestamp - stateTime;
    double dist = delta.getTranslation().getNorm();
    double dtheta = Math.abs(delta.getRotation().getRadians());

    // A heading error swings everything driven since: transport the covariance through
    // x' = x + R(theta) d.
    double a = -(after.getY() - before.getY());
    double b = after.getX() - before.getX();
    for (int j = 0; j < n; j++) {
      cov[0][j] += a * cov[2][j];
      cov[1][j] += b * cov[2][j];
    }
    for (int i = 0; i < n; i++) {
      cov[i][0] += a * cov[i][2];
      cov[i][1] += b * cov[i][2];
    }

    double qPos =
        square(cfg.odometrySigmaPerMeter * dist) + square(cfg.positionDriftMetersPerSqrtSec) * dt;
    double qRot =
        square(cfg.headingSigmaPerRadian * dtheta) + square(cfg.headingDriftRadPerSqrtSec) * dt;
    cov[0][0] += qPos;
    cov[1][1] += qPos;
    cov[2][2] += qRot;
    double mountCap = square(cfg.mountSigmaRad);
    double qMount = square(cfg.mountDriftRadPerSqrtSec) * dt;
    for (int i = 3; i < n; i++) {
      if (cov[i][i] + qMount < mountCap) {
        cov[i][i] += qMount;
      }
    }

    state[0] = after.getX();
    state[1] = after.getY();
    state[2] = after.getRotation().getRadians();
    odometryAtState = sample.get();
    stateTime = timestamp;
  }

  // ---------------------------------------------------------------------------------------------
  // Measurement update
  // ---------------------------------------------------------------------------------------------

  /**
   * Fuses a batch of camera frames. Pass everything that arrived since the last call, from all
   * cameras, in one batch.
   */
  public FusionResult update(List<CameraFrame> frames) {
    if (!hasOdometry) {
      return noData();
    }

    // Keep frames that are usable and still inside the odometry history.
    List<CameraFrame> usable = new ArrayList<>();
    double refTime = stateTime;
    for (CameraFrame frame : frames) {
      if (frame.intrinsics() == null
          || frame.cameraIndex() < 0
          || frame.cameraIndex() >= cameraCount
          || frame.tags().isEmpty()
          || frame.timestamp() < latestOdometryTime - cfg.historySeconds) {
        continue;
      }
      usable.add(frame);
      refTime = Math.max(refTime, frame.timestamp());
    }
    if (usable.isEmpty()) {
      return noData();
    }
    refTime = Math.min(refTime, latestOdometryTime);
    propagateTo(refTime);

    boolean lost = !isLocalized();
    if (!buildProblem(usable, lost)) {
      return noData();
    }
    int m = 2 * cornerCount;

    double[][] priorInfo = FusionMath.invertSpd(cov);
    if (priorInfo == null) {
      // Should not happen; recover by forgetting the correlations.
      resetCovarianceDiagonal();
      priorInfo = FusionMath.invertSpd(cov);
    }

    Solution anchored = lost ? null : solve(state, priorInfo, state, 1.0);
    double anchoredChi2 = anchored == null ? Double.POSITIVE_INFINITY : anchored.cost / m;

    if (anchored != null && anchoredChi2 <= cfg.consistencyGate) {
      disagreementCount = 0;
      return accept(anchored, Status.FUSED, m, usable);
    }

    // The detections do not fit the current estimate. Ask what the cameras say on their own, by
    // loosening the pose prior and starting from each plausible pose.
    double[][] loose = FusionMath.copy(cov);
    loose[0][0] += 9.0;
    loose[1][1] += 9.0;
    loose[2][2] += Math.PI * Math.PI;
    double[][] looseInfo = FusionMath.invertSpd(loose);
    Solution free = anchored == null ? null : solve(state, looseInfo, anchored.z, 1.0);
    for (double[] seed : seedStates(usable)) {
      Solution candidate = solve(state, looseInfo, seed, 1.0);
      if (candidate != null && (free == null || candidate.cost < free.cost)) {
        free = candidate;
      }
    }
    double freeChi2 = free == null ? Double.POSITIVE_INFINITY : free.cost / m;

    if (free == null || freeChi2 > cfg.rejectGate || !insideField(free.z)) {
      if (anchored == null || anchoredChi2 > cfg.rejectGate) {
        return result(Status.REJECTED, usable, Math.min(anchoredChi2, freeChi2), Double.NaN);
      }
      free = null;
    }

    boolean camerasAgree =
        free != null && freeChi2 <= cfg.consistencyGate && (lost || freeChi2 < 0.5 * anchoredChi2);
    if (camerasAgree) {
      // The cameras are self-consistent and the estimate is the odd one out.
      if (!lost && ++disagreementCount < cfg.slipConfirmUpdates) {
        return result(Status.DISAGREEMENT_PENDING, usable, anchoredChi2, Double.NaN);
      }
      disagreementCount = 0;
      return accept(free, Status.RELOCALIZED, m, usable);
    }

    // The detections do not even agree among themselves as well as the noise model expects (a
    // misplaced tag, a bumped camera, the robot tilted on a bump). Use them, but only as far as
    // their own scatter justifies.
    disagreementCount = 0;
    if (lost) {
      return result(Status.REJECTED, usable, freeChi2, Double.NaN);
    }
    double inflate = Math.max(1.0, Math.min(anchoredChi2, freeChi2));
    Solution cautious = solve(state, priorInfo, state, 1.0 / inflate);
    if (cautious == null) {
      return result(Status.REJECTED, usable, anchoredChi2, Double.NaN);
    }
    return accept(cautious, Status.FUSED_DOWNWEIGHTED, m, usable);
  }

  /**
   * Fuses an externally computed pose (for example a simulator's ground truth, or another
   * localization source).
   */
  public void addPoseMeasurement(
      Pose2d pose, double timestamp, double sigmaX, double sigmaY, double sigmaTheta) {
    if (!hasOdometry) {
      return;
    }
    propagateTo(Math.min(timestamp, latestOdometryTime));
    Optional<Pose2d> predicted = sampleAt(Math.min(timestamp, latestOdometryTime));
    if (predicted.isEmpty()) {
      return;
    }
    double[] innovation = {
      pose.getX() - predicted.get().getX(),
      pose.getY() - predicted.get().getY(),
      FusionMath.wrap(pose.getRotation().getRadians() - predicted.get().getRotation().getRadians())
    };
    double[] r = {
      Math.max(sigmaX * sigmaX, 1e-8),
      Math.max(sigmaY * sigmaY, 1e-8),
      Math.max(sigmaTheta * sigmaTheta, 1e-8)
    };
    double[][] s = new double[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        s[i][j] = cov[i][j] + (i == j ? r[i] : 0.0);
      }
    }
    double[][] sInv = FusionMath.invertSpd(s);
    if (sInv == null) {
      return;
    }
    // K = P H^T S^-1 with H selecting the pose
    double[][] gain = new double[n][3];
    for (int i = 0; i < n; i++) {
      for (int j = 0; j < 3; j++) {
        double sum = 0;
        for (int k = 0; k < 3; k++) {
          sum += cov[i][k] * sInv[k][j];
        }
        gain[i][j] = sum;
      }
    }
    for (int i = 0; i < n; i++) {
      for (int j = 0; j < 3; j++) {
        state[i] += gain[i][j] * innovation[j];
      }
    }
    state[2] = FusionMath.wrap(state[2]);
    double[][] next = new double[n][n];
    for (int i = 0; i < n; i++) {
      for (int j = 0; j < n; j++) {
        double sum = cov[i][j];
        for (int k = 0; k < 3; k++) {
          sum -= gain[i][k] * cov[k][j];
        }
        next[i][j] = sum;
      }
    }
    cov = symmetrized(next);
  }

  // ---------------------------------------------------------------------------------------------
  // Problem setup
  // ---------------------------------------------------------------------------------------------

  /** Flattens the frames into per-corner arrays. Returns false if nothing usable remains. */
  private boolean buildProblem(List<CameraFrame> frames, boolean lost) {
    Pose2d odomRef = odometryAtState;
    int maxCorners = 0;
    for (CameraFrame frame : frames) {
      maxCorners += 4 * frame.tags().size();
    }
    int f = frames.size();
    frameCamera = new int[f];
    frameDx = new double[f];
    frameDy = new double[f];
    frameDtheta = new double[f];
    frameBaseRot = new double[f][];
    frameRot = new double[f][9];
    frameCamX = new double[f];
    frameCamY = new double[f];
    frameCamZ = new double[f];
    cornerFrame = new int[maxCorners];
    cornerPx = new double[maxCorners];
    cornerPy = new double[maxCorners];
    cornerPz = new double[maxCorners];
    cornerMx = new double[maxCorners];
    cornerMy = new double[maxCorners];
    cornerInvSigma = new double[maxCorners];
    cornerInvSigmaCommon = new double[maxCorners];
    cornerInvSigmaCommonVertical = new double[maxCorners];
    cornerFocal = new double[maxCorners];
    frameCount = 0;
    cornerCount = 0;

    boolean priorityVisible = false;
    if (!priorityTags.isEmpty()) {
      for (CameraFrame frame : frames) {
        for (CameraFrame.Tag tag : frame.tags()) {
          if (priorityTags.contains(tag.id()) && tagCorners.containsKey(tag.id())) {
            priorityVisible = true;
          }
        }
      }
    }

    // Positioning relative to the priority tags is a change of reference frame: they, and whatever
    // they are mounted on, may be centimeters from where the rest of the field implies. The
    // moment they come into view, admit that much uncertainty, so the estimate moves onto them
    // within a few frames instead of creeping there.
    if (priorityVisible != priorityWasVisible
        && stateTime - lastPriorityChange > cfg.priorityReanchorHoldoffSeconds) {
      double extra = cfg.tagSigmaMeters * cfg.tagSigmaMeters;
      cov[0][0] += extra;
      cov[1][1] += extra;
      lastPriorityChange = stateTime;
    }
    priorityWasVisible = priorityVisible;

    double[] normalized = new double[2];
    for (CameraFrame frame : frames) {
      Optional<Pose2d> odom = odometryBuffer.getSample(frame.timestamp());
      if (odom.isEmpty()) {
        continue;
      }
      Transform2d delta = new Transform2d(odomRef, odom.get());
      int fi = frameCount;
      frameCamera[fi] = frame.cameraIndex();
      frameDx[fi] = delta.getX();
      frameDy[fi] = delta.getY();
      frameDtheta[fi] = delta.getRotation().getRadians();
      frameBaseRot[fi] = FusionMath.rotationMatrix(frame.robotToCamera().getRotation());
      frameCamX[fi] = frame.robotToCamera().getX();
      frameCamY[fi] = frame.robotToCamera().getY();
      frameCamZ[fi] = frame.robotToCamera().getZ();

      // Camera position on the field, for ranging the tags. When lost, use the frame's own seed.
      Pose2d robotAtFrame =
          (lost && frame.seedPose() != null) ? frame.seedPose() : statePose().plus(delta);
      double cos = robotAtFrame.getRotation().getCos();
      double sin = robotAtFrame.getRotation().getSin();
      double camFieldX = robotAtFrame.getX() + cos * frameCamX[fi] - sin * frameCamY[fi];
      double camFieldY = robotAtFrame.getY() + sin * frameCamX[fi] + cos * frameCamY[fi];

      double focal = frame.intrinsics().focal();
      int before = cornerCount;
      for (CameraFrame.Tag tag : frame.tags()) {
        double[] corners = tagCorners.get(tag.id());
        if (corners == null || tag.corners() == null || tag.corners().length != 8) {
          continue;
        }
        boolean priority = priorityTags.contains(tag.id());
        double weight = (priorityVisible && !priority) ? cfg.nonPriorityWeight : 1.0;
        if (weight <= 0.0) {
          continue;
        }
        double centerX = 0.25 * (corners[0] + corners[3] + corners[6] + corners[9]);
        double centerY = 0.25 * (corners[1] + corners[4] + corners[7] + corners[10]);
        double centerZ = 0.25 * (corners[2] + corners[5] + corners[8] + corners[11]);
        double range =
            Math.sqrt(
                square(centerX - camFieldX)
                    + square(centerY - camFieldY)
                    + square(centerZ - frameCamZ[fi]));
        if (range > cfg.maxTagDistanceMeters) {
          continue;
        }
        range = Math.max(range, 0.3);
        double tagSigma = priority ? cfg.priorityTagSigmaMeters : cfg.tagSigmaMeters;
        // A misplaced tag shifts all four of its corners together. So the residuals are split
        // (see residuals()) into the tag's common shift, which carries the placement error, and
        // its shape, which does not and is good to pixel accuracy.
        double pixelVariance = square(cfg.cornerSigmaPx / focal);
        double invSigma =
            Math.sqrt(
                weight
                    / (pixelVariance + square(cfg.tagTwistSigmaRad * TAG_HALF_DIAGONAL / range)));
        // Prioritizing a tag means positioning relative to it across the floor. Its height is
        // no better known than any other tag's, and to a level robot a tag that is too high
        // looks like a tag at a different range, so the vertical shift keeps the ordinary sigma.
        double invSigmaCommonVertical =
            Math.sqrt(
                weight
                    / (pixelVariance
                        + 4.0 * cfg.tagErrorRepeatFactor * square(cfg.tagSigmaMeters / range)));
        double invSigmaCommon =
            Math.sqrt(
                weight
                    / (pixelVariance + 4.0 * cfg.tagErrorRepeatFactor * square(tagSigma / range)));
        for (int c = 0; c < 4; c++) {
          frame
              .intrinsics()
              .pixelToNormalized(tag.corners()[2 * c], tag.corners()[2 * c + 1], normalized);
          int k = cornerCount++;
          cornerFrame[k] = fi;
          cornerPx[k] = corners[3 * c];
          cornerPy[k] = corners[3 * c + 1];
          cornerPz[k] = corners[3 * c + 2];
          cornerMx[k] = normalized[0];
          cornerMy[k] = normalized[1];
          cornerInvSigma[k] = invSigma;
          cornerInvSigmaCommon[k] = invSigmaCommon;
          cornerInvSigmaCommonVertical[k] = invSigmaCommonVertical;
          cornerFocal[k] = focal;
        }
      }
      if (cornerCount > before) {
        frameCount++;
      }
    }
    return cornerCount > 0;
  }

  /** Starting points for a solve that cannot rely on the current estimate. */
  private List<double[]> seedStates(List<CameraFrame> frames) {
    List<double[]> seeds = new ArrayList<>();
    for (CameraFrame frame : frames) {
      if (frame.seedPose() == null) {
        continue;
      }
      Optional<Pose2d> odom = odometryBuffer.getSample(frame.timestamp());
      if (odom.isEmpty()) {
        continue;
      }
      // Carry the seed from the frame's time to the reference time.
      Pose2d atRef = frame.seedPose().plus(new Transform2d(odom.get(), odometryAtState));
      double[] seed = state.clone();
      seed[0] = atRef.getX();
      seed[1] = atRef.getY();
      seed[2] = atRef.getRotation().getRadians();
      seeds.add(seed);
    }
    return seeds;
  }

  // ---------------------------------------------------------------------------------------------
  // Solver
  // ---------------------------------------------------------------------------------------------

  private static final class Solution {
    double[] z;
    double cost;
    double[][] hessian;
    double rmsPx;
  }

  /**
   * Whitened reprojection residuals at z.
   *
   * @return false if any corner is behind its camera
   */
  private boolean residuals(double[] z, double[] out) {
    double cos = Math.cos(z[2]);
    double sin = Math.sin(z[2]);
    int lastFrame = -1;
    double rx = 0;
    double ry = 0;
    double rc = 1;
    double rs = 0;
    double rawSumSq = 0;
    for (int k = 0; k < cornerCount; k++) {
      int fi = cornerFrame[k];
      if (fi != lastFrame) {
        lastFrame = fi;
        int o = 3 + 3 * frameCamera[fi];
        FusionMath.applyLocalRotation(frameBaseRot[fi], z[o], z[o + 1], z[o + 2], frameRot[fi]);
        rx = z[0] + cos * frameDx[fi] - sin * frameDy[fi];
        ry = z[1] + sin * frameDx[fi] + cos * frameDy[fi];
        double heading = z[2] + frameDtheta[fi];
        rc = Math.cos(heading);
        rs = Math.sin(heading);
      }
      double depth =
          FusionMath.project(
              rx,
              ry,
              rc,
              rs,
              frameRot[fi],
              frameCamX[fi],
              frameCamY[fi],
              frameCamZ[fi],
              cornerPx[k],
              cornerPy[k],
              cornerPz[k],
              projection);
      if (!(depth > MIN_DEPTH)) {
        return false;
      }
      out[2 * k] = projection[0] - cornerMx[k];
      out[2 * k + 1] = projection[1] - cornerMy[k];
      if ((k & 3) == 3) {
        // All four corners of this tag are in. Rotate them (an orthonormal Hadamard transform, so
        // pixel noise stays white) into one common-shift component and three shape components.
        int b = 2 * (k - 3);
        double focal = cornerFocal[k];
        for (int axis = 0; axis < 2; axis++) {
          double e0 = out[b + axis];
          double e1 = out[b + 2 + axis];
          double e2 = out[b + 4 + axis];
          double e3 = out[b + 6 + axis];
          rawSumSq += (e0 * e0 + e1 * e1 + e2 * e2 + e3 * e3) * focal * focal;
          double commonInvSigma =
              axis == 0 ? cornerInvSigmaCommon[k] : cornerInvSigmaCommonVertical[k];
          out[b + axis] = 0.5 * (e0 + e1 + e2 + e3) * commonInvSigma;
          out[b + 2 + axis] = 0.5 * (e0 - e1 + e2 - e3) * cornerInvSigma[k];
          out[b + 4 + axis] = 0.5 * (e0 + e1 - e2 - e3) * cornerInvSigma[k];
          out[b + 6 + axis] = 0.5 * (e0 - e1 - e2 + e3) * cornerInvSigma[k];
        }
      }
    }
    lastRawSumSqPx = rawSumSq;
    return true;
  }

  private double robustCost(double[] r, int m, double scale) {
    double k = cfg.huberSigmas;
    double cost = 0;
    for (int i = 0; i < m; i++) {
      double a = Math.abs(r[i]);
      cost += a <= k ? a * a : 2 * k * a - k * k;
    }
    return cost * scale;
  }

  private double priorCost(double[] z, double[] mean, double[][] info, double[] diff) {
    for (int i = 0; i < n; i++) {
      diff[i] = z[i] - mean[i];
    }
    diff[2] = FusionMath.wrap(diff[2]);
    double cost = 0;
    for (int i = 0; i < n; i++) {
      double row = 0;
      for (int j = 0; j < n; j++) {
        row += info[i][j] * diff[j];
      }
      cost += diff[i] * row;
    }
    return cost;
  }

  /**
   * Levenberg-Marquardt on: robust reprojection cost + (z - mean)' info (z - mean).
   *
   * @param measurementScale multiplies the information of every corner; below 1 to distrust them
   * @return the minimum, or null if the start is not viable
   */
  private Solution solve(double[] mean, double[][] info, double[] start, double measurementScale) {
    int m = 2 * cornerCount;
    double[] z = start.clone();
    double[] r = new double[m];
    double[] rStep = new double[m];
    double[] diff = new double[n];
    if (!residuals(z, r)) {
      return null;
    }
    double cost = robustCost(r, m, measurementScale) + priorCost(z, mean, info, diff);

    // Only the pose and the cameras present have a nonzero Jacobian.
    boolean[] active = new boolean[n];
    active[0] = true;
    active[1] = true;
    active[2] = true;
    for (int fi = 0; fi < frameCount; fi++) {
      int o = 3 + 3 * frameCamera[fi];
      active[o] = true;
      active[o + 1] = true;
      active[o + 2] = true;
    }
    double[][] jac = new double[n][];
    for (int p = 0; p < n; p++) {
      if (active[p]) {
        jac[p] = new double[m];
      }
    }
    double[][] hessian = new double[n][n];
    double[] gradient = new double[n];
    double[][] damped = new double[n][n];
    double[] step = new double[n];
    double[] trial = new double[n];
    double lambda = 1e-4;
    double huber = cfg.huberSigmas;

    for (int iteration = 0; iteration < 12; iteration++) {
      // Numerical Jacobian of the whitened residuals.
      final double h = 1e-6;
      for (int p = 0; p < n; p++) {
        if (!active[p]) {
          continue;
        }
        double saved = z[p];
        z[p] = saved + h;
        boolean ok = residuals(z, rStep);
        z[p] = saved;
        if (!ok) {
          return null;
        }
        double[] column = jac[p];
        for (int i = 0; i < m; i++) {
          column[i] = (rStep[i] - r[i]) / h;
        }
      }
      // Normal equations with Huber weights.
      priorCost(z, mean, info, diff);
      for (int p = 0; p < n; p++) {
        double g = 0;
        for (int q = 0; q < n; q++) {
          g += info[p][q] * diff[q];
        }
        gradient[p] = g;
        System.arraycopy(info[p], 0, hessian[p], 0, n);
      }
      for (int p = 0; p < n; p++) {
        if (!active[p]) {
          continue;
        }
        double[] jp = jac[p];
        double g = 0;
        for (int i = 0; i < m; i++) {
          double a = Math.abs(r[i]);
          double w = a <= huber ? 1.0 : huber / a;
          g += w * jp[i] * r[i];
        }
        gradient[p] += measurementScale * g;
        for (int q = p; q < n; q++) {
          if (!active[q]) {
            continue;
          }
          double[] jq = jac[q];
          double sum = 0;
          for (int i = 0; i < m; i++) {
            double a = Math.abs(r[i]);
            double w = a <= huber ? 1.0 : huber / a;
            sum += w * jp[i] * jq[i];
          }
          sum *= measurementScale;
          hessian[p][q] += sum;
          if (q != p) {
            hessian[q][p] += sum;
          }
        }
      }

      boolean improved = false;
      double stepNorm = 0;
      for (int attempt = 0; attempt < 8; attempt++) {
        for (int p = 0; p < n; p++) {
          System.arraycopy(hessian[p], 0, damped[p], 0, n);
          damped[p][p] *= 1 + lambda;
          step[p] = -gradient[p];
        }
        if (!FusionMath.cholesky(damped)) {
          lambda *= 10;
          continue;
        }
        FusionMath.choleskySolve(damped, step);
        for (int p = 0; p < n; p++) {
          trial[p] = z[p] + step[p];
        }
        if (residuals(trial, rStep)) {
          double trialCost =
              robustCost(rStep, m, measurementScale) + priorCost(trial, mean, info, diff);
          if (trialCost <= cost) {
            System.arraycopy(trial, 0, z, 0, n);
            System.arraycopy(rStep, 0, r, 0, m);
            double gain = cost - trialCost;
            cost = trialCost;
            lambda = Math.max(lambda * 0.3, 1e-9);
            improved = true;
            stepNorm = 0;
            for (int p = 0; p < 3; p++) {
              stepNorm = Math.max(stepNorm, Math.abs(step[p]));
            }
            if (gain < 1e-9 * (1 + cost)) {
              stepNorm = 0;
            }
            break;
          }
        }
        lambda *= 10;
      }
      if (!improved || stepNorm < 1e-6) {
        break;
      }
    }

    Solution solution = new Solution();
    z[2] = FusionMath.wrap(z[2]);
    solution.z = z;
    solution.cost = cost;
    solution.hessian = hessian;
    residuals(z, rStep);
    solution.rmsPx = Math.sqrt(lastRawSumSqPx / m);
    return solution;
  }

  private FusionResult accept(Solution solution, Status status, int m, List<CameraFrame> frames) {
    double[][] posterior = FusionMath.invertSpd(solution.hessian);
    if (posterior == null) {
      return result(Status.REJECTED, frames, solution.cost / m, solution.rmsPx);
    }
    System.arraycopy(solution.z, 0, state, 0, n);
    cov = posterior;
    return result(status, frames, solution.cost / m, solution.rmsPx);
  }

  private FusionResult result(Status status, List<CameraFrame> frames, double chi2, double rmsPx) {
    Set<Integer> cameras = new HashSet<>();
    for (int fi = 0; fi < frameCount; fi++) {
      cameras.add(frameCamera[fi]);
    }
    return new FusionResult(
        status,
        stateTime,
        statePose(),
        cornerCount / 4,
        cameras.size(),
        chi2,
        rmsPx,
        getPositionSigma(),
        getHeadingSigma());
  }

  private FusionResult noData() {
    return new FusionResult(
        Status.NO_DATA,
        stateTime,
        statePose(),
        0,
        0,
        Double.NaN,
        Double.NaN,
        getPositionSigma(),
        getHeadingSigma());
  }

  private boolean insideField(double[] z) {
    double margin = 0.5;
    return z[0] > -margin
        && z[0] < fieldLength + margin
        && z[1] > -margin
        && z[1] < fieldWidth + margin;
  }

  private void resetCovarianceDiagonal() {
    for (int i = 0; i < n; i++) {
      double d = Math.max(cov[i][i], 1e-8);
      java.util.Arrays.fill(cov[i], 0.0);
      cov[i][i] = d;
    }
  }

  private static double[][] symmetrized(double[][] a) {
    for (int i = 0; i < a.length; i++) {
      for (int j = i + 1; j < a.length; j++) {
        double v = 0.5 * (a[i][j] + a[j][i]);
        a[i][j] = v;
        a[j][i] = v;
      }
    }
    return a;
  }

  private static double square(double v) {
    return v * v;
  }

  /** The corrected mounting of a camera: its configured rotation with the learned correction. */
  public Rotation3d correctedRotation(Rotation3d configured, int cameraIndex) {
    double[] out = new double[9];
    int o = 3 + 3 * cameraIndex;
    FusionMath.applyLocalRotation(
        FusionMath.rotationMatrix(configured), state[o], state[o + 1], state[o + 2], out);
    return FusionMath.toRotation3d(out);
  }
}
