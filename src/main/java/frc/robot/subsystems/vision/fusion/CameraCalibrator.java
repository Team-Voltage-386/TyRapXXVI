package frc.robot.subsystems.vision.fusion;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * Finds where the cameras are really mounted, using nothing but the field's AprilTags and the
 * robot's own wheels and gyro.
 *
 * <p>The robot spins in place and drives a short straight line while every camera records the tags
 * it sees. One solve then finds the six-degree-of-freedom mounting of every camera at once, such
 * that all those sightings are consistent with one rigid robot moving the way the odometry says it
 * moved.
 *
 * <p>Why that motion: a camera's position relative to the robot's center of rotation shows up as
 * the circle it traces while the robot spins, so spinning pins down where each camera is and how
 * it is tilted. But a spin cannot tell "every camera is yawed 1 degree left" from "the robot is
 * facing 1 degree right". Driving straight settles that, because it shows which way the robot
 * calls forward. Spin both ways, so that any timestamp latency error cancels rather than
 * masquerading as yaw.
 *
 * <p>Cameras are calibrated against the tags, so the answer is only as good as the field. Tags
 * that disagree with the rest are reported (see {@link Result#tags}), which doubles as a check on
 * a hand-built practice field.
 */
public class CameraCalibrator {

  /** Per-camera cap on frames used in the solve; more than this adds time, not accuracy. */
  private static final int MAX_FRAMES_PER_CAMERA = 500;

  /**
   * How far a camera's orientation may be from nominal, radians (1 sigma). Loose: orientation is
   * what this routine is for.
   */
  public double rotationPriorRad = Math.toRadians(5.0);

  /**
   * How far a camera's position may be from nominal, meters (1 sigma). Tight on purpose: a tape
   * measure or CAD gives position to a centimeter or two, which is as well as tags can, and an
   * orientation error matters far more because it is multiplied by the distance to the tag.
   */
  public double translationPriorMeters = 0.02;

  private static final double TAG_HALF_DIAGONAL = FusionMath.TAG_SIZE_METERS / Math.sqrt(2);
  private static final int CAMERA_OFFSET = 5;
  private static final int GYRO_SCALE = 3;
  private static final int WHEEL_SCALE = 4;
  private static final double PRIOR_GYRO_SCALE_SIGMA = 0.01;
  private static final double PRIOR_WHEEL_SCALE_SIGMA = 0.03;

  /** continuousTheta is the odometry heading with the wraps at +/-180 degrees removed. */
  private record Sample(CameraFrame frame, Pose2d odometry, double continuousTheta) {}

  private double lastWrappedTheta = 0;
  private double lastContinuousTheta = 0;

  /**
   * How consistently one tag was seen.
   *
   * @param observations number of sightings used
   * @param offsetMeters how far, sideways as seen from the cameras, the tag appears to be from
   *     where the layout puts it (RMS over sightings). A tag several times worse than the rest is
   *     probably misplaced.
   */
  public record TagReport(int observations, double offsetMeters) {}

  /**
   * @param mounts the calibrated robot-to-camera transform of each camera
   * @param rotationSigmaRad 1-sigma uncertainty of each camera's orientation, per axis
   * @param translationSigmaMeters 1-sigma uncertainty of each camera's position, per axis
   * @param framesUsed frames that contributed, per camera; a camera with few frames is not
   *     calibrated and keeps (nearly) its nominal mount
   * @param rmsBeforePx reprojection error with the nominal mounts
   * @param rmsAfterPx reprojection error with the calibrated mounts
   * @param gyroScaleError fraction by which the gyro under-reads rotation (0.002 means a true
   *     360 degree turn reads as about 359.3)
   * @param wheelScaleError fraction by which wheel odometry under-reads distance; a nonzero
   *     value usually means the configured wheel radius is off by that fraction
   * @param tags per-tag consistency, by tag id
   */
  public record Result(
      Transform3d[] mounts,
      double[][] rotationSigmaRad,
      double[][] translationSigmaMeters,
      int[] framesUsed,
      double rmsBeforePx,
      double rmsAfterPx,
      double gyroScaleError,
      double wheelScaleError,
      Map<Integer, TagReport> tags) {

    /** Java source for the calibrated mounts, ready to paste into VisionConstants. */
    public String toJava(String[] cameraNames) {
      StringBuilder out = new StringBuilder();
      for (int i = 0; i < mounts.length; i++) {
        Transform3d m = mounts[i];
        out.append(
            String.format(
                "new CameraConfig(%n    \"%s\",%n    new Transform3d(%n        %.4f, %.4f, %.4f,%n"
                    + "        new Rotation3d(%n            Units.degreesToRadians(%.3f),%n"
                    + "            Units.degreesToRadians(%.3f),%n"
                    + "            Units.degreesToRadians(%.3f)))), // %d frames%n",
                cameraNames[i],
                m.getX(),
                m.getY(),
                m.getZ(),
                Math.toDegrees(m.getRotation().getX()),
                Math.toDegrees(m.getRotation().getY()),
                Math.toDegrees(m.getRotation().getZ()),
                framesUsed[i]));
      }
      return out.toString();
    }
  }

  private final Map<Integer, double[]> tagCorners = new HashMap<>();
  private final Transform3d[] nominal;
  private final FusionConfig cfg;
  private final List<List<Sample>> samples = new ArrayList<>();

  // Flattened problem
  private int cornerCount;
  private int[] cornerCamera;
  private int[] cornerTag;
  private double[] odomX;
  private double[] odomY;
  private double[] odomTheta;
  private double[] pointX;
  private double[] pointY;
  private double[] pointZ;
  private double[] measuredX;
  private double[] measuredY;
  private double[] invSigma;
  private double[] invSigmaCommon;
  private double[] focal;
  private double[] range;
  private double[][] baseRot;
  private double lastRawSumSqPx;
  private final double[] projection = new double[2];

  /**
   * @param layout where the tags are supposed to be
   * @param nominalMounts the configured robot-to-camera transforms, the starting point
   * @param config supplies the pixel-noise and tag-placement figures
   */
  public CameraCalibrator(
      AprilTagFieldLayout layout, Transform3d[] nominalMounts, FusionConfig config) {
    for (AprilTag tag : layout.getTags()) {
      layout
          .getTagPose(tag.ID)
          .ifPresent(pose -> tagCorners.put(tag.ID, FusionMath.tagCorners(pose)));
    }
    nominal = nominalMounts.clone();
    cfg = config;
    for (int i = 0; i < nominal.length; i++) {
      samples.add(new ArrayList<>());
    }
  }

  /**
   * Records one camera frame.
   *
   * @param frame the frame
   * @param wheelOdometryAtFrame wheel-and-gyro odometry (no vision correction) at the frame's
   *     timestamp
   */
  public void addSample(CameraFrame frame, Pose2d wheelOdometryAtFrame) {
    if (frame.intrinsics() == null
        || frame.cameraIndex() < 0
        || frame.cameraIndex() >= nominal.length
        || frame.tags().isEmpty()) {
      return;
    }
    double wrapped = wheelOdometryAtFrame.getRotation().getRadians();
    lastContinuousTheta += FusionMath.wrap(wrapped - lastWrappedTheta);
    lastWrappedTheta = wrapped;
    samples
        .get(frame.cameraIndex())
        .add(new Sample(frame, wheelOdometryAtFrame, lastContinuousTheta));
  }

  public int sampleCount() {
    int total = 0;
    for (List<Sample> list : samples) {
      total += list.size();
    }
    return total;
  }

  /**
   * Solves for the camera mounts.
   *
   * @param fieldPoseOfOdometryOrigin a rough field pose of the odometry frame's origin, that is,
   *     the pose P for which P composed with a wheel-odometry reading gives the robot's field
   *     pose. It is refined by the solve.
   * @return the calibration, or null if there is not enough data
   */
  public Result solve(Pose2d fieldPoseOfOdometryOrigin) {
    int cameras = nominal.length;
    int[] framesUsed = new int[cameras];
    if (!buildProblem(framesUsed) || cornerCount < 40) {
      return null;
    }
    int n = CAMERA_OFFSET + 6 * cameras;
    int m = 2 * cornerCount;
    double[] z = new double[n];
    z[0] = fieldPoseOfOdometryOrigin.getX();
    z[1] = fieldPoseOfOdometryOrigin.getY();
    z[2] = fieldPoseOfOdometryOrigin.getRotation().getRadians();

    double[] priorInfo = new double[n];
    priorInfo[GYRO_SCALE] = 1.0 / (PRIOR_GYRO_SCALE_SIGMA * PRIOR_GYRO_SCALE_SIGMA);
    priorInfo[WHEEL_SCALE] = 1.0 / (PRIOR_WHEEL_SCALE_SIGMA * PRIOR_WHEEL_SCALE_SIGMA);
    for (int c = 0; c < cameras; c++) {
      for (int k = 0; k < 3; k++) {
        priorInfo[CAMERA_OFFSET + 6 * c + k] = 1.0 / (rotationPriorRad * rotationPriorRad);
        priorInfo[CAMERA_OFFSET + 6 * c + 3 + k] =
            1.0 / (translationPriorMeters * translationPriorMeters);
      }
    }

    double[] r = new double[m];
    double[] rStep = new double[m];
    if (!residuals(z, r)) {
      return null;
    }
    double rmsBefore = Math.sqrt(lastRawSumSqPx / m);
    double cost = cost(r, z, priorInfo);
    double[][] jac = new double[n][m];
    double[][] hessian = new double[n][n];
    double[][] damped = new double[n][n];
    double[] gradient = new double[n];
    double[] step = new double[n];
    double[] trial = new double[n];
    double lambda = 1e-3;
    double huber = cfg.huberSigmas;

    for (int iteration = 0; iteration < 30; iteration++) {
      final double h = 1e-6;
      for (int p = 0; p < n; p++) {
        double saved = z[p];
        z[p] = saved + h;
        boolean ok = residuals(z, rStep);
        z[p] = saved;
        if (!ok) {
          return null;
        }
        for (int i = 0; i < m; i++) {
          jac[p][i] = (rStep[i] - r[i]) / h;
        }
      }
      double[] weight = new double[m];
      for (int i = 0; i < m; i++) {
        double a = Math.abs(r[i]);
        weight[i] = a <= huber ? 1.0 : huber / a;
      }
      for (int p = 0; p < n; p++) {
        double g = priorInfo[p] * z[p];
        for (int i = 0; i < m; i++) {
          g += weight[i] * jac[p][i] * r[i];
        }
        gradient[p] = g;
        for (int q = p; q < n; q++) {
          double sum = p == q ? priorInfo[p] : 0.0;
          for (int i = 0; i < m; i++) {
            sum += weight[i] * jac[p][i] * jac[q][i];
          }
          hessian[p][q] = sum;
          hessian[q][p] = sum;
        }
      }

      boolean improved = false;
      double biggest = 0;
      for (int attempt = 0; attempt < 10; attempt++) {
        for (int p = 0; p < n; p++) {
          System.arraycopy(hessian[p], 0, damped[p], 0, n);
          damped[p][p] = damped[p][p] * (1 + lambda) + 1e-12;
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
          double trialCost = cost(rStep, trial, priorInfo);
          if (trialCost <= cost) {
            double gain = cost - trialCost;
            System.arraycopy(trial, 0, z, 0, n);
            System.arraycopy(rStep, 0, r, 0, m);
            cost = trialCost;
            lambda = Math.max(lambda * 0.3, 1e-9);
            improved = true;
            for (int p = 0; p < n; p++) {
              biggest = Math.max(biggest, Math.abs(step[p]));
            }
            if (gain < 1e-10 * (1 + cost)) {
              biggest = 0;
            }
            break;
          }
        }
        lambda *= 10;
      }
      if (!improved || biggest < 1e-7) {
        break;
      }
    }

    residuals(z, r);
    double rmsAfter = Math.sqrt(lastRawSumSqPx / m);

    // Uncertainty from the curvature at the solution, scaled by how well the data actually fit.
    double[][] covariance = FusionMath.invertSpd(hessian);
    double fitScale = Math.max(1.0, cost / m);
    Transform3d[] mounts = new Transform3d[cameras];
    double[][] rotSigma = new double[cameras][3];
    double[][] transSigma = new double[cameras][3];
    double[] rot = new double[9];
    for (int c = 0; c < cameras; c++) {
      int o = CAMERA_OFFSET + 6 * c;
      FusionMath.applyLocalRotation(baseRot[c], z[o], z[o + 1], z[o + 2], rot);
      mounts[c] =
          new Transform3d(
              nominal[c].getTranslation().plus(new Translation3d(z[o + 3], z[o + 4], z[o + 5])),
              FusionMath.toRotation3d(rot));
      for (int k = 0; k < 3; k++) {
        rotSigma[c][k] =
            covariance == null ? Double.NaN : Math.sqrt(covariance[o + k][o + k] * fitScale);
        transSigma[c][k] =
            covariance == null
                ? Double.NaN
                : Math.sqrt(covariance[o + 3 + k][o + 3 + k] * fitScale);
      }
    }

    return new Result(
        mounts,
        rotSigma,
        transSigma,
        framesUsed,
        rmsBefore,
        rmsAfter,
        z[GYRO_SCALE],
        z[WHEEL_SCALE],
        tagReports(r));
  }

  private double cost(double[] r, double[] z, double[] priorInfo) {
    double k = cfg.huberSigmas;
    double cost = 0;
    for (double value : r) {
      double a = Math.abs(value);
      cost += a <= k ? a * a : 2 * k * a - k * k;
    }
    for (int p = 3; p < z.length; p++) {
      cost += priorInfo[p] * z[p] * z[p];
    }
    return cost;
  }

  private boolean buildProblem(int[] framesUsed) {
    int cameras = nominal.length;
    List<Sample> chosen = new ArrayList<>();
    int maxCorners = 0;
    for (int c = 0; c < cameras; c++) {
      List<Sample> list = samples.get(c);
      int stride = Math.max(1, (int) Math.ceil(list.size() / (double) MAX_FRAMES_PER_CAMERA));
      for (int i = 0; i < list.size(); i += stride) {
        chosen.add(list.get(i));
        maxCorners += 4 * list.get(i).frame().tags().size();
      }
    }
    cornerCamera = new int[maxCorners];
    cornerTag = new int[maxCorners];
    odomX = new double[maxCorners];
    odomY = new double[maxCorners];
    odomTheta = new double[maxCorners];
    pointX = new double[maxCorners];
    pointY = new double[maxCorners];
    pointZ = new double[maxCorners];
    measuredX = new double[maxCorners];
    measuredY = new double[maxCorners];
    invSigma = new double[maxCorners];
    invSigmaCommon = new double[maxCorners];
    focal = new double[maxCorners];
    range = new double[maxCorners];
    baseRot = new double[cameras][];
    for (int c = 0; c < cameras; c++) {
      baseRot[c] = FusionMath.rotationMatrix(nominal[c].getRotation());
    }
    cornerCount = 0;
    Map<Integer, Integer> sightings = new HashMap<>();
    for (Sample sample : chosen) {
      for (CameraFrame.Tag tag : sample.frame().tags()) {
        sightings.merge(tag.id(), 1, Integer::sum);
      }
    }
    double[] normalized = new double[2];
    for (Sample sample : chosen) {
      CameraFrame frame = sample.frame();
      int c = frame.cameraIndex();
      double f = frame.intrinsics().focal();
      boolean used = false;
      for (CameraFrame.Tag tag : frame.tags()) {
        double[] corners = tagCorners.get(tag.id());
        if (corners == null || tag.corners() == null || tag.corners().length != 8) {
          continue;
        }
        // Range from the tag's apparent size: its diagonal spans this many pixels.
        double diagonalPx =
            Math.hypot(tag.corners()[4] - tag.corners()[0], tag.corners()[5] - tag.corners()[1]);
        double tagRange =
            Math.max(0.3, FusionMath.TAG_SIZE_METERS * Math.sqrt(2) * f / Math.max(diagonalPx, 1));
        if (tagRange > cfg.maxTagDistanceMeters) {
          continue;
        }
        double pixelVariance = (cfg.cornerSigmaPx / f) * (cfg.cornerSigmaPx / f);
        double tagTerm = cfg.tagSigmaMeters / tagRange;
        double twistTerm = cfg.tagTwistSigmaRad * TAG_HALF_DIAGONAL / tagRange;
        // A tag is wrong in the same way every time it is seen, so a hundred sightings of it are
        // one piece of evidence about where it is, not a hundred.
        double repeats = sightings.get(tag.id());
        for (int k = 0; k < 4; k++) {
          frame
              .intrinsics()
              .pixelToNormalized(tag.corners()[2 * k], tag.corners()[2 * k + 1], normalized);
          int i = cornerCount++;
          cornerCamera[i] = c;
          cornerTag[i] = tag.id();
          odomX[i] = sample.odometry().getX();
          odomY[i] = sample.odometry().getY();
          odomTheta[i] = sample.continuousTheta();
          pointX[i] = corners[3 * k];
          pointY[i] = corners[3 * k + 1];
          pointZ[i] = corners[3 * k + 2];
          measuredX[i] = normalized[0];
          measuredY[i] = normalized[1];
          invSigma[i] = 1.0 / Math.sqrt(pixelVariance + repeats * twistTerm * twistTerm);
          invSigmaCommon[i] = 1.0 / Math.sqrt(pixelVariance + 4.0 * repeats * tagTerm * tagTerm);
          focal[i] = f;
          range[i] = tagRange;
        }
        used = true;
      }
      if (used) {
        framesUsed[c]++;
      }
    }
    return cornerCount > 0;
  }

  /** Whitened residuals, split per tag into common shift and shape as in the estimator. */
  private boolean residuals(double[] z, double[] out) {
    int cameras = nominal.length;
    double[][] rot = new double[cameras][9];
    double[] tx = new double[cameras];
    double[] ty = new double[cameras];
    double[] tz = new double[cameras];
    for (int c = 0; c < cameras; c++) {
      int o = CAMERA_OFFSET + 6 * c;
      FusionMath.applyLocalRotation(baseRot[c], z[o], z[o + 1], z[o + 2], rot[c]);
      tx[c] = nominal[c].getX() + z[o + 3];
      ty[c] = nominal[c].getY() + z[o + 4];
      tz[c] = nominal[c].getZ() + z[o + 5];
    }
    double cosA = Math.cos(z[2]);
    double sinA = Math.sin(z[2]);
    double gyro = 1 + z[GYRO_SCALE];
    double wheel = 1 + z[WHEEL_SCALE];
    double rawSumSq = 0;
    for (int i = 0; i < cornerCount; i++) {
      int c = cornerCamera[i];
      double robotX = z[0] + wheel * (cosA * odomX[i] - sinA * odomY[i]);
      double robotY = z[1] + wheel * (sinA * odomX[i] + cosA * odomY[i]);
      double heading = z[2] + gyro * odomTheta[i];
      double depth =
          FusionMath.project(
              robotX,
              robotY,
              Math.cos(heading),
              Math.sin(heading),
              rot[c],
              tx[c],
              ty[c],
              tz[c],
              pointX[i],
              pointY[i],
              pointZ[i],
              projection);
      if (!(depth > 0.05)) {
        return false;
      }
      out[2 * i] = projection[0] - measuredX[i];
      out[2 * i + 1] = projection[1] - measuredY[i];
      if ((i & 3) == 3) {
        int b = 2 * (i - 3);
        for (int axis = 0; axis < 2; axis++) {
          double e0 = out[b + axis];
          double e1 = out[b + 2 + axis];
          double e2 = out[b + 4 + axis];
          double e3 = out[b + 6 + axis];
          rawSumSq += (e0 * e0 + e1 * e1 + e2 * e2 + e3 * e3) * focal[i] * focal[i];
          out[b + axis] = 0.5 * (e0 + e1 + e2 + e3) * invSigmaCommon[i];
          out[b + 2 + axis] = 0.5 * (e0 - e1 + e2 - e3) * invSigma[i];
          out[b + 4 + axis] = 0.5 * (e0 + e1 - e2 - e3) * invSigma[i];
          out[b + 6 + axis] = 0.5 * (e0 - e1 - e2 + e3) * invSigma[i];
        }
      }
    }
    lastRawSumSqPx = rawSumSq;
    return true;
  }

  private Map<Integer, TagReport> tagReports(double[] r) {
    Map<Integer, double[]> sums = new TreeMap<>();
    for (int i = 3; i < cornerCount; i += 4) {
      int b = 2 * (i - 3);
      // Undo the whitening of the common component: it is twice the mean corner error.
      double meanX = 0.5 * r[b] / invSigmaCommon[i];
      double meanY = 0.5 * r[b + 1] / invSigmaCommon[i];
      double lateral = Math.hypot(meanX, meanY) * range[i];
      double[] sum = sums.computeIfAbsent(cornerTag[i], id -> new double[2]);
      sum[0] += lateral * lateral;
      sum[1] += 1;
    }
    Map<Integer, TagReport> reports = new TreeMap<>();
    for (var entry : sums.entrySet()) {
      double[] sum = entry.getValue();
      reports.put(entry.getKey(), new TagReport((int) sum[1], Math.sqrt(sum[0] / sum[1])));
    }
    return reports;
  }
}
