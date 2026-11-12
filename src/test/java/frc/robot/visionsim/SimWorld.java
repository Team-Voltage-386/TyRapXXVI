package frc.robot.visionsim;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.constants.jr.DriveConstants;
import frc.robot.subsystems.vision.TagCameraSim;
import frc.robot.subsystems.vision.VisionIOPhotonVision.CameraConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.SimCameraProperties;

/**
 * A robot on a field with everything that makes localization hard deliberately put in:
 *
 * <ul>
 *   <li>Cameras that are not mounted quite where the code believes (a fixed error per camera).
 *   <li>Tags that are not quite where the field layout says (a fixed error per tag).
 *   <li>Pixel noise, frame latency, and cameras that are not synchronized with each other or with
 *       the robot loop. These come from PhotonVision's own simulator.
 *   <li>Wheel odometry with a scale error, scrub, slip under acceleration, and occasional bumps
 *       that move the robot without the wheels noticing.
 * </ul>
 *
 * The world knows the truth; the pose estimators under test see only what a real robot would.
 */
public class SimWorld implements AutoCloseable {

  /** How wrong things are. All values are one standard deviation. */
  public static class Errors {
    public double mountRotDeg = 1.0;
    public double mountTransMeters = 0.015;

    /** Whole structures (a hub, a wall section) misplaced as rigid units. */
    public double elementPosMeters = 0.03;

    public double elementYawDeg = 1.5;

    /** Each tag's own error on its structure. */
    public double tagPosMeters = 0.01;

    public double tagRotDeg = 1.0;
    public double pixelNoiseAvg = 0.35;
    public double pixelNoiseStd = 0.25;
    public double latencyMs = 30;
    public double latencyStdMs = 5;

    /** Constant error in each camera's frame timestamps. */
    public double timestampBiasMs = 3;

    /** Wheel-radius style error: odometry over- or under-reads all distances by this fraction. */
    public double odometryScale = 0.01;

    /** Random scrub, meters per sqrt(meter driven). */
    public double odometryScrub = 0.01;

    /** Wheels lead the robot under acceleration: velocity error per m/s^2, up to this. */
    public double slipSecondsMax = 0.02;

    /** Mean seconds between bumps while moving; 0 disables. */
    public double bumpIntervalSec = 12.0;

    public double bumpMeters = 0.12;
    public double bumpDeg = 4.0;
    public double gyroDriftDegPerSec = 0.01;

    public static Errors practiceField() {
      return new Errors();
    }

    public static Errors competitionField() {
      Errors e = new Errors();
      e.elementPosMeters = 0.005;
      e.elementYawDeg = 0.2;
      e.tagPosMeters = 0.003;
      e.tagRotDeg = 0.3;

      return e;
    }
  }

  public static final double LOOP = 0.02;
  private static final int SUBSTEPS = 2;
  public static final double MAX_SPEED = 3.5;
  public static final double MAX_ACCEL = 5.0;
  public static final double MAX_OMEGA = Math.toRadians(360);
  public static final double MAX_ALPHA = Math.toRadians(720);

  private static int worldCounter = 0;

  public final AprilTagFieldLayout believedLayout;
  public final AprilTagFieldLayout trueLayout;
  public final CameraConfig[] believedCameras;
  public final Transform3d[] trueMounts;
  public final String[] cameraNames;

  private final Errors errors;
  private final Random random;
  private final TagCameraSim visionSim;
  private final List<PhotonCamera> cameras = new ArrayList<>();
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(DriveConstants.moduleTranslations);

  // Truth
  private Pose2d truePose;
  private Translation2d trueVelocity = new Translation2d();
  private double trueOmega = 0;
  private Translation2d commandedVelocity = new Translation2d();
  private double commandedOmega = 0;

  // What the robot's sensors report
  private final SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
  private Rotation2d gyro;
  private final double scaleError;
  private double slipSeconds;
  private double nextSlipRedraw = 0;
  private double nextBump;
  private double lastBumpTime = Double.NEGATIVE_INFINITY;

  /** One odometry sample, as the drive subsystem would receive it. */
  public record OdometrySample(double timestamp, Rotation2d gyro, SwerveModulePosition[] modules) {}

  private final List<OdometrySample> samples = new ArrayList<>();

  /**
   * @param layout the official field layout (what the robot code believes)
   * @param cameras the configured camera mounts (what the robot code believes)
   * @param start where the robot really starts
   * @param seed decides the field (tag placement) and the odometry and bump errors
   * @param robotSeed decides the robot (camera mounting and timestamp errors); the same value
   *     always builds the same robot
   * @param bumps whether the robot gets knocked about while driving
   */
  public SimWorld(
      AprilTagFieldLayout layout,
      CameraConfig[] cameras,
      Errors errors,
      Pose2d start,
      long seed,
      long robotSeed,
      boolean bumps) {
    this.believedLayout = layout;
    this.believedCameras = cameras;
    this.errors = errors;
    this.random = new Random(seed);
    Random robotRandom = new Random(robotSeed * 15485863 + 7);
    this.truePose = start;
    this.gyro = start.getRotation();
    for (int i = 0; i < 4; i++) {
      modulePositions[i] = new SwerveModulePosition();
    }
    scaleError = errors.odometryScale * random.nextGaussian();
    // Drawn even when bumps are off, so that the same seed always builds the same robot and field.
    double firstBump = exponential(Math.max(errors.bumpIntervalSec, 1e-3));
    nextBump = bumps && errors.bumpIntervalSec > 0 ? now() + firstBump : Double.MAX_VALUE;

    // The field as built.
    trueLayout =
        TagCameraSim.perturbLayout(
            layout,
            errors.elementPosMeters,
            Math.toRadians(errors.elementYawDeg),
            errors.tagPosMeters,
            Math.toRadians(errors.tagRotDeg),
            random);

    // The robot as built.
    int id = worldCounter++;
    visionSim = new TagCameraSim(trueLayout, layout);
    trueMounts = new Transform3d[cameras.length];
    cameraNames = new String[cameras.length];
    double[] fps = {30, 27, 33, 25, 31, 29};
    for (int i = 0; i < cameras.length; i++) {
      Transform3d nominal = cameras[i].robotToCamera;
      trueMounts[i] =
          TagCameraSim.perturbMount(
              nominal, errors.mountTransMeters, Math.toRadians(errors.mountRotDeg), robotRandom);
      cameraNames[i] = cameras[i].cameraName + "_w" + id;

      SimCameraProperties props = new SimCameraProperties();
      props.setRandomSeed(seed * 31 + i);
      props.setCalibration(1280, 800, Rotation2d.fromDegrees(80));
      props.setCalibError(errors.pixelNoiseAvg, errors.pixelNoiseStd);
      props.setFPS(fps[i % fps.length]);
      props.setExposureTimeMs(2);
      props.setAvgLatencyMs(errors.latencyMs);
      props.setLatencyStdDevMs(errors.latencyStdMs);
      PhotonCamera camera = new PhotonCamera(cameraNames[i]);
      visionSim.addCamera(
          camera,
          trueMounts[i],
          props,
          errors.timestampBiasMs / 1000.0 * robotRandom.nextGaussian());
      this.cameras.add(camera);
    }
    visionSim.update(now(), truePose);
  }

  /** The camera configs a pipeline under test should use: the believed mounts, this world's names. */
  public CameraConfig[] cameraConfigs() {
    return cameraConfigs(null);
  }

  /** As {@link #cameraConfigs()} but with different believed mounts (for instance calibrated). */
  public CameraConfig[] cameraConfigs(Transform3d[] mounts) {
    CameraConfig[] out = new CameraConfig[believedCameras.length];
    for (int i = 0; i < out.length; i++) {
      out[i] =
          new CameraConfig(
              cameraNames[i], mounts == null ? believedCameras[i].robotToCamera : mounts[i]);
    }
    return out;
  }

  public Pose2d truePose() {
    return truePose;
  }

  public double trueSpeed() {
    return trueVelocity.getNorm();
  }

  public double trueOmega() {
    return trueOmega;
  }

  public double now() {
    return Timer.getFPGATimestamp();
  }

  /** Seconds since the robot was last bumped. */
  public double timeSinceBump() {
    return now() - lastBumpTime;
  }

  public SwerveDriveKinematics kinematics() {
    return kinematics;
  }

  public Rotation2d gyro() {
    return gyro;
  }

  public SwerveModulePosition[] modulePositions() {
    return copy(modulePositions);
  }

  /** Field-relative velocity command; the drivetrain follows it within its acceleration limits. */
  public void command(Translation2d fieldVelocity, double omega) {
    double speed = fieldVelocity.getNorm();
    commandedVelocity = speed > MAX_SPEED ? fieldVelocity.times(MAX_SPEED / speed) : fieldVelocity;
    commandedOmega = MathUtil.clamp(omega, -MAX_OMEGA, MAX_OMEGA);
  }

  /**
   * Advances one robot loop: moves the robot, produces the odometry samples for the loop, and lets
   * the cameras publish whatever frames have come due.
   *
   * @return the odometry samples taken during this loop, oldest first
   */
  public List<OdometrySample> step() {
    SimHooks.stepTiming(LOOP);
    double end = now();
    samples.clear();
    double dt = LOOP / SUBSTEPS;
    for (int s = 0; s < SUBSTEPS; s++) {
      double t = end - LOOP + (s + 1) * dt;
      substep(t, dt);
      samples.add(new OdometrySample(t, gyro, copy(modulePositions)));
    }
    visionSim.update(now(), truePose);
    return samples;
  }

  private void substep(double t, double dt) {
    // Drivetrain dynamics: chase the command within acceleration limits.
    Translation2d dv = commandedVelocity.minus(trueVelocity);
    double dvNorm = dv.getNorm();
    Translation2d accel = new Translation2d();
    if (dvNorm > 1e-9) {
      double a = Math.min(MAX_ACCEL, dvNorm / dt);
      accel = dv.times(a / dvNorm);
    }
    Translation2d newVelocity = trueVelocity.plus(accel.times(dt));
    double alpha = MathUtil.clamp((commandedOmega - trueOmega) / dt, -MAX_ALPHA, MAX_ALPHA);
    double newOmega = trueOmega + alpha * dt;

    Translation2d fieldDelta = trueVelocity.plus(newVelocity).times(0.5 * dt);
    double dtheta = 0.5 * (trueOmega + newOmega) * dt;
    Rotation2d midHeading = truePose.getRotation().plus(new Rotation2d(dtheta / 2));
    truePose =
        new Pose2d(
            truePose.getTranslation().plus(fieldDelta),
            truePose.getRotation().plus(new Rotation2d(dtheta)));
    trueVelocity = newVelocity;
    trueOmega = newOmega;

    // What the wheels report: the true motion, scaled, scrubbed, and leading under acceleration.
    if (t >= nextSlipRedraw) {
      slipSeconds = errors.slipSecondsMax * random.nextDouble();
      nextSlipRedraw = t + 1.0;
    }
    double distance = fieldDelta.getNorm();
    Translation2d measuredField =
        fieldDelta
            .times(1 + scaleError)
            .plus(accel.times(slipSeconds * dt))
            .plus(
                new Translation2d(
                    errors.odometryScrub * Math.sqrt(distance) * random.nextGaussian(),
                    errors.odometryScrub * Math.sqrt(distance) * random.nextGaussian()));
    Translation2d measuredRobot = measuredField.rotateBy(midHeading.unaryMinus());
    SwerveModuleState[] states =
        kinematics.toSwerveModuleStates(
            new ChassisSpeeds(measuredRobot.getX() / dt, measuredRobot.getY() / dt, dtheta / dt));
    for (int i = 0; i < 4; i++) {
      modulePositions[i] =
          new SwerveModulePosition(
              modulePositions[i].distanceMeters + states[i].speedMetersPerSecond * dt,
              states[i].angle);
    }
    gyro =
        gyro.plus(new Rotation2d(dtheta * 1.002 + Math.toRadians(errors.gyroDriftDegPerSec) * dt));

    // Bumps: the robot is knocked sideways. The gyro feels the rotation; the wheels feel nothing.
    if (t >= nextBump) {
      nextBump = t + exponential(errors.bumpIntervalSec);
      if (trueVelocity.getNorm() > 1.0) {
        double direction = random.nextDouble() * 2 * Math.PI;
        double size = errors.bumpMeters * (0.5 + random.nextDouble());
        double twist = Math.toRadians(errors.bumpDeg) * random.nextGaussian();
        truePose =
            new Pose2d(
                truePose.getTranslation().plus(new Translation2d(size, new Rotation2d(direction))),
                truePose.getRotation().plus(new Rotation2d(twist)));
        gyro = gyro.plus(new Rotation2d(twist));
        lastBumpTime = t;
      }
    }
  }

  /** Wheel-odometry twist between two sets of module positions, as WPILib computes it. */
  public Twist2d twist(SwerveModulePosition[] before, SwerveModulePosition[] after) {
    return kinematics.toTwist2d(before, after);
  }

  private double exponential(double mean) {
    return -mean * Math.log(1 - random.nextDouble());
  }

  private static SwerveModulePosition[] copy(SwerveModulePosition[] in) {
    SwerveModulePosition[] out = new SwerveModulePosition[in.length];
    for (int i = 0; i < in.length; i++) {
      out[i] = new SwerveModulePosition(in[i].distanceMeters, in[i].angle);
    }
    return out;
  }

  @Override
  public void close() {
    visionSim.close();
    for (PhotonCamera camera : cameras) {
      camera.close();
    }
  }
}
