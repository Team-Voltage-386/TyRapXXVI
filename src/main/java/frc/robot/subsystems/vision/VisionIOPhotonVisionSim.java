package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.constants.jr.VisionConstants;
import frc.robot.visionfusion.CameraConfig;
import frc.robot.visionfusion.TagCameraSim;
import java.util.Random;
import java.util.function.Supplier;
import org.photonvision.simulation.SimCameraProperties;

/**
 * IO implementation for physics sim using PhotonVision's camera simulation.
 *
 * <p>The simulated robot and field are deliberately imperfect, the way real ones are: each camera
 * is mounted a little off from its configured position and each tag is a little off from the
 * layout (see {@link #MOUNT_ROT_DEG} and friends). The errors are fixed for a given {@link #SEED},
 * so a run is repeatable. Set them all to zero for an ideal world.
 */
public class VisionIOPhotonVisionSim extends VisionIOPhotonVision {

  /** Camera orientation error, degrees per axis (1 sigma). */
  public static final double MOUNT_ROT_DEG = 1.0;

  /** Camera position error, meters per axis (1 sigma). */
  public static final double MOUNT_TRANS_METERS = 0.015;

  /** How far whole structures (hub, wall sections) are misplaced, meters per axis (1 sigma). */
  public static final double ELEMENT_POS_METERS = 0.03;

  /** How far whole structures are turned, degrees (1 sigma). */
  public static final double ELEMENT_YAW_DEG = 1.5;

  /** Each tag's own position error on its structure, meters per axis (1 sigma). */
  public static final double TAG_POS_METERS = 0.01;

  /** Each tag's own twist on its structure, degrees per axis (1 sigma). */
  public static final double TAG_ROT_DEG = 1.0;

  /** Changing this builds a differently wrong robot and field. */
  public static final long SEED = 386;

  private static TagCameraSim sim;
  private static Random random;
  private static double lastUpdate = Double.NaN;
  private static int cameraCount = 0;

  private final Supplier<Pose2d> poseSupplier;

  /**
   * Creates a new VisionIOPhotonVisionSim.
   *
   * @param conf The configuration of the camera, as the robot code believes it to be.
   * @param poseSupplier Supplier for the robot's true pose.
   */
  public VisionIOPhotonVisionSim(CameraConfig conf, Supplier<Pose2d> poseSupplier) {
    super(conf);
    this.poseSupplier = poseSupplier;

    if (sim == null) {
      random = new Random(SEED);
      AprilTagFieldLayout believed = VisionConstants.aprilTagLayout;
      sim =
          new TagCameraSim(
              TagCameraSim.perturbLayout(
                  believed,
                  ELEMENT_POS_METERS,
                  Math.toRadians(ELEMENT_YAW_DEG),
                  TAG_POS_METERS,
                  Math.toRadians(TAG_ROT_DEG),
                  random),
              believed);
    }

    Transform3d trueMount =
        TagCameraSim.perturbMount(
            conf.robotToCamera, MOUNT_TRANS_METERS, Math.toRadians(MOUNT_ROT_DEG), random);
    SimCameraProperties properties = new SimCameraProperties();
    properties.setRandomSeed(SEED + cameraCount);
    properties.setCalibration(1280, 800, Rotation2d.fromDegrees(80));
    properties.setCalibError(0.35, 0.25);
    // Slightly different frame rates, so the cameras drift in and out of step as real ones do.
    properties.setFPS(30 - 2 * cameraCount);
    properties.setExposureTimeMs(2);
    properties.setAvgLatencyMs(30);
    properties.setLatencyStdDevMs(5);
    sim.addCamera(camera, trueMount, properties, 0.0);
    cameraCount++;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // Several cameras share the simulated world; advance it once per loop.
    double now = Timer.getFPGATimestamp();
    if (now != lastUpdate) {
      lastUpdate = now;
      sim.update(now, poseSupplier.get());
    }
    super.updateInputs(inputs);
  }
}
