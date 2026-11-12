package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.targeting.PhotonPipelineResult;

/**
 * Simulated AprilTag cameras, built on PhotonVision's camera simulation, in which the world need
 * not match what the robot code believes: cameras can be mounted somewhere other than their
 * configured position, and tags can be somewhere other than where the layout puts them.
 *
 * <p>This replaces {@code VisionSystemSim.update()} for one reason. That method renders each frame
 * for the instant the frame was due, but stamps it with the time the robot loop got around to
 * processing it, up to a whole loop later. To the robot code that looks like 0 to 20 ms of
 * timestamp error on every frame, which is a degree or more of heading whenever the robot is
 * turning. Real coprocessors timestamp frames at capture, so here each frame carries the time it
 * was actually rendered for, plus whatever timestamp error is asked for explicitly.
 */
public class TagCameraSim implements AutoCloseable {

  private static int instanceCount = 0;

  private record Camera(PhotonCameraSim sim, Transform3d trueRobotToCamera, long timestampBias) {}

  private final VisionSystemSim targets;
  private final AprilTagFieldLayout believedLayout;
  private final List<Camera> cameras = new ArrayList<>();
  private final TimeInterpolatableBuffer<Pose3d> truth = TimeInterpolatableBuffer.createBuffer(1.5);

  /**
   * @param trueLayout where the tags really are
   * @param believedLayout where the robot code (and the coprocessor's multi-tag solver) believes
   *     they are
   */
  public TagCameraSim(AprilTagFieldLayout trueLayout, AprilTagFieldLayout believedLayout) {
    targets = new VisionSystemSim("tags" + instanceCount++);
    targets.addAprilTags(trueLayout);
    this.believedLayout = believedLayout;
  }

  /**
   * Adds a camera.
   *
   * @param camera the PhotonCamera the robot code reads
   * @param trueRobotToCamera where the camera really is
   * @param properties resolution, field of view, noise, frame rate and latency
   * @param timestampBiasSeconds constant error added to this camera's frame timestamps
   */
  public PhotonCameraSim addCamera(
      PhotonCamera camera,
      Transform3d trueRobotToCamera,
      SimCameraProperties properties,
      double timestampBiasSeconds) {
    PhotonCameraSim sim = new PhotonCameraSim(camera, properties, believedLayout);
    // Rendering video is by far the most expensive part of the simulation and nothing reads it.
    sim.enableRawStream(false);
    sim.enableProcessedStream(false);
    sim.enableDrawWireframe(false);
    cameras.add(new Camera(sim, trueRobotToCamera, Math.round(timestampBiasSeconds * 1e6)));
    return sim;
  }

  /**
   * Call once per robot loop with the robot's true pose.
   *
   * @param nowSeconds current FPGA time
   */
  public void update(double nowSeconds, Pose2d truePose) {
    truth.addSample(nowSeconds, new Pose3d(truePose));
    List<VisionTargetSim> visible = new ArrayList<>(targets.getVisionTargets());
    for (Camera camera : cameras) {
      Optional<Long> due = camera.sim.consumeNextEntryTime();
      if (due.isEmpty()) {
        continue;
      }
      long publishMicros = due.get();
      double latencyMillis = camera.sim.prop.estLatencyMs();
      long captureMicros = publishMicros - Math.round(latencyMillis * 1000);
      Optional<Pose3d> robotAtCapture = truth.getSample(captureMicros / 1e6);
      if (robotAtCapture.isEmpty()) {
        continue;
      }
      Pose3d cameraPose = robotAtCapture.get().transformBy(camera.trueRobotToCamera);
      PhotonPipelineResult result = camera.sim.process(latencyMillis, cameraPose, visible);
      result.metadata.captureTimestampMicros = captureMicros + camera.timestampBias;
      result.metadata.publishTimestampMicros = publishMicros;
      camera.sim.submitProcessedFrame(result, publishMicros);
    }
  }

  /**
   * A copy of a field layout with every tag randomly displaced: a field as actually built.
   *
   * @param positionSigma meters per axis
   * @param rotationSigma radians per axis
   */
  public static AprilTagFieldLayout perturbLayout(
      AprilTagFieldLayout layout, double positionSigma, double rotationSigma, Random random) {
    return perturbLayout(layout, 0.0, 0.0, positionSigma, rotationSigma, random);
  }

  /**
   * A copy of a field layout as actually built. Tags close together are on the same structure (a
   * hub, a section of wall), and a structure is misplaced as a rigid unit: all its tags move and
   * turn together. On top of that each tag is stuck on a little off.
   *
   * @param elementPositionSigma how far a whole structure is from its place, meters per axis
   * @param elementYawSigma how far a whole structure is turned about the vertical, radians
   * @param tagPositionSigma how far each tag is from its place on the structure, meters per axis
   * @param tagRotationSigma how far each tag is twisted on the structure, radians per axis
   */
  public static AprilTagFieldLayout perturbLayout(
      AprilTagFieldLayout layout,
      double elementPositionSigma,
      double elementYawSigma,
      double tagPositionSigma,
      double tagRotationSigma,
      Random random) {
    List<AprilTag> tags = layout.getTags();
    int[] group = structureGroups(layout);
    // One rigid displacement per structure.
    int groups = 0;
    for (int g : group) {
      groups = Math.max(groups, g + 1);
    }
    Translation3d[] centroid = new Translation3d[groups];
    int[] members = new int[groups];
    for (int g = 0; g < groups; g++) {
      centroid[g] = new Translation3d();
    }
    for (int i = 0; i < tags.size(); i++) {
      centroid[group[i]] =
          centroid[group[i]].plus(layout.getTagPose(tags.get(i).ID).orElseThrow().getTranslation());
      members[group[i]]++;
    }
    Translation3d[] shift = new Translation3d[groups];
    Rotation3d[] turn = new Rotation3d[groups];
    for (int g = 0; g < groups; g++) {
      centroid[g] = centroid[g].div(members[g]);
      shift[g] =
          new Translation3d(
              elementPositionSigma * random.nextGaussian(),
              elementPositionSigma * random.nextGaussian(),
              elementPositionSigma * random.nextGaussian());
      turn[g] = new Rotation3d(0, 0, elementYawSigma * random.nextGaussian());
    }

    List<AprilTag> built = new ArrayList<>();
    for (int i = 0; i < tags.size(); i++) {
      Pose3d pose = layout.getTagPose(tags.get(i).ID).orElseThrow();
      int g = group[i];
      Translation3d onStructure =
          pose.getTranslation()
              .minus(centroid[g])
              .rotateBy(turn[g])
              .plus(centroid[g])
              .plus(shift[g]);
      Translation3d own =
          new Translation3d(
              tagPositionSigma * random.nextGaussian(),
              tagPositionSigma * random.nextGaussian(),
              tagPositionSigma * random.nextGaussian());
      built.add(
          new AprilTag(
              tags.get(i).ID,
              new Pose3d(
                  onStructure.plus(own),
                  pose.getRotation().plus(turn[g]).plus(smallRotation(tagRotationSigma, random)))));
    }
    return new AprilTagFieldLayout(built, layout.getFieldLength(), layout.getFieldWidth());
  }

  /**
   * Groups tags into structures: tags within a meter of each other across the floor, directly or
   * through other tags, are taken to be on the same one.
   *
   * @return a group index for each tag, in the order of {@code layout.getTags()}
   */
  public static int[] structureGroups(AprilTagFieldLayout layout) {
    List<AprilTag> tags = layout.getTags();
    int[] group = new int[tags.size()];
    java.util.Arrays.fill(group, -1);
    int next = 0;
    for (int i = 0; i < tags.size(); i++) {
      if (group[i] >= 0) {
        continue;
      }
      group[i] = next;
      List<Integer> frontier = new ArrayList<>(List.of(i));
      while (!frontier.isEmpty()) {
        int current = frontier.remove(frontier.size() - 1);
        Pose3d a = layout.getTagPose(tags.get(current).ID).orElseThrow();
        for (int j = 0; j < tags.size(); j++) {
          if (group[j] >= 0) {
            continue;
          }
          Pose3d b = layout.getTagPose(tags.get(j).ID).orElseThrow();
          if (a.toPose2d().getTranslation().getDistance(b.toPose2d().getTranslation()) < 1.0) {
            group[j] = next;
            frontier.add(j);
          }
        }
      }
      next++;
    }
    return group;
  }

  /**
   * A camera mount randomly displaced from its nominal one: a camera as actually bolted on.
   *
   * @param positionSigma meters per axis
   * @param rotationSigma radians per axis
   */
  public static Transform3d perturbMount(
      Transform3d nominal, double positionSigma, double rotationSigma, Random random) {
    Translation3d shift =
        new Translation3d(
            positionSigma * random.nextGaussian(),
            positionSigma * random.nextGaussian(),
            positionSigma * random.nextGaussian());
    return new Transform3d(
        nominal.getTranslation().plus(shift),
        nominal.getRotation().plus(smallRotation(rotationSigma, random)));
  }

  private static Rotation3d smallRotation(double sigma, Random random) {
    return new Rotation3d(
        sigma * random.nextGaussian(),
        sigma * random.nextGaussian(),
        sigma * random.nextGaussian());
  }

  @Override
  public void close() {
    for (Camera camera : cameras) {
      camera.sim.close();
    }
    cameras.clear();
  }
}
