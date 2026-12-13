package frc.robot.visionfusion;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleFunction;
import org.littletonrobotics.junction.AutoLog;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

/** Log everything needed to repeat a solve without a camera or a live field connection. */
@AutoLog
public class FusionCameraInputs {
  public boolean connected;
  public Transform3d robotToCamera = new Transform3d();
  public double[] cameraMatrix = new double[0];
  public double[] distCoeffs = new double[0];
  public TagObservation[] tagObservations = new TagObservation[0];
  public Seed[] seeds = new Seed[0];

  public record Seed(double timestamp, Pose2d pose) {}

  /**
   * One tag in one frame: its four corners in pixels, in PhotonVision's detected-corner order
   * (looking at the tag: bottom-left, bottom-right, top-right, top-left).
   */
  public record TagObservation(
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

  public static void collectTags(
      PhotonPipelineResult result, List<TagObservation> tagObservations) {
    // Raw corners of every tag, for corner-level fusion
    for (var target : result.getTargets()) {
      var corners = target.getDetectedCorners();
      if (target.getFiducialId() >= 0 && corners != null && corners.size() == 4) {
        tagObservations.add(
            new TagObservation(
                result.getTimestampSeconds(),
                target.getFiducialId(),
                corners.get(0).x,
                corners.get(0).y,
                corners.get(1).x,
                corners.get(1).y,
                corners.get(2).x,
                corners.get(2).y,
                corners.get(3).x,
                corners.get(3).y));
      }
    }
  }

  void read(PhotonCamera camera, CameraConfig config, AprilTagFieldLayout layout) {
    connected = camera.isConnected();
    robotToCamera = config.robotToCamera;
    cameraMatrix = camera.getCameraMatrix().map(m -> m.getData()).orElseGet(() -> new double[0]);
    distCoeffs = camera.getDistCoeffs().map(d -> d.getData()).orElseGet(() -> new double[0]);
    List<TagObservation> tags = new ArrayList<>();
    List<Seed> poses = new ArrayList<>();
    for (var result : camera.getAllUnreadResults()) {
      collectTags(result, tags);
      double time = result.getTimestampSeconds();
      if (result.multitagResult.isPresent()) {
        var fieldToCamera = result.multitagResult.get().estimatedPose.best;
        poses.add(
            new Seed(
                time, new Pose3d().plus(fieldToCamera).plus(robotToCamera.inverse()).toPose2d()));
      } else if (result.hasTargets()) {
        var target = result.getBestTarget();
        layout
            .getTagPose(target.getFiducialId())
            .ifPresent(
                tag ->
                    poses.add(
                        new Seed(
                            time,
                            tag.plus(target.getBestCameraToTarget().inverse())
                                .plus(robotToCamera.inverse())
                                .toPose2d())));
      }
    }
    tagObservations = tags.toArray(TagObservation[]::new);
    seeds = poses.toArray(Seed[]::new);
  }

  boolean appendFrames(int index, List<CameraFrame> frames) {
    return appendFrames(
        index,
        frames,
        robotToCamera,
        cameraMatrix,
        distCoeffs,
        tagObservations,
        time -> {
          for (Seed seed : seeds) {
            if (seed.timestamp() == time) return seed.pose();
          }
          return null;
        });
  }

  /** Group adjacent detections by capture time. Returns false when calibration is missing. */
  public static boolean appendFrames(
      int index,
      List<CameraFrame> frames,
      Transform3d mount,
      double[] matrix,
      double[] distortion,
      TagObservation[] observations,
      DoubleFunction<Pose2d> seed) {
    var intrinsics = CameraIntrinsics.fromArrays(matrix, distortion);
    if (intrinsics == null) return false;
    int i = 0;
    while (i < observations.length) {
      double time = observations[i].timestamp();
      if (!Double.isFinite(time)) {
        i++;
        continue;
      }
      List<CameraFrame.Tag> tags = new ArrayList<>();
      do {
        var o = observations[i++];
        tags.add(
            new CameraFrame.Tag(
                o.tagId(),
                new double[] {o.x0(), o.y0(), o.x1(), o.y1(), o.x2(), o.y2(), o.x3(), o.y3()}));
      } while (i < observations.length && observations[i].timestamp() == time);
      frames.add(new CameraFrame(index, time, mount, intrinsics, tags, seed.apply(time)));
    }
    return true;
  }
}
