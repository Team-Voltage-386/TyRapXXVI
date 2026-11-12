package frc.robot.subsystems.vision.fusion;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.List;

/**
 * Everything one camera saw in one exposure, in raw form: which tags, and where their corners
 * landed in the image.
 *
 * @param cameraIndex index of the camera, stable for the life of the program
 * @param timestamp capture time, seconds, on the same clock as the odometry samples
 * @param robotToCamera the camera's configured mounting
 * @param intrinsics the camera's calibration
 * @param tags the detections
 * @param seedPose a rough robot pose for this frame (for instance the coprocessor's own estimate),
 *     used only to start the solve when the robot does not yet know where it is; may be null
 */
public record CameraFrame(
    int cameraIndex,
    double timestamp,
    Transform3d robotToCamera,
    CameraIntrinsics intrinsics,
    List<Tag> tags,
    Pose2d seedPose) {

  /**
   * One detected tag.
   *
   * @param id fiducial id
   * @param corners eight doubles, pixel (x, y) for each corner in PhotonVision's detected-corner
   *     order
   */
  public record Tag(int id, double[] corners) {}
}
