package frc.robot.visionfusion;

import edu.wpi.first.math.geometry.Transform3d;

/** Camera identity and nominal mount. Calibration can update the mount while running. */
public final class CameraConfig {
  public final String cameraName;
  public Transform3d robotToCamera;

  public CameraConfig(String cameraName, Transform3d robotToCamera) {
    this.cameraName = cameraName;
    this.robotToCamera = robotToCamera;
  }
}
