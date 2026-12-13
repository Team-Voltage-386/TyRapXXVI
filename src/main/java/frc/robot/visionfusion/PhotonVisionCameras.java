package frc.robot.visionfusion;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;

/** Read all cameras once after the drive sample loop. Replay only reads AdvantageKit inputs. */
public final class PhotonVisionCameras implements AutoCloseable {
  private final VisionFusion fusion;
  private final PhotonCamera[] cameras;
  private final FusionCameraInputsAutoLogged[] inputs;
  private final Alert[] disconnected;
  private final Alert[] uncalibrated;

  public PhotonVisionCameras(VisionFusion fusion, boolean replay) {
    this.fusion = fusion;
    int count = fusion.cameras.length;
    cameras = new PhotonCamera[count];
    inputs = new FusionCameraInputsAutoLogged[count];
    disconnected = new Alert[count];
    uncalibrated = new Alert[count];
    for (int i = 0; i < count; i++) {
      String name = fusion.cameras[i].cameraName;
      if (!replay) cameras[i] = new PhotonCamera(name);
      inputs[i] = new FusionCameraInputsAutoLogged();
      disconnected[i] = new Alert(name + " is disconnected.", AlertType.kWarning);
      uncalibrated[i] =
          new Alert(name + " has no lens calibration. Ignoring corners.", AlertType.kWarning);
    }
  }

  /** For attaching a TagCameraSim in simulation. */
  public PhotonCamera camera(int index) {
    return cameras[index];
  }

  public FusionResult periodic() {
    List<CameraFrame> frames = new ArrayList<>();
    for (int i = 0; i < cameras.length; i++) {
      var in = inputs[i];
      if (cameras[i] != null) in.read(cameras[i], fusion.cameras[i], fusion.layout);
      Logger.processInputs("Vision/Camera" + i, in);
      disconnected[i].set(!in.connected);
      boolean calibrated = in.appendFrames(i, frames);
      uncalibrated[i].set(!calibrated && in.tagObservations.length > 0);
    }
    FusionResult result = fusion.addVisionFrames(frames);
    fusion.logOdometry();
    return result;
  }

  @Override
  public void close() {
    for (int i = 0; i < cameras.length; i++) {
      if (cameras[i] != null) cameras[i].close();
      disconnected[i].close();
      uncalibrated[i].close();
    }
  }
}
