package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.jr.VisionConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.fusion.CameraCalibrator;
import frc.robot.subsystems.vision.fusion.CameraFrame;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/**
 * Measures where the cameras are really mounted. See docs/vision-fusion.md for the procedure.
 *
 * <p>The robot spins both ways, drives two meters forward, spins both ways again, and returns,
 * recording every tag every camera sees. It needs about 3 m of clear floor ahead of it, tags in
 * view in most directions, and about 30 seconds. On finishing it applies the calibrated mounts to
 * the running code, and prints them as Java to paste into VisionConstants, where they must go to
 * survive a restart.
 */
public class CalibrateCameras extends Command {

  /**
   * The routine: {seconds, forward m/s, left m/s, counter-clockwise deg/s}, in the robot's own
   * frame. Spins are slow enough that frame-timestamp error is small against the motion, and are
   * made in both directions so that what is left of it cancels.
   */
  public static final double[][] ROUTINE = {
    {5.0, 0, 0, 80},
    {5.0, 0, 0, -80},
    {0.5, 0, 0, 0},
    {2.0, 1.0, 0, 0},
    {0.5, 0, 0, 0},
    {5.0, 0, 0, 80},
    {5.0, 0, 0, -80},
    {0.5, 0, 0, 0},
    {2.0, -1.0, 0, 0},
    {0.5, 0, 0, 0},
    {1.5, 0, 1.0, 0},
    {0.5, 0, 0, 0},
    {1.5, 0, -1.0, 0},
    {0.5, 0, 0, 0},
  };

  /** Fewer frames than this from a camera and its calibration is not trusted. */
  public static final int MIN_FRAMES = 60;

  private final Drive drive;
  private final Vision vision;
  private final Timer timer = new Timer();
  private CameraCalibrator calibrator;

  public CalibrateCameras(Drive drive, Vision vision) {
    this.drive = drive;
    this.vision = vision;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    Transform3d[] nominal = new Transform3d[VisionConstants.cameraConfigs.length];
    for (int i = 0; i < nominal.length; i++) {
      nominal[i] = VisionConstants.cameraConfigs[i].robotToCamera;
    }
    calibrator =
        new CameraCalibrator(VisionConstants.aprilTagLayout, nominal, VisionConstants.fusionConfig);
    vision.setFrameListener(this::record);
    timer.restart();
  }

  private void record(List<CameraFrame> frames) {
    for (CameraFrame frame : frames) {
      drive
          .getFusedEstimator()
          .sampleOdometry(frame.timestamp())
          .ifPresent(odometry -> calibrator.addSample(frame, odometry));
    }
  }

  @Override
  public void execute() {
    double t = timer.get();
    for (double[] phase : ROUTINE) {
      if (t < phase[0]) {
        drive.runVelocity(new ChassisSpeeds(phase[1], phase[2], Math.toRadians(phase[3])));
        return;
      }
      t -= phase[0];
    }
    drive.stop();
  }

  @Override
  public boolean isFinished() {
    double total = 0;
    for (double[] phase : ROUTINE) {
      total += phase[0];
    }
    return timer.get() > total;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    vision.setFrameListener(null);
    if (interrupted) {
      System.out.println("Camera calibration interrupted; nothing changed.");
      return;
    }
    // Where the odometry frame's origin sits on the field, from the current fused estimate.
    Pose2d odometryOrigin =
        drive
            .getFusedEstimator()
            .getPose()
            .plus(new Transform2d(drive.getWheelOdometryPose(), new Pose2d()));
    CameraCalibrator.Result result = calibrator.solve(odometryOrigin);
    if (result == null) {
      System.out.println("Camera calibration failed: not enough tags were seen.");
      Logger.recordOutput("Vision/Calibration/Succeeded", false);
      return;
    }

    String[] names = new String[VisionConstants.cameraConfigs.length];
    for (int i = 0; i < names.length; i++) {
      names[i] = VisionConstants.cameraConfigs[i].cameraName;
      if (result.framesUsed()[i] >= MIN_FRAMES) {
        VisionConstants.cameraConfigs[i].robotToCamera = result.mounts()[i];
      }
      Logger.recordOutput("Vision/Calibration/" + names[i] + "/Mount", result.mounts()[i]);
      Logger.recordOutput("Vision/Calibration/" + names[i] + "/Frames", result.framesUsed()[i]);
    }
    Logger.recordOutput("Vision/Calibration/Succeeded", true);
    Logger.recordOutput("Vision/Calibration/RmsBeforePx", result.rmsBeforePx());
    Logger.recordOutput("Vision/Calibration/RmsAfterPx", result.rmsAfterPx());
    Logger.recordOutput("Vision/Calibration/GyroScaleError", result.gyroScaleError());
    Logger.recordOutput("Vision/Calibration/WheelScaleError", result.wheelScaleError());

    StringBuilder report = new StringBuilder();
    report.append("\n===== Camera calibration =====\n");
    report.append(
        String.format(
            "Reprojection error: %.1f px before, %.1f px after.%n",
            result.rmsBeforePx(), result.rmsAfterPx()));
    report.append(
        String.format(
            "Gyro under-reads rotation by %.2f%%; wheels under-read distance by %.2f%%.%n",
            100 * result.gyroScaleError(), 100 * result.wheelScaleError()));
    for (int i = 0; i < names.length; i++) {
      if (result.framesUsed()[i] < MIN_FRAMES) {
        report.append(
            String.format(
                "WARNING: %s saw tags in only %d frames; its mount was NOT changed.%n",
                names[i], result.framesUsed()[i]));
      }
    }
    report.append("Tags, by how far each appears to be from its place in the layout:\n");
    result
        .tags()
        .forEach(
            (id, tag) ->
                report.append(
                    String.format(
                        "  tag %2d: %4.1f cm  (%d sightings)%n",
                        id, 100 * tag.offsetMeters(), tag.observations())));
    report.append("Paste into VisionConstants.cameraConfigs:\n");
    report.append(result.toJava(names));
    report.append("==============================\n");
    System.out.println(report);
  }
}
