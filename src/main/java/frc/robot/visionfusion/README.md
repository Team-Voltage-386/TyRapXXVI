# Adding vision fusion to an AdvantageKit swerve robot

Copy `src/main/java/frc/robot/visionfusion` into the same path in the new project.
The matching test folder is optional. If you have `visionfusion.zip`, extract it at the
project root. It includes both folders. Nothing else from the old robot is required.

This package was built against the 2026 Java APIs. Use the destination project's WPILib,
command framework, AdvantageKit (including the AutoLog annotation processor) and PhotonLib
vendordep. Check for API changes when moving seasons. The build generates
`FusionCameraInputsAutoLogged`. Leave generated sources out of version control.

## Wire it into Drive

These snippets use the sample names from the swerve template. Use your drive's equivalent
gyro, kinematics and module arrays. Keep the same module order throughout.

1. Add fields and imports to Drive.

```java
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.visionfusion.*;

// Inside Drive
private final VisionFusion fusion;
private final PhotonVisionCameras cameras;
```

2. Initialize once, after the kinematics and initial module positions are ready, before
   using any pose callbacks. Supply a `boolean replay` from the project's mode selection.
   Use true only for AdvantageKit log replay. Replace the example name and mount with
   your PhotonVision camera name and robot-to-camera transform. Add one CameraConfig per
   camera in a stable order. Translation is in meters, rotation in radians.

```java
var layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
fusion = new VisionFusion(
    kinematics, rawGyroRotation, lastModulePositions, layout, new FusionConfig(),
    new CameraConfig("front", new Transform3d(0.30, 0, 0.50,
        new Rotation3d(0, Math.toRadians(-15), 0))));
cameras = new PhotonVisionCameras(fusion, replay);
```

Confirm the layout matches the field and coprocessor, and check the tag edge length
in `FusionMath.TAG_SIZE_METERS` (6.5 inches). Calibrate the lenses at the operating
resolution. The solver skips detections without a camera matrix.

3. In Drive.periodic(), feed every timestamped odometry sample after computing gyro
   rotation, including the template's disconnected-gyro fallback. Call the camera
   reader **once after the loop**, even on cycles without new odometry.

```java
// Inside the sample loop, beside the template's poseEstimator.updateWithTime(...)
fusion.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);

// Outside the loop
cameras.periodic();
```

Use capture and odometry timestamps on the same clock in seconds. Only one reader should
drain each PhotonCamera. The solver combines all cameras and uses PhotonVision poses
only for initialization. Do not feed the same cameras' pose estimates back into fusion.

4. In Drive.getPose(), return `fusion.getPose()`. In Drive.setPose(pose), call
   `fusion.resetPose(pose)` alongside any retained template estimator reset. Have heading,
   path following and field displays use getPose(). For delayed pose lookups use
   `fusion.estimator().sampleAt(timestamp)`. Keep the template estimate available while
   comparing logs. The fusion estimate already includes wheel motion.

## Check the integration

- In AdvantageScope, compare `Odometry/WheelsOnly` and `Odometry/FusedPose`. Check
  `Vision/Fusion/Status`, `TagCount`, `ReprojectionRmsPx` and loop timing before using
  fusion for autonomous driving. Test a pose reset and motion with cameras covered.
- Replay with the same camera order. The reader logs corners, calibration, mounts and
  initialization seeds under `Vision/CameraN`. In replay it opens no PhotonCamera.
- For simulation, pass false for replay. Create a `TagCameraSim` with true and nominal
  field layouts, register each `cameras.camera(i)` with its true transform, SimCameraProperties
  and timestamp bias, then call `sim.update(nowSeconds, truePose)` before cameras.periodic().
  Use independent simulation ground truth.
- To favor a structure, call `fusion.setPriorityTags(List.of(...))` with its IDs and
  clear with `fusion.setPriorityTags(List.of())` when finished.
- Optional mount calibration uses `new CalibrateCameras(fusion, this, this::runVelocity,
  this::stop)` inside Drive. It requires robot-relative ChassisSpeeds and commands real
  motion, including spins, 2 m forward and 1.5 m sideways. Run only in a clear test area
  with tags visible throughout. Save the printed mounts in your camera configuration
  to persist them after restart.
- Run `./gradlew test --tests 'frc.robot.visionfusion.*'` with the optional JUnit tests.
