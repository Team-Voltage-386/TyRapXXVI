# Multi-camera AprilTag fusion

**Porting to another robot?** Run `./gradlew exportVisionFusion` to compile the package
independently and create `build/distributions/visionfusion.zip`. Extract it at the new project
root and follow the [AdvantageKit wiring guide](../src/main/java/frc/robot/visionfusion/README.md).
The dual-estimator setup below is specific to this robot.

This branch adds a second way of turning AprilTag detections into a robot pose, built to stop the
pose from thrashing when cameras or the field are not quite where the code thinks they are.
The old pipeline is still there and still runs; one constant chooses which pose the robot drives on.

**Status: validated in simulation only. It has not yet run on the robot.** See
[What has not been checked](#what-has-not-been-checked).

## Results in one table

Simulated robot with four cameras, each mounted about 1 degree and 1.5 cm off its configured
position. Twelve differently built robots and fields per column. "Legacy" is the pipeline as it
runs today; "Fused" is the new estimator with no calibration done.

| | Practice field (3 cm, 1.5 deg tag error) | | Competition field (0.5 cm) | |
|---|---|---|---|---|
| | **Legacy** | **Fused** | **Legacy** | **Fused** |
| Position error while driving, RMS | 9.7 cm | 3.8 cm | 3.7 cm | 2.4 cm |
| Wander of the pose while parked | 7.4 mm | 1.6 mm | 4.0 mm | 0.8 mm |
| Back within 6 cm inside 0.5 s of a bump | 64% | 82% | 85% | 100% |
| Drive-to-pose: true arrival error, median | 5.0 cm | 2.3 cm | 2.1 cm | 1.5 cm |
| Drive-to-pose: true arrival error, 95th percentile | 17.0 cm | 5.6 cm | 7.2 cm | 3.7 cm |
| Drive-to-pose: arrived within 5 cm | 53% | 92% | 92% | 99% |
| Creep while holding position | 8.6 cm/s | 1.8 cm/s | 3.3 cm/s | 1.6 cm/s |

Retuning the legacy standard deviations does not close the gap: a quarter of the current values
recovers from bumps faster but triples the jitter and times out on 11 of 96 drives on the practice
field; four times the current values is smoother but recovers within 0.5 s only 29% of the time.

One result goes the other way and needs attention on the real robot. Loop-to-loop jitter of the
fused pose is far lower in the typical loop (median 0.6 mm against 2.4 mm on the competition field,
0.75 against 4.8 on the practice field), but its RMS on the competition field is higher (8.4 mm
against 5.0), and likewise with two cameras. The fused pose is quiet nearly all the time and then
occasionally steps by centimeters when it decides the estimate was wrong and replaces it. Some of
those steps are correct recoveries from wheel slip; some are probably false alarms. They did not
hurt drive-to-pose accuracy in simulation, but a step in the pose is a step in the drive command.
Watch for `Vision/Fusion/Status` reading `RELOCALIZED` when nothing hit the robot; if it happens,
raise `consistencyGate` or `slipConfirmUpdates` in `FusionConfig`.

With two or three cameras the picture is the same (fused position error 4 to 5.5 cm against 10 cm
on the practice field). Prioritizing a scoring element's tags cut the field-to-field variation in
where the robot stops in front of it from 2.7 cm to 1.8 cm (median).

Full tables for every scenario, and the error model behind them, are in
[vision-fusion/benchmark-results.md](vision-fusion/benchmark-results.md). To regenerate them:
`./gradlew visionBenchmark` (about ten minutes).

![Position error over one drive](vision-fusion/error-over-time.svg)

![Estimated position while parked](vision-fusion/holding-still.svg)

## Why the old pipeline thrashes

In the old pipeline each camera works out a robot pose by itself, and each pose is fed to WPILib's
`SwerveDrivePoseEstimator` with a standard deviation that grows with the square of tag distance.
Three things go wrong.

1. **A camera's pose is much better in some directions than others, and the filter is not told
   which.** A camera looking at one or two tags four meters away knows the bearing to them very
   well and its own range and heading poorly. A one-degree error in the solved camera orientation
   moves the pose 7 cm at that distance. Boiling that down to "x, y, heading, each plus or minus
   so much" throws away the one thing the filter needs to know.
2. **Mounting and field errors are constant, not random.** If the front camera is really yawed one
   degree from its configured mount, every pose it produces is offset the same way. So is every
   pose from a tag that is 3 cm out of place. The filter treats each one as fresh, independent
   evidence, so it is pulled toward whichever camera reported last, and back again. That is the
   thrash.
3. **The only knob is trust.** Raising the standard deviations makes each pull smaller, which hides
   the thrash, and makes the robot slow to notice when it has genuinely been bumped. Lowering them
   does the reverse. The benchmark shows both ends of that trade (the "std devs / 4" and
   "std devs x 4" rows): neither is good.

## What the new estimator does differently

`TagFusionEstimator` (in `visionfusion`) fuses at the measurement level: its inputs
are the pixel positions of tag corners, not poses. Every corner from every camera is one
measurement of a single shared state, solved together.

- **One solve for all cameras.** Each loop, all new frames go into one least-squares problem: find
  the robot pose that best explains every corner seen by every camera, and that also agrees with
  where the wheels and gyro say the robot has moved since the last update. A camera that only
  knows its bearing to a tag contributes exactly that, and another camera's view supplies the
  rest.
- **The robot is assumed level on the floor.** That leaves three unknowns (x, y, heading) instead
  of six, which is what makes even a single distant tag useful and removes the single-tag flip
  ambiguity.
- **Camera mounting error is part of the state.** The estimator carries a small orientation
  correction for each camera and refines it whenever cameras disagree in the way a mounting error
  would explain. Once learned, the cameras stop disagreeing. The corrections are logged
  (`Vision/Fusion/MountCorrectionDeg/<camera>`); if one sits at a degree or more, fix that mount
  or run the calibration below.
- **Tag placement error is modeled for what it is.** A misplaced tag moves all four of its corners
  together. The estimator splits each tag's corners into that common shift, trusted only as far as
  the field is trusted (`tagSigmaMeters`), and the tag's apparent size and shape, trusted to the
  pixel. So a tag in the wrong place cannot yank the pose, but still tells the robot how far away
  it is.
- **Stiff when sure, fast when not.** Each update weighs the cameras against the odometry
  prediction by their actual uncertainties. Parked and well localized, new frames barely move the
  pose, so there is no jitter. After hard driving the prediction is less certain and the cameras
  count for more. If the cameras agree with each other but not with the estimate three updates
  running (a collision, wheel slip), the estimate is declared wrong and replaced within about
  60 ms. This is what removes the smooth-or-responsive trade.
- **Cameras need not be synchronized.** Frames taken at different instants are tied together by
  the wheel odometry between their timestamps.

The noise model lives in `FusionConfig`. Every field is a physical quantity ("how far off might a
tag be?"), not a gain. The two worth setting per robot and field:

| Field | Meaning | Typical |
|---|---|---|
| `tagSigmaMeters`, `tagTwistSigmaRad` | How far tags may be from the layout | 1 cm / 0.3 deg competition field; 3 cm / 1.5 deg hand-built practice field |
| `mountSigmaRad` | How far camera orientations may be from `VisionConstants` | 1 deg from CAD; 0.3 deg after calibration |

## Using it

**Switching.** `VisionConstants.useFusedPose` (default `true`) chooses the pose `Drive.getPose()`
returns. Both estimators always run, so a log from either setting shows both: `Odometry/FusedPose`,
`Odometry/LegacyPose`, and `Odometry/WheelsOnly`. `drive.setUseFusedPose(false)` switches at run
time.

**Requirements.** Each camera must be calibrated in PhotonVision, because corner pixels mean
nothing without the lens model. A camera that reports no calibration is skipped and raises an
alert. `VisionConstants.cameraConfigs` must list every camera.

**Priority tags.** While driving up to something, position the robot relative to the tags on it:

```java
vision.setPriorityTags(25, 26);   // or the command form: vision.prioritizeTags(25, 26)
// ... drive to the scoring position ...
vision.clearPriorityTags();
```

While any priority tag is in view it is treated as exactly placed across the floor, other tags are
down-weighted to a tenth (`nonPriorityWeight`), and the estimate re-anchors onto the priority tags
the moment they appear. The pose then follows the structure the tags are on, wherever it really
is. `preferHubTagsOn()` and friends now set the hub tags as priority tags as well as doing what
they did before.

**What to watch in AdvantageScope** (all under `Vision/Fusion/`):

| Key | Healthy | Meaning when not |
|---|---|---|
| `Status` | `FUSED` | `FUSED_DOWNWEIGHTED` often: tags or mounts worse than the config says. `RELOCALIZED`: the estimate was replaced (bump or slip). `REJECTED`: unusable frames |
| `Chi2PerDof` | around 1 | Well above 1: raise `tagSigmaMeters`, or calibrate |
| `ReprojectionRmsPx` | a few px | Large: a bad mount, a bad tag, or a camera without a good lens calibration |
| `PositionSigmaMeters` | under 0.02 with tags in view | Grows while no tags are visible |

## Calibrating the cameras

`CalibrateCameras` measures where the cameras really are, using only field tags and the robot's
own wheels and gyro. It is on the dashboard as **Calibrate Cameras**.

1. Put the robot where it has about 3 m of clear floor ahead and 2 m to its left, with tags
   visible in most directions. Use the best field available: the answer is only as good as the
   tags it is measured against.
2. Enable, and start **Calibrate Cameras**. The robot spins both ways, drives 2 m forward, spins
   both ways again, drives back, then 1.5 m left and back. About 30 seconds.
3. Read the console. It prints the reprojection error before and after, each tag's apparent
   offset, and Java source for the calibrated mounts.
4. The new mounts are already in use by the running code. To keep them, paste the printed
   `CameraConfig` lines into `VisionConstants`, then lower `fusionConfig.mountSigmaRad` to about
   0.3 degrees.

How it works: the spin shows each camera's position and tilt (it traces a circle around the
robot's center of rotation). The straight drives show which way the robot calls forward, which a
spin alone cannot. Spinning both ways cancels timestamp latency. One solve finds all cameras at
once.

Two by-products are printed and are worth reading:

- **Tag offsets.** A tag several times worse than the rest is probably misplaced. On the practice
  field this is a quick way to find the worst ones. To fix the layout itself, survey the field
  with WPIcal and load its JSON in place of the default layout.
- **Gyro and wheel scale.** "Wheels under-read distance by 1.2%" means the configured wheel radius
  is about 1.2% too small.

Camera position is held close to its configured value on purpose (2 cm, `translationPriorMeters`).
A tape measure gives position as well as tags can, and it is orientation that matters: an
orientation error is multiplied by the distance to the tag.

In simulation the routine brought the orientation disagreement between cameras from
1.45 to 0.13 degrees on a competition-grade field and to 0.39 on the
3 cm practice field. Calibration made only a small difference to the fused results, because the
estimator already learns mounting error as it drives; its main value is starting each match
already corrected, and the diagnostics above.

## The simulation

The benchmark (`src/test/java/frc/robot/visionsim`) runs the robot's real vision code against
PhotonVision's simulated cameras on a robot and field that are deliberately imperfect:

- cameras mounted off their configured position (1 degree and 1.5 cm, 1 sigma, per axis);
- whole field structures and individual tags misplaced (3 cm and 1.5 degrees for the practice
  field; 0.5 cm for the competition field);
- pixel noise, 30 ms latency, unsynchronized cameras at different frame rates, a few milliseconds
  of timestamp error per camera;
- wheel odometry with scale error, scrub and slip, and a 12 cm bump every 12 seconds or so of
  driving that the wheels do not see.

Each "robot" is a different random draw of all of these. Every pipeline sees the same camera
frames and odometry. Three experiments are run: all pipelines estimating along one drive; each
pipeline driving the robot to a series of poses on its own estimate, scored on where the robot
truly ended up; and driving up to a hub face with and without priority tags.

To watch it instead of measuring it: `./gradlew simulateJava -PvisionSim` runs the normal robot
simulation with simulated cameras (error sizes are constants at the top of
`VisionIOPhotonVisionSim`). In AdvantageScope compare `FieldSimulation/RobotPosition` (truth)
with `Odometry/FusedPose` and `Odometry/LegacyPose`. Without `-PvisionSim` the simulation behaves
as before: no cameras, and the robot is told its true pose.

Simulator caveats that affect how far to trust the numbers:

- PhotonVision's simulator has no occlusion, so cameras see tags through the hub. Both pipelines
  get the same extra tags.
- Its `VisionSystemSim.update()` stamps each frame up to one robot loop later than the instant it
  rendered. `TagCameraSim` replaces it for that reason.
- The drivetrain is a simple acceleration-limited model, not maple-sim physics, so that slip and
  bumps can be injected on purpose and identically for every pipeline.
- Lens distortion is zero in the simulated cameras. The undistortion code is therefore exercised
  only as a pass-through.

## What has not been checked

- **Nothing here has run on the real robot.** Before trusting it in a match: drive with
  `useFusedPose = false`, and compare `Odometry/FusedPose` against `Odometry/LegacyPose` in the
  log.
- **roboRIO loop time.** One fused update took about 23 microseconds on a development PC. A
  roboRIO 2 is perhaps 10 to 20 times slower, which should still fit, but measure it.
- **Driving over the bump.** The estimator assumes a level robot. Tilted, the tags will not fit;
  the consistency check should then down-weight or reject those frames, but this was not
  simulated.
- **Real lens distortion and real corner-detection noise.**
- **The legacy numbers on the practice field are worse than the team's experience may suggest.**
  If the real practice field is better than 3 cm and 1.5 degrees, the gap will be smaller; the
  competition-field rows are the conservative comparison.

## Where things are

| File | What |
|---|---|
| `visionfusion/TagFusionEstimator.java` | The estimator |
| `visionfusion/FusionConfig.java` | Its noise model |
| `visionfusion/CameraCalibrator.java` | The calibration solve |
| `visionfusion/CalibrateCameras.java` | The calibration routine |
| `subsystems/vision/Vision.java` | Feeds raw corners to the estimator; priority-tag API |
| `subsystems/vision/VisionIO*.java` | Corners and lens calibration are now logged inputs |
| `subsystems/drive/Drive.java` | Owns both estimators; `getPose()` chooses |
| `visionfusion/TagCameraSim.java` | Simulated cameras with mounting and field errors |
| `src/test/.../visionsim/` | The benchmark |
| `src/test/.../visionfusion/` | Unit tests (`./gradlew test`) |
