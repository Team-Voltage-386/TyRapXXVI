package frc.robot.visionsim;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.commands.CalibrateCameras;
import frc.robot.constants.jr.VisionConstants;
import frc.robot.subsystems.vision.VisionIOPhotonVision.CameraConfig;
import frc.robot.subsystems.vision.fusion.CameraCalibrator;
import frc.robot.subsystems.vision.fusion.CameraFrame;
import frc.robot.subsystems.vision.fusion.FusionConfig;
import frc.robot.visionsim.Pipelines.Pipeline;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonCamera;

/**
 * Compares the legacy per-camera pipeline with corner-level fusion on simulated robots with
 * imperfect cameras and fields, and writes the results to docs/vision-fusion/.
 *
 * <p>Run with {@code ./gradlew visionBenchmark}. Not part of the normal test run.
 */
@Tag("benchmark")
class VisionBenchmark {

  static final AprilTagFieldLayout LAYOUT = VisionConstants.aprilTagLayout;
  static final int SEEDS = Integer.getInteger("visionBenchmark.seeds", 12);
  static final Path OUT = Path.of("docs", "vision-fusion");

  /** How far in front of a hub face the scoring position is; near enough to matter, far enough
   * that the front camera still has the face's tags in frame. */
  static final double STANDOFF = 1.8;

  static final String LEGACY = "Legacy (current)";
  static final String LEGACY_TIGHT = "Legacy, std devs / 4";
  static final String LEGACY_LOOSE = "Legacy, std devs x 4";
  static final String LEGACY_CAL = "Legacy + calibration";
  static final String FUSED = "Fused";
  static final String FUSED_CAL = "Fused + calibration";

  @BeforeAll
  static void setup() {
    Locale.setDefault(Locale.US);
    HAL.initialize(500, 0);
    PhotonCamera.setVersionCheckEnabled(false);
    SimHooks.pauseTiming();
  }

  /** One robot-and-field combination to evaluate. */
  record Scenario(String title, String key, SimWorld.Errors errors, int[] cameraIndices) {
    CameraConfig[] cameras() {
      CameraConfig[] out = new CameraConfig[cameraIndices.length];
      for (int i = 0; i < out.length; i++) {
        out[i] = VisionConstants.cameraConfigs[cameraIndices[i]];
      }
      return out;
    }

    FusionConfig fusionConfig(boolean calibrated) {
      FusionConfig config = new FusionConfig();
      config.tagSigmaMeters =
          Math.max(0.01, Math.hypot(errors.elementPosMeters, errors.tagPosMeters));
      config.priorityTagSigmaMeters = Math.max(0.003, errors.tagPosMeters);
      config.tagTwistSigmaRad =
          Math.toRadians(Math.max(0.3, Math.hypot(errors.elementYawDeg, errors.tagRotDeg)));
      config.mountSigmaRad = Math.toRadians(calibrated ? 0.3 : 1.0);
      return config;
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Building blocks
  // ---------------------------------------------------------------------------------------------

  static Pose2d randomGoal(Random random) {
    return new Pose2d(
        1.2 + 14.1 * random.nextDouble(),
        1.0 + 6.0 * random.nextDouble(),
        Rotation2d.fromDegrees(360 * random.nextDouble() - 180));
  }

  static Pose2d startPose(long seed) {
    Random random = new Random(seed * 7919 + 13);
    return randomGoal(random);
  }

  /** Where the drive team thinks they put the robot: a few centimeters and a degree or so off. */
  static Pose2d placedPose(Pose2d truth, long seed) {
    Random random = new Random(seed * 104729 + 5);
    return new Pose2d(
        truth.getX() + 0.03 * random.nextGaussian(),
        truth.getY() + 0.03 * random.nextGaussian(),
        truth.getRotation().plus(Rotation2d.fromDegrees(1.0 * random.nextGaussian())));
  }

  static void feed(List<Pipeline> pipelines, List<SimWorld.OdometrySample> samples) {
    for (Pipeline pipeline : pipelines) {
      for (SimWorld.OdometrySample sample : samples) {
        pipeline.addOdometry(sample);
      }
      pipeline.periodic();
    }
  }

  static List<Pipeline> start(SimWorld world, List<Pipeline> pipelines, Pose2d believedStart) {
    List<SimWorld.OdometrySample> samples = world.step();
    for (Pipeline pipeline : pipelines) {
      for (SimWorld.OdometrySample sample : samples) {
        pipeline.addOdometry(sample);
      }
      pipeline.resetPose(believedStart);
      pipeline.periodic();
    }
    return pipelines;
  }

  /** The result of running the calibration routine on a simulated robot. */
  record Calibration(Transform3d[] mounts, CameraCalibrator.Result result, SimWorld world) {}

  /**
   * Runs the on-robot calibration routine: spin both ways, drive out and back, spin again.
   *
   * <p>The world is rebuilt from the same seed afterwards, so the cameras and field being
   * calibrated are the ones later evaluated.
   */
  static Calibration calibrate(Scenario scenario, long seed) {
    return calibrate(scenario, seed, seed);
  }

  static Calibration calibrate(Scenario scenario, long seed, long robotSeed) {
    SimWorld.Errors errors = scenario.errors();
    Pose2d start = new Pose2d(3.0, 4.0, Rotation2d.kZero);
    try (SimWorld world =
        new SimWorld(LAYOUT, scenario.cameras(), errors, start, seed, robotSeed, false)) {
      Pipelines.Fused fused =
          new Pipelines.Fused(
              "calibration", world, LAYOUT, world.cameraConfigs(), scenario.fusionConfig(false));
      fused.recordedFrames = new ArrayList<>();
      Transform3d[] nominal = new Transform3d[scenario.cameras().length];
      for (int i = 0; i < nominal.length; i++) {
        nominal[i] = scenario.cameras()[i].robotToCamera;
      }
      CameraCalibrator calibrator =
          new CameraCalibrator(LAYOUT, nominal, scenario.fusionConfig(false));
      List<Pipeline> pipelines = start(world, List.of(fused), placedPose(start, seed));

      // {duration s, forward m/s, left m/s, omega deg/s} in the robot's own frame
      for (double[] phase : CalibrateCameras.ROUTINE) {
        int loops = (int) Math.round(phase[0] / SimWorld.LOOP);
        for (int i = 0; i < loops; i++) {
          Translation2d field =
              new Translation2d(phase[1], phase[2]).rotateBy(world.truePose().getRotation());
          world.command(field, Math.toRadians(phase[3]));
          feed(pipelines, world.step());
          for (CameraFrame frame : fused.recordedFrames) {
            fused
                .estimator
                .sampleOdometry(frame.timestamp())
                .ifPresent(odom -> calibrator.addSample(frame, odom));
          }
          fused.recordedFrames.clear();
        }
      }
      Pose2d odomOrigin =
          fused.getPose().plus(new Transform2d(fused.wheelOdometry(), new Pose2d()));
      CameraCalibrator.Result result = calibrator.solve(odomOrigin);
      return new Calibration(result == null ? nominal : result.mounts(), result, world);
    }
  }

  static List<Pipeline> allPipelines(Scenario scenario, SimWorld world, Transform3d[] calibrated) {
    List<Pipeline> list = new ArrayList<>();
    list.add(new Pipelines.Legacy(LEGACY, world, world.cameraConfigs(), 1.0));
    list.add(new Pipelines.Legacy(LEGACY_TIGHT, world, world.cameraConfigs(), 0.25));
    list.add(new Pipelines.Legacy(LEGACY_LOOSE, world, world.cameraConfigs(), 4.0));
    list.add(new Pipelines.Legacy(LEGACY_CAL, world, world.cameraConfigs(calibrated), 1.0));
    list.add(
        new Pipelines.Fused(
            FUSED, world, LAYOUT, world.cameraConfigs(), scenario.fusionConfig(false)));
    list.add(
        new Pipelines.Fused(
            FUSED_CAL,
            world,
            LAYOUT,
            world.cameraConfigs(calibrated),
            scenario.fusionConfig(true)));
    return list;
  }

  // ---------------------------------------------------------------------------------------------
  // Experiment 1: everyone watches the same drive
  // ---------------------------------------------------------------------------------------------

  /** A time series kept from one run for plotting. */
  static class Trace {
    final List<Double> time = new ArrayList<>();
    final Map<String, List<Double>> error = new LinkedHashMap<>();
    final Map<String, List<double[]>> holdXY = new LinkedHashMap<>();
  }

  /**
   * Drives a tour of random waypoints using the true pose, so the motion is identical for every
   * pipeline, while all pipelines estimate along.
   */
  static void openLoop(
      Scenario scenario,
      long seed,
      Transform3d[] calibrated,
      Map<String, Metrics> metrics,
      Trace trace) {
    Pose2d start = startPose(seed);
    try (SimWorld world =
        new SimWorld(LAYOUT, scenario.cameras(), scenario.errors(), start, seed, seed, true)) {
      List<Pipeline> pipelines =
          start(world, allPipelines(scenario, world, calibrated), placedPose(start, seed));
      for (Pipeline pipeline : pipelines) {
        metrics.computeIfAbsent(pipeline.name(), Metrics::new).beginRun();
      }
      Random random = new Random(seed * 31 + 1);
      Pose2d goal = start;
      double dwellUntil = world.now() + 2.0;
      double t0 = world.now();
      int holdIndex = 0;
      boolean holding = false;
      for (int loop = 0; loop < 60 / SimWorld.LOOP; loop++) {
        boolean arrived = Navigator.atGoal(world.truePose(), goal) && world.trueSpeed() < 0.02;
        if (arrived && dwellUntil == 0) {
          dwellUntil = world.now() + 2.0;
        } else if (dwellUntil != 0 && world.now() > dwellUntil) {
          goal = randomGoal(random);
          dwellUntil = 0;
        }
        Navigator.Command command = Navigator.drive(world.truePose(), goal);
        world.command(command.fieldVelocity(), command.omega());
        feed(pipelines, world.step());
        for (Pipeline pipeline : pipelines) {
          metrics.get(pipeline.name()).sample(world, pipeline.getPose());
        }
        if (trace != null) {
          trace.time.add(world.now() - t0);
          boolean still = world.trueSpeed() < 0.01 && Math.abs(world.trueOmega()) < 0.01;
          if (still && !holding) {
            holdIndex++;
          }
          holding = still;
          for (Pipeline pipeline : pipelines) {
            Translation2d error =
                pipeline.getPose().getTranslation().minus(world.truePose().getTranslation());
            trace
                .error
                .computeIfAbsent(pipeline.name(), k -> new ArrayList<>())
                .add(error.getNorm());
            // The third stop of the tour, as a picture of what "holding position" looks like.
            if (still && holdIndex == 3) {
              trace
                  .holdXY
                  .computeIfAbsent(pipeline.name(), k -> new ArrayList<>())
                  .add(new double[] {error.getX(), error.getY()});
            }
          }
        }
      }
      for (Pipeline pipeline : pipelines) {
        metrics.get(pipeline.name()).endRun();
      }
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Experiment 2: each pipeline drives the robot itself
  // ---------------------------------------------------------------------------------------------

  /** How well a robot navigating on one pipeline's estimate actually ends up where it was sent. */
  static class DriveStats {
    final List<Double> arrivalError = new ArrayList<>();
    final List<Double> arrivalHeadingError = new ArrayList<>();
    final List<Double> legTime = new ArrayList<>();
    final List<Double> holdSpeed = new ArrayList<>();
    int legs = 0;
    int timeouts = 0;
  }

  interface PipelineFactory {
    Pipeline create(SimWorld world);
  }

  /**
   * Drives a tour of waypoints on the pipeline's own estimate. A leg ends when the estimate has
   * been within tolerance of the goal for 0.2 s; what is scored is where the robot truly is then.
   */
  static void closedLoop(
      Scenario scenario, long seed, PipelineFactory factory, DriveStats stats, int legs) {
    Pose2d start = startPose(seed);
    try (SimWorld world =
        new SimWorld(LAYOUT, scenario.cameras(), scenario.errors(), start, seed, seed, true)) {
      Pipeline pipeline = factory.create(world);
      List<Pipeline> pipelines = start(world, List.of(pipeline), placedPose(start, seed));
      Random random = new Random(seed * 31 + 1);
      for (int i = 0; i < 50; i++) {
        world.command(new Translation2d(), 0);
        feed(pipelines, world.step());
      }
      for (int leg = 0; leg < legs; leg++) {
        Pose2d goal = randomGoal(random);
        driveLeg(world, pipeline, goal, goal, stats);
      }
    }
  }

  /**
   * @param goal the pose the robot is told to reach
   * @param scoredAgainst the pose it is truly meant to end up at (differs from goal only when the
   *     goal was derived from a tag that is not where the layout says)
   */
  static void driveLeg(
      SimWorld world, Pipeline pipeline, Pose2d goal, Pose2d scoredAgainst, DriveStats stats) {
    List<Pipeline> pipelines = List.of(pipeline);
    double legStart = world.now();
    int atGoalLoops = 0;
    boolean done = false;
    while (world.now() - legStart < 12.0) {
      Navigator.Command command = Navigator.drive(pipeline.getPose(), goal);
      world.command(command.fieldVelocity(), command.omega());
      feed(pipelines, world.step());
      atGoalLoops = Navigator.atGoal(pipeline.getPose(), goal) ? atGoalLoops + 1 : 0;
      if (atGoalLoops >= 10) {
        done = true;
        break;
      }
    }
    stats.legs++;
    if (!done) {
      stats.timeouts++;
    }
    stats.legTime.add(world.now() - legStart);
    stats.arrivalError.add(
        world.truePose().getTranslation().getDistance(scoredAgainst.getTranslation()));
    stats.arrivalHeadingError.add(
        Math.abs(world.truePose().getRotation().minus(scoredAgainst.getRotation()).getRadians()));
    // Hold position for a second; a jittery estimate keeps the wheels working.
    for (int i = 0; i < 50; i++) {
      Navigator.Command command = Navigator.drive(pipeline.getPose(), goal);
      world.command(command.fieldVelocity(), command.omega());
      feed(pipelines, world.step());
      stats.holdSpeed.add(world.trueSpeed());
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Experiment 3: priority tags
  // ---------------------------------------------------------------------------------------------

  /** Tags on the same face as the given tag: within 0.8 m and facing the same way. */
  static List<Integer> faceTags(int tagId) {
    Pose3d reference = LAYOUT.getTagPose(tagId).orElseThrow();
    List<Integer> ids = new ArrayList<>();
    for (AprilTag tag : LAYOUT.getTags()) {
      Pose3d pose = LAYOUT.getTagPose(tag.ID).orElseThrow();
      double facing =
          Math.abs(
              pose.getRotation()
                  .toRotation2d()
                  .minus(reference.getRotation().toRotation2d())
                  .getRadians());
      if (pose.getTranslation().getDistance(reference.getTranslation()) < 0.8 && facing < 0.2) {
        ids.add(tag.ID);
      }
    }
    return ids;
  }

  static Pose2d standoff(Pose3d tag, double distance) {
    Pose2d tag2d = tag.toPose2d();
    return new Pose2d(
        tag2d.getTranslation().plus(new Translation2d(distance, tag2d.getRotation())),
        tag2d.getRotation().plus(Rotation2d.k180deg));
  }

  /**
   * Drives up to a scoring element and scores the result against where the element really is.
   * The element is wherever its tags really are, which on an imperfect field is not where the
   * layout says.
   */
  static double[] approach(
      Scenario scenario,
      long seed,
      long robotSeed,
      Transform3d[] calibrated,
      boolean prioritize,
      int tagId) {
    Pose2d start = startPose(seed);
    try (SimWorld world =
        new SimWorld(
            LAYOUT, scenario.cameras(), scenario.errors(), start, seed, robotSeed, false)) {
      Pipelines.Fused pipeline =
          new Pipelines.Fused(
              "approach",
              world,
              LAYOUT,
              world.cameraConfigs(calibrated),
              scenario.fusionConfig(true));
      List<Pipeline> pipelines = start(world, List.of(pipeline), placedPose(start, seed));
      for (int i = 0; i < 50; i++) {
        world.command(new Translation2d(), 0);
        feed(pipelines, world.step());
      }
      List<Integer> face = faceTags(tagId);
      // The face is wherever its tags really are.
      Translation2d nominalCenter = new Translation2d();
      Translation2d trueCenter = new Translation2d();
      for (int id : face) {
        Pose2d nominal = LAYOUT.getTagPose(id).orElseThrow().toPose2d();
        Pose2d built = world.trueLayout.getTagPose(id).orElseThrow().toPose2d();
        nominalCenter = nominalCenter.plus(nominal.getTranslation().div(face.size()));
        trueCenter = trueCenter.plus(built.getTranslation().div(face.size()));
      }
      Pose2d goal = standoff(LAYOUT.getTagPose(tagId).orElseThrow(), STANDOFF);
      Pose2d trueGoal =
          new Pose2d(
              goal.getTranslation().minus(nominalCenter).plus(trueCenter), goal.getRotation());
      if (prioritize) {
        pipeline.vision().setPriorityTags(face.stream().mapToInt(Integer::intValue).toArray());
      }
      driveLeg(world, pipeline, goal, trueGoal, new DriveStats());
      // What scoring depends on is where the face is relative to the robot, since the mechanisms
      // are bolted to the robot. Compare where its center really is in the robot's frame with
      // where the robot meant it to be (x is range, y is sideways).
      Pose2d robot = world.truePose();
      Translation2d actual =
          trueCenter.minus(robot.getTranslation()).rotateBy(robot.getRotation().unaryMinus());
      Translation2d intended =
          nominalCenter.minus(goal.getTranslation()).rotateBy(goal.getRotation().unaryMinus());
      Translation2d miss = actual.minus(intended);
      if (Boolean.getBoolean("visionBenchmark.debug")) {
        var last = pipeline.results.get(pipeline.results.size() - 1);
        StringBuilder twist = new StringBuilder();
        for (int id : face) {
          Pose3d built = world.trueLayout.getTagPose(id).orElseThrow();
          Pose3d nominal = LAYOUT.getTagPose(id).orElseThrow();
          twist.append(
              String.format(
                  " tag%d d=(%+.1f %+.1f %+.1f)cm yaw%+.1f",
                  id,
                  100 * (built.getX() - nominal.getX()),
                  100 * (built.getY() - nominal.getY()),
                  100 * (built.getZ() - nominal.getZ()),
                  Math.toDegrees(built.getRotation().getZ() - nominal.getRotation().getZ())));
        }
        System.out.printf(
            "DBG prio=%b tag=%d face=%s miss=(%+.1f %+.1f)cm estVsGoal=%.1fcm %s chi2=%.2f"
                + " tags=%d cams=%d sig=%.3f seen=%s |%s%n",
            prioritize,
            tagId,
            face,
            100 * miss.getX(),
            100 * miss.getY(),
            100 * pipeline.getPose().getTranslation().getDistance(goal.getTranslation()),
            last.status(),
            last.chi2PerDof(),
            last.tagCount(),
            last.cameraCount(),
            last.positionSigmaMeters(),
            pipeline.lastSeenTags,
            twist);
      }
      return new double[] {miss.getX(), miss.getY()};
    }
  }

  /**
   * Sends a few robots to the same scoring position on many differently built fields.
   *
   * <p>Two numbers matter. The raw miss is how far the robot ends up from the right spot. But each
   * robot also has a constant miss of its own, mostly from not knowing its cameras' positions
   * exactly, which the team removes when it tunes its scoring setpoints. What is left after that
   * is how much the robot's stopping point moves around from one field to the next, and that is
   * what decides whether a setpoint tuned at home still works at an event.
   */
  static String approachExperiment(Scenario scenario) {
    int robots = 4;
    int fields = Math.max(SEEDS, 6);
    int[] tagIds = {26, 21};
    List<List<Double>> raw = List.of(new ArrayList<>(), new ArrayList<>());
    List<List<Double>> tuned = List.of(new ArrayList<>(), new ArrayList<>());
    for (int robot = 0; robot < robots; robot++) {
      long robotSeed = 7000 + robot;
      // Calibrated once, at home.
      Transform3d[] calibrated = calibrate(scenario, 7500 + robot, robotSeed).mounts();
      for (int mode = 0; mode < 2; mode++) {
        for (int tagId : tagIds) {
          List<double[]> misses = new ArrayList<>();
          for (int field = 0; field < fields; field++) {
            misses.add(approach(scenario, 8000 + field, robotSeed, calibrated, mode == 1, tagId));
          }
          double meanX = 0;
          double meanY = 0;
          for (double[] miss : misses) {
            meanX += miss[0] / misses.size();
            meanY += miss[1] / misses.size();
          }
          for (double[] miss : misses) {
            raw.get(mode).add(Math.hypot(miss[0], miss[1]));
            tuned.get(mode).add(Math.hypot(miss[0] - meanX, miss[1] - meanY));
          }
        }
      }
    }
    return Report.approachTable(robots, fields, raw, tuned);
  }

  // ---------------------------------------------------------------------------------------------
  // The benchmark
  // ---------------------------------------------------------------------------------------------

  /** Prints what the calibration routine recovered, camera by camera, for a few robots. */
  @Test
  void calibrationDetail() {
    int[] all = {0, 1, 2, 3};
    for (SimWorld.Errors errors :
        List.of(SimWorld.Errors.competitionField(), SimWorld.Errors.practiceField())) {
      Scenario scenario = new Scenario("detail", "detail", errors, all);
      for (long seed = 1000; seed < 1003; seed++) {
        Calibration calibration = calibrate(scenario, seed);
        CameraCalibrator.Result result = calibration.result();
        System.out.printf(
            "tags %.1f cm, seed %d: rms %.2f -> %.2f px, gyro scale %+.4f wheel scale %+.4f%n",
            errors.tagPosMeters * 100,
            seed,
            result.rmsBeforePx(),
            result.rmsAfterPx(),
            result.gyroScaleError(),
            result.wheelScaleError());
        for (int i = 0; i < all.length; i++) {
          Transform3d truth = calibration.world().trueMounts[i];
          Transform3d nominal = scenario.cameras()[i].robotToCamera;
          Transform3d found = result.mounts()[i];
          Translation3d before = nominal.getTranslation().minus(truth.getTranslation());
          Translation3d after = found.getTranslation().minus(truth.getTranslation());
          System.out.printf(
              "  %-10s frames %3d  rot %.2f -> %.2f deg (sigma %.2f)   xyz error"
                  + " (%+.1f %+.1f %+.1f) -> (%+.1f %+.1f %+.1f) cm (sigma %.1f %.1f %.1f)%n",
              scenario.cameras()[i].cameraName,
              result.framesUsed()[i],
              Math.toDegrees(angleBetween(nominal.getRotation(), truth.getRotation())),
              Math.toDegrees(angleBetween(found.getRotation(), truth.getRotation())),
              Math.toDegrees(result.rotationSigmaRad()[i][2]),
              100 * before.getX(),
              100 * before.getY(),
              100 * before.getZ(),
              100 * after.getX(),
              100 * after.getY(),
              100 * after.getZ(),
              100 * result.translationSigmaMeters()[i][0],
              100 * result.translationSigmaMeters()[i][1],
              100 * result.translationSigmaMeters()[i][2]);
        }
        StringBuilder tags = new StringBuilder("  tag offsets (cm):");
        result
            .tags()
            .forEach(
                (id, report) ->
                    tags.append(
                        String.format(
                            " %d:%.1f(%d)",
                            id, 100 * report.offsetMeters(), report.observations())));
        System.out.println(tags);
      }
    }
  }

  /** Just the scoring-element experiment, for iterating on it. */
  @Test
  void approachOnly() {
    System.out.println(
        approachExperiment(
            new Scenario(
                "Practice field, 4 cameras",
                "practice4",
                SimWorld.Errors.practiceField(),
                new int[] {0, 1, 2, 3})));
  }

  @Test
  void benchmark() throws IOException {
    Files.createDirectories(OUT);
    int[] all = {0, 1, 2, 3};
    List<Scenario> scenarios =
        List.of(
            new Scenario(
                "Practice field, 4 cameras", "practice4", SimWorld.Errors.practiceField(), all),
            new Scenario(
                "Competition field, 4 cameras",
                "competition4",
                SimWorld.Errors.competitionField(),
                all),
            new Scenario(
                "Practice field, 3 cameras",
                "practice3",
                SimWorld.Errors.practiceField(),
                new int[] {0, 1, 2}),
            new Scenario(
                "Practice field, 2 cameras",
                "practice2",
                SimWorld.Errors.practiceField(),
                new int[] {1, 2}));

    StringBuilder report = new StringBuilder();
    report.append("# Vision fusion benchmark results\n\n");
    report.append(
        "Generated by `./gradlew visionBenchmark` ("
            + SEEDS
            + " simulated robots per scenario; each is a different random draw of camera"
            + " mounting errors, tag placement errors and odometry errors). Do not edit by"
            + " hand.\n\n");
    report.append(Report.errorModel(SimWorld.Errors.practiceField(), "Practice field"));
    report.append(Report.errorModel(SimWorld.Errors.competitionField(), "Competition field"));

    for (Scenario scenario : scenarios) {
      long wall = System.currentTimeMillis();
      Map<String, Metrics> metrics = new LinkedHashMap<>();
      Map<String, DriveStats> drive = new LinkedHashMap<>();
      List<double[]> calibrationErrors = new ArrayList<>();
      Trace trace = new Trace();
      boolean primary = scenario.key().equals("practice4");

      for (int s = 0; s < SEEDS; s++) {
        long seed = 1000 + s;
        Calibration calibration = calibrate(scenario, seed);
        Transform3d[] calibrated = calibration.mounts();
        calibrationErrors.add(mountErrors(scenario, seed, calibration));

        openLoop(scenario, seed, calibrated, metrics, primary && s == 0 ? trace : null);

        Map<String, PipelineFactory> drivers = new LinkedHashMap<>();
        drivers.put(LEGACY, w -> new Pipelines.Legacy(LEGACY, w, w.cameraConfigs(), 1.0));
        drivers.put(
            LEGACY_TIGHT, w -> new Pipelines.Legacy(LEGACY_TIGHT, w, w.cameraConfigs(), 0.25));
        drivers.put(
            LEGACY_LOOSE, w -> new Pipelines.Legacy(LEGACY_LOOSE, w, w.cameraConfigs(), 4.0));
        drivers.put(
            LEGACY_CAL, w -> new Pipelines.Legacy(LEGACY_CAL, w, w.cameraConfigs(calibrated), 1.0));
        drivers.put(
            FUSED,
            w ->
                new Pipelines.Fused(
                    FUSED, w, LAYOUT, w.cameraConfigs(), scenario.fusionConfig(false)));
        drivers.put(
            FUSED_CAL,
            w ->
                new Pipelines.Fused(
                    FUSED_CAL,
                    w,
                    LAYOUT,
                    w.cameraConfigs(calibrated),
                    scenario.fusionConfig(true)));
        for (var entry : drivers.entrySet()) {
          closedLoop(
              scenario,
              seed,
              entry.getValue(),
              drive.computeIfAbsent(entry.getKey(), k -> new DriveStats()),
              8);
        }
      }

      report.append("\n## ").append(scenario.title()).append("\n\n");
      report.append(Report.estimateTable(metrics));
      report.append(Report.driveTable(drive));
      report.append(Report.calibrationTable(calibrationErrors));
      if (primary) {
        List<Double> micros = new ArrayList<>();
        // Skip the first few thousand updates, while the JIT is still warming up.
        for (int i = Math.min(5000, Pipelines.UPDATE_NANOS.size() / 2);
            i < Pipelines.UPDATE_NANOS.size();
            i++) {
          micros.add(Pipelines.UPDATE_NANOS.get(i) / 1000.0);
        }
        report.append(
            String.format(
                "### Cost\n\nOne fused update (all cameras' new frames) took %.0f microseconds on"
                    + " average and %.0f at the 99th percentile on the development PC that ran"
                    + " this benchmark. A roboRIO 2 is very roughly 10 to 20 times slower.\n\n",
                Metrics.mean(micros), Metrics.percentile(micros, 99)));
      }
      if (primary) {
        report.append(approachExperiment(scenario));
        Files.writeString(OUT.resolve("error-over-time.svg"), Report.errorPlot(trace));
        Files.writeString(OUT.resolve("holding-still.svg"), Report.holdPlot(trace));
      }
      System.out.printf(
          "%s done in %.0f s%n", scenario.title(), (System.currentTimeMillis() - wall) / 1000.0);
    }
    Files.writeString(OUT.resolve("benchmark-results.md"), report.toString());
    System.out.println(report);
  }

  /**
   * Mounting error before and after calibration, averaged over cameras.
   *
   * @return {rotation before deg, rotation after deg, translation before m, translation after m}
   */
  static double[] mountErrors(Scenario scenario, long seed, Calibration calibration) {
    double rotBefore = 0;
    double rotAfter = 0;
    double transBefore = 0;
    double transAfter = 0;
    Transform3d[] truth = calibration.world().trueMounts;
    int count = truth.length;
    double[][] vectorBefore = new double[count][];
    double[][] vectorAfter = new double[count][];
    for (int i = 0; i < count; i++) {
      Transform3d nominal = scenario.cameras()[i].robotToCamera;
      Transform3d calibrated = calibration.mounts()[i];
      rotBefore += angleBetween(nominal.getRotation(), truth[i].getRotation());
      rotAfter += angleBetween(calibrated.getRotation(), truth[i].getRotation());
      vectorBefore[i] = errorVector(nominal.getRotation(), truth[i].getRotation());
      vectorAfter[i] = errorVector(calibrated.getRotation(), truth[i].getRotation());
      transBefore += nominal.getTranslation().getDistance(truth[i].getTranslation());
      transAfter += calibrated.getTranslation().getDistance(truth[i].getTranslation());
    }
    return new double[] {
      Math.toDegrees(rotBefore / count),
      Math.toDegrees(rotAfter / count),
      Math.toDegrees(disagreement(vectorBefore)),
      Math.toDegrees(disagreement(vectorAfter)),
      transBefore / count,
      transAfter / count
    };
  }

  /** The rotation taking the true orientation to the believed one, as a vector in robot axes. */
  static double[] errorVector(Rotation3d believed, Rotation3d truth) {
    Rotation3d error = truth.unaryMinus().rotateBy(believed);
    double angle = error.getAngle();
    if (angle > Math.PI) {
      angle -= 2 * Math.PI;
    }
    var axis = error.getAxis();
    return new double[] {axis.get(0, 0) * angle, axis.get(1, 0) * angle, axis.get(2, 0) * angle};
  }

  /**
   * How much the cameras' orientation errors differ from one another. An error shared by every
   * camera only turns the whole robot's idea of "forward"; it is the differences between cameras
   * that make them fight.
   */
  static double disagreement(double[][] vectors) {
    double[] mean = new double[3];
    for (double[] v : vectors) {
      for (int k = 0; k < 3; k++) {
        mean[k] += v[k] / vectors.length;
      }
    }
    double sum = 0;
    for (double[] v : vectors) {
      sum +=
          Math.sqrt(
              Math.pow(v[0] - mean[0], 2)
                  + Math.pow(v[1] - mean[1], 2)
                  + Math.pow(v[2] - mean[2], 2));
    }
    return sum / vectors.length;
  }

  static double angleBetween(Rotation3d a, Rotation3d b) {
    double angle = Math.abs(a.minus(b).getAngle());
    return Math.min(angle, 2 * Math.PI - angle);
  }
}
