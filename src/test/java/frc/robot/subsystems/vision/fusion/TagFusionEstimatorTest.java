package frc.robot.subsystems.vision.fusion;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;

/**
 * Checks the estimator against corners synthesized with WPILib's own geometry classes, which share
 * no code with the estimator's fast projection path.
 */
class TagFusionEstimatorTest {

  static final CameraIntrinsics INTRINSICS =
      new CameraIntrinsics(900, 900, 640, 400, new double[0]);

  /** A small room: tags on all four walls facing inward. */
  static AprilTagFieldLayout layout() {
    List<AprilTag> tags = new ArrayList<>();
    tags.add(new AprilTag(1, new Pose3d(8, 2, 1.0, new Rotation3d(0, 0, Math.PI))));
    tags.add(new AprilTag(2, new Pose3d(8, 5, 1.2, new Rotation3d(0, 0, Math.PI))));
    tags.add(new AprilTag(3, new Pose3d(0, 3, 1.0, new Rotation3d(0, 0, 0))));
    tags.add(new AprilTag(4, new Pose3d(3, 7, 1.1, new Rotation3d(0, 0, -Math.PI / 2))));
    tags.add(new AprilTag(5, new Pose3d(5, 0, 0.9, new Rotation3d(0, 0, Math.PI / 2))));
    tags.add(new AprilTag(6, new Pose3d(6, 7, 1.1, new Rotation3d(0, 0, -Math.PI / 2))));
    return new AprilTagFieldLayout(tags, 8, 7);
  }

  static final Transform3d[] MOUNTS = {
    new Transform3d(0.3, 0.0, 0.5, new Rotation3d(0, Math.toRadians(-15), 0)),
    new Transform3d(0.0, 0.3, 0.5, new Rotation3d(0, Math.toRadians(-15), Math.PI / 2)),
    new Transform3d(-0.3, 0.0, 0.5, new Rotation3d(0, Math.toRadians(-15), Math.PI)),
    new Transform3d(0.0, -0.3, 0.5, new Rotation3d(0, Math.toRadians(-15), -Math.PI / 2)),
  };

  /** Images the layout through a camera using Pose3d math. */
  static CameraFrame render(
      AprilTagFieldLayout layout,
      int cameraIndex,
      double timestamp,
      Pose2d robot,
      Transform3d trueMount,
      Transform3d configuredMount,
      double noisePx,
      Random random) {
    Pose3d camera = new Pose3d(robot).transformBy(trueMount);
    List<CameraFrame.Tag> tags = new ArrayList<>();
    double half = FusionMath.TAG_SIZE_METERS / 2;
    double[][] local = {{0, -half, -half}, {0, half, -half}, {0, half, half}, {0, -half, half}};
    for (AprilTag tag : layout.getTags()) {
      // Only tags facing the camera.
      Translation3d toCamera = camera.getTranslation().minus(tag.pose.getTranslation());
      Translation3d normal = new Translation3d(1, 0, 0).rotateBy(tag.pose.getRotation());
      double facing =
          (toCamera.getX() * normal.getX()
                  + toCamera.getY() * normal.getY()
                  + toCamera.getZ() * normal.getZ())
              / toCamera.getNorm();
      if (facing < 0.3) {
        continue;
      }
      double[] corners = new double[8];
      boolean visible = true;
      for (int c = 0; c < 4; c++) {
        Pose3d corner =
            tag.pose.transformBy(
                new Transform3d(
                    new Translation3d(local[c][0], local[c][1], local[c][2]), new Rotation3d()));
        Translation3d inCamera = corner.relativeTo(camera).getTranslation();
        if (inCamera.getX() < 0.2) {
          visible = false;
          break;
        }
        double u = INTRINSICS.fx() * (-inCamera.getY() / inCamera.getX()) + INTRINSICS.cx();
        double v = INTRINSICS.fy() * (-inCamera.getZ() / inCamera.getX()) + INTRINSICS.cy();
        if (u < 0 || u > 1280 || v < 0 || v > 800) {
          visible = false;
          break;
        }
        corners[2 * c] = u + noisePx * random.nextGaussian();
        corners[2 * c + 1] = v + noisePx * random.nextGaussian();
      }
      if (visible) {
        tags.add(new CameraFrame.Tag(tag.ID, corners));
      }
    }
    return new CameraFrame(cameraIndex, timestamp, configuredMount, INTRINSICS, tags, null);
  }

  static List<CameraFrame> renderAll(
      AprilTagFieldLayout layout,
      double timestamp,
      Pose2d robot,
      Transform3d[] trueMounts,
      double noisePx,
      Random random) {
    List<CameraFrame> frames = new ArrayList<>();
    for (int c = 0; c < MOUNTS.length; c++) {
      frames.add(render(layout, c, timestamp, robot, trueMounts[c], MOUNTS[c], noisePx, random));
    }
    return frames;
  }

  @Test
  void convergesOnTheTruePoseFromNoiselessCorners() {
    AprilTagFieldLayout layout = layout();
    FusionConfig config = new FusionConfig();
    TagFusionEstimator estimator = new TagFusionEstimator(layout, 4, config);
    Pose2d truth = new Pose2d(3.7, 3.1, Rotation2d.fromDegrees(25));
    estimator.addOdometry(0.0, new Pose2d());
    // Start 30 cm and 8 degrees off.
    estimator.resetPose(new Pose2d(3.4, 3.2, Rotation2d.fromDegrees(33)));
    Random random = new Random(1);
    for (int i = 1; i <= 50; i++) {
      estimator.addOdometry(i * 0.02, new Pose2d());
      estimator.update(renderAll(layout, i * 0.02, truth, MOUNTS, 0.0, random));
    }
    Pose2d pose = estimator.getPose();
    assertEquals(truth.getX(), pose.getX(), 0.01);
    assertEquals(truth.getY(), pose.getY(), 0.01);
    assertEquals(truth.getRotation().getRadians(), pose.getRotation().getRadians(), 0.01);
  }

  @Test
  void localizesFromNothingWhenGivenASeed() {
    AprilTagFieldLayout layout = layout();
    TagFusionEstimator estimator = new TagFusionEstimator(layout, 4, new FusionConfig());
    Pose2d truth = new Pose2d(5.0, 4.0, Rotation2d.fromDegrees(-120));
    Random random = new Random(2);
    assertTrue(!estimator.isLocalized());
    for (int i = 0; i <= 5; i++) {
      estimator.addOdometry(i * 0.02, new Pose2d());
      List<CameraFrame> seeded = new ArrayList<>();
      for (CameraFrame frame : renderAll(layout, i * 0.02, truth, MOUNTS, 0.5, random)) {
        // A seed that is in the right neighbourhood, as a coprocessor's own estimate would be.
        seeded.add(
            new CameraFrame(
                frame.cameraIndex(),
                frame.timestamp(),
                frame.robotToCamera(),
                frame.intrinsics(),
                frame.tags(),
                new Pose2d(5.3, 3.8, Rotation2d.fromDegrees(-110))));
      }
      estimator.update(seeded);
    }
    assertTrue(estimator.isLocalized());
    Pose2d pose = estimator.getPose();
    assertEquals(truth.getX(), pose.getX(), 0.03);
    assertEquals(truth.getY(), pose.getY(), 0.03);
    assertEquals(
        0.0, truth.getRotation().minus(pose.getRotation()).getRadians(), Math.toRadians(1.0));
  }

  @Test
  void followsOdometryBetweenFramesAndRecoversFromASlip() {
    AprilTagFieldLayout layout = layout();
    TagFusionEstimator estimator = new TagFusionEstimator(layout, 4, new FusionConfig());
    Random random = new Random(3);
    estimator.addOdometry(0.0, new Pose2d());
    estimator.resetPose(new Pose2d(2.0, 3.0, Rotation2d.kZero));
    double t = 0;
    Pose2d truth = new Pose2d(2.0, 3.0, Rotation2d.kZero);
    Pose2d odom = new Pose2d();
    // Drive +x at 2 m/s for a second.
    for (int i = 0; i < 50; i++) {
      t += 0.02;
      truth = new Pose2d(truth.getX() + 0.04, truth.getY(), truth.getRotation());
      odom = new Pose2d(odom.getX() + 0.04, odom.getY(), odom.getRotation());
      estimator.addOdometry(t, odom);
      estimator.update(renderAll(layout, t, truth, MOUNTS, 0.5, random));
    }
    assertEquals(truth.getX(), estimator.getPose().getX(), 0.03);

    // The robot is shoved 40 cm sideways; the wheels see none of it.
    truth = new Pose2d(truth.getX(), truth.getY() + 0.4, truth.getRotation());
    int updatesToRecover = -1;
    for (int i = 0; i < 25; i++) {
      t += 0.02;
      estimator.addOdometry(t, odom);
      estimator.update(renderAll(layout, t, truth, MOUNTS, 0.5, random));
      if (updatesToRecover < 0 && Math.abs(estimator.getPose().getY() - truth.getY()) < 0.05) {
        updatesToRecover = i + 1;
      }
    }
    assertTrue(updatesToRecover > 0 && updatesToRecover <= 6, "recovered in " + updatesToRecover);
    assertEquals(truth.getY(), estimator.getPose().getY(), 0.03);
  }

  @Test
  void learnsACameraMountingError() {
    AprilTagFieldLayout layout = layout();
    TagFusionEstimator estimator = new TagFusionEstimator(layout, 4, new FusionConfig());
    Random random = new Random(4);
    // Camera 0 is really yawed 1.5 degrees from where the code thinks it is.
    Transform3d[] trueMounts = MOUNTS.clone();
    trueMounts[0] =
        new Transform3d(
            MOUNTS[0].getTranslation(),
            MOUNTS[0].getRotation().plus(new Rotation3d(0, 0, Math.toRadians(1.5))));
    estimator.addOdometry(0.0, new Pose2d());
    estimator.resetPose(new Pose2d(4.0, 3.5, Rotation2d.kZero));
    double t = 0;
    // Spin slowly in place so every camera sees every wall.
    for (int i = 0; i < 600; i++) {
      t += 0.02;
      Rotation2d heading = Rotation2d.fromDegrees(i * 1.2);
      Pose2d truth = new Pose2d(4.0, 3.5, heading);
      estimator.addOdometry(t, new Pose2d(0, 0, heading));
      estimator.update(renderAll(layout, t, truth, trueMounts, 0.5, random));
    }
    double[] correction = estimator.getMountCorrection(0);
    // Yaw about the robot's z axis is mostly about the camera's z axis (it is pitched 15 degrees).
    assertEquals(1.5, Math.toDegrees(correction[2]), 0.5);
    for (int c = 1; c < 4; c++) {
      assertEquals(0.0, Math.toDegrees(estimator.getMountCorrection(c)[2]), 0.5);
    }
  }

  @Test
  void priorityTagsPullThePoseOntoThemselves() {
    // Tag 1 is really 5 cm further along y than the layout says. Everything else is right.
    List<AprilTag> shifted = new ArrayList<>();
    for (AprilTag tag : layout().getTags()) {
      Pose3d pose = tag.pose;
      if (tag.ID == 1) {
        pose = new Pose3d(pose.getX(), pose.getY() + 0.05, pose.getZ(), pose.getRotation());
      }
      shifted.add(new AprilTag(tag.ID, pose));
    }
    AprilTagFieldLayout world = new AprilTagFieldLayout(shifted, 8, 7);
    AprilTagFieldLayout believed = layout();
    Pose2d truth = new Pose2d(6.0, 2.5, Rotation2d.kZero);

    double[] y = new double[2];
    for (int pass = 0; pass < 2; pass++) {
      TagFusionEstimator estimator = new TagFusionEstimator(believed, 4, new FusionConfig());
      if (pass == 1) {
        estimator.setPriorityTags(List.of(1));
      }
      Random random = new Random(5);
      estimator.addOdometry(0.0, new Pose2d());
      estimator.resetPose(truth);
      for (int i = 1; i <= 150; i++) {
        estimator.addOdometry(i * 0.02, new Pose2d());
        estimator.update(renderAll(world, i * 0.02, truth, MOUNTS, 0.5, random));
      }
      y[pass] = estimator.getPose().getY();
    }
    // Relative to tag 1, the robot is 5 cm lower in y than its true field position. With the tag
    // prioritized the estimate should sit most of the way there (the other tags still have a
    // small say); without, they outvote it and the estimate stays near the field position.
    assertEquals(truth.getY() - 0.05, y[1], 0.03);
    assertEquals(truth.getY(), y[0], 0.02);
  }
}
