package frc.robot.visionsim;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * A plain drive-to-pose controller: head straight for the goal as fast as the deceleration limit
 * allows, with a proportional finish. It acts on whatever pose it is given, so any noise or
 * jumping in that pose goes straight into the commanded velocity, as it would on the robot.
 */
public final class Navigator {

  private Navigator() {}

  public static final double POSITION_TOLERANCE = 0.03;
  public static final double HEADING_TOLERANCE = Math.toRadians(1.5);

  private static final double DECEL = 0.7 * SimWorld.MAX_ACCEL;
  private static final double KP = 5.0;
  private static final double ANGULAR_DECEL = 0.7 * SimWorld.MAX_ALPHA;
  private static final double KP_THETA = 6.0;

  public record Command(Translation2d fieldVelocity, double omega) {}

  public static Command drive(Pose2d current, Pose2d goal) {
    Translation2d toGoal = goal.getTranslation().minus(current.getTranslation());
    double distance = toGoal.getNorm();
    double speed =
        Math.min(SimWorld.MAX_SPEED, Math.min(Math.sqrt(2 * DECEL * distance), KP * distance));
    Translation2d velocity = distance > 1e-6 ? toGoal.times(speed / distance) : new Translation2d();
    double headingError = goal.getRotation().minus(current.getRotation()).getRadians();
    double omega =
        Math.signum(headingError)
            * Math.min(
                SimWorld.MAX_OMEGA,
                Math.min(
                    Math.sqrt(2 * ANGULAR_DECEL * Math.abs(headingError)),
                    KP_THETA * Math.abs(headingError)));
    return new Command(velocity, MathUtil.clamp(omega, -SimWorld.MAX_OMEGA, SimWorld.MAX_OMEGA));
  }

  public static boolean atGoal(Pose2d current, Pose2d goal) {
    return current.getTranslation().getDistance(goal.getTranslation()) < POSITION_TOLERANCE
        && Math.abs(goal.getRotation().minus(current.getRotation()).getRadians())
            < HEADING_TOLERANCE;
  }
}
