package frc.robot.subsystems.vision.fusion;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

/**
 * Allocation-free geometry and small dense linear algebra shared by the fusion estimator and the
 * camera calibrator.
 *
 * <p>Everything here works on plain doubles on purpose. The estimator projects a few hundred tag
 * corners per robot loop (every corner once per Jacobian column), and doing that with Pose3d
 * objects would allocate thousands of short-lived objects every 20 ms on the roboRIO.
 *
 * <p>Conventions: the robot and camera frames are WPILib's (x forward, y left, z up). Image
 * coordinates are OpenCV's normalized coordinates (x right, y down, at unit depth), so a point
 * (cx, cy, cz) in the camera frame images at (-cy/cx, -cz/cx).
 */
public final class FusionMath {

  private FusionMath() {}

  /** Edge length of the 36h11 tags used since 2024, in meters. */
  public static final double TAG_SIZE_METERS = Units.inchesToMeters(6.5);

  /** Row-major 3x3 rotation matrix of a Rotation3d. */
  public static double[] rotationMatrix(Rotation3d rot) {
    Quaternion q = rot.getQuaternion();
    double w = q.getW();
    double x = q.getX();
    double y = q.getY();
    double z = q.getZ();
    return new double[] {
      1 - 2 * (y * y + z * z),
      2 * (x * y - w * z),
      2 * (x * z + w * y),
      2 * (x * y + w * z),
      1 - 2 * (x * x + z * z),
      2 * (y * z - w * x),
      2 * (x * z - w * y),
      2 * (y * z + w * x),
      1 - 2 * (x * x + y * y)
    };
  }

  /** Inverse of {@link #rotationMatrix(Rotation3d)}. */
  public static Rotation3d toRotation3d(double[] r) {
    // Shepperd's method; picks the numerically largest pivot.
    double trace = r[0] + r[4] + r[8];
    double w;
    double x;
    double y;
    double z;
    if (trace > 0) {
      double s = Math.sqrt(trace + 1.0) * 2;
      w = 0.25 * s;
      x = (r[7] - r[5]) / s;
      y = (r[2] - r[6]) / s;
      z = (r[3] - r[1]) / s;
    } else if (r[0] > r[4] && r[0] > r[8]) {
      double s = Math.sqrt(1.0 + r[0] - r[4] - r[8]) * 2;
      w = (r[7] - r[5]) / s;
      x = 0.25 * s;
      y = (r[1] + r[3]) / s;
      z = (r[2] + r[6]) / s;
    } else if (r[4] > r[8]) {
      double s = Math.sqrt(1.0 + r[4] - r[0] - r[8]) * 2;
      w = (r[2] - r[6]) / s;
      x = (r[1] + r[3]) / s;
      y = 0.25 * s;
      z = (r[5] + r[7]) / s;
    } else {
      double s = Math.sqrt(1.0 + r[8] - r[0] - r[4]) * 2;
      w = (r[3] - r[1]) / s;
      x = (r[2] + r[6]) / s;
      y = (r[5] + r[7]) / s;
      z = 0.25 * s;
    }
    return new Rotation3d(new Quaternion(w, x, y, z));
  }

  /**
   * out = base * Exp(rx, ry, rz): the base rotation followed by a small rotation expressed in the
   * rotated (camera) frame.
   */
  public static void applyLocalRotation(
      double[] base, double rx, double ry, double rz, double[] out) {
    double angle = Math.sqrt(rx * rx + ry * ry + rz * rz);
    double a;
    double b;
    if (angle < 1e-9) {
      a = 1.0;
      b = 0.5;
    } else {
      a = Math.sin(angle) / angle;
      b = (1 - Math.cos(angle)) / (angle * angle);
    }
    // Rodrigues: E = I + a*K + b*K^2
    double e00 = 1 - b * (ry * ry + rz * rz);
    double e01 = -a * rz + b * rx * ry;
    double e02 = a * ry + b * rx * rz;
    double e10 = a * rz + b * rx * ry;
    double e11 = 1 - b * (rx * rx + rz * rz);
    double e12 = -a * rx + b * ry * rz;
    double e20 = -a * ry + b * rx * rz;
    double e21 = a * rx + b * ry * rz;
    double e22 = 1 - b * (rx * rx + ry * ry);
    for (int row = 0; row < 3; row++) {
      double b0 = base[row * 3];
      double b1 = base[row * 3 + 1];
      double b2 = base[row * 3 + 2];
      out[row * 3] = b0 * e00 + b1 * e10 + b2 * e20;
      out[row * 3 + 1] = b0 * e01 + b1 * e11 + b2 * e21;
      out[row * 3 + 2] = b0 * e02 + b1 * e12 + b2 * e22;
    }
  }

  /**
   * Projects a field point into a camera.
   *
   * @param robotX robot x on the field, meters
   * @param robotY robot y on the field, meters
   * @param cos cosine of robot heading
   * @param sin sine of robot heading
   * @param camRot row-major robot-to-camera rotation
   * @param camX camera position in the robot frame
   * @param out receives the normalized image coordinates
   * @return depth along the optical axis in meters; the projection is only meaningful when this is
   *     comfortably positive
   */
  public static double project(
      double robotX,
      double robotY,
      double cos,
      double sin,
      double[] camRot,
      double camX,
      double camY,
      double camZ,
      double px,
      double py,
      double pz,
      double[] out) {
    double dx = px - robotX;
    double dy = py - robotY;
    // field -> robot (the robot is assumed level on the floor)
    double vx = cos * dx + sin * dy - camX;
    double vy = -sin * dx + cos * dy - camY;
    double vz = pz - camZ;
    // robot -> camera is the transpose of the camera's rotation
    double cx = camRot[0] * vx + camRot[3] * vy + camRot[6] * vz;
    double cy = camRot[1] * vx + camRot[4] * vy + camRot[7] * vz;
    double cz = camRot[2] * vx + camRot[5] * vy + camRot[8] * vz;
    out[0] = -cy / cx;
    out[1] = -cz / cx;
    return cx;
  }

  /**
   * The four corners of a tag on the field, in the order PhotonVision reports detected corners
   * (matching {@code TargetModel.kAprilTag36h11}): looking at the tag, bottom-left, bottom-right,
   * top-right, top-left.
   *
   * @return 12 doubles: x, y, z for each corner
   */
  public static double[] tagCorners(Pose3d tagPose) {
    double h = TAG_SIZE_METERS / 2;
    double[][] local = {{0, -h, -h}, {0, h, -h}, {0, h, h}, {0, -h, h}};
    double[] out = new double[12];
    for (int i = 0; i < 4; i++) {
      Translation3d p =
          tagPose
              .getTranslation()
              .plus(
                  new Translation3d(local[i][0], local[i][1], local[i][2])
                      .rotateBy(tagPose.getRotation()));
      out[i * 3] = p.getX();
      out[i * 3 + 1] = p.getY();
      out[i * 3 + 2] = p.getZ();
    }
    return out;
  }

  /** Wraps an angle to (-pi, pi]. */
  public static double wrap(double angle) {
    return Math.atan2(Math.sin(angle), Math.cos(angle));
  }

  // ---------------------------------------------------------------------------------------------
  // Dense symmetric positive-definite linear algebra. The systems here are at most ~30x30.
  // ---------------------------------------------------------------------------------------------

  /**
   * In-place Cholesky factorization A = L L^T of a symmetric positive-definite matrix; only the
   * lower triangle is read and written.
   *
   * @return false if the matrix is not positive definite
   */
  public static boolean cholesky(double[][] a) {
    int n = a.length;
    for (int j = 0; j < n; j++) {
      double d = a[j][j];
      for (int k = 0; k < j; k++) {
        d -= a[j][k] * a[j][k];
      }
      if (!(d > 1e-300)) {
        return false;
      }
      d = Math.sqrt(d);
      a[j][j] = d;
      for (int i = j + 1; i < n; i++) {
        double s = a[i][j];
        for (int k = 0; k < j; k++) {
          s -= a[i][k] * a[j][k];
        }
        a[i][j] = s / d;
      }
    }
    return true;
  }

  /** Solves L L^T x = b in place, given the factor from {@link #cholesky}. */
  public static void choleskySolve(double[][] l, double[] b) {
    int n = l.length;
    for (int i = 0; i < n; i++) {
      double s = b[i];
      for (int k = 0; k < i; k++) {
        s -= l[i][k] * b[k];
      }
      b[i] = s / l[i][i];
    }
    for (int i = n - 1; i >= 0; i--) {
      double s = b[i];
      for (int k = i + 1; k < n; k++) {
        s -= l[k][i] * b[k];
      }
      b[i] = s / l[i][i];
    }
  }

  /**
   * Inverse of a symmetric positive-definite matrix.
   *
   * @return the inverse, or null if the matrix is not positive definite
   */
  public static double[][] invertSpd(double[][] a) {
    int n = a.length;
    double[][] l = copy(a);
    if (!cholesky(l)) {
      return null;
    }
    double[][] inv = new double[n][n];
    double[] col = new double[n];
    for (int j = 0; j < n; j++) {
      java.util.Arrays.fill(col, 0);
      col[j] = 1;
      choleskySolve(l, col);
      for (int i = 0; i < n; i++) {
        inv[i][j] = col[i];
      }
    }
    // remove the asymmetry that rounding leaves behind
    for (int i = 0; i < n; i++) {
      for (int j = i + 1; j < n; j++) {
        double m = 0.5 * (inv[i][j] + inv[j][i]);
        inv[i][j] = m;
        inv[j][i] = m;
      }
    }
    return inv;
  }

  public static double[][] copy(double[][] a) {
    double[][] out = new double[a.length][];
    for (int i = 0; i < a.length; i++) {
      out[i] = a[i].clone();
    }
    return out;
  }
}
