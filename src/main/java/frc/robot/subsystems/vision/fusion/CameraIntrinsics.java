package frc.robot.subsystems.vision.fusion;

/**
 * Pinhole intrinsics plus OpenCV distortion coefficients (k1, k2, p1, p2, k3, k4, k5, k6; trailing
 * coefficients may be omitted).
 */
public record CameraIntrinsics(double fx, double fy, double cx, double cy, double[] dist) {

  /**
   * Builds intrinsics from the arrays PhotonVision publishes.
   *
   * @param cameraMatrix row-major 3x3 camera matrix
   * @param distCoeffs distortion coefficients, possibly empty
   * @return the intrinsics, or null if the camera matrix is missing or malformed (an uncalibrated
   *     camera)
   */
  public static CameraIntrinsics fromArrays(double[] cameraMatrix, double[] distCoeffs) {
    if (cameraMatrix == null || cameraMatrix.length != 9 || !(cameraMatrix[0] > 1.0)) {
      return null;
    }
    return new CameraIntrinsics(
        cameraMatrix[0],
        cameraMatrix[4],
        cameraMatrix[2],
        cameraMatrix[5],
        distCoeffs == null ? new double[0] : distCoeffs.clone());
  }

  private double coeff(int i) {
    return i < dist.length ? dist[i] : 0.0;
  }

  /**
   * Converts a detected pixel to undistorted normalized image coordinates.
   *
   * @param out receives (x, y) at unit depth
   */
  public void pixelToNormalized(double u, double v, double[] out) {
    double xd = (u - cx) / fx;
    double yd = (v - cy) / fy;
    boolean distorted = false;
    for (double d : dist) {
      if (d != 0.0) {
        distorted = true;
        break;
      }
    }
    if (!distorted) {
      out[0] = xd;
      out[1] = yd;
      return;
    }
    // Fixed-point inversion of the distortion model, as cv::undistortPoints does.
    double k1 = coeff(0);
    double k2 = coeff(1);
    double p1 = coeff(2);
    double p2 = coeff(3);
    double k3 = coeff(4);
    double k4 = coeff(5);
    double k5 = coeff(6);
    double k6 = coeff(7);
    double x = xd;
    double y = yd;
    for (int i = 0; i < 12; i++) {
      double r2 = x * x + y * y;
      double radial = (1 + ((k3 * r2 + k2) * r2 + k1) * r2) / (1 + ((k6 * r2 + k5) * r2 + k4) * r2);
      double dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
      double dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
      x = (xd - dx) / radial;
      y = (yd - dy) / radial;
    }
    out[0] = x;
    out[1] = y;
  }

  /** Mean focal length in pixels, used to convert pixel noise to normalized units. */
  public double focal() {
    return 0.5 * (fx + fy);
  }
}
