package frc.robot.visionsim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Scores one pipeline's pose estimate against the truth, accumulated over many runs. */
public class Metrics {

  /** Position error below which a pipeline counts as having recovered from a bump, meters. */
  public static final double RECOVERED = 0.06;

  public final String name;
  public final List<Double> positionError = new ArrayList<>();
  public final List<Double> headingError = new ArrayList<>();

  /**
   * How far the estimate's error moved in one 20 ms loop. The truth cannot do this, so it is
   * pure estimator jitter: exactly what a drive controller would chase.
   */
  public final List<Double> jitter = new ArrayList<>();

  /** Scatter of the estimate while the robot sat still, one value per stop. */
  public final List<Double> holdScatter = new ArrayList<>();

  /** Seconds from a bump until the estimate was back within {@link #RECOVERED}. */
  public final List<Double> recovery = new ArrayList<>();

  private Translation2d previousError;
  private final List<Translation2d> hold = new ArrayList<>();
  private double holdStart;
  private boolean wasStill;
  private double bumpTime = Double.NaN;
  private double lastSeenBump = Double.NEGATIVE_INFINITY;
  private int recoveredLoops;

  public Metrics(String name) {
    this.name = name;
  }

  public void beginRun() {
    previousError = null;
    wasStill = false;
    hold.clear();
    bumpTime = Double.NaN;
    recoveredLoops = 0;
  }

  public void sample(SimWorld world, Pose2d estimate) {
    Pose2d truth = world.truePose();
    Translation2d error = estimate.getTranslation().minus(truth.getTranslation());
    double distance = error.getNorm();
    positionError.add(distance);
    headingError.add(Math.abs(estimate.getRotation().minus(truth.getRotation()).getRadians()));

    boolean justBumped = world.timeSinceBump() < 1.5 * SimWorld.LOOP;
    // Snapping back after a bump is the estimator doing its job, not jitter; leave it out.
    if (previousError != null && world.timeSinceBump() > 1.0) {
      jitter.add(error.minus(previousError).getNorm());
    }
    previousError = error;

    // Bump recovery
    double bump = world.now() - world.timeSinceBump();
    if (justBumped && bump > lastSeenBump + 1e-6) {
      if (!Double.isNaN(bumpTime)) {
        recovery.add(Math.min(3.0, world.now() - bumpTime));
      }
      lastSeenBump = bump;
      bumpTime = bump;
      recoveredLoops = 0;
    }
    if (!Double.isNaN(bumpTime)) {
      recoveredLoops = distance < RECOVERED ? recoveredLoops + 1 : 0;
      double elapsed = world.now() - bumpTime;
      if (recoveredLoops >= 5) {
        recovery.add(Math.max(0, elapsed - 4 * SimWorld.LOOP));
        bumpTime = Double.NaN;
      } else if (elapsed > 3.0) {
        recovery.add(3.0);
        bumpTime = Double.NaN;
      }
    }

    // Scatter while stationary
    boolean still = world.trueSpeed() < 0.01 && Math.abs(world.trueOmega()) < 0.01;
    if (still) {
      if (!wasStill) {
        holdStart = world.now();
      }
      wasStill = true;
      if (world.now() - holdStart > 0.3) {
        hold.add(estimate.getTranslation());
      }
    } else {
      wasStill = false;
      finishHold();
    }
  }

  public void endRun() {
    finishHold();
  }

  private void finishHold() {
    if (hold.size() >= 35) {
      double meanX = 0;
      double meanY = 0;
      for (Translation2d p : hold) {
        meanX += p.getX();
        meanY += p.getY();
      }
      meanX /= hold.size();
      meanY /= hold.size();
      double variance = 0;
      for (Translation2d p : hold) {
        variance += Math.pow(p.getX() - meanX, 2) + Math.pow(p.getY() - meanY, 2);
      }
      holdScatter.add(Math.sqrt(variance / hold.size()));
    }
    hold.clear();
  }

  public static double rms(List<Double> values) {
    if (values.isEmpty()) {
      return Double.NaN;
    }
    double sum = 0;
    for (double v : values) {
      sum += v * v;
    }
    return Math.sqrt(sum / values.size());
  }

  public static double mean(List<Double> values) {
    if (values.isEmpty()) {
      return Double.NaN;
    }
    double sum = 0;
    for (double v : values) {
      sum += v;
    }
    return sum / values.size();
  }

  public static double percentile(List<Double> values, double p) {
    if (values.isEmpty()) {
      return Double.NaN;
    }
    List<Double> sorted = new ArrayList<>(values);
    Collections.sort(sorted);
    int index = (int) Math.min(sorted.size() - 1, Math.floor(p / 100.0 * sorted.size()));
    return sorted.get(index);
  }

  public static double fractionBelow(List<Double> values, double limit) {
    if (values.isEmpty()) {
      return Double.NaN;
    }
    int count = 0;
    for (double v : values) {
      if (v < limit) {
        count++;
      }
    }
    return count / (double) values.size();
  }
}
