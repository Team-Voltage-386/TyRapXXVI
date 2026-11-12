package frc.robot.visionsim;

import frc.robot.visionsim.VisionBenchmark.DriveStats;
import frc.robot.visionsim.VisionBenchmark.Trace;
import java.util.List;
import java.util.Map;

/** Turns benchmark numbers into Markdown tables and SVG plots. */
final class Report {

  private Report() {}

  static String errorModel(SimWorld.Errors e, String title) {
    return String.format(
        "**%s error model** (1 sigma): camera mounts off by %.1f deg per axis and %.1f cm per"
            + " axis; whole structures (hub, wall sections) misplaced by %.1f cm per axis and"
            + " %.1f deg, and each tag a further %.1f cm per axis and %.1f deg; frame timestamps"
            + " off by %.0f ms per camera; corner noise about"
            + " %.1f px; frame latency %.0f +/- %.0f ms; cameras at 25-33 fps, unsynchronized;"
            + " odometry scale error %.0f%%, scrub %.0f%% per sqrt(m), wheel slip under"
            + " acceleration; a bump of about %.0f cm and %.0f deg roughly every %.0f s of"
            + " driving.\n\n",
        title,
        e.mountRotDeg,
        e.mountTransMeters * 100,
        e.elementPosMeters * 100,
        e.elementYawDeg,
        e.tagPosMeters * 100,
        e.tagRotDeg,
        e.timestampBiasMs,
        e.pixelNoiseAvg + e.pixelNoiseStd,
        e.latencyMs,
        e.latencyStdMs,
        e.odometryScale * 100,
        e.odometryScrub * 100,
        e.bumpMeters * 100,
        e.bumpDeg,
        e.bumpIntervalSec);
  }

  static String estimateTable(Map<String, Metrics> metrics) {
    StringBuilder out = new StringBuilder();
    out.append("### Estimate quality (all pipelines watching the same drive)\n\n");
    out.append(
        "| Pipeline | Position error RMS (cm) | Position error 95% (cm) | Heading error RMS (deg)"
            + " | Jitter, median (mm per loop) | Jitter, RMS (mm per loop) | Scatter when parked (mm) | Recovery after bump,"
            + " median (s) | Recovered within 0.5 s |\n");
    out.append("|---|---|---|---|---|---|---|---|---|\n");
    for (Metrics m : metrics.values()) {
      out.append(
          String.format(
              "| %s | %.1f | %.1f | %.2f | %.2f | %.2f | %.1f | %.2f | %.0f%% |\n",
              m.name,
              100 * Metrics.rms(m.positionError),
              100 * Metrics.percentile(m.positionError, 95),
              Math.toDegrees(Metrics.rms(m.headingError)),
              1000 * Metrics.percentile(m.jitter, 50),
              1000 * Metrics.rms(m.jitter),
              1000 * Metrics.percentile(m.holdScatter, 50),
              Metrics.percentile(m.recovery, 50),
              100 * Metrics.fractionBelow(m.recovery, 0.5)));
    }
    out.append("\n");
    return out.toString();
  }

  static String driveTable(Map<String, DriveStats> drive) {
    StringBuilder out = new StringBuilder();
    out.append("### Driving to a pose on each pipeline's own estimate\n\n");
    out.append(
        "| Pipeline | True arrival error, median (cm) | True arrival error, 95% (cm) | Arrived"
            + " within 5 cm | Heading error, median (deg) | Mean leg time (s) | Timeouts |"
            + " Creep while holding (cm/s RMS) |\n");
    out.append("|---|---|---|---|---|---|---|---|\n");
    for (var entry : drive.entrySet()) {
      DriveStats s = entry.getValue();
      out.append(
          String.format(
              "| %s | %.1f | %.1f | %.0f%% | %.2f | %.2f | %d of %d | %.1f |\n",
              entry.getKey(),
              100 * Metrics.percentile(s.arrivalError, 50),
              100 * Metrics.percentile(s.arrivalError, 95),
              100 * Metrics.fractionBelow(s.arrivalError, 0.05),
              Math.toDegrees(Metrics.percentile(s.arrivalHeadingError, 50)),
              Metrics.mean(s.legTime),
              s.timeouts,
              s.legs,
              100 * Metrics.rms(s.holdSpeed)));
    }
    out.append("\n");
    return out.toString();
  }

  static String calibrationTable(List<double[]> errors) {
    double[] mean = new double[6];
    double[] worst = new double[6];
    for (double[] e : errors) {
      for (int i = 0; i < 6; i++) {
        mean[i] += e[i] / errors.size();
        worst[i] = Math.max(worst[i], e[i]);
      }
    }
    return String.format(
        "### Calibration routine\n\n"
            + "| | Before | After | After, worst robot |\n|---|---|---|---|\n"
            + "| Camera orientation error, mean over cameras (deg) | %.2f | %.2f | %.2f |\n"
            + "| Orientation disagreement between cameras (deg) | %.2f | %.2f | %.2f |\n"
            + "| Camera position error, mean over cameras (cm) | %.1f | %.1f | %.1f |\n\n",
        mean[0],
        mean[1],
        worst[1],
        mean[2],
        mean[3],
        worst[3],
        100 * mean[4],
        100 * mean[5],
        100 * worst[5]);
  }

  static String approachTable(
      int robots, int fields, List<List<Double>> raw, List<List<Double>> tuned) {
    StringBuilder out = new StringBuilder();
    out.append("### Driving up to a scoring element (fused + calibration)\n\n");
    out.append(
        String.format(
            "%d robots each drive to 1.8 m in front of two hub faces on %d differently built"
                + " fields. The miss is measured against where the hub face really is, which is"
                + " not where the layout says. \"After tuning\" removes each robot's own constant"
                + " miss at each face, as tuning a scoring setpoint would, leaving how much the"
                + " stopping point moves from field to field.\n\n",
            robots, fields));
    out.append(
        "| | Miss, median (cm) | Miss, 95% (cm) | After tuning, median (cm) | After tuning, 95%"
            + " (cm) | After tuning, within 2 cm |\n");
    out.append("|---|---|---|---|---|---|\n");
    for (int i = 0; i < 2; i++) {
      out.append(
          String.format(
              "| %s | %.1f | %.1f | %.1f | %.1f | %.0f%% |\n",
              i == 0 ? "All tags equal" : "That face's tags prioritized",
              100 * Metrics.percentile(raw.get(i), 50),
              100 * Metrics.percentile(raw.get(i), 95),
              100 * Metrics.percentile(tuned.get(i), 50),
              100 * Metrics.percentile(tuned.get(i), 95),
              100 * Metrics.fractionBelow(tuned.get(i), 0.02)));
    }
    out.append("\n");
    return out.toString();
  }

  // ---------------------------------------------------------------------------------------------
  // Plots. Two series each, the current pipeline against the new one, in colors that stay
  // distinguishable in grayscale and for color-blind readers.
  // ---------------------------------------------------------------------------------------------

  private static final String[] SERIES = {VisionBenchmark.LEGACY, VisionBenchmark.FUSED_CAL};
  private static final String[] COLORS = {"#c2410c", "#1d4ed8"};

  private static String header(int width, int height, String title) {
    return String.format(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 %d %d\" font-family=\"sans-serif\""
            + " font-size=\"13\">\n<rect width=\"%d\" height=\"%d\" fill=\"#ffffff\"/>\n"
            + "<text x=\"%d\" y=\"22\" font-size=\"15\" font-weight=\"bold\" fill=\"#111827\">%s"
            + "</text>\n",
        width, height, width, height, 60, title);
  }

  private static String legend(int x, int y) {
    StringBuilder out = new StringBuilder();
    for (int i = 0; i < SERIES.length; i++) {
      out.append(
          String.format(
              "<rect x=\"%d\" y=\"%d\" width=\"14\" height=\"4\" fill=\"%s\"/>"
                  + "<text x=\"%d\" y=\"%d\" fill=\"#111827\">%s</text>\n",
              x + i * 190, y - 5, COLORS[i], x + i * 190 + 20, y, SERIES[i]));
    }
    return out.toString();
  }

  static String errorPlot(Trace trace) {
    int width = 900;
    int height = 360;
    int left = 60;
    int right = 20;
    int top = 60;
    int bottom = 45;
    double tMax = trace.time.get(trace.time.size() - 1);
    double yMax = 0.30;
    StringBuilder out =
        new StringBuilder(
            header(width, height, "Position error over one 60 s drive (practice field, robot 1)"));
    out.append(legend(left, 44));
    for (int cm = 0; cm <= 30; cm += 5) {
      double y = top + (height - top - bottom) * (1 - cm / 100.0 / yMax);
      out.append(
          String.format(
              "<line x1=\"%d\" y1=\"%.1f\" x2=\"%d\" y2=\"%.1f\" stroke=\"#e5e7eb\"/>"
                  + "<text x=\"%d\" y=\"%.1f\" text-anchor=\"end\" fill=\"#374151\">%d</text>\n",
              left, y, width - right, y, left - 8, y + 4, cm));
    }
    for (int s = 0; s <= tMax; s += 10) {
      double x = left + (width - left - right) * s / tMax;
      out.append(
          String.format(
              "<text x=\"%.1f\" y=\"%d\" text-anchor=\"middle\" fill=\"#374151\">%d</text>\n",
              x, height - bottom + 18, s));
    }
    out.append(
        String.format(
            "<text x=\"%d\" y=\"%d\" text-anchor=\"middle\" fill=\"#374151\">time (s)</text>\n",
            (left + width - right) / 2, height - 8));
    out.append(
        String.format(
            "<text x=\"16\" y=\"%d\" transform=\"rotate(-90 16 %d)\" text-anchor=\"middle\""
                + " fill=\"#374151\">position error (cm)</text>\n",
            (top + height - bottom) / 2, (top + height - bottom) / 2));
    for (int i = 0; i < SERIES.length; i++) {
      List<Double> error = trace.error.get(SERIES[i]);
      StringBuilder points = new StringBuilder();
      for (int k = 0; k < error.size(); k++) {
        double x = left + (width - left - right) * trace.time.get(k) / tMax;
        double y = top + (height - top - bottom) * (1 - Math.min(error.get(k), yMax) / yMax);
        points.append(String.format("%.1f,%.1f ", x, y));
      }
      out.append(
          String.format(
              "<polyline fill=\"none\" stroke=\"%s\" stroke-width=\"1.5\" points=\"%s\"/>\n",
              COLORS[i], points));
    }
    out.append("</svg>\n");
    return out.toString();
  }

  static String holdPlot(Trace trace) {
    int size = 380;
    int gap = 30;
    int top = 70;
    int width = 2 * size + 3 * gap;
    int height = size + top + 40;
    double span = 0.20;
    StringBuilder out =
        new StringBuilder(
            header(width, height, "Estimated position while parked for 2 s (truth at the cross)"));
    for (int i = 0; i < SERIES.length; i++) {
      int x0 = gap + i * (size + gap);
      out.append(
          String.format(
              "<rect x=\"%d\" y=\"%d\" width=\"%d\" height=\"%d\" fill=\"#f9fafb\""
                  + " stroke=\"#d1d5db\"/>\n",
              x0, top, size, size));
      out.append(
          String.format(
              "<text x=\"%d\" y=\"%d\" fill=\"%s\" font-weight=\"bold\">%s</text>\n",
              x0, top - 10, COLORS[i], SERIES[i]));
      double cx = x0 + size / 2.0;
      double cy = top + size / 2.0;
      for (int cm = 5; cm <= 10; cm += 5) {
        out.append(
            String.format(
                "<circle cx=\"%.1f\" cy=\"%.1f\" r=\"%.1f\" fill=\"none\" stroke=\"#d1d5db\"/>"
                    + "<text x=\"%.1f\" y=\"%.1f\" fill=\"#6b7280\" font-size=\"11\">%d cm</text>\n",
                cx, cy, cm / 100.0 / span * size, cx + 4, cy - cm / 100.0 / span * size - 3, cm));
      }
      out.append(
          String.format(
              "<path d=\"M%.1f %.1f h16 M%.1f %.1f v16\" stroke=\"#111827\" stroke-width=\"1.5\"/>\n",
              cx - 8, cy, cx, cy - 8));
      List<double[]> points = trace.holdXY.get(SERIES[i]);
      if (points != null) {
        for (double[] p : points) {
          double x = cx + Math.max(-span / 2, Math.min(span / 2, p[0])) / span * size;
          double y = cy - Math.max(-span / 2, Math.min(span / 2, p[1])) / span * size;
          out.append(
              String.format(
                  "<circle cx=\"%.1f\" cy=\"%.1f\" r=\"2\" fill=\"%s\" fill-opacity=\"0.55\"/>\n",
                  x, y, COLORS[i]));
        }
      }
    }
    out.append("</svg>\n");
    return out.toString();
  }
}
