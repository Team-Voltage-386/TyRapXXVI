package frc.robot.subsystems.vision.fusion;

import java.util.Collection;
import java.util.List;

/** Whatever owns the fused pose estimate (normally the drive subsystem). */
public interface FusionSink {

  /** Hands over every camera frame that arrived this loop, from all cameras, in one batch. */
  FusionResult addVisionFrames(List<CameraFrame> frames);

  /** See {@link TagFusionEstimator#setPriorityTags}. */
  void setPriorityTags(Collection<Integer> tagIds);
}
