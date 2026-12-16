package frc.team670.libs.subsystems.vision;

import edu.wpi.first.math.geometry.Transform3d;
import java.util.HashMap;
import java.util.Map;

public class VisionCameraLayout {
  private Map<String, Transform3d> cameras = new HashMap<>();

  public VisionCameraLayout() {}

  public VisionCameraLayout addCamera(String name, Transform3d position) {
    cameras.put(name, position);
    return this;
  }

  public Map<String, Transform3d> getCameras() {
    return cameras;
  }
}
