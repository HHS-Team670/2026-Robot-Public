package frc.team670.robot.constants;

import edu.wpi.first.math.geometry.Transform3d;
import frc.team670.libs.subsystems.drive.swervedrive.SwerveDriveConfig;
import frc.team670.libs.subsystems.vision.VisionCameraLayout;
import java.util.Map;

public class RobotConstants {
  public static final Robot robot = Robot.APPA_2;

  public static enum Robot {
    APPA_2(VisionConstants.Appa2(), DrivetrainConstants.Appa2());

    private final VisionCameraLayout visionConstants;
    private final SwerveDriveConfig drivetrainConstants;

    private Robot(VisionCameraLayout visionConstants, SwerveDriveConfig drivetrainConstants) {
      this.visionConstants = visionConstants;
      this.drivetrainConstants = drivetrainConstants;
    }

    public Map<String, Transform3d> getVisionCameras() {
      return visionConstants.getCameras();
    }

    public SwerveDriveConfig getDrivetrainConstants() {
      return drivetrainConstants;
    }
  }
}
