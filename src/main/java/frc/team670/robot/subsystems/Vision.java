package frc.team670.robot.subsystems;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.DebugSubsystem;
import frc.team670.libs.subsystems.vision.VisionCamera;
import frc.team670.robot.constants.RobotConstants;
import frc.team670.robot.constants.VisionConstants;
import java.util.Map;

public class Vision implements Subsystem, DebugSubsystem {

  private static Vision mInstance = null;

  private Drivetrain mDrivetrain = Drivetrain.getInstance();

  public static synchronized Vision getInstance() {
    mInstance = mInstance == null ? new Vision() : mInstance;
    return mInstance;
  }

  private Vision() {
    Map<String, Transform3d> cameras = RobotConstants.robot.getVisionCameras();
    for (String name : cameras.keySet()) {
      new VisionCamera(name, cameras.get(name), VisionConstants.AprilTagConstants.layout);
    }
  }

  @Override
  public void debugSubsystem() {}

  @Override
  public void periodic() {
    MustangNotifier.setContext(this);
    debugSubsystem();
    VisionCamera.visionCameraPeriodic(mDrivetrain.getPose(), mDrivetrain.getState().Speeds);
    MustangNotifier.clearContext();
  }
}
