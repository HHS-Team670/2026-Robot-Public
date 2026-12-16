package frc.team670.robot.subsystems;

import frc.team670.libs.subsystems.drive.swervedrive.SwerveDrive;
import frc.team670.libs.subsystems.vision.VisionCamera;
import frc.team670.robot.constants.RobotConstants;
import frc.team670.robot.constants.VisionConstants;

public class Drivetrain extends SwerveDrive {
  public double autoRotVelocity = Double.NaN; // not implemented

  private static Drivetrain mInstance;

  public static synchronized Drivetrain getInstance() {
    mInstance = mInstance == null ? new Drivetrain() : mInstance;
    return mInstance;
  }

  private Drivetrain() {
    super(
        RobotConstants.robot.getDrivetrainConstants(),
        VisionCamera::getEstimatedPose,
        VisionConstants.AprilTagConstants.layout.getFieldLength(),
        VisionConstants.AprilTagConstants.layout.getFieldWidth());
  }

  @Override
  public void debugSubsystem() {}
}
