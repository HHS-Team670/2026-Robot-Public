package frc.team670.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.team670.robot.OI;
import frc.team670.robot.constants.RobotConstants;
import frc.team670.robot.constants.VisionConstants;
import frc.team670.robot.constants.VisionConstants.AprilTagConstants;
import frc.team670.robot.subsystems.Drivetrain;

public class ZeroPoseAtHub extends InstantCommand {
  private Drivetrain mDrivetrain = Drivetrain.getInstance();

  public ZeroPoseAtHub() {}

  @Override
  public void initialize() {
    boolean redAlliance = OI.alliance == Alliance.Red;
    int hubAprilTagID =
        (redAlliance)
            ? VisionConstants.AprilTagConstants.hubAprilTagIDRed
            : VisionConstants.AprilTagConstants.hubAprilTagIDBlue;
    Pose3d tagPose = AprilTagConstants.layout.getTagPose(hubAprilTagID).get();
    Pose2d newPose =
        new Pose2d(
            tagPose.getX()
                + (redAlliance ? 1 : -1)
                    * (RobotConstants.robot.getDrivetrainConstants().lengthWithBumpersMeters / 2
                        + Units.inchesToMeters(8.8)),
            tagPose.getY(),
            new Rotation2d(redAlliance ? Math.PI : 0));

    if (OI.alliance == Alliance.Red) {
      mDrivetrain.setOperatorPerspectiveForward(Rotation2d.k180deg);
    } else {
      mDrivetrain.setOperatorPerspectiveForward(Rotation2d.kZero);
    }

    mDrivetrain.resetPose(newPose);
  }
}
