package frc.team670.libs.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.utils.MustangMath;
import java.util.function.Consumer;
import java.util.function.Supplier;

/** A command to align the robot to a target position */
public class AlignToTarget extends Command {

  private double xDis;
  private double yDis;
  private Rotation2d rotDis = new Rotation2d();
  private double maxTranslationalSpeed;
  private double maxRotationalSpeed;
  public static boolean isRunning;

  private Pose2d targetPose;
  private Supplier<Pose2d> poseSupplier;
  private Supplier<ChassisSpeeds> currentChassisSpeedsSupplier;
  private Consumer<ChassisSpeeds> controlDrivetrainSpeed;

  /**
   * Drives the robot to a target position
   *
   * @param maxTranslationalSpeed max translational speed the robot is allowed to travel at in
   *     meters per second
   * @param maxRotationalSpeed max rotational speed the robot is allowed to travel at in radians per
   *     second
   * @param targetPose target pose that the robot should travel to
   * @param poseSupplier a supplier for the robot's current pose
   * @param controlDrivetrainSpeed a consumer to apply a field-centric chassis speeds to the
   *     drivetrain
   * @param drivetrain the drivetrain subsystem to add to this command's requirements
   * @param currentChassisSpeedsSupplier a supplier to get the current field centric robot
   *     velocities
   */
  public AlignToTarget(
      double maxTranslationalSpeed,
      double maxRotationalSpeed,
      Pose2d targetPose,
      Supplier<Pose2d> poseSupplier,
      Consumer<ChassisSpeeds> controlDrivetrainSpeed,
      Subsystem drivetrain,
      Supplier<ChassisSpeeds> currentChassisSpeedsSupplier) {
    this.targetPose = targetPose;
    this.poseSupplier = poseSupplier;
    this.controlDrivetrainSpeed = controlDrivetrainSpeed;
    this.maxRotationalSpeed = maxRotationalSpeed;
    this.maxTranslationalSpeed = maxTranslationalSpeed;
    this.currentChassisSpeedsSupplier = currentChassisSpeedsSupplier;
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    isRunning = true;
  }

  @Override
  public void execute() {
    Pose2d curPose2d = poseSupplier.get();
    xDis = targetPose.getX() - curPose2d.getX();
    yDis = targetPose.getY() - curPose2d.getY();
    rotDis = targetPose.getRotation().minus(curPose2d.getRotation());
    MustangMath.normalizeAngleRad(rotDis.getDegrees());

    double translationalSpeed = maxTranslationalSpeed * Math.tanh(Math.hypot(xDis, yDis));

    if (translationalSpeed > 0) {
      translationalSpeed = Math.max(translationalSpeed, 0.6);
    } else {
      translationalSpeed = Math.min(translationalSpeed, -0.6);
    }

    double xSpeed =
        (Math.abs(xDis) >= 0.03) ? Math.cos(Math.atan2(yDis, xDis)) * translationalSpeed : 0;

    double ySpeed =
        (Math.abs(yDis) >= 0.03) ? Math.sin(Math.atan2(yDis, xDis)) * translationalSpeed : 0;

    double rotSpeed;

    if (Math.abs(rotDis.getDegrees()) >= 0.75) {
      rotSpeed = maxRotationalSpeed * Math.tanh(1 * rotDis.getRadians());
      double minRotSpeed =
          (Math.abs(currentChassisSpeedsSupplier.get().omegaRadiansPerSecond) < 0.4) ? 1 : 0.8;
      if (rotSpeed > 0) {
        rotSpeed = Math.max(rotSpeed, minRotSpeed);
        rotSpeed = Math.min(rotSpeed, 3);
      } else {
        rotSpeed = Math.min(rotSpeed, -minRotSpeed);
        rotSpeed = Math.max(rotSpeed, -3);
      }
    } else {
      rotSpeed = 0;
    }

    controlDrivetrainSpeed.accept(new ChassisSpeeds(xSpeed, ySpeed, rotSpeed));
  }

  @Override
  public boolean isFinished() {
    if (!isRunning) {
      return true;
    }
    return (Math.abs(xDis) <= 0.03 && Math.abs(yDis) <= 0.03 && Math.abs(rotDis.getDegrees()) <= 1);
  }

  @Override
  public void end(boolean interrupted) {
    controlDrivetrainSpeed.accept(new ChassisSpeeds());
    isRunning = false;
  }
}
