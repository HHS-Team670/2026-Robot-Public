package frc.team670.libs.auton;

import choreo.Choreo;
import choreo.trajectory.Trajectory;
import choreo.trajectory.TrajectorySample;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.utils.MustangMath;
import java.util.Optional;
import java.util.function.BiConsumer;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;

public class ChoreoCommand extends Command {

  public enum AllianceFlipMethod {
    ROTATION_180(
        pose ->
            new Pose2d(
                layout.getFieldLength() - pose.getX(),
                layout.getFieldWidth() - pose.getY(),
                pose.getRotation().plus(new Rotation2d(Math.PI))),
        speeds ->
            new ChassisSpeeds(
                -speeds.vxMetersPerSecond,
                -speeds.vyMetersPerSecond,
                speeds.omegaRadiansPerSecond)),
    FLIP(
        pose ->
            new Pose2d(
                layout.getFieldLength() - pose.getX(),
                pose.getY(),
                MustangMath.reflectOverMidline(pose.getRotation())),
        speeds ->
            new ChassisSpeeds(
                -speeds.vxMetersPerSecond,
                speeds.vyMetersPerSecond,
                -speeds.omegaRadiansPerSecond));

    private UnaryOperator<Pose2d> poseModifier;
    private UnaryOperator<ChassisSpeeds> speedsModifier;

    private AllianceFlipMethod(
        UnaryOperator<Pose2d> poseModifier, UnaryOperator<ChassisSpeeds> speedsModifier) {
      this.poseModifier = poseModifier;
      this.speedsModifier = speedsModifier;
    }

    private Pose2d modifyPose(Pose2d pose) {
      return this.poseModifier.apply(pose);
    }

    private ChassisSpeeds modifySpeeds(ChassisSpeeds speeds) {
      return this.speedsModifier.apply(speeds);
    }
  }

  private String choreoPath;

  private static Subsystem drivetrainSubsystem;
  private static Consumer<Rotation2d> setOperatorPerspectiveForward;
  private static Consumer<Pose2d> resetPose;
  private static BiConsumer<Pose2d, ChassisSpeeds> driveAutoConsumer;
  private static AprilTagFieldLayout layout;
  private static AllianceFlipMethod allianceFlipMethod;
  private static Supplier<Alliance> alliance;

  public static boolean isRunning = false;
  private static boolean choreoConfigured = false;

  private boolean shouldResetPose;
  private Timer timer = new Timer();

  private double extraTime;

  private Trajectory<?> trajectory;
  private boolean mirrorPath;

  public ChoreoCommand(String choreoPath, boolean mirrorPath, boolean shouldResetPose) {
    this(choreoPath, mirrorPath, shouldResetPose, 0);
  }

  public ChoreoCommand(
      String choreoPath, boolean mirrorPath, boolean shouldResetPose, double extraTime) {
    this.shouldResetPose = shouldResetPose;
    this.mirrorPath = mirrorPath;
    this.extraTime = extraTime;
    this.choreoPath = choreoPath;

    if (!choreoConfigured) {
      throw new RuntimeException("Choreo Not Configured");
    }

    try {
      var trajectoryOptional = Choreo.loadTrajectory(choreoPath);

      if (trajectoryOptional.isEmpty()) {
        throw new RuntimeException("Empty Trajectory");
      }

      trajectory = trajectoryOptional.get();

      addRequirements(drivetrainSubsystem);
    } catch (Exception e) {
      MustangNotifier.error(e);
    }
  }

  public static void configure(
      Subsystem drivetrainSubsystem,
      Consumer<Rotation2d> setOperatorPerspectiveForward,
      Consumer<Pose2d> resetPose,
      AprilTagFieldLayout layout,
      BiConsumer<Pose2d, ChassisSpeeds> driveAutoConsumer,
      AllianceFlipMethod allianceFlipMethod,
      Supplier<Alliance> alliance) {
    ChoreoCommand.drivetrainSubsystem = drivetrainSubsystem;

    ChoreoCommand.setOperatorPerspectiveForward = setOperatorPerspectiveForward;
    ChoreoCommand.resetPose = resetPose;

    ChoreoCommand.layout = layout;
    ChoreoCommand.driveAutoConsumer = driveAutoConsumer;
    ChoreoCommand.allianceFlipMethod = allianceFlipMethod;

    ChoreoCommand.alliance = alliance;

    ChoreoCommand.choreoConfigured = true;
  }

  private Pose2d modifyPose(Pose2d pose) {
    if (mirrorPath) {
      pose =
          new Pose2d(
              pose.getX(), layout.getFieldWidth() - pose.getY(), pose.getRotation().times(-1));
    }
    if (alliance.get() == Alliance.Red) {
      pose = allianceFlipMethod.modifyPose(pose);
    }

    return pose;
  }

  private ChassisSpeeds modifySpeeds(ChassisSpeeds speeds) {
    if (mirrorPath) {
      speeds =
          new ChassisSpeeds(
              speeds.vxMetersPerSecond, -speeds.vyMetersPerSecond, -speeds.omegaRadiansPerSecond);
    }
    if (alliance.get() == Alliance.Red) {
      speeds = allianceFlipMethod.modifySpeeds(speeds);
    }

    return speeds;
  }

  @Override
  public void initialize() {
    timer.start();

    Pose2d initialPose = modifyPose(trajectory.getInitialPose(false).get());
    MustangNotifier.log("Auto/%s/AutoInit".formatted(choreoPath), true);
    if (shouldResetPose) {
      resetPose.accept(initialPose);
      setOperatorPerspectiveForward.accept(
          new Rotation2d(alliance.get() == Alliance.Red ? Math.PI : 0));
    }

    isRunning = true;
  }

  @Override
  public void execute() {
    Optional<?> sampleTemp = trajectory.sampleAt(timer.get(), false);

    if (sampleTemp.isEmpty()) {
      return;
    }

    TrajectorySample<?> sample = (TrajectorySample<?>) sampleTemp.get();

    ChassisSpeeds speeds = modifySpeeds(sample.getChassisSpeeds());

    Pose2d pose = sample.getPose();
    pose = modifyPose(pose);

    MustangNotifier.log("Auto/TargetPose", pose);

    driveAutoConsumer.accept(pose, speeds);
  }

  @Override
  public boolean isFinished() {
    return timer.get() >= trajectory.getTotalTime() + extraTime;
  }

  @Override
  public void end(boolean interrupted) {
    isRunning = false;

    timer.stop();

    timer.reset();
  }
}
