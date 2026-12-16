package frc.team670.robot.auton;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.team670.libs.auton.AutoPath;
import frc.team670.libs.auton.ChoreoCommand;
import frc.team670.robot.OI;
import frc.team670.robot.managers.fuelmanager.FuelManager;
import frc.team670.robot.subsystems.Deployer;
import frc.team670.robot.subsystems.Drivetrain;
import frc.team670.robot.subsystems.GroundClaw;
import java.util.HashMap;
import java.util.Map;

public class Autos {

  private static final Map<String, AutoPath> autos = new HashMap<>();
  private static final SendableChooser<AutoPath> auto_chooser = new SendableChooser<>();

  public static Command getSelectedAuto() {
    double initialDelay = SmartDashboard.getNumber("Autos/AutoDelay", 0);

    Command auto = auto_chooser.getSelected().compileAuto();

    return new WaitCommand(initialDelay).andThen(auto);
  }

  private static Command enableIntake() {
    return new InstantCommand(
        () -> {
          GroundClaw.getInstance().setStatus(GroundClaw.Status.INTAKING);
          Deployer.getInstance().setStatus(Deployer.Status.DEPLOYED);
        });
  }

  private static Command shoot(boolean shouldEnd) {
    return new SequentialCommandGroup(
        new InstantCommand(
            () -> FuelManager.getInstance().setState(FuelManager.State.SNAP_ROTATE_TO_HUB)),
        shouldEnd
            ? new SequentialCommandGroup(
                new WaitCommand(3.5),
                new InstantCommand(
                    () -> FuelManager.getInstance().setState((FuelManager.State.OFF))))
            : new InstantCommand());
  }

  private static Command doubleNeutral(boolean isLeft) {
    return new SequentialCommandGroup(
        enableIntake(),
        new ChoreoCommand("Trench_Cycle_1", isLeft, true, 0.3),
        shoot(true),
        new ChoreoCommand("Trench_Cycle_2", isLeft, false, 0.25),
        shoot(true),
        new ChoreoCommand("Trench_Cycle_3", isLeft, false, 1));
  }

  private static Command centerPreloads() {
    return new SequentialCommandGroup(
        enableIntake(), new ChoreoCommand("Center_Preloads", false, true), shoot(true));
  }

  private static Command centerDepot() {
    return new SequentialCommandGroup(
        enableIntake(), new ChoreoCommand("Center_Depot", false, true), shoot(false), shoot(false));
  }

  public static void initialize() {
    Drivetrain drivetrain = Drivetrain.getInstance();

    SmartDashboard.putNumber("Autos/AutoDelay", 0);

    ChoreoCommand.configure(
        (Subsystem) drivetrain,
        rotation2d -> drivetrain.setOperatorPerspectiveForward(rotation2d),
        pose2d -> drivetrain.resetPose(pose2d),
        AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField),
        (pose, linearVelocity) -> {
          drivetrain.driveAuto(pose, linearVelocity);
        },
        ChoreoCommand.AllianceFlipMethod.ROTATION_180,
        () -> OI.alliance);

    final AutoPath Left = new AutoPath("Left", autos, doubleNeutral(true));
    final AutoPath Right = new AutoPath("Right", autos, doubleNeutral(false));
    new AutoPath("Center Preloads", autos, centerPreloads());
    new AutoPath("Center Depot", autos, centerDepot());

    auto_chooser.setDefaultOption("Right", Right);

    autos.forEach(
        (name, path) -> {
          auto_chooser.addOption(name, path);
        });

    SmartDashboard.putData("AutoChooser", auto_chooser);
  }
}
