package frc.team670.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.XboxController;
import frc.team670.libs.oi.XboxJoystickButtons;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.commands.ZeroPoseAtHub;
import frc.team670.robot.constants.DeployerConstants;
import frc.team670.robot.managers.fuelmanager.FuelManager;
import frc.team670.robot.managers.fuelmanager.FuelManager.State;
import frc.team670.robot.subsystems.Deployer;
import frc.team670.robot.subsystems.Drivetrain;
import frc.team670.robot.subsystems.Feeder;
import frc.team670.robot.subsystems.GroundClaw;
import frc.team670.robot.subsystems.Indexer;

public class OI {
  public static final XboxController driver = XboxJoystickButtons.getDriverController();
  public static final XboxController operator = XboxJoystickButtons.getOperatorController();

  public static Alliance alliance = null;

  public static boolean calibrationModeOn = true;

  private static Drivetrain drivetrain = Drivetrain.getInstance();
  private static GroundClaw groundClaw = GroundClaw.getInstance();
  private static Deployer deployer = Deployer.getInstance();
  private static Feeder feeder = Feeder.getInstance();
  private static Indexer indexer = Indexer.getInstance();
  private static FuelManager fuelManager = FuelManager.getInstance();

  public static void configureDriverControls() {
    XboxJoystickButtons.Driver_ButtonStart.onTrue(
        () -> {
          Rotation2d angle = OI.alliance == Alliance.Blue ? Rotation2d.k180deg : Rotation2d.kZero;
          drivetrain.resetPose(new Pose2d(drivetrain.getPose().getTranslation(), angle));
          drivetrain.setOperatorPerspectiveForward(angle);
        });

    XboxJoystickButtons.Driver_ButtonBack.onTrue(new ZeroPoseAtHub());

    XboxJoystickButtons.Driver_RightTrigger.onTrue(
        () -> {
          fuelManager.setState(State.SNAP_ROTATE_TO_HUB);
        });

    XboxJoystickButtons.Driver_RightTrigger.onFalse(
        () -> {
          fuelManager.setState(State.OFF);
        });

    XboxJoystickButtons.Driver_LeftTrigger.onTrue(
        () -> {
          fuelManager.setState(State.PASS);
        });

    XboxJoystickButtons.Driver_LeftTrigger.onFalse(
        () -> {
          fuelManager.setState(FuelManager.State.OFF);
        });

    XboxJoystickButtons.Driver_RightBumper.onTrue(
        () -> {
          feeder.setStatus(Feeder.Status.REVERSE);
          indexer.setStatus(Indexer.Status.REVERSE);
          groundClaw.setStatus(GroundClaw.Status.CLEAR);
        });

    XboxJoystickButtons.Driver_RightBumper.onFalse(
        () -> {
          feeder.setStatus(Feeder.Status.OFF);
          indexer.setStatus(Indexer.Status.OFF);
          groundClaw.setStatus(GroundClaw.Status.INTAKING);
        });

    XboxJoystickButtons.Driver_ButtonX.onTrue(
        () -> {
          fuelManager.setState(FuelManager.State.BACKUP_SHOOT_TRENCH);
        });

    XboxJoystickButtons.Driver_ButtonX.onFalse(
        () -> {
          fuelManager.setState(FuelManager.State.OFF);
        });

    XboxJoystickButtons.Driver_ButtonB.onTrue(
        () -> {
          fuelManager.setState(FuelManager.State.BACKUP_SHOOT_TOWER);
        });

    XboxJoystickButtons.Driver_ButtonB.onFalse(
        () -> {
          fuelManager.setState(FuelManager.State.OFF);
        });

    XboxJoystickButtons.Driver_ButtonA.onTrue(
        () -> {
          fuelManager.addDistanceOffset(Units.inchesToMeters(-12));
        });

    XboxJoystickButtons.Driver_ButtonY.onTrue(
        () -> {
          fuelManager.addDistanceOffset(Units.inchesToMeters(12));
        });

    XboxJoystickButtons.Driver_Dpad_North.onTrue(
        () -> {
          deployer
              .getStatus()
              .incrementOffset(
                  MustangMath.getRotationsFromDegrees(10, DeployerConstants.kGearRatio));
        });

    XboxJoystickButtons.Driver_Dpad_South.onTrue(
        () -> {
          deployer
              .getStatus()
              .incrementOffset(
                  MustangMath.getRotationsFromDegrees(-10, DeployerConstants.kGearRatio));
        });

    XboxJoystickButtons.Driver_Dpad_West.onTrue(
        () -> {
          fuelManager.addSnapRotateOffset(Math.toRadians(1));
        });

    XboxJoystickButtons.Driver_Dpad_East.onTrue(
        () -> {
          fuelManager.addSnapRotateOffset(Math.toRadians(-1));
        });
  }

  public static void configureOperatorControls() {
    XboxJoystickButtons.Operator_ButtonA.onTrue(
        () -> {
          if (groundClaw.getStatus() == GroundClaw.Status.OFF) {
            groundClaw.setStatus(GroundClaw.Status.INTAKING);
          } else {
            groundClaw.setStatus(GroundClaw.Status.OFF);
          }
        });

    XboxJoystickButtons.Operator_ButtonX.onTrue(
        () -> {
          if (indexer.getStatus() == Indexer.Status.OFF) {
            indexer.setStatus(Indexer.Status.ON);
          } else {
            indexer.setStatus(Indexer.Status.OFF);
          }
        });

    XboxJoystickButtons.Operator_ButtonB.onTrue(
        () -> {
          if (feeder.getStatus() == Feeder.Status.OFF) {
            feeder.setStatus(Feeder.Status.ON);
          } else {
            feeder.setStatus(Feeder.Status.OFF);
          }
        });

    XboxJoystickButtons.Operator_ButtonY.onTrue(
        () -> {
          if (deployer.getStatus() == Deployer.Status.STOWED) {
            deployer.setStatus(Deployer.Status.DEPLOYED);
          } else {
            deployer.setStatus(Deployer.Status.STOWED);
          }
        });

    XboxJoystickButtons.Operator_LeftBumper.onTrue(
        () -> {
          fuelManager.toggleParkOverride();
        });

    XboxJoystickButtons.Operator_RightBumper.onTrue(
        () -> {
          fuelManager.toggleDeployerAgitage();
        });
  }

  public static void configureBindings() {
    // driver controls
    configureDriverControls();

    // operator controls
    configureOperatorControls();
  }
}
