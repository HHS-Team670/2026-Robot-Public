// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.team670.robot;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.robot.auton.Autos;
import frc.team670.robot.managers.fuelmanager.FuelManager;
import frc.team670.robot.subsystems.Deployer;
import frc.team670.robot.subsystems.Drivetrain;
import frc.team670.robot.subsystems.Feeder;
import frc.team670.robot.subsystems.GroundClaw;
import frc.team670.robot.subsystems.Indexer;
import frc.team670.robot.subsystems.Shooter;
import frc.team670.robot.subsystems.Vision;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

  private double previousTime = 0;
  private Timer timer = new Timer();

  private int[] shifts = new int[] {10, 25, 25, 25, 25};
  private int nextTimeIndex = 0;
  private int shiftTime = 0;

  private FuelManager fuelManager = FuelManager.getInstance();

  private Timer autonTimer = new Timer();

  private boolean notSetCoast = true;

  public static final SendableChooser<Alliance> allianceChooser = new SendableChooser<>();

  public RobotContainer() {
    OI.configureBindings();
    registerSubsytems(
        Drivetrain.getInstance(),
        Vision.getInstance(),
        GroundClaw.getInstance(),
        Feeder.getInstance(),
        Indexer.getInstance(),
        Shooter.getInstance(),
        Deployer.getInstance());
    Autos.initialize();

    RobotController.setBrownoutVoltage(5.5);

    allianceChooser.setDefaultOption("Blue", Alliance.Blue);
    allianceChooser.addOption("Red", Alliance.Red);

    SmartDashboard.putData("Alliance", allianceChooser);
  }

  private static List<Subsystem> registeredSubsystems = new ArrayList<>();

  /** This is to be used within the {@link Robot} class to register subsytems */
  public void registerSubsytems(Subsystem... subsystems) {
    for (Subsystem s : subsystems) {
      registeredSubsystems.add(s);
    }
    CommandScheduler.getInstance()
        .registerSubsystem(subsystems); // the subsytems periodic is called by the CommandScheduler
  }

  public static boolean isRegistered(Subsystem subsystem) {
    return registeredSubsystems.contains(subsystem);
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return Autos.getSelectedAuto();
  }

  public void robotPeriodic() {
    Optional<Alliance> alliance = DriverStation.getAlliance();
    if (alliance.isPresent()) {
      OI.alliance = alliance.get();
      MustangNotifier.log("OI/UsingDriverstationAlliance", true);
    } else {
      OI.alliance = allianceChooser.getSelected();
      MustangNotifier.log("OI/UsingDriverstationAlliance", false);
    }

    if (OI.alliance != null) {
      MustangNotifier.log("OI/Alliance", OI.alliance);
    }
    MustangNotifier.log("OI/MatchTime", Timer.getMatchTime());
    MustangNotifier.log("OI/ShiftTime", (double) shiftTime);
    MustangNotifier.log("OI/BatteryVoltage", RobotController.getBatteryVoltage());

    fuelManager.managerPeriodic();
  }

  public void autonomousInit() {
    autonTimer.restart();

    notSetCoast = true;
    Drivetrain.getInstance().setNeutralMode(NeutralModeValue.Brake);
  }

  public void autonomousPeriodic() {
    if (autonTimer.get() > 19 && notSetCoast) {
      Drivetrain.getInstance().setNeutralMode(NeutralModeValue.Coast);
      notSetCoast = false;
    }
  }

  public void autonomousExit() {
    FuelManager.getInstance().setState(FuelManager.State.OFF);
    Deployer.getInstance().setStatus(Deployer.Status.DEPLOYED);
    Drivetrain.getInstance().autoRotVelocity = Double.NaN;
  }

  public void teleopInit() {
    timer.stop();
    timer.reset();
    timer.start();
    previousTime = 0;
    nextTimeIndex = 0;
    shiftTime = 0;
    var m = Drivetrain.getInstance().getModules();

    for (int i = 0; i < 4; i++) {
      m[i].getDriveMotor()
          .getConfigurator()
          .apply(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimit(80)
                  .withStatorCurrentLimitEnable(true)
                  .withSupplyCurrentLimit(50)
                  .withSupplyCurrentLimitEnable(true));
    }
    Drivetrain.getInstance().setNeutralMode(NeutralModeValue.Brake);
  }

  public void teleopPeriodic() {
    if (shiftTime <= 0) {
      if (nextTimeIndex < shifts.length) {
        shiftTime = shifts[nextTimeIndex];
        nextTimeIndex++;
      }
    }

    int time = (int) timer.get();
    if (time > previousTime) {
      previousTime = time;
      shiftTime = Math.max(0, shiftTime - 1);
    }
  }

  public void testInit() {}

  public void testPeriodic() {}

  public void simulationInit() {}

  public void simulationPeriodic() {}
}
