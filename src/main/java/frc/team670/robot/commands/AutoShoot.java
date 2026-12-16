package frc.team670.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.team670.robot.managers.fuelmanager.FuelManager;
import frc.team670.robot.subsystems.Deployer;
import frc.team670.robot.subsystems.Shooter;

public class AutoShoot extends Command {

  public static double SHOOTER_GRACE_PERIOD = 3;
  public static double SHOOTER_STOP_DELAY = 1;
  public static double FUEL_PRESENT_THRESHOLD = 6;
  public static double SHOOTER_HARDSTOP = 5;

  private boolean shooterIsEmpty = false;
  private Timer mTimer;
  private Timer mFuelTimer;

  private FuelManager mFuelManager = FuelManager.getInstance();
  private Shooter mShooter = Shooter.getInstance();

  public AutoShoot() {
    mTimer = new Timer();
    mFuelTimer = new Timer();
    addRequirements(mShooter, Deployer.getInstance());
  }

  @Override
  public void initialize() {
    mFuelManager.setState(FuelManager.State.SNAP_ROTATE_TO_HUB);
    shooterIsEmpty = false;
    mTimer.reset();
    mTimer.start();
    mFuelTimer.reset();
    mFuelTimer.start();
  }

  @Override
  public void execute() {
    double leftShooterVel = mShooter.getMotorVelocity(0);
    double rightShooterVel = mShooter.getMotorVelocity(1);
    double targetRPS = mShooter.getTargetVelocity();
    boolean fuelPresent =
        (targetRPS - leftShooterVel) > FUEL_PRESENT_THRESHOLD
            || (targetRPS - rightShooterVel) > FUEL_PRESENT_THRESHOLD;

    if (fuelPresent) {
      mFuelTimer.reset();
    }

    if (mFuelTimer.hasElapsed(SHOOTER_STOP_DELAY)) {
      shooterIsEmpty = true;
    }
  }

  @Override
  public boolean isFinished() {
    return mTimer.hasElapsed(SHOOTER_HARDSTOP);
  }

  @Override
  public void end(boolean interrupted) {
    mFuelManager.setState(FuelManager.State.OFF);
    mTimer.stop();
    mTimer.reset();
    mFuelTimer.stop();
    mFuelTimer.reset();
  }
}
