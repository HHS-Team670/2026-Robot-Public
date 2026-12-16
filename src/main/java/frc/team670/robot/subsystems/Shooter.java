package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.ShooterConstants.motorTorqueControl;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsystem;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.constants.ShooterConstants;

public class Shooter extends KrakenSubsystem {

  private double targetVelocity = 0;

  private static Shooter mInstance = null;

  public static synchronized Shooter getInstance() {
    mInstance = mInstance == null ? new Shooter() : mInstance;
    return mInstance;
  }

  private Shooter() {
    final TalonFX leadShooter =
        TalonFXUtils.construct(ShooterConstants.leadShooterID, ShooterConstants.motorConfig);

    final TalonFX follower1 =
        TalonFXUtils.construct(ShooterConstants.followerShooter1ID, ShooterConstants.motorConfig);

    final TalonFX follower2 =
        TalonFXUtils.construct(ShooterConstants.followerShooter2ID, ShooterConstants.motorConfig);

    final TalonFX follower3 =
        TalonFXUtils.construct(ShooterConstants.followerShooter3ID, ShooterConstants.motorConfig);

    follower1.setControl(new Follower(ShooterConstants.leadShooterID, MotorAlignmentValue.Aligned));
    follower2.setControl(new Follower(ShooterConstants.leadShooterID, MotorAlignmentValue.Opposed));
    follower3.setControl(new Follower(ShooterConstants.leadShooterID, MotorAlignmentValue.Opposed));

    registerMotor("Leader", leadShooter);
    registerMotor("Follower1", follower1);
    registerMotor("Follower2", follower2);
    registerMotor("Follower3", follower3);
  }

  public void setTargetVelocity(double targetVelocity) {
    this.targetVelocity = targetVelocity;
  }

  public double getTargetVelocity() {
    return targetVelocity;
  }

  @Override
  protected void subsystemPeriodic() {
    double motorVelocity = getMotorVelocity();
    double motorAcceleration = getMotorAcceleration();
    double output = 0;

    if (Math.abs(targetVelocity) > 1e-6) {
      output = motorTorqueControl.calculate(targetVelocity, motorVelocity, motorAcceleration);
    }
    setTorqueCurrentFOC(output);
  }

  @Override
  public void debugSubsystem() {
    MustangNotifier.log("TargetVelocity", targetVelocity);
  }
}
