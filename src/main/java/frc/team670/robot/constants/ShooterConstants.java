package frc.team670.robot.constants;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import frc.team670.libs.motor.VelocityBangBangControl;

public class ShooterConstants {
  public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  public static final int kPeakStatorCurrent = 100;

  public static final double shooterWheelRadius = Units.inchesToMeters(2);
  public static final double shooterGearRatio = 0.5;

  public static final int leadShooterID = 14;
  public static final int followerShooter1ID = 15;
  public static final int followerShooter2ID = 18;
  public static final int followerShooter3ID = 19;

  public static final VelocityBangBangControl motorTorqueControl =
      new VelocityBangBangControl(1.8, 0.06, 4, 0, 50, 5, 5, kPeakStatorCurrent, "Shooter/Motor");

  static {
    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    motorConfig.Slot0.kV = 0.17;
    motorConfig.Slot0.kP = 2;

    motorConfig.CurrentLimits.StatorCurrentLimit = ShooterConstants.kPeakStatorCurrent;
    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
  }
}
