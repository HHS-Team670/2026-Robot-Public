package frc.team670.robot.constants;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;

public class FeederConstants {
  public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  public static final int kPeakStatorCurrent = 100;

  public static final double feederWheelRadius = Units.inchesToMeters(1);

  public static final int leaderID = 12;
  public static final int followerID = 11;

  public static final double kP = 0.75;
  public static final double kI = 0;
  public static final double kD = 0.15;

  public static final double kS = 0.1;
  public static final double kV = 0.12;
  public static final double kA = 0;

  public static final double MotionMagicCruiseVelocity = 80;
  public static final double MotionMagicCruiseAcceleration = MotionMagicCruiseVelocity * 5;

  static {
    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    motorConfig.CurrentLimits.StatorCurrentLimit = FeederConstants.kPeakStatorCurrent;
    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    motorConfig.MotionMagic.MotionMagicCruiseVelocity = MotionMagicCruiseVelocity / 60.0;
    motorConfig.MotionMagic.MotionMagicAcceleration = MotionMagicCruiseAcceleration / 60.0;

    motorConfig.Slot0.kP = kP;
    motorConfig.Slot0.kI = kI;
    motorConfig.Slot0.kD = kD;
    motorConfig.Slot0.kS = kS;
    motorConfig.Slot0.kV = kV;
    motorConfig.Slot0.kA = kA;
  }
}
