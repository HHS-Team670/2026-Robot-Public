package frc.team670.robot.constants;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.team670.libs.utils.MustangMath;

public class DeployerConstants {

  public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  public static final int kMotorID = 16;

  public static final double kGearRatio = 44.44;

  public static final double deployedPosition = 0;
  public static final double dejamUpPosition = 11.67 / 3;
  public static final double dejamDownPosition = 1;
  public static final double stowedPosition = 15.254;
  public static final double slowRisePostition = 8.25;

  public static final double kP = 1;
  public static final double kI = 0;
  public static final double kD = 0;

  public static double kG = 1.3;

  public static final double MotionMagicCruiseVelocity = 1500;
  public static final double MotionMagicCruiseAcceleration = MotionMagicCruiseVelocity * 20;

  public static final double MotionMagicSlowRiseVelocity = 1500;
  public static final double MotionMagicSlowRiseAcceleration = MotionMagicCruiseVelocity * 1;

  public static final int kPeakCurrent = 80;

  public static final double kAllowedErrorDegrees = 1;
  public static final double kAllowedErrorRotations =
      MustangMath.getRotationsFromDegrees(kAllowedErrorDegrees, kGearRatio);

  static {
    motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    motorConfig.Slot0.kP = kP;
    motorConfig.Slot0.kI = kI;
    motorConfig.Slot0.kD = kD;

    motorConfig.CurrentLimits.StatorCurrentLimit = DeployerConstants.kPeakCurrent;
    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

    motorConfig.MotionMagic.MotionMagicCruiseVelocity =
        DeployerConstants.MotionMagicCruiseVelocity / 60.0;
    motorConfig.MotionMagic.MotionMagicAcceleration =
        DeployerConstants.MotionMagicCruiseAcceleration / 60.0;
    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
  }
}
