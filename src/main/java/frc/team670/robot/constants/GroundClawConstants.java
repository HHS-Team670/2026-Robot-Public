package frc.team670.robot.constants;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class GroundClawConstants {
  public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  public static final int leaderID = 10;
  public static final int followerID = 17;

  public static final double rollingVoltage = 12;

  public static final double kCurrentMax = 80;

  static {
    motorConfig.CurrentLimits.StatorCurrentLimit = kCurrentMax;
    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
  }
}
