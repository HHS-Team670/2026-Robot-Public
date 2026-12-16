package frc.team670.robot.constants;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;

public class IndexerConstants {
  public static final int kMotorID = 13;

  public static final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  public static final int statorCurrentLimit = 70;

  public static final double indexerWheelRadius = Units.inchesToMeters(.75);

  public static final double kP = 0.75;
  public static final double kI = 0;
  public static final double kD = 0.15;

  public static final double kS = 0.1;
  public static final double kV = 0.12;
  public static final double kA = 0;

  static {
    motorConfig.Slot0.kP = kP;
    motorConfig.Slot0.kI = kI;
    motorConfig.Slot0.kD = kD;
    motorConfig.Slot0.kS = kS;
    motorConfig.Slot0.kV = kV;
    motorConfig.Slot0.kA = kA;

    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    motorConfig.CurrentLimits.StatorCurrentLimit = statorCurrentLimit;
    motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
  }
}
