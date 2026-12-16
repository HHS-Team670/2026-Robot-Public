package frc.team670.libs.subsystems.drive.swervedrive;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;

public class SwerveMotorConfig {
  public final double driveGearRatio;
  public final double steerGearRatio;
  public final double coupleRatio;
  public final double wheelRadiusMeters;

  public final double driveFrictionVoltage;
  public final double steerFrictionVoltage;

  public final double driveInertiakgSquareMeters;
  public final double steerInertiakgSquareMeters;

  public final double slipCurrent;

  public final TalonFXConfiguration driveInitialConfigs;
  public final TalonFXConfiguration steerInitialConfigs;

  public final ClosedLoopOutputType driveClosedLoopOutput;
  public final ClosedLoopOutputType steerClosedLoopOutput;

  public final DriveMotorArrangement driveMotorType;
  public final SteerMotorArrangement steerMotorType;

  public final SteerFeedbackType steerFeedbackType;

  public final Slot0Configs driveGains;
  public final Slot0Configs steerGains;

  public SwerveMotorConfig(
      double driveGearRatio,
      double steerGearRatio,
      double coupleRatio,
      double wheelRadiusMeters,
      double driveFrictionVoltage,
      double steerFrictionVoltage,
      double driveInertiakgSquareMeters,
      double steerInertiakgSquareMeters,
      double slipCurrent,
      TalonFXConfiguration driveInitialConfigs,
      TalonFXConfiguration steerInitialConfigs,
      ClosedLoopOutputType driveClosedLoopOutput,
      ClosedLoopOutputType steerClosedLoopOutput,
      DriveMotorArrangement driveMotorType,
      SteerMotorArrangement steerMotorType,
      SteerFeedbackType steerFeedbackType,
      Slot0Configs driveGains,
      Slot0Configs steerGains) {
    this.driveGearRatio = driveGearRatio;
    this.steerGearRatio = steerGearRatio;
    this.coupleRatio = coupleRatio;
    this.wheelRadiusMeters = wheelRadiusMeters;
    this.driveFrictionVoltage = driveFrictionVoltage;
    this.steerFrictionVoltage = steerFrictionVoltage;
    this.driveInertiakgSquareMeters = driveInertiakgSquareMeters;
    this.steerInertiakgSquareMeters = steerInertiakgSquareMeters;
    this.driveInitialConfigs = driveInitialConfigs;
    this.steerInitialConfigs = steerInitialConfigs;
    this.driveClosedLoopOutput = driveClosedLoopOutput;
    this.steerClosedLoopOutput = steerClosedLoopOutput;
    this.driveMotorType = driveMotorType;
    this.steerMotorType = steerMotorType;
    this.steerFeedbackType = steerFeedbackType;
    this.driveGains = driveGains;
    this.steerGains = steerGains;
    this.slipCurrent = slipCurrent;
  }
}
