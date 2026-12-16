package frc.team670.libs.subsystems.drive.swervedrive;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import com.ctre.phoenix6.swerve.SwerveRequest;

public class SwerveDriveConfig {
  public final SwerveModuleConfig frontLeft;
  public final SwerveModuleConfig frontRight;
  public final SwerveModuleConfig backLeft;
  public final SwerveModuleConfig backRight;
  public final SwerveSpeedConfig speedConfig;
  public final SwerveMotorConfig motorConfig;

  public final int pigeonID;
  public final String drivetrainCanivoreName;

  public final double moduleDistXFromCenterMeters;
  public final double moduleDistYFromCenterMeters;

  public final double lengthWithBumpersMeters;
  public final double widthWithBumpersMeters;

  public final CANcoderConfiguration encoderInitialConfigs;
  public final Pigeon2Configuration pigeonConfig;

  public final SwerveRequest.FieldCentric fieldCentricDrive;
  public final SwerveRequest.RobotCentric robotCentricDrive;
  public final SwerveRequest.Idle idle;

  public final CANBus kCANBus;

  public final SwerveDrivetrainConstants DrivetrainConstants;

  private final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      ConstantCreator;

  public final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontLeft;

  public final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontRight;

  public final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackLeft;

  public final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackRight;

  public SwerveDriveConfig(
      SwerveModuleConfig frontLeft,
      SwerveModuleConfig frontRight,
      SwerveModuleConfig backLeft,
      SwerveModuleConfig backRight,
      SwerveSpeedConfig speedConfig,
      SwerveMotorConfig motorConfig,
      int pigeonID,
      String drivetrainCanivoreName,
      double moduleDistXFromCenterMeters,
      double moduleDistYFromCenterMeters,
      double lengthWithBumpersMeters,
      double widthWithBumpersMeters,
      CANcoderConfiguration encoderInitialConfigs,
      Pigeon2Configuration pigeonConfig) {
    this.frontLeft = frontLeft;
    this.frontRight = frontRight;
    this.backLeft = backLeft;
    this.backRight = backRight;
    this.speedConfig = speedConfig;
    this.motorConfig = motorConfig;
    this.pigeonID = pigeonID;
    this.drivetrainCanivoreName = drivetrainCanivoreName;
    this.moduleDistXFromCenterMeters = moduleDistXFromCenterMeters;
    this.moduleDistYFromCenterMeters = moduleDistYFromCenterMeters;
    this.lengthWithBumpersMeters = lengthWithBumpersMeters;
    this.widthWithBumpersMeters = widthWithBumpersMeters;
    this.encoderInitialConfigs = encoderInitialConfigs;
    this.pigeonConfig = pigeonConfig;

    this.fieldCentricDrive =
        new SwerveRequest.FieldCentric()
            .withDeadband(speedConfig.translationalDeadbandMetersPerSecond)
            .withRotationalDeadband(speedConfig.angularDeadbandRadiansPerSecond)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    this.robotCentricDrive =
        new SwerveRequest.RobotCentric()
            .withDeadband(speedConfig.translationalDeadbandMetersPerSecond)
            .withRotationalDeadband(speedConfig.angularDeadbandRadiansPerSecond)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    this.idle = new SwerveRequest.Idle();

    this.kCANBus = new CANBus(this.drivetrainCanivoreName, "./logs/example.hoot");

    this.DrivetrainConstants =
        new SwerveDrivetrainConstants()
            .withCANBusName(kCANBus.getName())
            .withPigeon2Id(this.pigeonID)
            .withPigeon2Configs(this.pigeonConfig);

    this.ConstantCreator =
        new SwerveModuleConstantsFactory<
                TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
            .withDriveMotorGearRatio(motorConfig.driveGearRatio)
            .withSteerMotorGearRatio(motorConfig.steerGearRatio)
            .withCouplingGearRatio(motorConfig.coupleRatio)
            .withWheelRadius(motorConfig.wheelRadiusMeters)
            .withSteerMotorGains(motorConfig.steerGains)
            .withDriveMotorGains(motorConfig.driveGains)
            .withSteerMotorClosedLoopOutput(motorConfig.steerClosedLoopOutput)
            .withDriveMotorClosedLoopOutput(motorConfig.driveClosedLoopOutput)
            .withSlipCurrent(motorConfig.slipCurrent)
            .withSpeedAt12Volts(speedConfig.maxSpeedMetersPerSecond)
            .withDriveMotorType(motorConfig.driveMotorType)
            .withSteerMotorType(motorConfig.steerMotorType)
            .withFeedbackSource(motorConfig.steerFeedbackType)
            .withDriveMotorInitialConfigs(motorConfig.driveInitialConfigs)
            .withSteerMotorInitialConfigs(motorConfig.steerInitialConfigs)
            .withEncoderInitialConfigs(this.encoderInitialConfigs)
            .withSteerInertia(motorConfig.steerInertiakgSquareMeters)
            .withDriveInertia(motorConfig.driveInertiakgSquareMeters)
            .withSteerFrictionVoltage(motorConfig.steerFrictionVoltage)
            .withDriveFrictionVoltage(motorConfig.driveFrictionVoltage);

    this.FrontLeft =
        ConstantCreator.createModuleConstants(
            this.frontLeft.steerID,
            this.frontLeft.driveID,
            this.frontLeft.encoderID,
            this.frontLeft.encoderOffset,
            this.moduleDistXFromCenterMeters,
            this.moduleDistYFromCenterMeters,
            this.frontLeft.driveInverted,
            this.frontLeft.steerInverted,
            this.frontLeft.encoderInverted);

    this.FrontRight =
        ConstantCreator.createModuleConstants(
            this.frontRight.steerID,
            this.frontRight.driveID,
            this.frontRight.encoderID,
            this.frontRight.encoderOffset,
            this.moduleDistXFromCenterMeters,
            this.moduleDistYFromCenterMeters * -1,
            this.frontRight.driveInverted,
            this.frontRight.steerInverted,
            this.frontRight.encoderInverted);

    this.BackLeft =
        ConstantCreator.createModuleConstants(
            this.backLeft.steerID,
            this.backLeft.driveID,
            this.backLeft.encoderID,
            this.backLeft.encoderOffset,
            this.moduleDistXFromCenterMeters * -1,
            this.moduleDistYFromCenterMeters,
            this.backLeft.driveInverted,
            this.backLeft.steerInverted,
            this.backLeft.encoderInverted);

    this.BackRight =
        ConstantCreator.createModuleConstants(
            this.backRight.steerID,
            this.backRight.driveID,
            this.backRight.encoderID,
            this.backRight.encoderOffset,
            this.moduleDistXFromCenterMeters * -1,
            this.moduleDistYFromCenterMeters * -1,
            this.backRight.driveInverted,
            this.backRight.steerInverted,
            this.backRight.encoderInverted);
  }
}
