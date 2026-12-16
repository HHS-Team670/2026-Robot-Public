package frc.team670.robot.constants;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.GyroTrimConfigs;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import edu.wpi.first.math.util.Units;
import frc.team670.libs.subsystems.drive.swervedrive.SwerveDriveConfig;
import frc.team670.libs.subsystems.drive.swervedrive.SwerveModuleConfig;
import frc.team670.libs.subsystems.drive.swervedrive.SwerveMotorConfig;
import frc.team670.libs.subsystems.drive.swervedrive.SwerveSpeedConfig;

public class DrivetrainConstants {

  public static SwerveDriveConfig Appa2() {
    final SwerveModuleConfig FL = new SwerveModuleConfig(0, 1, true, false, 0, false, -0.01171875);

    final SwerveModuleConfig FR =
        new SwerveModuleConfig(2, 3, false, false, 1, false, 0.25732421875);

    final SwerveModuleConfig BL =
        new SwerveModuleConfig(4, 5, true, false, 2, false, 0.207763671875);

    final SwerveModuleConfig BR =
        new SwerveModuleConfig(6, 7, false, false, 3, false, 0.139404296875);

    final SwerveSpeedConfig speeds =
        new SwerveSpeedConfig(5.12, 3 * Math.PI, 5, 10, 0.25, Math.PI / 4);

    final TalonFXConfiguration driveConfig =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(120)
                    .withStatorCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(70)
                    .withSupplyCurrentLimitEnable(true));
    final TalonFXConfiguration steerConfig =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(60)
                    .withStatorCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(40)
                    .withSupplyCurrentLimitEnable(true));

    final Slot0Configs drivePID = new Slot0Configs().withKP(3);

    final Slot0Configs steerPID =
        new Slot0Configs()
            .withKP(550)
            .withKD(10)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);

    final SwerveMotorConfig motorConfig =
        new SwerveMotorConfig(
            7.03,
            26.09090909090909,
            4.5,
            Units.inchesToMeters(2.0),
            0.2,
            0.2,
            0.01,
            0.01,
            120,
            driveConfig,
            steerConfig,
            ClosedLoopOutputType.TorqueCurrentFOC,
            ClosedLoopOutputType.TorqueCurrentFOC,
            DriveMotorArrangement.TalonFX_Integrated,
            SteerMotorArrangement.TalonFX_Integrated,
            SteerFeedbackType.FusedCANcoder,
            drivePID,
            steerPID);

    final CANcoderConfiguration canConfig = new CANcoderConfiguration();

    final Pigeon2Configuration bird =
        new Pigeon2Configuration()
            .withMountPose(new MountPoseConfigs().withMountPoseRoll(180).withMountPoseYaw(90))
            .withGyroTrim(new GyroTrimConfigs().withGyroScalarZ(-2.26 - 0.1538086 - 0.3535));

    final SwerveDriveConfig drivetrainConfig =
        new SwerveDriveConfig(
            FL,
            FR,
            BL,
            BR,
            speeds,
            motorConfig,
            0,
            "CANivore0",
            Units.inchesToMeters(10.875),
            Units.inchesToMeters(10.875),
            Units.inchesToMeters(33.156),
            Units.inchesToMeters(33.156),
            canConfig,
            bird);
    return drivetrainConfig;
  }
}
