package frc.team670.libs.subsystems.drive.swervedrive;

public class SwerveSpeedConfig {

  public final double maxSpeedMetersPerSecond;
  public final double maxAngularSpeedRadiansPerSecond;

  public final double maxAccelerationMetersPerSecondSquared;
  public final double maxRotationalAccelerationRadiansPerSecondSquared;

  public final double translationalDeadbandMetersPerSecond;
  public final double angularDeadbandRadiansPerSecond;

  public SwerveSpeedConfig(
      double maxSpeedMetersPerSecond,
      double maxAngularSpeedRadiansPerSecond,
      double maxAccelerationMetersPerSecondSquared,
      double maxRotationalAccelerationRadiansPerSecondSquared,
      double translationalDeadbandMetersPerSecond,
      double angularDeadbandRadiansPerSecond) {
    this.maxSpeedMetersPerSecond = maxSpeedMetersPerSecond;
    this.maxAngularSpeedRadiansPerSecond = maxAngularSpeedRadiansPerSecond;
    this.maxAccelerationMetersPerSecondSquared = maxAccelerationMetersPerSecondSquared;
    this.maxRotationalAccelerationRadiansPerSecondSquared =
        maxRotationalAccelerationRadiansPerSecondSquared;
    this.translationalDeadbandMetersPerSecond = translationalDeadbandMetersPerSecond;
    this.angularDeadbandRadiansPerSecond = angularDeadbandRadiansPerSecond;
  }
}
