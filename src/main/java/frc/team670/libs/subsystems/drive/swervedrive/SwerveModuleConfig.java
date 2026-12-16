package frc.team670.libs.subsystems.drive.swervedrive;

public class SwerveModuleConfig {
  public final int driveID;
  public final int steerID;
  public final boolean driveInverted;
  public final boolean steerInverted;
  public final int encoderID;
  public final boolean encoderInverted;
  public final double encoderOffset;

  public SwerveModuleConfig(
      int driveID,
      int steerID,
      boolean driveInverted,
      boolean steerInverted,
      int encoderID,
      boolean encoderInverted,
      double encoderOffset) {
    this.driveID = driveID;
    this.steerID = steerID;
    this.driveInverted = driveInverted;
    this.steerInverted = steerInverted;
    this.encoderID = encoderID;
    this.encoderInverted = encoderInverted;
    this.encoderOffset = encoderOffset;
  }
}
