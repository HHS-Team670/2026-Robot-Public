package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.DeployerConstants.dejamDownPosition;
import static frc.team670.robot.constants.DeployerConstants.dejamUpPosition;
import static frc.team670.robot.constants.DeployerConstants.deployedPosition;
import static frc.team670.robot.constants.DeployerConstants.kAllowedErrorRotations;
import static frc.team670.robot.constants.DeployerConstants.kMotorID;
import static frc.team670.robot.constants.DeployerConstants.motorConfig;
import static frc.team670.robot.constants.DeployerConstants.slowRisePostition;
import static frc.team670.robot.constants.DeployerConstants.stowedPosition;

import com.ctre.phoenix6.hardware.TalonFX;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsystem;
import frc.team670.libs.utils.MustangMath;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.constants.DeployerConstants;

public class Deployer extends KrakenSubsystem {

  public enum Status {
    DEPLOYED(deployedPosition, 0),
    DEJAM_UP(dejamUpPosition, 0),
    DEJAM_DOWN(dejamDownPosition, 0),
    SLOW_RISE(slowRisePostition, 0),
    STOWED(stowedPosition, 0);

    private final double targetPosition;
    private double offset;

    private Status(double targetPosition, double offset) {
      this.targetPosition = targetPosition;
      this.offset = offset;
    }

    public void incrementOffset(double increment) {
      this.offset += increment;
    }
  }

  private Status status = Status.DEPLOYED;

  private static Deployer mInstance = null;

  public static synchronized Deployer getInstance() {
    mInstance = mInstance == null ? new Deployer() : mInstance;
    return mInstance;
  }

  private Deployer() {
    final TalonFX mMotor = TalonFXUtils.construct(kMotorID, motorConfig);
    mMotor.setPosition(Status.DEPLOYED.targetPosition);

    registerMotor(mMotor);
  }

  public void setStatus(Deployer.Status status) {
    this.status = status;

    double vel =
        (status == Status.SLOW_RISE
                ? DeployerConstants.MotionMagicSlowRiseVelocity
                : DeployerConstants.MotionMagicCruiseVelocity)
            / 60;

    double acc =
        (status == Status.SLOW_RISE
                ? DeployerConstants.MotionMagicSlowRiseAcceleration
                : DeployerConstants.MotionMagicCruiseAcceleration)
            / 60;

    DeployerConstants.motorConfig.MotionMagic.MotionMagicCruiseVelocity = vel;
    DeployerConstants.motorConfig.MotionMagic.MotionMagicAcceleration = acc;

    getMotor().getConfigurator().apply(DeployerConstants.motorConfig.MotionMagic);
  }

  public Status getStatus() {
    return status;
  }

  public boolean hasReachedTargetPosition() {
    return (MustangMath.doublesEqual(
        getMotorPosition(), status.targetPosition, kAllowedErrorRotations));
  }

  public double getSubsystemPositionInDegrees() {
    return MustangMath.getDegreesFromRotations(getMotorPosition(), DeployerConstants.kGearRatio);
  }

  @Override
  protected void subsystemPeriodic() {
    setMotorTargetRotations(status.targetPosition + status.offset, 0);
  }

  @Override
  public void debugSubsystem() {
    MustangNotifier.log("RoundedPosition", ((int) (getMotorPosition() * 100)) / 100.0);
  }
}
