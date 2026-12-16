package frc.team670.robot.subsystems;

import static frc.team670.robot.constants.IndexerConstants.kMotorID;
import static frc.team670.robot.constants.IndexerConstants.motorConfig;

import com.ctre.phoenix6.hardware.TalonFX;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsystem;
import frc.team670.libs.utils.TalonFXUtils;

public class Indexer extends KrakenSubsystem {

  public enum Status {
    ON(50),
    OFF(0),
    REVERSE(-30);

    private final double speed;

    private Status(double speed) {
      this.speed = speed;
    }
  }

  private Status status = Status.OFF;

  private static Indexer mInstance = null;

  public static synchronized Indexer getInstance() {
    mInstance = mInstance == null ? new Indexer() : mInstance;
    return mInstance;
  }

  private Indexer() {
    TalonFX mMotor = TalonFXUtils.construct(kMotorID, motorConfig);

    registerMotor(mMotor);
  }

  public void setStatus(Status status) {
    this.status = status;
    if (status.speed == 0) {
      setMotorVoltage(0);
    } else {
      setMotorSpeed(status.speed);
    }
  }

  public Status getStatus() {
    return status;
  }

  @Override
  protected void subsystemPeriodic() {}

  @Override
  public void debugSubsystem() {
    MustangNotifier.log("Speed", getMotorVelocity());
  }
}
