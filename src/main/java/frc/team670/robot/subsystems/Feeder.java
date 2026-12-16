package frc.team670.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.KrakenSubsystem;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.constants.FeederConstants;

public class Feeder extends KrakenSubsystem {

  public enum Status {
    ON(30),
    SLOW(1),
    OFF(0),
    REVERSE(-5);

    private double speed;

    private Status(double speed) {
      this.speed = speed;
    }
  }

  private Status status = Status.OFF;

  private static Feeder mInstance = null;

  public static synchronized Feeder getInstance() {
    mInstance = mInstance == null ? new Feeder() : mInstance;
    return mInstance;
  }

  private Feeder() {
    final TalonFX leader =
        TalonFXUtils.construct(FeederConstants.leaderID, FeederConstants.motorConfig);

    FeederConstants.motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    final TalonFX follower =
        TalonFXUtils.construct(FeederConstants.followerID, FeederConstants.motorConfig);

    registerMotor("Leader", leader);
    registerMotor("Follower", follower);
  }

  public void setStatus(Status status) {
    this.status = status;
    if (status.speed == 0) {
      setMotorVoltage(0);
      setMotorVoltage(1, 0);
    } else {
      setMotorSpeed(status.speed);
      setMotorSpeed(1, status.speed);
    }
  }

  public Status getStatus() {
    return status;
  }

  @Override
  protected void subsystemPeriodic() {}

  public void debugSubsystem() {
    MustangNotifier.log("Speed1", getMotorVelocity());
    MustangNotifier.log("Speed2", getMotorVelocity(1));
  }
}
