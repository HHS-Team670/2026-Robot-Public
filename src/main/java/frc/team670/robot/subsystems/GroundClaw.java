package frc.team670.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.wpilibj.Timer;
import frc.team670.libs.subsystems.KrakenSubsystem;
import frc.team670.libs.utils.TalonFXUtils;
import frc.team670.robot.constants.GroundClawConstants;

public class GroundClaw extends KrakenSubsystem {

  public enum Status {
    INTAKING(12),
    CLEAR(-12),
    PULSING(12),
    OFF(0);

    private final double voltage;

    private Status(double voltage) {
      this.voltage = voltage;
    }
  }

  private GroundClaw.Status status = Status.OFF;

  private Timer timer = new Timer();

  private static GroundClaw mInstance = null;

  public static synchronized GroundClaw getInstance() {
    mInstance = mInstance == null ? new GroundClaw() : mInstance;
    return mInstance;
  }

  private GroundClaw() {
    final TalonFX leader =
        TalonFXUtils.construct(GroundClawConstants.leaderID, GroundClawConstants.motorConfig);

    GroundClawConstants.motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    final TalonFX follower =
        TalonFXUtils.construct(GroundClawConstants.followerID, GroundClawConstants.motorConfig);

    registerMotor("Leader", leader);
    registerMotor("Follower", follower);
  }

  public void setStatus(GroundClaw.Status status) {
    this.status = status;

    setMotorVoltage(status.voltage);
    setMotorVoltage(1, status.voltage);

    if (status == Status.PULSING) {
      timer.stop();
      timer.reset();
      timer.start();
    }
  }

  public Status getStatus() {
    return status;
  }

  @Override
  protected void subsystemPeriodic() {
    if (status == Status.PULSING) {
      double cycleTime = timer.get() % 0.7;
      if (cycleTime < 0.5) {
        setMotorVoltage(status.voltage);
        setMotorVoltage(1, status.voltage);
      } else {
        setMotorVoltage(-status.voltage);
        setMotorVoltage(1, -status.voltage);
      }
    }
  }

  @Override
  public void debugSubsystem() {}
}
