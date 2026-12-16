package frc.team670.libs.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.logging.MustangNotifier;
import java.util.ArrayList;
import java.util.List;

public abstract class KrakenSubsystem implements Subsystem, DebugSubsystem {

  private List<VoltageOut> voltageOuts = new ArrayList<>();
  private List<VelocityVoltage> velocityVoltages = new ArrayList<>();
  private List<TorqueCurrentFOC> torqueCurrentFOCs = new ArrayList<>();
  private List<MotionMagicVoltage> motionMagicVoltages = new ArrayList<>();
  private List<TalonFX> motors = new ArrayList<>();
  private List<String> motorNames = new ArrayList<>();

  /**
   * Gets a list of motors registered with this KrakenSubsystem
   *
   * @return a list of motors registered with this KrakenSubsystem
   */
  protected List<TalonFX> getMotors() {
    return motors;
  }

  /**
   * Gets the first motor registered with this KrakenSubsystem
   *
   * @return the first motor registered with this KrakenSubsystem
   */
  public TalonFX getMotor() {
    return getMotor(0);
  }

  /**
   * Gets the motor registered at index with this KrakenSubsystem
   *
   * @param index index of the registered motor
   * @return the motor registered at index with this KrakenSubsystem
   */
  protected TalonFX getMotor(int index) {
    try {
      return motors.get(index);
    } catch (IndexOutOfBoundsException e) {
      MustangNotifier.error(
          "Motor at index %d is not registered. for substem: %s. Motor array size = %d"
              .formatted(index, getName(), motors.size()));
      throw e;
    }
  }

  /**
   * Registers a motor with this KrakenSubsystem
   *
   * @param motor motor to register
   */
  protected void registerMotor(TalonFX motor) {
    registerMotor("Motor" + motors.size(), motor);
  }

  protected void registerMotor(String name, TalonFX motor) {
    motorNames.add(name);
    motors.add(motor);
    voltageOuts.add(new VoltageOut(0));
    velocityVoltages.add(new VelocityVoltage(0));
    torqueCurrentFOCs.add(new TorqueCurrentFOC(0));
    motionMagicVoltages.add(new MotionMagicVoltage(0));
  }

  @Override
  public final void periodic() {
    MustangNotifier.setContext(this);
    subsystemPeriodic();
    debugSubsystem();
    logDefaults();
    MustangNotifier.clearContext();
  }

  /** Used to run periodic actions on a subsystem */
  protected abstract void subsystemPeriodic();

  /**
   * Gets the current motor position at index 0
   *
   * @return the current motor position at index 0
   */
  public double getMotorPosition() {
    return getMotorPosition(0);
  }

  /**
   * Gets the current motor position at specified index
   *
   * @param index index of the registered motor
   * @return the current motor position at specified index
   */
  public double getMotorPosition(int index) {
    return getMotor(index).getPosition().getValueAsDouble();
  }

  /**
   * Gets the current motor velocity in RPS at index 0
   *
   * @return the current motor velocity in RPS at index 0
   */
  public double getMotorVelocity() {
    return getMotorVelocity(0);
  }

  /**
   * Gets the current motor velocity in RPS at specified index
   *
   * @param index index of the registered motor
   * @return the current motor velocity in RPS at specified index
   */
  public double getMotorVelocity(int index) {
    return getMotor(index).getVelocity().getValueAsDouble();
  }

  /**
   * Gets the current motor acceleration in RPS^2 at index 0
   *
   * @return the current motor acceleration in RPS^2 at index 0
   */
  public double getMotorAcceleration() {
    return getMotorAcceleration(0);
  }

  /**
   * Gets the current motor acceleration in RPS^2 at specified index
   *
   * @param index index of the registered motor
   * @return the current motor velocity in RPS^2 at specified index
   */
  public double getMotorAcceleration(int index) {
    return getMotor(index).getAcceleration().getValueAsDouble();
  }

  /**
   * Gets the current motor supply current in amps at index 0
   *
   * @return the current motor supply current in amps at index 0
   */
  public double getMotorSupplyCurrent() {
    return getMotorSupplyCurrent(0);
  }

  /**
   * Gets the current motor supply current in amps at specified index
   *
   * @param index index of the registered motor
   * @return the current motor supply current in amps at specified index
   */
  public double getMotorSupplyCurrent(int index) {
    return getMotor(index).getSupplyCurrent().getValueAsDouble();
  }

  /**
   * Gets the current motor stator current in amps at index 0
   *
   * @return the current motor stator current in amps at index 0
   */
  public double getMotorStatorCurrent() {
    return getMotorStatorCurrent(0);
  }

  /**
   * Gets the current motor stator current in amps at specified index
   *
   * @param index index of the registered motor
   * @return the current motor stator current in amps at specified index
   */
  public double getMotorStatorCurrent(int index) {
    return getMotor(index).getStatorCurrent().getValueAsDouble();
  }

  /** Gets the current motor temperature in celsius at index 0 */
  public double getMotorTemp() {
    return getMotorTemp(0);
  }

  /**
   * Gets the current motor temperature in celsius at specified index
   *
   * @index index of the registered motor
   */
  public double getMotorTemp(int index) {
    return getMotor(index).getDeviceTemp().getValueAsDouble();
  }

  /** Gets the current motor voltage at index 0 */
  public double getMotorVoltage() {
    return getMotorVoltage(0);
  }

  /**
   * Gets the current motor voltage at specified index
   *
   * @index index of the registered motor
   */
  public double getMotorVoltage(int index) {
    return getMotor(index).getMotorVoltage().getValueAsDouble();
  }

  /**
   * Sets the target motor speed of the first registered motor in RPS. Motor Feedforward & PID gains
   * must already be configured and non-zero
   *
   * @param rotationsPerSecond target velocity in RPS
   */
  protected void setMotorSpeed(double rotationsPerSecond) {
    setMotorSpeed(0, rotationsPerSecond);
  }

  /**
   * Sets the target motor speed of a registered motor in RPS. Motor Feedforward & PID gains must
   * already be configured and non-zero
   *
   * @param index index of the registered motor
   * @param rotationsPerSecond target velocity in RPS
   */
  protected void setMotorSpeed(int index, double rotationsPerSecond) {
    getMotor(index)
        .setControl(
            velocityVoltages.get(index).withVelocity(rotationsPerSecond).withEnableFOC(true));
  }

  /**
   * Sets the target motor position of the first registered motor in rotations. MotionMagic
   * Feedforward & PID gains must already be configurd and non-zero
   *
   * @param rotations target position in rotations
   */
  protected void setMotorTargetRotations(double rotations) {
    setMotorTargetRotations(0, rotations, 0);
  }

  /**
   * Sets the target motor position of the first registered motor in rotations. MotionMagic
   * Feedforward & PID gains must already be configurd and non-zero
   *
   * @param rotations target position in rotations
   * @param feedforward extra voltage to apply to the motor
   */
  protected void setMotorTargetRotations(double rotations, double feedforward) {
    setMotorTargetRotations(0, rotations, feedforward);
  }

  /**
   * Sets the target motor position of a registered motor in rotations. MotionMagic Feedforward &
   * PID gains must already be configurd and non-zero
   *
   * @param index index of the registered motor
   * @param rotations target position in rotations
   */
  protected void setMotorTargetRotations(int index, double rotations) {
    setMotorTargetRotations(index, rotations, 0);
  }

  /**
   * Sets the target motor position of a registered motor in rotations. MotionMagic Feedforward &
   * PID gains must already be configurd and non-zero
   *
   * @index index of the registered motor
   * @param rotations target position in rotations
   * @param feedforward extra voltage to apply to the motor
   */
  protected void setMotorTargetRotations(int index, double rotations, double feedforward) {
    getMotor(index)
        .setControl(
            motionMagicVoltages
                .get(index)
                .withPosition(rotations)
                .withEnableFOC(true)
                .withFeedForward(feedforward));
  }

  protected void configureStatusSignalDefault(TalonFX motor) {
    BaseStatusSignal.setUpdateFrequencyForAll(
        50, motor.getPosition(), motor.getVelocity(), motor.getAcceleration());

    BaseStatusSignal.setUpdateFrequencyForAll(
        10,
        motor.getStatorCurrent(),
        motor.getSupplyCurrent(),
        motor.getDeviceTemp(),
        motor.getSupplyVoltage());
  }

  /**
   * Sets the voltage request of the first registered motor in volts.
   *
   * @param voltage voltage to request in volts
   */
  protected void setMotorVoltage(double voltage) {
    setMotorVoltage(0, voltage);
  }

  /**
   * Sets the voltage request of a registered motor in volts.
   *
   * @param index index of the registered motor
   * @param voltage voltage to request in volts
   */
  protected void setMotorVoltage(int index, double voltage) {
    getMotor(index).setControl(voltageOuts.get(index).withOutput(voltage).withEnableFOC(true));
  }

  /**
   * Sets the current request of the first registered motor in amps. Is limited by configured stator
   * current limits. Uses FOC
   *
   * @param current current in amps to request
   */
  protected void setTorqueCurrentFOC(double current) {
    setTorqueCurrentFOC(0, current);
  }

  /**
   * Sets the current request of a registered motor in amps. Is limited by configured stator current
   * limits. Uses FOC
   *
   * @index index of the registered motor
   * @param current current in amps to request
   */
  protected void setTorqueCurrentFOC(int index, double current) {
    getMotor(index).setControl(torqueCurrentFOCs.get(index).withOutput(current));
  }

  private void logDefaults() {
    for (int i = 0; i < motors.size(); i++) {
      String name = motorNames.get(i);
      MustangNotifier.log(String.format("%s/StatorCurrent", name), getMotorStatorCurrent(i));
    }
  }
}
