package frc.team670.libs.motor;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * This class is used to determine how much output (voltage, torque, etc..) to apply to a motor to
 * get it to reach a target velocity. This control type is specifically used for helping a motor
 * recovery quickly when it is under load. (ex: 2026 Prompt 'Rebuilt' shooting)
 *
 * <p>Learn more here:
 * https://docs.google.com/document/d/14jAOy4qh88A_QuAbnXiHeHYoS5QMZz1QBsRR4p-lsC4/edit?usp=sharing
 */
public class VelocityBangBangControl {

  private double kS;
  private double kV;
  private double kP;
  private double kD;
  private double kBang;
  private double bangToleranceVelocityDecreasing;
  private double bangToleranceVelocityIncreasing;
  private double maxVal;
  private String smartDashboardPrefix;

  private double prevTime;
  private double prevError;
  private boolean firstRun = true;

  /**
   * Find more information about this control system:
   * https://docs.google.com/document/d/14jAOy4qh88A_QuAbnXiHeHYoS5QMZz1QBsRR4p-lsC4/edit?usp=sharing
   */
  public VelocityBangBangControl(
      double kS,
      double kV,
      double kP,
      double kD,
      double kBang,
      double bangToleranceVelocityDecreasing,
      double bangToleranceVelocityIncreasing,
      double maxVal,
      String smartDashboardPrefix) {
    this.kS = kS;
    this.kV = kV;
    this.kP = kP;
    this.kD = kD;
    this.kBang = kBang;
    this.bangToleranceVelocityDecreasing = bangToleranceVelocityDecreasing;
    this.bangToleranceVelocityIncreasing = bangToleranceVelocityIncreasing;
    this.maxVal = maxVal;
    this.smartDashboardPrefix = smartDashboardPrefix;
  }

  /**
   * Calculates the amount of output to be applied to the motor. If target velocity is close to 0,
   * output will be 0.
   *
   * @param targetVelocity target motor of the motor
   * @param motorVelocity current velocity of the motor
   * @param motorAcceleration current acceleration of the motor
   */
  public double calculate(double targetVelocity, double motorVelocity, double motorAcceleration) {
    if (Math.abs(targetVelocity) < 1e-2) {
      return 0;
    }

    double error = targetVelocity - motorVelocity;
    double time = Timer.getFPGATimestamp();

    double errorDeriv = 0;
    if (!firstRun) {
      errorDeriv = (error - prevError) / (time - prevTime);
    } else {
      firstRun = false;
    }

    double output =
        kS * Math.signum(targetVelocity) + kV * targetVelocity + kP * error + kD * errorDeriv;

    double tolerance =
        (error * motorAcceleration > 0)
            ? bangToleranceVelocityIncreasing
            : bangToleranceVelocityDecreasing;

    if (Math.abs(error) > tolerance) {
      output += kBang * Math.signum(error);
    }

    prevTime = time;
    prevError = error;

    return MathUtil.clamp(output, -maxVal, maxVal);
  }

  /** Puts gains in SmartDashboard */
  public void putInSmartDashboard() {
    SmartDashboard.putNumber("%s/kS".formatted(smartDashboardPrefix), kS);
    SmartDashboard.putNumber("%s/kV".formatted(smartDashboardPrefix), kV);
    SmartDashboard.putNumber("%s/kP".formatted(smartDashboardPrefix), kP);
    SmartDashboard.putNumber("%s/kD".formatted(smartDashboardPrefix), kD);
    SmartDashboard.putNumber("%s/kBang".formatted(smartDashboardPrefix), kBang);
    SmartDashboard.putNumber(
        "%s/bangToleranceVelocityDecreasing".formatted(smartDashboardPrefix),
        bangToleranceVelocityDecreasing);
    SmartDashboard.putNumber(
        "%s/bangToleranceVelocityIncreasing".formatted(smartDashboardPrefix),
        bangToleranceVelocityIncreasing);
  }

  /** Updates local gains from SmartDashboard */
  public void updateFromSmartDashboard() {
    this.kS = SmartDashboard.getNumber("%s/kS".formatted(smartDashboardPrefix), 0);
    this.kV = SmartDashboard.getNumber("%s/kV".formatted(smartDashboardPrefix), 0);
    this.kP = SmartDashboard.getNumber("%s/kP".formatted(smartDashboardPrefix), 0);
    this.kD = SmartDashboard.getNumber("%s/kD".formatted(smartDashboardPrefix), 0);
    this.kBang = SmartDashboard.getNumber("%s/kBang".formatted(smartDashboardPrefix), 0);
    this.bangToleranceVelocityDecreasing =
        SmartDashboard.getNumber(
            "%s/bangToleranceVelocityDecreasing".formatted(smartDashboardPrefix), 0);
    this.bangToleranceVelocityIncreasing =
        SmartDashboard.getNumber(
            "%s/bangToleranceVelocityIncreasing".formatted(smartDashboardPrefix), 0);
  }
}
