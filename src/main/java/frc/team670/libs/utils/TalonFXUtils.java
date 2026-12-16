package frc.team670.libs.utils;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.team670.libs.logging.MustangNotifier;

public class TalonFXUtils {
  private static final String configFailLog = "Motor configuration failed: %s\nMotor ID: %d";

  /**
   * Constructs a TalonFX motor with a specified motor ID and configuration
   *
   * @param motorID the unique ID used to identify this motor set in PhoenixTuner
   * @param config the TalonFXConfiguration to apply to this motor
   * @return the instantiated TalonFX motor
   */
  public static TalonFX construct(int motorID, TalonFXConfiguration config) {
    final TalonFX motor = new TalonFX(motorID);
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 30; ++i) {
      status = motor.getConfigurator().apply(config);
      if (status.isOK()) {
        break;
      }
    }
    if (!status.isOK()) {
      MustangNotifier.error(configFailLog.formatted(status.toString(), motor.getDeviceID()));
    }
    return motor;
  }

  /**
   * Checks if a TalonFX motor is not null and is not errored out
   *
   * @param motor A TalonFX motor object
   * @return Returns a boolean value indicating whether the TalonFX motor is healthy or not.
   */
  public static boolean isHealthy(TalonFX motor) {
    return (motor != null && motor.isAlive());
  }
}
