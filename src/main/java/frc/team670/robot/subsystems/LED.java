package frc.team670.robot.subsystems;

import static frc.team670.libs.utils.Color.fromHSV;
import static frc.team670.robot.constants.LEDConstants.kEndindex;
import static frc.team670.robot.constants.LEDConstants.kStartIndex;
import static frc.team670.robot.constants.LEDConstants.mLed;
import static frc.team670.robot.constants.LEDConstants.mLedBuffer;

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.subsystems.DebugSubsystem;
import frc.team670.libs.utils.Color;

public class LED implements Subsystem, DebugSubsystem {

  public static final Color BATTERY_LOW = Color.RED;
  public static final Color MATCH_PERIOD = Color.YELLOW;
  public static final Color BASE_COLOR = Color.DARK_GREEN;
  public static final Color ACCENT_COLOR = Color.WHITE;
  public static final Color OFF = Color.OFF;
  public static Color CHANGING_COLOR = Color.WHITE;
  public static Color CHANGING_BAR_COLOR = Color.WHITE;

  private Color status = BASE_COLOR;

  private boolean isFlashing = false;
  private boolean flashChecker = false;
  private boolean flashIsOff = false;
  private boolean reverse = false;
  private boolean defaultState = true;
  private boolean matchPeriod = false;
  private boolean lowBattery = false;

  private int accentSize = 6;
  private int startIndex = kStartIndex;

  private static LED mInstance = null;

  private int blinkCounter = 0;
  private double colorBlink = 0;

  public static synchronized LED getInstance() {
    mInstance = mInstance == null ? new LED() : mInstance;
    return mInstance;
  }

  private final Shooter shooter = Shooter.getInstance();

  private LED() {
    mLed.start();
  }

  public void setColor(Color status) {
    if (status == null) {
      return;
    }

    this.status = status;

    status.applyTo(mLedBuffer);
    mLed.setData(mLedBuffer);
  }

  public void offWithoutStatusUpdate() {
    Color.OFF.applyTo(mLedBuffer);
    mLed.setData(mLedBuffer);
  }

  @Override
  public void periodic() {
    double matchTimer = Timer.getMatchTime();
    double battery = RobotController.getBatteryVoltage();

    if (Math.abs(shooter.getTargetVelocity()) > 1e-2) {
      if (colorBlink < 1 && !reverse) {
        colorBlink += 0.001;
        if (colorBlink >= 1) {
          reverse = true;
        }
      } else if (colorBlink > 0 && reverse) {
        colorBlink -= 0.001;
        if (colorBlink <= 0) {
          reverse = false;
        }
        isFlashing = false;
        mLed.setData(mLedBuffer);
        defaultState = false;
      }

      CHANGING_COLOR = fromHSV(colorBlink, 1, 0.5);

      CHANGING_BAR_COLOR = fromHSV((colorBlink + 0.5) % 1, 1, 0.5);
    }

    if (defaultState) {
      isFlashing = false;
      BASE_COLOR.applyTo(mLedBuffer);
      ACCENT_COLOR.applyTo(mLedBuffer, startIndex, accentSize);
      mLed.setData(mLedBuffer);

      startIndex--;
      if (startIndex < 0) {
        startIndex = kEndindex;
      }
    }

    if ((matchTimer >= 130.0 && matchTimer <= 135.0)
        || (matchTimer >= 105.0 && matchTimer <= 110.0)
        || (matchTimer >= 80.0 && matchTimer <= 85.0)
        || (matchTimer >= 55.0 && matchTimer <= 60.0)) {
      if (!flashChecker) {
        prepareFlashing();
      }
      matchPeriod = true;
      defaultState = false;
    } else if (battery <= 9) {
      if (!flashChecker) {
        prepareFlashing();
      }
      lowBattery = true;
      defaultState = false;
    } else {
      matchPeriod = false;
      lowBattery = false;
      defaultState = true;
      flashIsOff = true;
      flashChecker = false;
    }

    if (isFlashing) {
      if (blinkCounter % 5 == 0) {
        blinkCounter = 0;
        flashIsOff = !flashIsOff;
        if (flashIsOff) {
          setColor(OFF);
        } else if (!flashIsOff) {
          if (lowBattery) {
            setColor(BATTERY_LOW);
          } else if (matchPeriod) {
            setColor(MATCH_PERIOD);
          }
        }
      }
      status.applyTo(mLedBuffer);
      blinkCounter++;
    }

    MustangNotifier.setContext(this);
    debugSubsystem();
    MustangNotifier.clearContext();
  }

  private void prepareFlashing() {
    isFlashing = true;
    flashIsOff = false;
    flashChecker = true;
  }

  @Override
  public void debugSubsystem() {}
}
