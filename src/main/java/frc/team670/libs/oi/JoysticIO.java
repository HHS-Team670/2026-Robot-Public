package frc.team670.libs.oi;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.event.BooleanEvent;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * The JoysticIO class provides a flexible way to handle input triggers for various types of Xbox
 * buttons controllers
 */
public class JoysticIO {

  private final Trigger io;

  /**
   * @param io the trigger to bind buttons to
   */
  public JoysticIO(Trigger io) {
    this.io = io;
  }

  /**
   * @param controller the xbox controller to assosiate the button with
   * @param button the button id of the xbox button
   */
  public JoysticIO(XboxController controller, int button) {
    io = new JoystickButton(controller, button);
  }

  /**
   * @param event the event to trigger this command
   */
  public JoysticIO(BooleanEvent event) {
    io = new Trigger(event);
  }

  /**
   * @param controller the controler to bind the dpad angle to
   * @param angle the angle of the dpad to bind
   */
  public JoysticIO(XboxController controller, double angle) {
    io = new POVButton(controller, (int) angle);
  }

  /**
   * @param command binds a command to be run when this trigger is activated
   * @return this object
   */
  public JoysticIO onTrue(Command command) {
    io.onTrue(command);
    return this;
  }

  /**
   * @param command binds a command to be run when this trigger is activated
   * @return this object
   */
  public JoysticIO onTrue(Runnable command) {
    io.onTrue(new InstantCommand(command));
    return this;
  }

  /**
   * @param command binds a command to be run when this trigger is deactivated
   * @return this object
   */
  public JoysticIO onFalse(Command command) {
    io.onFalse(command);
    return this;
  }

  /**
   * @param command binds a command to be run when this trigger is deactivated
   * @return this object
   */
  public JoysticIO onFalse(Runnable command) {
    io.onFalse(new InstantCommand(command));
    return this;
  }
}
