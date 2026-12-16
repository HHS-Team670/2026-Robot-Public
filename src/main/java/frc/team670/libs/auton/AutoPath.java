package frc.team670.libs.auton;

import edu.wpi.first.wpilibj2.command.Command;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

public class AutoPath {
  private List<Command> allCommands = new ArrayList<>();
  private String name;

  public AutoPath(String name, Map<String, AutoPath> paths, Command... commands) {
    this.name = name;
    for (Command c : commands) {
      allCommands.add(c);
    }
    paths.put(this.name, this);
  }

  public Command compileAuto() {
    Command current = allCommands.get(0);
    for (int i = 1; i < allCommands.size(); i++) {
      current = current.andThen(allCommands.get(i));
    }
    return current;
  }
}
