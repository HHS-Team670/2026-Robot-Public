package frc.team670.robot.managers.fuelmanager;

import edu.wpi.first.math.util.Units;
import frc.team670.robot.constants.VisionConstants.AprilTagConstants;

public class FuelManagerConstants {
  public static final double CENTER_TO_FUEL_RADIUS_METERS = Units.inchesToMeters(7);
  public static final int HUB_POSE_ITERATIONS = 3;

  public static final int PASSING_ITERATIONS = 5;
  public static final double metersOffsetEdge = 0.5;
  public static final double BOTTOM_BOUNDARY = metersOffsetEdge;

  public static final double TOP_BOUNDARY =
      AprilTagConstants.layout.getFieldWidth() - metersOffsetEdge;
  public static final double RED_HUB_BOUNDARY =
      AprilTagConstants.layout.getTagPose(AprilTagConstants.hubAprilTagIDRed).get().getX();
  public static final double BLUE_HUB_BOUNDARY =
      AprilTagConstants.layout.getTagPose(AprilTagConstants.hubAprilTagIDBlue).get().getX();
  public static final double passingOffsetX = 1.5;
  public static final double passingOffsetY = 1.5;

  public static final double minShooterRPS = 51;
  public static final double maxShooterRPS = 70;
  public static final double towerShootRPS = 51;
  public static final double trenchShootRPS = 48;

  public static final double yFieldMidLine = AprilTagConstants.layout.getFieldWidth() / 2;
  public static final double xFieldMidLine = AprilTagConstants.layout.getFieldLength() / 2;
  public static final double topYPassingHubMargin = yFieldMidLine + 0.9;
  public static final double bottomYPassingHubMargin = yFieldMidLine - 0.9;

  public static final double feederToShooterTime = 1.0 / 6.0;

  public static final double[] DISTANCES =
      new double[] {
        1.3,
        Units.inchesToMeters(65 + 23.5),
        Units.inchesToMeters(81 + 23.5),
        Units.inchesToMeters(102 + 23.5),
        Units.inchesToMeters(122 + 23.5),
        Units.inchesToMeters(157 + 23.5),
        Units.inchesToMeters(185 + 23.5),
      };

  public static final double[] RPSS = new double[] {38.3, 43, 46, 48.2, 51, 55.5, 61};

  public static final double[] TIMES =
      new double[] {0.90, 0.949, 1.054, 1.135, 1.099, 1.379, 1.349};
}
