package frc.team670.robot.managers.fuelmanager;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.OI;
import frc.team670.robot.constants.VisionConstants;
import frc.team670.robot.subsystems.Drivetrain;

class ShooterManager {

  private static ShooterManager mInstance = null;

  public static synchronized ShooterManager getInstance() {
    mInstance = mInstance == null ? new ShooterManager() : mInstance;
    return mInstance;
  }

  private HubData hubData = new HubData(0, 0);

  private ShooterManager() {}

  public HubData getHubData(Translation2d fuelVelocities, Pose2d robotPose) {
    double xFuelVelocity = fuelVelocities.getX();
    double yFuelVelocity = fuelVelocities.getY();

    Translation2d robotCentricAccel = Drivetrain.getInstance().getAcceleration();
    Translation2d fieldCentricAccel = robotCentricAccel.rotateBy(robotPose.getRotation());
    double ax = fieldCentricAccel.getX();
    double ay = fieldCentricAccel.getY();

    Pose2d latestHubPose = getLatestHubPose(xFuelVelocity, yFuelVelocity, ax, ay, robotPose);
    if (latestHubPose == null) {
      return null;
    }
    double distX = latestHubPose.getX() - robotPose.getX();
    double distY = latestHubPose.getY() - robotPose.getY();

    double targetAngle = Math.atan2(distY, distX);
    double distanceToHub = Math.hypot(distX, distY);

    hubData.distanceToHub = distanceToHub;
    hubData.targetAngle = targetAngle;
    return hubData;
  }

  private Pose2d getLatestHubPose(double vx, double vy, double ax, double ay, Pose2d robotPose) {
    Pose2d realHubPose =
        (OI.alliance == Alliance.Red)
            ? VisionConstants.HUB_POSE_RED
            : VisionConstants.HUB_POSE_BLUE;
    Pose2d latestHubPose = realHubPose;
    for (int i = 0; i < FuelManagerConstants.HUB_POSE_ITERATIONS; i++) {
      latestHubPose = calculateNextHubPose(vx, vy, ax, ay, latestHubPose, robotPose, realHubPose);
      if (latestHubPose == null) {
        return null;
      }
    }
    return latestHubPose;
  }

  private Pose2d calculateNextHubPose(
      double vx,
      double vy,
      double ax,
      double ay,
      Pose2d latestHubPose,
      Pose2d robotPose,
      Pose2d realHubPose) {
    Double time = FuelManager.getTime(MustangMath.distance(latestHubPose, robotPose));
    if (time == null) {
      return null;
    }
    return new Pose2d(
        realHubPose.getX() - vx * time - ax * 0.5 * time * time,
        realHubPose.getY() - vy * time - ay * 0.5 * time * time,
        realHubPose.getRotation());
  }
}
