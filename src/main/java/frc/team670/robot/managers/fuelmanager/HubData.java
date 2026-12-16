package frc.team670.robot.managers.fuelmanager;

class HubData {
  double targetAngle;
  double distanceToHub;

  HubData(double targetAngle, double distanceToHub) {
    this.targetAngle = targetAngle;
    this.distanceToHub = distanceToHub;
  }

  public double getTargetAngle() {
    return targetAngle;
  }

  public double getDistanceToHub() {
    return distanceToHub;
  }
}
