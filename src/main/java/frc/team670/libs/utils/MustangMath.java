package frc.team670.libs.utils;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import java.util.List;

public class MustangMath {
  /**
   * Compares two double values with a default tolerance of 0.0001.
   *
   * @param double1 The first double
   * @param double2 The second double
   * @return A boolean representing whether they can be considered equal
   */
  public static boolean doublesEqual(double double1, double double2) {
    return doublesEqual(double1, double2, 0.0001);
  }

  /**
   * Compares two double values with a specified tolerance
   *
   * @param double1 The first double
   * @param double2 The second double
   * @param errorMargin The error allowed between the two doubles
   * @return A boolean representing whether they can be considered equal
   */
  public static boolean doublesEqual(double double1, double double2, double errorMargin) {
    return Math.abs(double1 - double2) <= errorMargin;
  }

  /**
   * The function calculates the number of rotations based on an input angle in degrees and a gear
   * ratio.
   *
   * @param theta The `theta` parameter represents the angle in degrees that you want to convert to
   *     rotations.
   * @param gearRatio The gear ratio represents the ratio of the number of teeth on the driven gear
   *     to the number of teeth on the driving gear in a gear system. It is used to determine how
   *     many times the output shaft rotates compared to the input shaft.
   * @return The method `getRotationsFromDegrees` returns the number of rotations based on the input
   *     angle `theta` in degrees and the gear ratio.
   */
  public static double getRotationsFromDegrees(double theta, double gearRatio) {
    return (theta / 360) * gearRatio;
  }

  /**
   * The function calculates the degrees of rotation based on the number of rotations and a gear
   * ratio.
   *
   * @param rotations Rotations typically refer to the number of complete revolutions made by a
   *     rotating object. It is a unit of angular measurement.
   * @param gearRatio The `gearRatio` parameter represents the ratio of the number of rotations of
   *     the input gear to the number of rotations of the output gear in a gear system. It is used
   *     to calculate the degrees of rotation based on the input rotations and the gear ratio.
   * @return The method is returning the number of degrees based on the input rotations and gear
   *     ratio.
   */
  public static double getDegreesFromRotations(double rotations, double gearRatio) {
    return (rotations * 360) / gearRatio;
  }

  /**
   * The function calculates the distance traveled in meters based on the number of rotations, gear
   * ratio, and circumference of the sprocket.
   *
   * @param rotations The `rotations` parameter represents the number of rotations made by a
   *     rotating object, such as a wheel or a sprocket.
   * @param gearRatio The gear ratio is a measure of the number of rotations the input shaft makes
   *     compared to the output shaft. It is typically represented as a decimal or fraction.
   * @param circumferenceSprocket The `circumferenceSprocket` parameter represents the circumference
   *     of the sprocket in meters. This value is used in the calculation to convert the number of
   *     rotations to meters traveled based on the gear ratio.
   * @return The method is returning the distance in meters traveled based on the number of
   *     rotations, gear ratio, and circumference of the sprocket provided as input parameters.
   */
  public static double getMetersFromRotations(
      double rotations, double gearRatio, double circumferenceSprocket) {
    return (rotations / gearRatio) * circumferenceSprocket;
  }

  /**
   * The function calculates the number of rotations based on the distance in meters, gear ratio,
   * and sprocket circumference.
   *
   * @param meters The `meters` parameter represents the distance traveled by a rotating object in
   *     meters.
   * @param gearRatio The gear ratio is a measure of the mechanical advantage provided by a gear
   *     system. It is calculated as the ratio of the number of teeth on the driven gear to the
   *     number of teeth on the driving gear.
   * @param circumferenceSprocket The circumferenceSprocket parameter refers to the circumference of
   *     the sprocket or gear that is being used in a mechanical system. It is the distance around
   *     the outer edge of the sprocket and is typically measured in meters. This parameter is used
   *     in the calculation to determine the number of rotations based
   * @return The method is returning the number of rotations based on the input parameters of
   *     meters, gear ratio, and circumference of the sprocket.
   */
  public static double getRotationsFromMeters(
      double meters, double gearRatio, double circumferenceSprocket) {
    return (meters / circumferenceSprocket) * gearRatio;
  }

  /**
   * Calculates the distance in meters between two Pose2d objects
   *
   * @param pose1 the first pose
   * @param pose2 the second pose
   * @return the distance between the two poses
   */
  public static double distance(Pose2d pose1, Pose2d pose2) {
    return pose1.getTranslation().getDistance(pose2.getTranslation());
  }

  /**
   * Checks if a value is in between a minimum and maximum allowed value
   *
   * @param val the value to check
   * @param min the minimum allowed value
   * @param max the maximum allowed value
   * @return A boolean indicating if the value is between the minimum and maximum allowed value
   */
  public static boolean between(double val, double min, double max) {
    return val < max && val > min;
  }

  /**
   * Normalizes an angle in radians to the range of -π to π
   *
   * @param angle the angle in radians to normalize
   * @return the normalized angle
   */
  public static double normalizeAngleRad(double angle) {
    double twoPi = 2.0 * Math.PI;

    angle = angle % twoPi;

    if (angle > Math.PI) {
      angle -= twoPi;
    } else if (angle < -Math.PI) {
      angle += twoPi;
    }

    return angle;
  }

  /**
   * Calculates the average pose from a list of poses
   *
   * @param poses a list of Pose2d objects
   * @return the average of the poses
   */
  public static Pose2d getAveragePose(List<Pose2d> poses) {
    if (poses.isEmpty()) {
      return null;
    }

    double sumX = 0;
    double sumY = 0;
    double sumCos = 0;
    double sumSin = 0;

    for (Pose2d p : poses) {
      sumX += p.getX();
      sumY += p.getY();
      double ang = p.getRotation().getRadians();
      sumCos += Math.cos(ang);
      sumSin += Math.sin(ang);
    }

    Pose2d robotPos =
        new Pose2d(
            sumX / poses.size(), sumY / poses.size(), new Rotation2d(Math.atan2(sumSin, sumCos)));
    return robotPos;
  }

  /**
   * Converts robot-centric distances to field-centric distances based on the drivetrain's rotation.
   *
   * @param robotCentricDistances distance in the robot-centric coordinate plane
   * @param drivetrainRotation the current drivetrain's rotation in the field-centric coordinate
   *     plane
   * @return the distances in the field-centric coordinate plane
   */
  public static Transform2d robotCentricToFieldCentricDelta(
      Transform2d robotCentricDistances, Rotation2d drivetrainRotation) {
    double xDist = robotCentricDistances.getX();
    double yDist = robotCentricDistances.getY();
    double cos = Math.cos(drivetrainRotation.getRadians());
    double sin = Math.sin(drivetrainRotation.getRadians());

    Transform2d distancesFromTargetFieldCentric =
        new Transform2d(
            xDist * cos - yDist * sin,
            xDist * sin + yDist * cos,
            robotCentricDistances.getRotation());

    return distancesFromTargetFieldCentric;
  }

  /**
   * Reflects a rotation across the y-axis of the field
   *
   * @param rot a Rotation2d to reflect
   * @return thew new reflected Rotation2d
   */
  public static Rotation2d reflectOverMidline(Rotation2d rot) {
    return new Rotation2d(-rot.getCos(), rot.getSin());
  }

  /**
   * Mirrors a given Pose2d object across the y-axis of the field
   *
   * @param pose the pose to mirror
   * @param layout the field layout
   * @return the mirrored pose
   */
  public static Pose2d mirrorOverMidline(Pose2d pose, AprilTagFieldLayout layout) {
    return new Pose2d(
        pose.getX(), layout.getFieldWidth() - pose.getY(), reflectOverMidline(pose.getRotation()));
  }

  /**
   * Clamps a value to be between a minimum and maximum value.
   *
   * @param val the value to clamp
   * @param min the minimum that the value cannot be less than
   * @param max the maximum that the value cannot be greater than
   * @return the clamped value.
   */
  public static double clamp(double val, double min, double max) {
    return Math.max(Math.min(val, max), min);
  }

  /**
   * Performs linear interpolation between the two closest points to estimate a corresponding
   * y-value of an x-value based on two arrays of x- and y- values. Does not extrapolate, returns
   * null if the x-value is out of range of the data provided.
   *
   * @pre must be sorted in ascending order
   * @pre length of xs and xy must be the same
   * @param x the x-value to interpolate
   * @param x an array of x-values in strictly increasing order
   * @param ys an array of y-values corresponding to xs
   * @return the interpolated y-value, null if x is out of range of xs
   */
  public static Double lerp(double x, double[] xs, double[] ys) {
    for (int i = 0; i < xs.length - 1; i++) {
      if (x >= xs[i] && x <= xs[i + 1]) {
        double x0 = xs[i];
        double x1 = xs[i + 1];
        double y0 = ys[i];
        double y1 = ys[i + 1];
        return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
      }
    }
    return null;
  }

  public static Pose2d addTransformToPose2d(Pose2d pose, Transform2d transform) {
    return new Pose2d(
        pose.getX() + transform.getX(),
        pose.getY() + transform.getY(),
        pose.getRotation().plus(transform.getRotation()));
  }
}
