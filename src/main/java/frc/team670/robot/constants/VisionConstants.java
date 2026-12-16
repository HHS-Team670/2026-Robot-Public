package frc.team670.robot.constants;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import frc.team670.libs.subsystems.vision.VisionCameraLayout;

public class VisionConstants {

  public static final double HUB_CENTER_OFFSET = Units.inchesToMeters(23.5);
  public static Pose2d HUB_POSE_BLUE =
      new Pose2d(
          AprilTagConstants.layout.getTagPose(AprilTagConstants.hubAprilTagIDBlue).get().getX()
              + HUB_CENTER_OFFSET,
          AprilTagConstants.layout.getTagPose(AprilTagConstants.hubAprilTagIDBlue).get().getY(),
          new Rotation2d());
  public static Pose2d HUB_POSE_RED =
      new Pose2d(
          AprilTagConstants.layout.getTagPose(AprilTagConstants.hubAprilTagIDRed).get().getX()
              - HUB_CENTER_OFFSET,
          AprilTagConstants.layout.getTagPose(AprilTagConstants.hubAprilTagIDRed).get().getY(),
          new Rotation2d());

  public class AprilTagConstants {

    public static int hubAprilTagIDRed = 10;
    public static int hubAprilTagIDBlue = 26;

    public static final AprilTagFieldLayout layout =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
  }

  public static VisionCameraLayout Appa2() {
    final VisionCameraLayout layout = new VisionCameraLayout();

    layout.addCamera(
        "ArducamFrontLeft",
        new Transform3d(
            Units.inchesToMeters(9.141),
            Units.inchesToMeters(13.219),
            Units.inchesToMeters(16.927),
            new Rotation3d(0, Math.toRadians(25), Math.toRadians(20))));
    layout.addCamera(
        "ArducamFrontRight",
        new Transform3d(
            Units.inchesToMeters(9.141),
            Units.inchesToMeters(-13.219),
            Units.inchesToMeters(16.927),
            new Rotation3d(0, Math.toRadians(25), Math.toRadians(-20))));
    layout.addCamera(
        "ArducamBackLeft",
        new Transform3d(
            Units.inchesToMeters(5.790),
            Units.inchesToMeters(13.286),
            Units.inchesToMeters(16.906),
            new Rotation3d(0, Math.toRadians(25), Math.toRadians(150))));
    layout.addCamera(
        "ArducamBackRight",
        new Transform3d(
            Units.inchesToMeters(5.790),
            Units.inchesToMeters(-13.286),
            Units.inchesToMeters(16.906),
            new Rotation3d(0, Math.toRadians(25), Math.toRadians(-150))));
    return layout;
  }

  public static VisionCameraLayout Appa1() {

    final VisionCameraLayout layout = new VisionCameraLayout();
    layout.addCamera(
        "ArducamFrontLeft",
        new Transform3d(
            Units.inchesToMeters(9.314),
            Units.inchesToMeters(8.6558),
            Units.inchesToMeters(29),
            new Rotation3d(0, Math.toRadians(12), Math.toRadians(22.5))));
    layout.addCamera(
        "ArducamFrontRight",
        new Transform3d(
            Units.inchesToMeters(9.314),
            Units.inchesToMeters(-8.6558),
            Units.inchesToMeters(29),
            new Rotation3d(0, Math.toRadians(12), Math.toRadians(-20))));
    layout.addCamera(
        "ArducamBackLeft",
        new Transform3d(
            Units.inchesToMeters(7.068),
            Units.inchesToMeters(9.458541),
            Units.inchesToMeters(19),
            new Rotation3d(0, Math.toRadians(8), Math.toRadians(160))));
    layout.addCamera(
        "ArducamBackRight",
        new Transform3d(
            Units.inchesToMeters(7.068),
            Units.inchesToMeters(-9.458541),
            Units.inchesToMeters(19),
            new Rotation3d(0, Math.toRadians(8), Math.toRadians(-160))));
    return layout;
  }
  ;
}
