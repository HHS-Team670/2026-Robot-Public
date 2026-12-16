package frc.team670.libs.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.utils.MustangMath;
import java.util.ArrayList;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.common.hardware.VisionLEDMode;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class VisionCamera {

  public static final List<VisionCamera> allCameras = new ArrayList<>();

  private static ArrayList<Pose2d> estimatedPoses = new ArrayList<>();
  private static Pose2d estimatedPose = null;

  private final String name;
  public final Transform3d cameraOffset;
  private final PhotonCamera mCamera;

  private final AprilTagFieldLayout layout;

  public static final boolean manual = false;

  /**
   * Instantiates a camera used for photonvision
   *
   * @param name the name of the camera this must match whats in the photonvision dashboard
   * @param cameraOffset the cameras position relative to the center of the drivebase
   */
  public VisionCamera(String name, Transform3d cameraOffset, AprilTagFieldLayout layout) {
    mCamera = new PhotonCamera(name);
    mCamera.setLED(VisionLEDMode.kOff);
    mCamera.setFPSLimit(30);
    allCameras.add(this);
    this.layout = layout;
    this.name = name;
    this.cameraOffset = cameraOffset;
  }

  /**
   * @return the name of the camera
   */
  public String getName() {
    return name;
  }

  /**
   * @return if the camera is connected to the robot
   */
  public boolean isConnected() {
    return mCamera.isConnected();
  }

  private void estimateRobotPosesFromApriltags(
      Pose2d currentPose, ChassisSpeeds robotCentricSpeeds) {
    double targets = 0;

    // can only be called once per periodic loop
    List<PhotonPipelineResult> pipelineResults = mCamera.getAllUnreadResults();

    for (PhotonPipelineResult pipelineResult : pipelineResults) {
      for (PhotonTrackedTarget target : pipelineResult.getTargets()) {
        Translation2d trans = target.getBestCameraToTarget().getTranslation().toTranslation2d();

        if (target.poseAmbiguity < 0.2 && Math.hypot(trans.getX(), trans.getY()) < 5) {
          Pose2d pose =
              calculatePoseFromVisionTarget(
                  target,
                  currentPose,
                  pipelineResult.metadata.captureTimestampMicros,
                  robotCentricSpeeds);

          estimatedPoses.add(pose);
          targets++;
        }
      }
    }

    MustangNotifier.log("%s/SeenTargets".formatted(this.name), targets);
  }

  private Pose2d calculatePoseFromVisionTarget(
      PhotonTrackedTarget target,
      Pose2d currentPose,
      long captureTimeMicros,
      ChassisSpeeds robotCentricSpeeds) {
    Transform3d cameraToTarget = target.getBestCameraToTarget();

    Transform3d robotToCamera = cameraOffset;

    Transform3d robotToTarget = robotToCamera.plus(cameraToTarget);

    Pose3d fieldToTarget = layout.getTagPose(target.getFiducialId()).get();

    Pose3d fieldToRobot = fieldToTarget.transformBy(robotToTarget.inverse());

    double latencySeconds = MathSharedStore.getTimestamp() - captureTimeMicros / 1e6;

    double latencyX = robotCentricSpeeds.vxMetersPerSecond * latencySeconds;
    double latencyY = robotCentricSpeeds.vyMetersPerSecond * latencySeconds;
    double latencyRot = robotCentricSpeeds.omegaRadiansPerSecond * latencySeconds;

    Transform3d latencyTransform =
        new Transform3d(latencyX, latencyY, 0, new Rotation3d(new Rotation2d(latencyRot)));

    Pose3d fieldToRobotWithLatency = fieldToRobot.transformBy(latencyTransform);

    Pose2d pose = fieldToRobotWithLatency.toPose2d();

    return pose;
  }

  /**
   * Run this periodically to update the readings of each vision camera
   *
   * @param drivetrainPose the current drivetrain pose
   * @param robotCentricSpeeds the current robot-centric chassis speeds of the robot
   */
  public static void visionCameraPeriodic(Pose2d drivetrainPose, ChassisSpeeds robotCentricSpeeds) {
    estimatedPoses.clear();
    for (VisionCamera camera : VisionCamera.allCameras) {
      camera.estimateRobotPosesFromApriltags(drivetrainPose, robotCentricSpeeds);
    }
    if (!estimatedPoses.isEmpty()) {
      estimatedPose = MustangMath.getAveragePose(estimatedPoses);
    } else {
      estimatedPose = null;
    }
  }

  /**
   * @return the current estimated pose from solely vision, null if no vision readings
   */
  public static Pose2d getEstimatedPose() {
    return estimatedPose;
  }
}
