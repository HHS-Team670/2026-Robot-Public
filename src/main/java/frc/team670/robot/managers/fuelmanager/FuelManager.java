package frc.team670.robot.managers.fuelmanager;

import static frc.team670.robot.managers.fuelmanager.FuelManagerConstants.feederToShooterTime;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.oi.XboxJoystickButtons;
import frc.team670.libs.subsystems.drive.swervedrive.SwerveDrive.DriveType;
import frc.team670.libs.utils.MustangMath;
import frc.team670.robot.OI;
import frc.team670.robot.constants.RobotConstants;
import frc.team670.robot.constants.VisionConstants;
import frc.team670.robot.constants.VisionConstants.AprilTagConstants;
import frc.team670.robot.subsystems.Deployer;
import frc.team670.robot.subsystems.Drivetrain;
import frc.team670.robot.subsystems.Feeder;
import frc.team670.robot.subsystems.GroundClaw;
import frc.team670.robot.subsystems.Indexer;
import frc.team670.robot.subsystems.Shooter;

public class FuelManager {

  public enum State {
    OFF(Indexer.Status.OFF, Feeder.Status.OFF, GroundClaw.Status.INTAKING, 0.0, "OFF"),
    SNAP_ROTATE_TO_HUB(
        Indexer.Status.OFF, Feeder.Status.OFF, GroundClaw.Status.INTAKING, null, "SNAP ROTATE"),
    SHOOTING(Indexer.Status.OFF, Feeder.Status.OFF, GroundClaw.Status.INTAKING, null, "SHOOT"),
    AUTOS_SHOOT_WHILE_MOVING(
        Indexer.Status.ON, Feeder.Status.ON, GroundClaw.Status.INTAKING, null, "AUTO SHOOT"),
    BACKUP_SHOOT_TOWER(
        Indexer.Status.OFF,
        Feeder.Status.OFF,
        GroundClaw.Status.INTAKING,
        FuelManagerConstants.towerShootRPS,
        "BACKUP TOWER"),
    BACKUP_SHOOT_TRENCH(
        Indexer.Status.OFF,
        Feeder.Status.OFF,
        GroundClaw.Status.INTAKING,
        FuelManagerConstants.trenchShootRPS,
        "BACKUP TRENCH"),
    PASS(Indexer.Status.OFF, Feeder.Status.OFF, GroundClaw.Status.INTAKING, null, "PASS");

    private Indexer.Status indexerStatus;
    private Feeder.Status feederStatus;
    private GroundClaw.Status groundClawStatus;
    private Double shooterVel;
    private String loggedName;

    private State(
        Indexer.Status indexerStatus,
        Feeder.Status feederStatus,
        GroundClaw.Status groundClawStatus,
        Double shooterVel,
        String loggedName) {
      this.indexerStatus = indexerStatus;
      this.feederStatus = feederStatus;
      this.groundClawStatus = groundClawStatus;
      this.shooterVel = shooterVel;
      this.loggedName = loggedName;
    }
  }

  private State state = State.OFF;

  private Debouncer snapRotateDebouncer = new Debouncer(0.1, DebounceType.kRising);
  private Debouncer mShootingDebouncer = new Debouncer(0.1, DebounceType.kRising);

  private final ShooterManager mShooterManager = ShooterManager.getInstance();

  private final Drivetrain mDrivetrain = Drivetrain.getInstance();
  private final Shooter mShooter = Shooter.getInstance();
  private final Indexer mIndexer = Indexer.getInstance();
  private final Feeder mFeeder = Feeder.getInstance();
  private final Deployer mDeployer = Deployer.getInstance();
  private final GroundClaw mGroundClaw = GroundClaw.getInstance();

  private boolean snapRotate = true;
  private double distanceOffset = Units.inchesToMeters(22);
  private double snapRotateOffset = 0;

  public boolean overridePark = false;

  private Timer deployerTimer = new Timer();

  private boolean overrideDeployerAgitate = false;

  private static FuelManager mInstance = null;

  public static synchronized FuelManager getInstance() {
    mInstance = mInstance == null ? new FuelManager() : mInstance;
    return mInstance;
  }

  private FuelManager() {
    deployerTimer.start();
  }

  public void managerPeriodic() {
    MustangNotifier.log("FuelManager/StateShortName", state.loggedName);
    MustangNotifier.log("FuelManager/RunsPark", !overridePark);
    MustangNotifier.log("FuelManager/DeployerAgitate", !overrideDeployerAgitate);

    SwerveDriveState driveState = mDrivetrain.getState();
    ChassisSpeeds robotCentricSpeeds = driveState.Speeds;
    double angularSpeed =
        Math.toRadians(mDrivetrain.getPigeon2().getAngularVelocityZDevice().getValueAsDouble());

    double joystickX =
        -XboxJoystickButtons.driverUtils.getLeftStickY()
            * RobotConstants.robot.getDrivetrainConstants().speedConfig.maxSpeedMetersPerSecond;
    double joystickY =
        -XboxJoystickButtons.driverUtils.getLeftStickX()
            * RobotConstants.robot.getDrivetrainConstants().speedConfig.maxSpeedMetersPerSecond;
    double joystickRot =
        -XboxJoystickButtons.driverUtils.getRightStickX()
            * RobotConstants.robot.getDrivetrainConstants()
                .speedConfig
                .maxAngularSpeedRadiansPerSecond;

    Pose2d robotPose = driveState.Pose;

    ChassisSpeeds fieldCentric =
        ChassisSpeeds.fromRobotRelativeSpeeds(robotCentricSpeeds, robotPose.getRotation());
    Translation2d fieldCentricSpeeds =
        new Translation2d(fieldCentric.vxMetersPerSecond, fieldCentric.vyMetersPerSecond);

    Translation2d robotCentricAccel = mDrivetrain.getAcceleration();
    Translation2d fieldCentricAccel = robotCentricAccel.rotateBy(robotPose.getRotation());

    Pose2d robotPoseAccelComp =
        new Pose2d(
            robotPose
                .getTranslation()
                .plus(
                    fieldCentricSpeeds
                        .times(feederToShooterTime)
                        .plus(
                            fieldCentricAccel
                                .times(0.5)
                                .times(feederToShooterTime * feederToShooterTime))),
            robotPose.getRotation());

    Pose2d HUB_POSE =
        OI.alliance == Alliance.Red ? VisionConstants.HUB_POSE_RED : VisionConstants.HUB_POSE_BLUE;

    Translation2d fuelVelocities =
        getFuelVelocities(
            robotCentricSpeeds.vxMetersPerSecond,
            robotCentricSpeeds.vyMetersPerSecond,
            angularSpeed,
            mDrivetrain.getPose().getRotation(),
            robotCentricAccel);

    if (state == State.SNAP_ROTATE_TO_HUB) {
      snapRotate(robotPose, HUB_POSE, joystickRot);
    } else if (state == State.SHOOTING) {
      shoot(robotPoseAccelComp, fuelVelocities, joystickX, joystickY, joystickRot);
    } else if (state == State.AUTOS_SHOOT_WHILE_MOVING) {
      manageAutoShootingWhileMoving(robotPoseAccelComp, fuelVelocities, joystickX, joystickY);
    } else if (state == State.PASS) {
      pass(robotPose, joystickX, joystickY);
    } else if (state == State.BACKUP_SHOOT_TOWER || state == State.BACKUP_SHOOT_TRENCH) {
      shootingSetup();
      if (!overrideDeployerAgitate) {
        deployerShake();
      }
      if (!overridePark) {
        managePark();
      }
    } else {
      mDrivetrain.autoRotVelocity = Double.NaN;
    }
  }

  private Translation2d getFuelVelocities(
      double xTrans,
      double yTrans,
      double angularSpeed,
      Rotation2d drivetrainRotation,
      Translation2d robotCentricAccel) {
    double xRot = 0;
    double yRot =
        xTrans < 0.25 && yTrans < 0.25
            ? FuelManagerConstants.CENTER_TO_FUEL_RADIUS_METERS * angularSpeed
            : 0;

    double xVelocity = xTrans + xRot + robotCentricAccel.getX() * feederToShooterTime;
    double yVelocity = yTrans + yRot + robotCentricAccel.getY() * feederToShooterTime;

    return MustangMath.robotCentricToFieldCentricDelta(
            new Transform2d(xVelocity, yVelocity, new Rotation2d()), drivetrainRotation)
        .getTranslation();
  }

  private void snapRotate(Pose2d robotPose, Pose2d targetPose, double joystickRot) {
    controlShooter(new Translation2d(), robotPose);
    mShootingDebouncer.calculate(
        Math.abs(mShooter.getMotorVelocity() - mShooter.getTargetVelocity()) < 2.5
            && mShooter.getTargetVelocity() > 1e-2);

    double targetAngle =
        Math.atan2(targetPose.getY() - robotPose.getY(), targetPose.getX() - robotPose.getX())
            + snapRotateOffset;

    double rotSpeed = mDrivetrain.snapToHeadingVelocity(targetAngle);
    mDrivetrain.setDesiredVelocities(0, 0, rotSpeed, DriveType.FIELD_CENTRIC);

    double deltaRad =
        MustangMath.normalizeAngleRad(
            targetAngle - mDrivetrain.getPose().getRotation().getRadians());

    boolean aligned = Math.abs(deltaRad) < Math.toRadians(1.8);
    if (snapRotateDebouncer.calculate(aligned)) {
      if (state == State.SNAP_ROTATE_TO_HUB) {
        setState(State.SHOOTING);
      }
    }
  }

  private void shoot(
      Pose2d robotPose,
      Translation2d fuelVelocities,
      double joystickX,
      double joystickY,
      double joystickRot) {
    double rotSpeed = 0;
    double min = 0.07 * mDrivetrain.getConstants().speedConfig.maxSpeedMetersPerSecond;
    boolean translating = Math.abs(joystickX) > min || Math.abs(joystickY) > min;
    HubData data = controlShooter(fuelVelocities, robotPose);

    if (mShootingDebouncer.calculate(
            Math.abs(mShooter.getMotorVelocity() - mShooter.getTargetVelocity()) < 2.5)
        && mShooter.getTargetVelocity() > 1e-2) {
      mIndexer.setStatus(Indexer.Status.ON);
      mFeeder.setStatus(Feeder.Status.ON);
      if (!overrideDeployerAgitate) {
        deployerShake();
      }
    }
    if (translating) {
      snapRotate = true;
    } else if (Math.abs(joystickRot) > 0.3) {
      // if this becomes false and we're still not translating, stick with what
      // the driver is inputting (0) until we begin translating
      snapRotate = false;
    }

    if (data != null) {
      double targetAngle = data.targetAngle + snapRotateOffset;
      if (Math.abs(robotPose.getRotation().getDegrees() - Math.toDegrees(data.targetAngle)) > 0.1
          && snapRotate) {
        rotSpeed = mDrivetrain.snapToHeadingVelocity(targetAngle);
      }
    }

    if (!snapRotate) {
      rotSpeed = joystickRot;
    }

    if (Math.abs(rotSpeed) < 1.5 && !translating && snapRotate) {
      if (!overridePark) {
        managePark();
      }
    } else {
      mDrivetrain.setDesiredVelocities(
          joystickX * 1, joystickY * 1, rotSpeed, DriveType.FIELD_CENTRIC);
    }
  }

  private void manageAutoShootingWhileMoving(
      Pose2d robotPose, Translation2d fuelVelocities, double joystickX, double joystickY) {
    double rotSpeed = 0;
    HubData data = controlShooter(fuelVelocities, robotPose);

    if (Math.abs(mShooter.getMotorVelocity() - mShooter.getTargetVelocity()) < 2.5) {
      mFeeder.setStatus(Feeder.Status.ON);
    }
    if (data != null) {
      if (Math.abs(robotPose.getRotation().getDegrees() - Math.toDegrees(data.targetAngle)) > 1.5) {
        rotSpeed = mDrivetrain.snapToHeadingVelocity(data.targetAngle);
      }
    }

    mDrivetrain.autoRotVelocity = rotSpeed;
  }

  private HubData controlShooter(Translation2d fuelVelocities, Pose2d robotPose) {
    HubData hubData = mShooterManager.getHubData(fuelVelocities, robotPose);

    if (hubData == null) {
      return null;
    }
    Double rps = getRPS(hubData.getDistanceToHub());

    if (rps != null && Math.abs(rps - mShooter.getTargetVelocity()) > 0.25) {
      mShooter.setTargetVelocity(rps);
    }

    return hubData;
  }

  private void pass(Pose2d robotPose, double joystickX, double joystickY) {
    double targetAngle = OI.alliance == Alliance.Red ? 0 : Math.PI;

    double rotSpeed = mDrivetrain.snapToHeadingVelocity(targetAngle);

    double deltaRad =
        MustangMath.normalizeAngleRad(
            targetAngle - mDrivetrain.getPose().getRotation().getRadians());

    mDrivetrain.setDesiredVelocities(
        joystickX * 0.5, joystickY * 0.5, rotSpeed, DriveType.FIELD_CENTRIC);

    Double rps = 0.0;

    if (robotPose.getY() < FuelManagerConstants.bottomYPassingHubMargin
        || robotPose.getY() > FuelManagerConstants.topYPassingHubMargin) {
      double distanceToEdge =
          (OI.alliance == Alliance.Red
                  ? AprilTagConstants.layout.getFieldLength() - robotPose.getX()
                  : robotPose.getX())
              - 1;
      rps = getRPS(distanceToEdge);
      rps =
          rps == null
              ? FuelManagerConstants.maxShooterRPS
              : Math.min(rps, FuelManagerConstants.maxShooterRPS);
      mShooter.setTargetVelocity(rps);

      if (Math.abs(deltaRad) < Math.toRadians(7.5)
          && Math.abs(mShooter.getMotorVelocity() - mShooter.getTargetVelocity()) < 2.5
          && mShooter.getTargetVelocity() > 1e-2) {
        mIndexer.setStatus(Indexer.Status.ON);
        mFeeder.setStatus(Feeder.Status.ON);
        if (!overrideDeployerAgitate) {
          deployerShake();
        }
      }
    } else {
      mShooter.setTargetVelocity(rps);
    }
  }

  private void managePark() {
    double operatorJoytickX = XboxJoystickButtons.operatorUtils.getLeftStickX();
    double operatorJoytickY = XboxJoystickButtons.operatorUtils.getLeftStickY();
    boolean operatorJoytick = Math.hypot(operatorJoytickX, operatorJoytickY) > 0.7;
    if (mShooter.getTargetVelocity() > 0 && operatorJoytick) {
      double parkAngle =
          Math.toDegrees(
              MustangMath.normalizeAngleRad(
                  Math.atan2(operatorJoytickY, operatorJoytickX) + Math.PI));
      mDrivetrain.park(parkAngle);
    } else {
      mDrivetrain.park();
    }
  }

  public void setState(State state) {
    this.state = state;

    mIndexer.setStatus(state.indexerStatus);
    mFeeder.setStatus(state.feederStatus);
    mGroundClaw.setStatus(state.groundClawStatus);

    if (state == State.OFF) {
      mDeployer.setStatus(Deployer.Status.DEPLOYED);
    }

    if (state.shooterVel != null) {
      mShooter.setTargetVelocity(state.shooterVel);
    }

    if (state == State.SHOOTING
        || state == State.BACKUP_SHOOT_TOWER
        || state == State.BACKUP_SHOOT_TRENCH
        || state == State.PASS) {
      deployerTimer.reset();
      deployerTimer.start();
    } else if (state == State.SNAP_ROTATE_TO_HUB) {
      mDrivetrain.resetSnapPID();
      snapRotate = true;
    } else if (state == State.OFF) {
      mDeployer.setStatus(Deployer.Status.DEPLOYED);
    }
  }

  public State getState() {
    return state;
  }

  public void addDistanceOffset(double offset) {
    this.distanceOffset += offset;
  }

  public void addSnapRotateOffset(double offset) {
    this.snapRotateOffset += offset;
  }

  public static Pose2d getLandingPose(double rps, Pose2d robotPose, Translation2d fuelVelocities) {
    Double shootingDistance = FuelManager.getDistance(rps);

    if (shootingDistance == null) {
      return null;
    }

    double robotAngle = robotPose.getRotation().getRadians();

    double xDistance = shootingDistance * Math.cos(robotAngle);
    double yDistance = shootingDistance * Math.sin(robotAngle);

    Double flightTime = FuelManager.getTime(shootingDistance);

    if (flightTime == null) {
      return null;
    }

    double extraXDist = fuelVelocities.getX() * flightTime;
    double extraYDist = fuelVelocities.getY() * flightTime;

    double landingX = robotPose.getX() + xDistance + extraXDist;
    double landingY = robotPose.getY() + yDistance + extraYDist;

    Pose2d landingPose = new Pose2d(landingX, landingY, new Rotation2d(0));

    return landingPose;
  }

  public static Double getRPS(double d) {
    return MustangMath.lerp(
        d + FuelManager.getInstance().distanceOffset,
        FuelManagerConstants.DISTANCES,
        FuelManagerConstants.RPSS);
  }

  public static Double getTime(double d) {
    return MustangMath.lerp(
        d + FuelManager.getInstance().distanceOffset,
        FuelManagerConstants.DISTANCES,
        FuelManagerConstants.TIMES);
  }

  public static Double getDistance(double RPS) {
    Double dist = MustangMath.lerp(RPS, FuelManagerConstants.RPSS, FuelManagerConstants.DISTANCES);

    if (dist == null) {
      return null;
    }
    return dist - FuelManager.getInstance().distanceOffset;
  }

  public void toggleParkOverride() {
    overridePark = !overridePark;
  }

  public void toggleDeployerAgitage() {
    overrideDeployerAgitate = !overrideDeployerAgitate;
    if (overrideDeployerAgitate) {
      mDeployer.setStatus(Deployer.Status.DEPLOYED);
    }
  }

  private void shootingSetup() {
    if (Math.abs(mShooter.getMotorVelocity() - mShooter.getTargetVelocity()) < 2.5
        && mShooter.getTargetVelocity() > 1e-2) {
      mFeeder.setStatus(Feeder.Status.ON);
      mIndexer.setStatus(Indexer.Status.ON);
    }
  }

  private void deployerShake() {
    if (deployerTimer.get() % 0.6 > 0.35) {
      mDeployer.setStatus(Deployer.Status.DEJAM_UP);
    } else {
      mDeployer.setStatus(Deployer.Status.DEJAM_DOWN);
    }
  }
}
