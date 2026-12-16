package frc.team670.libs.subsystems.drive.swervedrive;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.ModuleRequest;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.team670.libs.logging.MustangNotifier;
import frc.team670.libs.oi.XboxJoystickButtons;
import frc.team670.libs.subsystems.DebugSubsystem;
import frc.team670.libs.utils.MustangMath;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.function.Supplier;

public abstract class SwerveDrive extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder>
    implements Subsystem, DebugSubsystem {

  private final SwerveDriveConfig swerveDriveConstants;

  protected PIDController autoXController;
  protected PIDController autoYController;
  protected PIDController autoRotController;

  public enum DriveType {
    FIELD_CENTRIC,
    ROBOT_CENTRIC,
  }

  private boolean useHeadings = false;
  private DriveType driveType = DriveType.FIELD_CENTRIC;
  private boolean parking = false;

  private double xVel = 0;
  private double yVel = 0;
  private double rot = 0;

  private double transVelLimit = 1;
  private double rotVelLimit = 1;

  private final double minEstimationDeviation = 0.05;
  private final SwerveDrivePoseEstimator poseEstimator;

  private final Matrix<N3, N1> stateDevs = VecBuilder.fill(0.03, 0.03, 0);
  private final Matrix<N3, N1> visionDevs = VecBuilder.fill(0.1, 0.1, 9999);

  private final Field2d field = new Field2d();
  private final double fieldLength;
  private final double fieldWidth;

  private final double HEADING_KS = 0.8;
  private final double HEADING_KP2 = 1.875;
  private final PIDController headingPID = new PIDController(2.1, 0, 1.35);

  private final int prevStatesSize = 5;
  private final ArrayBlockingQueue<SwerveDriveState> prevStates =
      new ArrayBlockingQueue<>(prevStatesSize);

  private final Supplier<Pose2d> visionPose;

  /**
   * Creates a new SwerveDrive
   *
   * @param swerveDriveConstants a configured SwerveDriveConstants
   * @param visionPose a supplier to get a vision based pose to feed into pose estimation, pass in
   *     null to never do pose estimation
   */
  protected SwerveDrive(
      SwerveDriveConfig swerveDriveConstants,
      Supplier<Pose2d> visionPose,
      double fieldLength,
      double fieldWidth) {
    super(
        TalonFX::new,
        TalonFX::new,
        CANcoder::new,
        swerveDriveConstants.DrivetrainConstants,
        swerveDriveConstants.FrontLeft,
        swerveDriveConstants.FrontRight,
        swerveDriveConstants.BackLeft,
        swerveDriveConstants.BackRight);
    poseEstimator =
        new SwerveDrivePoseEstimator(
            getKinematics(),
            getState().RawHeading,
            getState().ModulePositions,
            getState().Pose,
            stateDevs,
            visionDevs);

    this.autoXController = new PIDController(10, 0, 0);
    this.autoYController = new PIDController(10, 0, 0);
    this.autoRotController = new PIDController(7, 0, 0);
    this.autoRotController.enableContinuousInput(-Math.PI, Math.PI);

    this.swerveDriveConstants = swerveDriveConstants;
    this.visionPose = visionPose;
    this.fieldLength = fieldLength;
    this.fieldWidth = fieldWidth;
    headingPID.enableContinuousInput(-Math.PI, Math.PI);
  }

  /**
   * Gets the constants used to configure this SwerveDrivetrain
   *
   * @return this SwerveDrivetrain's constants
   */
  public SwerveDriveConfig getConstants() {
    return swerveDriveConstants;
  }

  /**
   * Gets the current pose of this SwerveDrive, which is influenced by vision-based pose estimation
   *
   * @return the current pose of this SwerveDrive
   */
  public Pose2d getPose() {
    return getState().Pose;
  }

  /**
   * Gets the current robot-centric acceleration of this SwerveDrive based on the previous five
   * states
   *
   * @return the current robot-centric acceleration
   */
  public Translation2d getAcceleration() {
    if (prevStates.size() < prevStatesSize) {
      return new Translation2d();
    }
    SwerveDriveState last = prevStates.peek();
    SwerveDriveState curr = getState();
    ChassisSpeeds accel = curr.Speeds.minus(last.Speeds).div(curr.Timestamp - last.Timestamp);
    return new Translation2d(accel.vxMetersPerSecond, accel.vyMetersPerSecond);
  }

  /**
   * Used by ChoreoCommand to drive the robot through an autonomous path
   *
   * @param <ST> the trajectory sample type used by the Choreo trajectory
   * @param pose the next pose to go to in the autonomous path
   * @param linearVelocity the desired linear velocity at that pose
   */
  public void driveAuto(Pose2d pose, ChassisSpeeds speeds) {
    Pose2d currentPose = getPose();
    double x = autoXController.calculate(currentPose.getX(), pose.getX());
    double y = autoYController.calculate(currentPose.getY(), pose.getY());
    double rot =
        autoRotController.calculate(
            currentPose.getRotation().getRadians(), pose.getRotation().getRadians());

    ChassisSpeeds adjustedSpeeds = speeds.plus(new ChassisSpeeds(x, y, rot));
    adjustedSpeeds =
        ChassisSpeeds.fromFieldRelativeSpeeds(adjustedSpeeds, currentPose.getRotation());

    setDesiredVelocities(adjustedSpeeds, DriveType.ROBOT_CENTRIC);
  }

  /**
   * Sets the desired velocities of this SwerveDrive
   *
   * @param x the target x velocity in meters per second
   * @param y the target y velocity in meters per second
   * @param rot the target rotational velocity in meters per second
   * @param driveType the drive type
   */
  public void setDesiredVelocities(double x, double y, double rot, DriveType driveType) {
    this.driveType = driveType;
    this.useHeadings = true;
    this.xVel = x;
    this.yVel = y;
    this.rot = rot;
  }

  /**
   * Sets the desired velocities of this SwerveDrive
   *
   * @param chassisSpeeds the target chassis speeds
   * @param driveType the drive type
   */
  public void setDesiredVelocities(ChassisSpeeds chassisSpeeds, DriveType driveType) {
    this.driveType = driveType;
    this.useHeadings = true;
    this.xVel = chassisSpeeds.vxMetersPerSecond;
    this.yVel = chassisSpeeds.vyMetersPerSecond;
    this.rot = chassisSpeeds.omegaRadiansPerSecond;
  }

  /**
   * Calculates the velocity this SwerveDrive must rotate at to smoothly reach a target angle using
   * PID
   *
   * <p>Must reset PID each time before starting to call periodically.
   *
   * @param targetAngle the field-centric target angle
   * @return the required rotational velocity of this SwerveDrive
   */
  public double snapToHeadingVelocity(double targetAngle) {
    double normalizedTargetAngle = MustangMath.normalizeAngleRad(targetAngle);
    double currentRobotBearing =
        MustangMath.normalizeAngleRad(getPose().getRotation().getRadians());

    double error = MathUtil.angleModulus(headingPID.getError());
    double kPSquare = Math.copySign(HEADING_KP2 * Math.pow(Math.toDegrees(error) / 2.35, 2), error);
    double output =
        Math.toRadians(kPSquare)
            + Math.copySign(HEADING_KS, error)
            + headingPID.calculate(currentRobotBearing, normalizedTargetAngle);
    double rotSpeed =
        MathUtil.clamp(
            output,
            -swerveDriveConstants.speedConfig.maxAngularSpeedRadiansPerSecond * rotVelLimit,
            swerveDriveConstants.speedConfig.maxAngularSpeedRadiansPerSecond * rotVelLimit);

    return rotSpeed;
  }

  /** Resets the PID controller for snapping to headings */
  public void resetSnapPID() {
    headingPID.reset();
  }

  /**
   * Temporarily modifies the max velocity of this SwerveDrive to a percent of the normal max
   * velocity. Must be called periodically.
   *
   * @param transVelLimit the limit for translational velocity. for example, 0.6 will not allow this
   *     SwerveDrive to travel at more than 60% of it's maximum configured translational velocity
   *     for the next periodic loop
   * @param rotVelLimit the limit for rotational velocity. for example, 0.6 will not allow this
   *     SwerveDrive to rotate at more than 60% of it's maximum configured rotational velocity for
   *     the next periodic loop
   */
  public void limitDrivetrainVelocities(double transVelLimit, double rotVelLimit) {
    this.transVelLimit = transVelLimit;
    this.rotVelLimit = rotVelLimit;
  }

  /** Resets the pose of this SwerveDrive */
  @Override
  public void resetPose(Pose2d pose) {
    super.resetPose(pose);
    poseEstimator.resetPose(pose);
  }

  /**
   * Commands this SwerveDrive to park (all wheels facing toward the center of the robot). Overrides
   * joystick inputs. Must be called periodically.
   */
  public void park() {
    final SwerveModule<TalonFX, TalonFX, CANcoder>[] modules = getModules();

    parking = true;
    setControl(swerveDriveConstants.idle);
    SwerveModule.ModuleRequest[] requests = {
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(45))),
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45))),
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45))),
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(45))),
    };

    int i = 0;
    for (SwerveModule<TalonFX, TalonFX, CANcoder> module : modules) {
      module.apply(requests[i]);
      i++;
    }
  }

  /**
   * Commands this SwerveDrive to park with all wheels facing a certain direction. Overrides
   * joystick inputs. Must be called periodically.
   *
   * @param angle angle in degrees to direct the wheels to, 0 is forward robot-centrically and the
   *     positive direction is counter-clockwise
   */
  public void park(double angle) {
    final SwerveModule<TalonFX, TalonFX, CANcoder>[] modules = getModules();

    parking = true;
    setControl(swerveDriveConstants.idle);
    SwerveModule.ModuleRequest[] requests = {
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(angle))),
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(angle))),
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(angle))),
      new ModuleRequest().withState(new SwerveModuleState(0, Rotation2d.fromDegrees(angle))),
    };

    int i = 0;
    for (SwerveModule<TalonFX, TalonFX, CANcoder> module : modules) {
      module.apply(requests[i]);
      i++;
    }
  }

  public void setNeutralMode(NeutralModeValue val) {
    for (SwerveModule<TalonFX, TalonFX, CANcoder> module : getModules()) {
      module.getDriveMotor().setNeutralMode(val);
    }
  }

  @Override
  public final void periodic() {
    MustangNotifier.setContext(this);

    SwerveDriveState state = getState();

    if (!prevStates.offer(state)) {
      prevStates.poll();
    } else {
      prevStates.offer(state);
    }

    Pose2d currRobotPose = state.Pose;

    // pose estimation
    poseEstimator.update(state.RawHeading, state.ModulePositions);

    Pose2d visionEstimate = visionPose == null ? null : visionPose.get();
    if (visionEstimate != null) {
      poseEstimator.addVisionMeasurement(visionPose.get(), MathSharedStore.getTimestamp());

      double deviation = MustangMath.distance(poseEstimator.getEstimatedPosition(), state.Pose);
      if (deviation > minEstimationDeviation) {
        super.resetPose(poseEstimator.getEstimatedPosition());
      }
    }

    // clamp the pose to within the field
    double clampedX = MathUtil.clamp(currRobotPose.getX(), 0, fieldLength);
    double clampedY = MathUtil.clamp(currRobotPose.getY(), 0, fieldWidth);
    Pose2d clampedPose = new Pose2d(clampedX, clampedY, currRobotPose.getRotation());
    if (!clampedPose.equals(currRobotPose)) {
      resetPose(clampedPose);
    }

    if (!parking) {
      // update the headings from joysticks if not yet configured
      if (!useHeadings) {
        driveType = DriveType.FIELD_CENTRIC;
        xVel =
            -XboxJoystickButtons.driverUtils.getLeftStickY()
                * swerveDriveConstants.speedConfig.maxSpeedMetersPerSecond;
        yVel =
            -XboxJoystickButtons.driverUtils.getLeftStickX()
                * swerveDriveConstants.speedConfig.maxSpeedMetersPerSecond;
        rot =
            -XboxJoystickButtons.driverUtils.getRightStickX()
                * swerveDriveConstants.speedConfig.maxAngularSpeedRadiansPerSecond;
      }

      // clamp the rotation
      rot =
          MathUtil.clamp(
              rot,
              -swerveDriveConstants.speedConfig.maxAngularSpeedRadiansPerSecond * rotVelLimit,
              swerveDriveConstants.speedConfig.maxAngularSpeedRadiansPerSecond * rotVelLimit);

      // clamp the translation
      double hypot = Math.hypot(xVel, yVel);
      if (hypot > swerveDriveConstants.speedConfig.maxSpeedMetersPerSecond * transVelLimit) {
        xVel =
            (xVel / hypot)
                * swerveDriveConstants.speedConfig.maxSpeedMetersPerSecond
                * transVelLimit;
        yVel =
            (yVel / hypot)
                * swerveDriveConstants.speedConfig.maxSpeedMetersPerSecond
                * transVelLimit;
      }

      // control the drivetrain
      if (driveType == DriveType.ROBOT_CENTRIC) {
        setControl(
            swerveDriveConstants
                .robotCentricDrive
                .withVelocityX(xVel)
                .withVelocityY(yVel)
                .withRotationalRate(rot));
      } else {
        setControl(
            swerveDriveConstants
                .fieldCentricDrive
                .withVelocityX(xVel)
                .withVelocityY(yVel)
                .withRotationalRate(rot));
      }
    }

    // reset
    useHeadings = false;
    transVelLimit = 1;
    rotVelLimit = 1;
    parking = false;

    // logs
    defaultLogs();
    debugSubsystem();

    MustangNotifier.clearContext();
  }

  private final void defaultLogs() {
    SwerveDriveState state = this.getState();

    Pose2d pose = state.Pose;
    ChassisSpeeds robotCentric = state.Speeds;
    MustangNotifier.log("CurrentPose2d", pose);
    for (int i = 0; i < 4; i++) {
      SwerveModule<TalonFX, TalonFX, CANcoder> module = getModule(i);
      TalonFX drive = module.getDriveMotor();
      MustangNotifier.log(
          "Modules/Module%s/Drive/StatorCurrent".formatted(i),
          drive.getStatorCurrent().getValueAsDouble());
    }

    field.setRobotPose(pose);
    SmartDashboard.putData(field);
  }
}
