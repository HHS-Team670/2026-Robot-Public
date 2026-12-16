# Autonomous Stage - Logical Flow Diagram

## Overview

The autonomous stage executes pre-programmed routines using Choreo trajectory following with coordinated subsystem control through the FuelManager.

## Initialization Flow

```
┌─────────────────────────────────────────────────────────────────┐
│                    AUTONOMOUS STAGE FLOW                         │
└─────────────────────────────────────────────────────────────────┘

Robot.autonomousInit()
    │
    ├──> RobotContainer.getAutonomousCommand()
    │       │
    │       └──> Autos.getSelected()
    │              │
    │              └──> autoChooser.getSelected().compileAuto()
    │                      │
    │                      └──> Returns SequentialCommandGroup
    │                             (ChoreoCommand paths + FuelManager commands)
    │
    ├──> CommandScheduler.schedule(autonomousCommand)
    │
    └──> RobotContainer.autonomousInit()

┌─────────────────────────────────────────────────────────────────┐
│              EVERY 20ms: Robot.robotPeriodic()                   │
└─────────────────────────────────────────────────────────────────┘
    │
    ├──> CommandScheduler.getInstance().run()
    │       │
    │       ├──> Poll button bindings (no-op in auto)
    │       ├──> Execute scheduled commands
    │       │      │
    │       │      └──> ChoreoCommand.execute()
    │       │             │
    │       │             ├──> trajectory.sampleAt(timer.get())
    │       │             ├──> modifyPose() for alliance flip
    │       │             └──> driveAutoConsumer.accept(pose, velocity)
    │       │                    │
    │       │                    └──> Drivetrain.driveAuto()
    │       │                           │
    │       │                           └──> holonomicAutoController.calculate()
    │       │                                  │
    │       │                                  └──> setControl(robotCentricDrive)
    │       │
    │       └──> Call subsystem.periodic() for all subsystems
    │              │
    │              ├──> Drivetrain.periodic()
    │              ├──> Shooter.periodic() -> manageMotorMovement()
    │              ├──> Feeder.periodic() -> manageMotorMovement()
    │              ├──> Indexer.periodic() -> manageMotorMovement()
    │              └──> [other subsystems...]
    │
    ├──> HealthChecker.periodic()
    │
    └──> RobotContainer.robotPeriodic()
            │
            └──> FuelManager.managerPeriodic()
                   │
                   ├──> Get drivetrain state & velocities
                   ├──> getFuelVelocities() [CREATES: Transform2d, Translation2d]
                   ├──> ShooterManager.getHubData() [CREATES: HubData, Pose2d]
                   ├──> State machine logic
                   │      │
                   │      ├──> SNAP_ROTATE_TO_HUB: snapRotateToHub()
                   │      ├──> SHOOTING_WHILE_STOPPED: shootingWhileStopped()
                   │      ├──> SHOOTING_WHILE_MOVING: shootingWhileMoving()
                   │      └──> PASSING: PassingManager.getMidRPS()
                   │
                   ├──> Update Shooter target RPS
                   ├──> Update Feeder target RPS
                   └──> Update Indexer mode
```

## TELEOP ##

```
┌─────────────────────────────────────────────────────────────────┐
│                    TELEOP STAGE FLOW                             │
└─────────────────────────────────────────────────────────────────┘

Robot.teleopInit()
    │
    ├──> Cancel autonomous command
    │
    └──> RobotContainer.teleopInit()

┌─────────────────────────────────────────────────────────────────┐
│              EVERY 20ms: Robot.robotPeriodic()                   │
└─────────────────────────────────────────────────────────────────┘
    │
    ├──> CommandScheduler.getInstance().run()
    │       │
    │       ├──> Poll button bindings from OI
    │       │      │
    │       │      ├──> XboxJoysticButtons.Driver_ButtonStart
    │       │      │      └──> drivetrain.seedFieldCentric()
    │       │      │
    │       │      ├──> XboxJoysticButtons.Driver_LeftTrigger
    │       │      │      └──> new SetFuelManagerState(OFF)
    │       │      │
    │       │      ├──> XboxJoysticButtons.Driver_RightBumper
    │       │      │      └──> new SnapRotateAndShoot()
    │       │      │
    │       │      ├──> XboxJoysticButtons.Driver_LeftBumper
    │       │      │      └──> new SetFuelManagerState(PASSING)
    │       │      │
    │       │      └──> XboxJoysticButtons.Driver_ButtonY
    │       │             └──> new SetFuelManagerState(SHOOTING_WHILE_MOVING)
    │       │
    │       ├──> Execute scheduled commands
    │       │
    │       └──> Call subsystem.periodic() for all subsystems
    │              │
    │              └──> Drivetrain.periodic()
    │                     │
    │                     ├──> Update pose estimation
    │                     │      │
    │                     │      └──> poseEstimator.update()
    │                     │             └──> poseEstimator.addVisionMeasurement()
    │                     │
    │                     ├──> Check if ChoreoCommand.isRunning (false in teleop)
    │                     ├──> Read joystick inputs
    │                     │      │
    │                     │      ├──> xVel = driverUtils.getLeftStickY()
    │                     │      ├──> yVel = driverUtils.getLeftStickX()
    │                     │      └──> rot = driverUtils.getRightStickX()
    │                     │
    │                     ├──> Apply velocity limits
    │                     │
    │                     └──> setControl(fieldCentricDrive or robotCentricDrive)
    │
    ├──> HealthChecker.periodic()
    │       │
    │       └──> Check health of all registered subsystems
    │
    └──> RobotContainer.robotPeriodic()
            │
            └──> FuelManager.managerPeriodic()
                   │
                   ├──> Get robot velocities (x, y, angular)
                   ├──> Calculate fuel velocities [CREATES: Transform2d]
                   ├──> Get hub data from ShooterManager [CREATES: HubData, Pose2d]
                   │
                   ├──> State machine execution:
                   │      │
                   │      ├──> OFF: No action
                   │      │
                   │      ├──> SNAP_ROTATE_TO_HUB:
                   │      │      ├──> Drivetrain.snapRotate(targetAngle)
                   │      │      ├──> Indexer.setMode(REVERSE)
                   │      │      └──> Check alignment -> transition to SHOOTING_WHILE_STOPPED
                   │      │
                   │      ├──> SHOOTING_WHILE_STOPPED:
                   │      │      ├──> Indexer.setMode(ON)
                   │      │      ├──> Read joystick inputs
                   │      │      └──> Limit drivetrain or park
                   │      │
                   │      ├──> SHOOTING_WHILE_MOVING:
                   │      │      ├──> Indexer.setMode(ON)
                   │      │      ├──> Limit drivetrain velocities
                   │      │      └──> Drivetrain.turnToHeadingWhileMoving()
                   │      │
                   │      ├──> PASSING:
                   │      │      ├──> PassingManager.getMidRPS()
                   │      │      └──> Indexer.setMode(ON or REVERSE)
                   │      │
                   │      └──> INTAKE_IN_DRIVE_DIRECTION:
                   │             ├──> Indexer.setMode(REVERSE)
                   │             └──> Drivetrain.turnToHeadingWhileMoving()
                   │
                   ├──> Update Shooter.setTargetRPS()
                   ├──> Update Feeder.setTargetRPS()
                   └──> Log state
```

## General UML of classes ##

```
┌─────────────────────────────────────────────────────────────────┐
│                      CLASS RELATIONSHIPS                         │
└─────────────────────────────────────────────────────────────────┘

                    ┌──────────────┐
                    │ LoggedRobot  │
                    │  (WPILib)    │
                    └──────┬───────┘
                           │
                           │ extends
                           │
                    ┌──────▼───────┐
                    │    Robot     │
                    │              │
                    │ - mRobotContainer │
                    │ - mAutonomousCommand │
                    └──────┬───────┘
                           │
                           │ contains
                           │
                    ┌──────▼──────────┐
                    │ RobotContainer  │
                    │                 │
                    │ + registerSubsytems() │
                    │ + getAutonomousCommand() │
                    └─────┬───┬───────┘
                          │   │
           ┌──────────────┘   └──────────────┐
           │                                  │
           │ initializes                      │ uses
           │                                  │
    ┌──────▼──────┐                    ┌─────▼─────┐
    │     OI      │                    │   Autos   │
    │             │                    │           │
    │ + driver    │                    │ + getSelected() │
    │ + operator  │                    │ + initialize() │
    │ + configureBindings() │          └─────┬─────┘
    └─────────────┘                          │
                                             │ creates
                                             │
                                    ┌────────▼────────┐
                                    │ ChoreoCommand   │
                                    │                 │
                                    │ - trajectory    │
                                    │ + execute()     │
                                    └─────────────────┘


┌─────────────────────────────────────────────────────────────────┐
│                    SUBSYSTEM HIERARCHY                           │
└─────────────────────────────────────────────────────────────────┘

    ┌──────────────────┐              ┌──────────────────┐
    │   Subsystem      │              │ HealthySubsytem  │
    │   (WPILib)       │              │  (interface)     │
    └────────┬─────────┘              └────────┬─────────┘
             │                                 │
             │                                 │
             │                    ┌────────────┴──────────┐
             │                    │                       │
    ┌────────▼────────────────────▼──────┐      ┌────────▼────────┐
    │      KrakenSubsytem                │      │  DebugSubsytem  │
    │      (abstract)                    │      │   (interface)   │
    │                                    │      └─────────────────┘
    │ - motors: List<TalonFX>            │
    │ - setpoints: List<Double>          │
    │ + periodic() [final]               │
    │ # manageMotorMovement() [abstract] │
    │ # subsystemPeriodic() [abstract]   │
    └────────┬───────────────────────────┘
             │
             │ extends
             │
    ┌────────┴──────────┬──────────┬──────────┐
    │                   │          │          │
┌───▼────┐      ┌───────▼──┐  ┌───▼────┐  ┌──▼──────┐
│Shooter │      │  Feeder  │  │Indexer │  │ Climb   │
│        │      │          │  │        │  │         │
│-targetRPS│    │-targetRPS│  │-status │  │         │
└────────┘      └──────────┘  └────────┘  └─────────┘


    ┌──────────────────┐
    │   Subsystem      │
    │   (WPILib)       │
    └────────┬─────────┘
             │
             │ implements
             │
    ┌────────▼─────────────────────────┐
    │      Drivetrain                  │
    │  extends SwerveDrivetrain        │
    │                                  │
    │ - holonomicAutoController        │
    │ - poseEstimator                  │
    │ - xVel, yVel, rot                │
    │ + driveAuto()                    │
    │ + snapRotate()                   │
    │ + turnToHeadingWhileMoving()     │
    │ + periodic()                     │
    └──────────────────────────────────┘


┌─────────────────────────────────────────────────────────────────┐
│                    MANAGER HIERARCHY                             │
└─────────────────────────────────────────────────────────────────┘

    ┌──────────────────┐
    │   FuelManager    │ (Singleton)
    │                  │
    │ - state: State   │
    │ - mDrivetrain    │
    │ - mShooter       │
    │ - mFeeder        │
    │ - mIndexer       │
    │ - mShooterManager│
    │                  │
    │ + managerPeriodic() │
    │ + setState()     │
    └────────┬─────────┘
             │
             │ uses
             │
    ┌────────▼──────────┐
    │ ShooterManager    │ (Singleton)
    │                   │
    │ + getHubData()    │
    │ - getLatestHubPose() │
    │ - calculateNextHubPose() │
    └───────────────────┘

    ┌───────────────────┐
    │ PassingManager    │ (Singleton)
    │                   │
    │ + getMidRPS()     │
    │ - getLandingPose()│
    └───────────────────┘
```
