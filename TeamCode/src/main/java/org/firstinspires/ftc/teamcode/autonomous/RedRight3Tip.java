package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.odometry.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Actuators;
import org.firstinspires.ftc.teamcode.subsystems.AutoLedAction;
import org.firstinspires.ftc.teamcode.subsystems.AutoMatchTimer;
import org.firstinspires.ftc.teamcode.subsystems.AutoVisionLaunchAction;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherAction;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Sensors;

import java.util.Arrays;

@Autonomous(name = "Red Right 3 Tip", group = "Auto")
public class RedRight3Tip extends LinearOpMode {

    Robot robot;
    Actuators actuator;
    Sensors sensor;
    IntakeSubsystem intakeSubsystem;
    LauncherSubsystem launcher;
    ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {

        robot = new Robot(hardwareMap);

        actuator = robot.actuator;
        sensor = robot.sensor;
        intakeSubsystem = robot.intake;
        launcher = robot.launcher;

        // STARTING POSE (Red Right alliance side)
        Pose2d startPose = new Pose2d(
                60, -11.5, Math.toRadians(180)
        );

        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        // FIRST LAUNCH POSITION (Move forward to launch position)
        Action launchPositionRight =
                drive.actionBuilder(startPose)
                        .strafeToLinearHeading(
                                new Vector2d(55, -11.5),
                                Math.toRadians(180)
                        )
                        .build();

        // 1. GARDEN (GROUND PICKUP) - Starts from the initial launch position.
        Action pickupGroundPosition =
                drive.actionBuilder(
                                new Pose2d(55, -11.5, Math.toRadians(180))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(40, -51),
                                Math.toRadians(0)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(63, -54),
                                Math.toRadians(0)
                        )
                        .build();

        // 2. RETURN TO RED LAUNCH POSITION FROM GARDEN
        Action returnFromGardenToLaunch =
                drive.actionBuilder(
                                new Pose2d(63, -54, Math.toRadians(0))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(50, -54),
                                Math.toRadians(0)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(49, -35),
                                Math.toRadians(165)
                        )
                        .build();

        // 2. RED FLOWER PICKUP - Starts after the ground return.
        Action flowerPosition =
                drive.actionBuilder(
                                new Pose2d(49, -35, Math.toRadians(165))
                        )
                        .splineTo(
                                new Vector2d(28, -42),
                                Math.toRadians(270)
                        )
                        .strafeTo(new Vector2d(23, -58))
                        .build();

        // Back out and re-enter the flower once to improve collection reliability.
        Action flowerReapproach =
                drive.actionBuilder(
                                new Pose2d(23, -58, Math.toRadians(270))
                        )
                        .strafeTo(new Vector2d(23, -52))
                        .strafeTo(new Vector2d(23, -58))
                        .build();

        // 4. RETURN TO RED LAUNCH POSITION FROM FLOWER
        Action returnFromFlowerToLaunch =
                drive.actionBuilder(
                                new Pose2d(23, -58, Math.toRadians(270))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(49, -31),
                                Math.toRadians(155)
                        )
                        .build();

        // FAST PARK CONSTRAINTS
        VelConstraint fastVel = new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(95),
                new AngularVelConstraint(Math.PI * 1.5)
        ));

        AccelConstraint fastAccel =
                new ProfileAccelConstraint(-70, 75);

        // 5. RED SIDE PARK PATH (High speed crossing to park)
        Action parkRedSide =
                drive.actionBuilder(
                                new Pose2d(49, -31, Math.toRadians(155))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(20, -33),
                                Math.toRadians(0),
                                fastVel,
                                fastAccel
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-25, -45),
                                Math.toRadians(0),
                                fastVel,
                                fastAccel
                        )
                        .build();

        waitForStart();
        AutoMatchTimer.start(parkRedSide);
        matchTimer.reset();

        // Keep the flywheel at launch speed for the full autonomous period.
        launcher.setFlywheelVelocity(LauncherSubsystem.TARGET_VELOCITY);

        try {

            if (opModeIsActive() && !isStopRequested()) {

                // STEP 1: MOVE FORWARD TO INITIAL LAUNCH POSITION AND SHOOT PRELOAD
                launcher.setFlywheelVelocity(
                        LauncherSubsystem.TARGET_VELOCITY
                );

                AutoLedAction.runBlocking(
                        actuator,
                        launcher,
                        launchPositionRight
                );

                if (opModeIsActive() && !isStopRequested()) {

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            new AutoVisionLaunchAction(
                                    sensor, launcher, actuator, true
                            )
                    );

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            new LauncherAction(launcher)
                    );
                }



                // STEP 2: PICKUP FROM THE GROUND FIRST.
                if (opModeIsActive() && !isStopRequested()) {

                    intakeSubsystem.intake(1);

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            new SequentialAction(
                                    pickupGroundPosition,
                                    new SleepAction(1.2),
                                    returnFromGardenToLaunch
                            )
                    );

                    intakeSubsystem.stopIntake();

                    intakeSubsystem.startStepUpReversePulse();

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            packet -> {
                                intakeSubsystem.update();
                                return intakeSubsystem.isStepUpReverseActive();
                            }
                    );

                    intakeSubsystem.stopFeeding();
                    launcher.setFlywheelVelocity(
                            LauncherSubsystem.TARGET_VELOCITY
                    );
                }

                // STEP 3: WAIT FOR A TARGET LOCK, THEN LAUNCH GROUND BALLS
                if (opModeIsActive() && !isStopRequested()) {

                    // Spin up flywheel while checking for AprilTag
                    launcher.setFlywheelVelocity(
                            LauncherSubsystem.TARGET_VELOCITY
                    );

                    // Check for an alliance AprilTag before launching the ground balls
                    boolean tagDetected = sensor.seesAllianceAprilTag(true, 0.1);

                    while (!tagDetected && opModeIsActive() && !isStopRequested() && matchTimer.seconds() < 25.5) {
                        sleep(50);
                        tagDetected = sensor.seesAllianceAprilTag(true, 0.1);
                    }

                    // Once an AprilTag is detected, launch ground balls
                    if (tagDetected && opModeIsActive() && !isStopRequested()) {

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new AutoVisionLaunchAction(
                                        sensor, launcher, actuator, true
                                )
                        );

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new LauncherAction(launcher)
                        );
                    }

    
                }

                // STEP 4: PICKUP FROM THE FLOWER IF THERE IS TIME.
                boolean parkEarly = matchTimer.seconds() >= 26.0;

                if (!parkEarly && opModeIsActive() && !isStopRequested()) {

                    // PICKUP FROM THE RED FLOWER
                    intakeSubsystem.rampDown();
                    intakeSubsystem.intake(1);

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            new SequentialAction(
                                    flowerPosition,
                                    new SleepAction(0.35),
                                    flowerReapproach,
                                    new SleepAction(0.5),
                                    returnFromFlowerToLaunch
                            )
                    );

                    intakeSubsystem.rampUp();
                    intakeSubsystem.stopIntake();

                    intakeSubsystem.startStepUpReversePulse();

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            packet -> {
                                intakeSubsystem.update();
                                return intakeSubsystem.isStepUpReverseActive();
                            }
                    );

                    intakeSubsystem.stopFeeding();

                    // LAUNCH FLOWER BALLS
                    if (opModeIsActive() && !isStopRequested()) {

                        launcher.setFlywheelVelocity(
                                LauncherSubsystem.TARGET_VELOCITY
                        );

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new AutoVisionLaunchAction(
                                        sensor, launcher, actuator, true
                                )
                        );

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new LauncherAction(launcher)
                        );

        
                    }
                }

                // STEP 5: PARK ON RED SIDE (Runs regardless of early timer or flower completion)
                if (opModeIsActive() && !isStopRequested()) {

    

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            parkRedSide
                    );
                }
            }

        } finally {

            launcher.setFlywheelVelocity(0);

            intakeSubsystem.rampUp();

            robot.shutdown();

            sleep(1000);
        }
    }
}
