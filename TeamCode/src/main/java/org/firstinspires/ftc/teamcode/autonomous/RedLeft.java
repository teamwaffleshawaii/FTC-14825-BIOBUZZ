
package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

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
@Disabled
@Autonomous(name = "Red Left", group = "Auto")
public class RedLeft extends LinearOpMode {

    // References to shared Robot subsystems.
    Robot robot;
    Actuators actuator;
    Sensors sensor;
    IntakeSubsystem intakeSubsystem;
    LauncherSubsystem launcher;

    @Override
    public void runOpMode() throws InterruptedException {

        // Initialize robot hardware and subsystems.
        robot = new Robot(hardwareMap);

        actuator = robot.actuator;
        sensor = robot.sensor;
        intakeSubsystem = robot.intake;
        launcher = robot.launcher;

        // Starting pose.
        Pose2d startingPose = new Pose2d(
                -60, -11.5, Math.toRadians(0)
        );

        MecanumDrive drive = new MecanumDrive(
                hardwareMap,
                startingPose
        );

        // First shooting position.
        Action launchPositionRight =
                drive.actionBuilder(startingPose)
                        .strafeToLinearHeading(
                                new Vector2d(-47, -11.5),
                                Math.toRadians(0)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-47, -30),
                                Math.toRadians(20)
                        )
                        .build();

        // Collection path.
        Action flowerPosition =
                drive.actionBuilder(
                                new Pose2d(-47, -30, Math.toRadians(20))
                        )
                        .splineTo(
                                new Vector2d(-38, -33),
                                Math.toRadians(180)
                        )
                        .strafeTo(
                                new Vector2d(-58, -30)
                        )
                        .build();

        // Back out and re-enter the flower once before the normal return.
        Action flowerReapproach =
                drive.actionBuilder(
                                new Pose2d(-58, -30, Math.toRadians(180))
                        )
                        .strafeTo(new Vector2d(-52, -30))
                        .strafeTo(new Vector2d(-58, -30))
                        .build();

        // Move backward out of the collection area.
        Action moveBack =
                drive.actionBuilder(
                                new Pose2d(-58, -33, Math.toRadians(180))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-40, -33),
                                Math.toRadians(180)
                        )
                        .build();

        // Return to the second shooting position.
        Action movetolaunchPositionAgain =
                drive.actionBuilder(
                                new Pose2d(-40, -33, Math.toRadians(180))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-45, -12),
                                Math.toRadians(-1)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-45, -30),
                                Math.toRadians(20)
                        )
                        .build();

        // Normal parking path.
        Action park =
                drive.actionBuilder(
                                new Pose2d(-45, -30, Math.toRadians(20))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-50, -40),
                                Math.toRadians(90)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-45, -61),
                                Math.toRadians(90)
                        )
                        .build();

        // Deadline and no-tag parking: move forward, settle, then enter the park zone.
        Action moveForwardPark =
                drive.actionBuilder(startingPose)
                        .strafeToLinearHeading(
                                new Vector2d(-40, -10),
                                Math.toRadians(90)
                        )
                        .build();
        Action parkFromStart =
                drive.actionBuilder(new Pose2d(-40, -10, Math.toRadians(90)))
                        .strafeToLinearHeading(
                                new Vector2d(-40, -60),
                                Math.toRadians(90)
                        )
                        .build();
        Action deadlinePark = new SequentialAction(
                moveForwardPark,
                new SleepAction(1.2),
                parkFromStart
        );

        waitForStart();
        AutoMatchTimer.start(deadlinePark);

        try {

            if (opModeIsActive() && !isStopRequested()) {

                // ==========================================
                // WAIT UP TO 25 SECONDS FOR RED APRILTAG
                // ==========================================

                final double TAG_WAIT_SECONDS = 25.0;

                boolean aprilTagDetected = false;

                long tagWaitStartTime = System.nanoTime();

                while (opModeIsActive()
                        && !isStopRequested()
                        && !aprilTagDetected
                        && (System.nanoTime() - tagWaitStartTime)
                        / 1_000_000_000.0 < TAG_WAIT_SECONDS) {

                    // Check for a Red Alliance AprilTag.
                    aprilTagDetected =
                            sensor.seesAllianceAprilTag(true, 0.5);

                    idle();
                }

                // Stop immediately if STOP was pressed.
                if (!opModeIsActive() || isStopRequested()) {
                    return;
                }

                // ==========================================
                // NO TAG FOUND: SKIP NORMAL AUTO AND PARK
                // ==========================================

                if (!aprilTagDetected) {

                    telemetry.addLine("No AprilTag; parking");
                    telemetry.update();

                    // Stop flywheel and intake.
                    launcher.setFlywheelVelocity(0);
                    intakeSubsystem.stopIntake();
                    intakeSubsystem.stopFeeding();

                    if (opModeIsActive() && !isStopRequested()) {

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                deadlinePark
                        );
                    }

                } else {

                    // ==========================================
                    // APRILTAG FOUND: RUN NORMAL AUTONOMOUS
                    // ==========================================

                    // Wait one second before beginning.
                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            new SleepAction(1)
                    );

                    // Spin up while driving to the first launch position.
                    launcher.setFlywheelVelocity(
                            LauncherSubsystem.TARGET_VELOCITY
                    );

                    AutoLedAction.runBlocking(
                            actuator,
                            launcher,
                            new SequentialAction(
                                    launchPositionRight
                            )
                    );

                    // Launch preload balls.
                    if (opModeIsActive() && !isStopRequested()) {

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new AutoVisionLaunchAction(
                                        sensor,
                                        launcher,
                                        actuator,
                                        true
                                )
                        );

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new LauncherAction(launcher)
                        );
                    }

                    // Stop flywheel after first volley.
                    launcher.setFlywheelVelocity(0);

                    // Collect balls.
                    if (opModeIsActive() && !isStopRequested()) {

                        intakeSubsystem.rampDown();
                        intakeSubsystem.intake(1);

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new SequentialAction(
                                        flowerPosition,
                                        new SleepAction(0.35),
                                        flowerReapproach,
                                        new SleepAction(2),
                                        moveBack
                                )
                        );

                        // Raise ramp, stop intake, and reverse transfer.
                        intakeSubsystem.rampUp();
                        intakeSubsystem.stopIntake();
                        intakeSubsystem.startStepUpReversePulse();

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                (packet) -> {
                                    intakeSubsystem.update();
                                    return intakeSubsystem.isStepUpReverseActive();
                                }
                        );

                        intakeSubsystem.stopFeeding();
                    }

                    // Return to the second shooting position.
                    if (opModeIsActive() && !isStopRequested()) {

                        launcher.setFlywheelVelocity(
                                LauncherSubsystem.TARGET_VELOCITY
                        );

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                movetolaunchPositionAgain
                        );

                        // Allow flywheel to settle.
                        if (opModeIsActive() && !isStopRequested()) {

                            AutoLedAction.runBlocking(
                                    actuator,
                                    launcher,
                                    new SleepAction(1)
                            );
                        }

                        // Require a ball before raising the kicker.
                        launcher.requireBallBeforeKicker = true;

                        // Launch second volley.
                        if (opModeIsActive() && !isStopRequested()) {

                            AutoLedAction.runBlocking(
                                    actuator,
                                    launcher,
                                    new AutoVisionLaunchAction(
                                            sensor,
                                            launcher,
                                            actuator,
                                            true
                                    )
                            );

                            AutoLedAction.runBlocking(
                                    actuator,
                                    launcher,
                                    new LauncherAction(launcher)
                            );
                        }

                        launcher.setFlywheelVelocity(0);
                    }

                    // Normal parking path.
                    if (opModeIsActive() && !isStopRequested()) {

                        AutoLedAction.runBlocking(
                                actuator,
                                launcher,
                                new SequentialAction(park)
                        );
                    }
                }
            }

        } finally {

            // Cleanup whether autonomous finishes or STOP is pressed.
            launcher.setFlywheelVelocity(0);
            intakeSubsystem.rampUp();
            intakeSubsystem.stopIntake();
            intakeSubsystem.stopFeeding();

            robot.shutdown();

            sleep(2000);
        }
    }
}
