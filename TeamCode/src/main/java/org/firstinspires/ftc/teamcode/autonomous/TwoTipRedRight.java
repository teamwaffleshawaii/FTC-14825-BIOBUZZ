package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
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

@Autonomous(name = "2 Tip Red Right", group = "Auto")
public class TwoTipRedRight extends LinearOpMode {
    private static final double PARTNER_WAIT_SECONDS = 7.0;

    private Robot robot;
    private Actuators actuator;
    private Sensors sensor;
    private IntakeSubsystem intakeSubsystem;
    private LauncherSubsystem launcher;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new Robot(hardwareMap);
        actuator = robot.actuator;
        sensor = robot.sensor;
        intakeSubsystem = robot.intake;
        launcher = robot.launcher;

        Pose2d startPose = new Pose2d(60, -11.5, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        Action initialLaunchPosition =
                drive.actionBuilder(startPose)
                        .strafeToLinearHeading(
                                new Vector2d(55, -11.5),
                                Math.toRadians(180)
                        )
                        .build();

        Action pickupGroundBalls =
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

        // Cross after the garden pickup and wait at the mapped partner-safe corner.
        Action driveToPartnerWait =
                drive.actionBuilder(
                                new Pose2d(63, -54, Math.toRadians(0))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(50, -30),
                                Math.toRadians(-47)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-65, -48),
                                Math.toRadians(47)
                        )
                        .build();

        Action driveToShootPosition =
                drive.actionBuilder(
                                new Pose2d(-65, -48, Math.toRadians(-47))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-62, -22),
                                Math.toRadians(44)
                        )
                        .build();

        // No flower pickup: shoot from the mapped position, then park.
        Action park =
                drive.actionBuilder(
                                new Pose2d(-62, -22, Math.toRadians(44))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-58, -50),
                                Math.toRadians(90)
                        )
                        .build();

        waitForStart();
        AutoMatchTimer.start(park);

        try {
            if (!opModeIsActive() || isStopRequested()) {
                return;
            }

            launcher.setFlywheelVelocity(LauncherSubsystem.TARGET_VELOCITY);

            // Shoot preload.
            AutoLedAction.runBlocking(actuator, launcher, initialLaunchPosition);
            AutoLedAction.runBlocking(
                    actuator,
                    launcher,
                    new AutoVisionLaunchAction(sensor, launcher, actuator, true)
            );
            AutoLedAction.runBlocking(actuator, launcher, new LauncherAction(launcher));

            // Collect only the ground balls, then cross to the mapped wait corner.
            intakeSubsystem.intake(1);
            AutoLedAction.runBlocking(
                    actuator,
                    launcher,
                    new SequentialAction(
                            pickupGroundBalls,
                            new SleepAction(1.2),
                            driveToPartnerWait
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

            // Wait at the mapped corner for alliance partners to clear.
            AutoLedAction.runBlocking(
                    actuator,
                    launcher,
                    new SleepAction(PARTNER_WAIT_SECONDS)
            );

            // Drive to the mapped shooting location, shoot, then park.
            if (opModeIsActive() && !isStopRequested()) {
                AutoLedAction.runBlocking(actuator, launcher, driveToShootPosition);
                launcher.requireBallBeforeKicker = true;
                AutoLedAction.runBlocking(
                        actuator,
                        launcher,
                        new AutoVisionLaunchAction(sensor, launcher, actuator, true)
                );
                AutoLedAction.runBlocking(actuator, launcher, new LauncherAction(launcher));
                launcher.setFlywheelVelocity(0);
            }

            if (opModeIsActive() && !isStopRequested()) {
                AutoLedAction.runBlocking(actuator, launcher, park);
            }
        } finally {
            launcher.setFlywheelVelocity(0);
            intakeSubsystem.rampUp();
            robot.shutdown();
            sleep(1000);
        }
    }
}
