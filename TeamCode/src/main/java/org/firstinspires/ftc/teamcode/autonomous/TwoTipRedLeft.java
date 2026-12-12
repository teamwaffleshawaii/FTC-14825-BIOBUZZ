package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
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
import org.opencv.core.Mat;

@Autonomous(name = "2 Tip Red Left", group = "Auto")
public class TwoTipRedLeft extends LinearOpMode {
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

        Pose2d startPose = new Pose2d(-60, -11.5, Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        // Limit only the final flower entry to 15 in/s for reliable collection.
        VelConstraint flowerEntryVel =
                drive.kinematics.new WheelVelConstraint(15);
        AccelConstraint flowerEntryAccel =
                new ProfileAccelConstraint(-20, 20);

        Action initialShootPosition =
                drive.actionBuilder(startPose)
                        .strafeToLinearHeading(
                                new Vector2d(-44, -11.5),
                                Math.toRadians(0)
                        )
                        .build();

        Action flowerAlign =
                drive.actionBuilder(
                                new Pose2d(-44, -11.5, Math.toRadians(0))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-53, -32),
                                Math.toRadians(47)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-38, -33),
                                Math.toRadians(180)
                        )
                        .build();

        Action enterFlower =
                drive.actionBuilder(
                                new Pose2d(-38, -33, Math.toRadians(180))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-56, -35),
                                Math.toRadians(180)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-50, -35),
                                Math.toRadians(180)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-56, -35),
                                Math.toRadians(180),
                                flowerEntryVel,
                                flowerEntryAccel
                        )
                        .build();

        Action backOutOfFlower =
                drive.actionBuilder(
                                new Pose2d(-54, -35, Math.toRadians(180))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-38, -33),
                                Math.toRadians(180)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-46, -11.5),
                                Math.toRadians(0)
                        )
                        .build();

        Action Corner =
                drive.actionBuilder(
                        new Pose2d(-46, -11.5, Math.toRadians(0))
                )
                        .strafeToLinearHeading(
                                new Vector2d(-57,-60), Math.toRadians(90)
                        )
                        .build();
        Action park =
                drive.actionBuilder(
                                new Pose2d(-57, -60, Math.toRadians(90))
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-20, -44),
                                Math.toRadians(90)
                        )
                        .strafeToLinearHeading(
                                new Vector2d(-20, -60),
                                Math.toRadians(90)
                        )
                        .build();

        waitForStart();

        // Start parking with two seconds left in the 30-second autonomous period.
        AutoMatchTimer.PARK_DEADLINE_SECONDS = 28.0;
        AutoMatchTimer.start(park);

        try {
            if (!opModeIsActive() || isStopRequested()) {
                return;
            }

            launcher.setFlywheelVelocity(LauncherSubsystem.TARGET_VELOCITY);

            // First shot: preload.
            AutoLedAction.runBlocking(actuator, launcher, initialShootPosition);
            AutoLedAction.runBlocking(
                    actuator,
                    launcher,
                    new AutoVisionLaunchAction(sensor, launcher, actuator, true)
            );
            AutoLedAction.runBlocking(actuator, launcher, new LauncherAction(launcher));

            // Lower the ramp before aligning to and entering the flower.
            intakeSubsystem.rampDown();
            intakeSubsystem.intake(1);
            AutoLedAction.runBlocking(
                    actuator,
                    launcher,
                    new SequentialAction(
                            flowerAlign,
                            enterFlower,
                            new SleepAction(3),
                            backOutOfFlower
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

            // Second shot: flower balls.
            if (opModeIsActive() && !isStopRequested()) {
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
                // Wait in the corner; AutoMatchTimer starts the registered park action at 28 s.
                AutoLedAction.runBlocking(actuator, launcher, Corner);
                AutoLedAction.runBlocking(actuator, launcher, new SleepAction(30));
            }
        } finally {
            launcher.setFlywheelVelocity(0);
            intakeSubsystem.rampUp();
            robot.shutdown();
            sleep(1000);
        }
    }
}
