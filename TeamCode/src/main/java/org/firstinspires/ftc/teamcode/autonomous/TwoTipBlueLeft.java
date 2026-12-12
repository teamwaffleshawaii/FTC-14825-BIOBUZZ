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

@Autonomous(name = "2 Tip Blue Left", group = "Auto")
public class TwoTipBlueLeft extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(hardwareMap);
        Actuators actuator = robot.actuator;
        Sensors sensor = robot.sensor;
        IntakeSubsystem intakeSubsystem = robot.intake;
        LauncherSubsystem launcher = robot.launcher;

        Pose2d startPose = new Pose2d(60, 11.5, Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        VelConstraint flowerEntryVel = drive.kinematics.new WheelVelConstraint(15);
        AccelConstraint flowerEntryAccel = new ProfileAccelConstraint(-20, 20);

        Action initialShootPosition = drive.actionBuilder(startPose)
                .strafeToLinearHeading(new Vector2d(44, 11.5), Math.toRadians(180))
                .build();

        Action flowerAlign = drive.actionBuilder(
                        new Pose2d(44, 11.5, Math.toRadians(180)))
                .strafeToLinearHeading(new Vector2d(53, 32), Math.toRadians(227))
                .strafeToLinearHeading(new Vector2d(38, 33), Math.toRadians(0))
                .build();

        Action enterFlower = drive.actionBuilder(
                        new Pose2d(38, 33, Math.toRadians(0)))
                .strafeToLinearHeading(new Vector2d(56, 35), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(50, 35), Math.toRadians(0))
                .strafeToLinearHeading(
                        new Vector2d(56, 35), Math.toRadians(0),
                        flowerEntryVel, flowerEntryAccel)
                .build();

        Action backOutOfFlower = drive.actionBuilder(
                        new Pose2d(54, 35, Math.toRadians(0)))
                .strafeToLinearHeading(new Vector2d(38, 33), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(46, 13), Math.toRadians(198))
                .build();

        Action corner = drive.actionBuilder(
                        new Pose2d(46, 13, Math.toRadians(198)))
                .strafeToLinearHeading(new Vector2d(57, 60), Math.toRadians(270))
                .build();

        Action park = drive.actionBuilder(
                        new Pose2d(57, 60, Math.toRadians(270)))
                .strafeToLinearHeading(new Vector2d(57, 58), Math.toRadians(270))
                .strafeToLinearHeading(new Vector2d(57, 50), Math.toRadians(270))
                .build();

        waitForStart();
        AutoMatchTimer.PARK_DEADLINE_SECONDS = 28.0;
        AutoMatchTimer.start(park);

        try {
            if (!opModeIsActive() || isStopRequested()) return;

            launcher.setFlywheelVelocity(LauncherSubsystem.TARGET_VELOCITY);
            AutoLedAction.runBlocking(actuator, launcher, initialShootPosition);
            AutoLedAction.runBlocking(actuator, launcher,
                    new AutoVisionLaunchAction(sensor, launcher, actuator, false));
            AutoLedAction.runBlocking(actuator, launcher, new LauncherAction(launcher));

            intakeSubsystem.rampDown();
            intakeSubsystem.intake(1);
            AutoLedAction.runBlocking(actuator, launcher, new SequentialAction(
                    flowerAlign, enterFlower, new SleepAction(3), backOutOfFlower));
            intakeSubsystem.rampUp();
            intakeSubsystem.stopIntake();
            intakeSubsystem.startStepUpReversePulse();
            AutoLedAction.runBlocking(actuator, launcher, packet -> {
                intakeSubsystem.update();
                return intakeSubsystem.isStepUpReverseActive();
            });
            intakeSubsystem.stopFeeding();

            if (opModeIsActive() && !isStopRequested()) {
                launcher.requireBallBeforeKicker = true;
                AutoLedAction.runBlocking(actuator, launcher,
                        new AutoVisionLaunchAction(sensor, launcher, actuator, false));
                AutoLedAction.runBlocking(actuator, launcher, new LauncherAction(launcher));
                launcher.setFlywheelVelocity(0);
            }

            if (opModeIsActive() && !isStopRequested()) {
                AutoLedAction.runBlocking(actuator, launcher, corner);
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
