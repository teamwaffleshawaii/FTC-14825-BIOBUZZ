package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.roadrunner.Pose2d;
import org.firstinspires.ftc.teamcode.odometry.MecanumDrive;
import org.firstinspires.ftc.teamcode.odometry.PinpointLocalizer;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.subsystems.Actuators;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagVelocityController;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DefenderSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Sensors;
import org.firstinspires.ftc.teamcode.subsystems.TurretAimController;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * STUDENT GUIDE: Driver-controlled robot program (TeleOp).
 * Robot owns the shared hardware and subsystems; this class maps gamepad
 * inputs to commands and displays information on the Driver Station.
 * The while loop must run repeatedly so driving, timers and sensors update.
 */
@Config
@Disabled // Shared implementation; choose TeleOp RED or TeleOp BLUE.
public class TeleOperated extends LinearOpMode {

    // References to the SAME objects created by Robot; no extra hardware setup.
    // Starting field pose in inches and degrees; set to the robot's actual TeleOp placement.
    public static double TELEOP_START_X = 0.0;
    public static double TELEOP_START_Y = 0.0;
    public static double TELEOP_START_HEADING_DEGREES = 0.0;
    public static double RED_LEFT_HIVE_X = -15.0;
    public static double RED_LEFT_HIVE_Y = -45.0;
    // Set the measured right hive coordinates in Dashboard before selecting it.
    public static double RED_RIGHT_HIVE_X = Double.NaN;
    public static double RED_RIGHT_HIVE_Y = Double.NaN;
    private PinpointLocalizer aimLocalizer;
    protected boolean odometryAimEnabled = false;
    private boolean aimLeftWasPressed = false;
    private boolean aimRightWasPressed = false;
    private boolean aimRightHive = false;
    // Approximate distance from robot to hive when seen, in inches; tune in Dashboard.
    public static double VISION_HIVE_DISTANCE_INCHES = 48.0;
    private final double[] observedHiveX = {Double.NaN, Double.NaN};
    private final double[] observedHiveY = {Double.NaN, Double.NaN};
    Robot robot;
    Actuators actuator;
    Sensors sensor;
    IntakeSubsystem intakeSubsystem;
    DrivetrainSubsystem drivetrain;
    DefenderSubsystem defender;

    // Driver 1 bumper toggles; edge detection prevents repeated toggles while held.
    private boolean flowerRampDown = false;
    private boolean flowerBumperWasPressed = false;
    private boolean defenderExtended = false;
    private boolean defenderBumperWasPressed = false;

    // Shared baseline for TeleOp and Auto. Vision may adjust the flywheel
    // target in both modes; auto samples/locks before each feeding sequence.
    // Remember whether X started the flywheel so changes apply while spinning.
    boolean flywheelEnabled = false;
    // Rumble only once each time X starts the flywheel; Y rearms it.
    private boolean flywheelReadyRumbled = false;
    // Moving-shot compensation is Dashboard-tunable.
    public static boolean MOVING_SHOT_COMPENSATION_ENABLED = true;
    public static double MOVING_SHOT_GAIN_TICKS_PER_MPS = 35.0;
    public static double MAX_MOVING_SHOT_ADJUSTMENT_TICKS = 75.0;
    public static double MOVING_SHOT_SMOOTHING = 0.35;
    // Higher value releases a prior movement adjustment faster when stopping or reversing.
    public static double MOVING_SHOT_RELEASE_SMOOTHING = 0.85;
    private double filteredMovingShotAdjustment = 0.0;
    private double measuredTowardGoalVelocityMps = 0.0;

    // Actual encoder velocity (ticks/second), refreshed every loop.
    double currentVelocity = 0;
    // Readiness is based on the currently commanded target, not the baseline.
    boolean launcherReady = false;

    LauncherSubsystem launcher;
    private AprilTagVelocityController visionVelocity;
    private LLResult currentAprilTagFrame;

    /** Overridden by the RED and BLUE OpMode entry points. */
    protected boolean isRedAlliance() { return true; }

    // ElapsedTime measures real elapsed time without pausing the robot loop.
    // It is used to blink the indicator LED without sleep().
    private final ElapsedTime ledTimer = new ElapsedTime();
    private boolean launchBumperWasPressed = false;

    // FTC SDK calls runOpMode() when the driver selects and starts this OpMode.
    @Override
    public void runOpMode() {
        // Send the same telemetry to Driver Station and FTC Dashboard.
        // Dashboard can graph Target Velocity and Actual Velocity together
        // while students adjust launcher PIDF values live.
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );


        robot = new Robot(hardwareMap);
        actuator = robot.actuator;
        sensor = robot.sensor;
        intakeSubsystem = robot.intake;
        drivetrain = robot.drivetrain;
        defender = robot.defender;
        launcher = robot.launcher;
        visionVelocity = new AprilTagVelocityController(isRedAlliance());
        aimLocalizer = new PinpointLocalizer(hardwareMap, MecanumDrive.PARAMS.inPerTick,
                new Pose2d(TELEOP_START_X, TELEOP_START_Y,
                        Math.toRadians(TELEOP_START_HEADING_DEGREES)));

        // Always clean up after STOP, even if a loop operation throws.
        try {
        // Initialization happens BEFORE the match; wait until PLAY is pressed.
        waitForStart();

        if (opModeIsActive()) {
            // Main loop: read controls, update subsystems, then send telemetry.
            // Do not insert long sleeps here; they delay every robot control.
            while (opModeIsActive()) {
                drive();
                resetAngle();
                intake();
                flowerRamp();
                updateDefenderToggle();
                telemetry.addData("Defender Position", defender.getPosition());
                // Read Limelight once per loop for both velocity and telemetry.
                currentAprilTagFrame = sensor.getFreshAprilTagResult();
                // Aim the turret using the latest alliance AprilTags and cross-velocity lead.
                double angleDegrees = TurretAimController.getHorizontalAngleDegrees(
                        currentAprilTagFrame, isRedAlliance());
                double tangentialVelMps = drivetrain.getTangentialVelocityMps(angleDegrees);
                Double turretTarget = TurretAimController.calculateTurretServoPosition(
                        currentAprilTagFrame, isRedAlliance(), tangentialVelMps);
                if (gamepad2.dpad_up && !aimLeftWasPressed) {
                    odometryAimEnabled = !(odometryAimEnabled && !aimRightHive);
                    aimRightHive = false;
                } else if (gamepad2.dpad_down && !aimRightWasPressed) {
                    odometryAimEnabled = !(odometryAimEnabled && aimRightHive);
                    aimRightHive = true;
                }
                aimLeftWasPressed = gamepad2.dpad_up;
                aimRightWasPressed = gamepad2.dpad_down;
                double hiveX = aimRightHive ? RED_RIGHT_HIVE_X : RED_LEFT_HIVE_X;
                double hiveY = aimRightHive ? RED_RIGHT_HIVE_Y : RED_LEFT_HIVE_Y;
                if (aimLocalizer != null) aimLocalizer.update();
                // Red left hive uses tags 30–33; red right uses tags 34–37.
                int selectedFirstTag = aimRightHive ? 34 : 30;
                int hiveIndex = aimRightHive ? 1 : 0;
                Double selectedTx = isRedAlliance() ? TurretAimController.getAngleForTags(
                        currentAprilTagFrame, selectedFirstTag, selectedFirstTag + 3) : null;
                double selectedCrossVelocity = selectedTx == null ? 0.0
                        : drivetrain.getTangentialVelocityMps(selectedTx);
                Double selectedVisionTarget = selectedTx == null ? null
                        : TurretAimController.calculateTurretServoPositionForTags(
                                currentAprilTagFrame, selectedFirstTag, selectedFirstTag + 3, selectedCrossVelocity);
                if (odometryAimEnabled && selectedVisionTarget != null && selectedTx != null) {
                    Pose2d pose = aimLocalizer.getPose();
                    double bearing = pose.heading.toDouble() - Math.toRadians(selectedTx);
                    if (Double.isFinite(VISION_HIVE_DISTANCE_INCHES) && VISION_HIVE_DISTANCE_INCHES > 0) {
                        observedHiveX[hiveIndex] = pose.position.x + VISION_HIVE_DISTANCE_INCHES * Math.cos(bearing);
                        observedHiveY[hiveIndex] = pose.position.y + VISION_HIVE_DISTANCE_INCHES * Math.sin(bearing);
                    }
                    actuator.turretServo.setPosition(selectedVisionTarget);
                } else if (odometryAimEnabled && isRedAlliance()
                        && Double.isFinite(observedHiveX[hiveIndex]) && Double.isFinite(observedHiveY[hiveIndex])) {
                    Pose2d pose = aimLocalizer.getPose();
                    double bearing = Math.atan2(observedHiveY[hiveIndex] - pose.position.y,
                            observedHiveX[hiveIndex] - pose.position.x);
                    double relative = bearing - pose.heading.toDouble();
                    relative = Math.atan2(Math.sin(relative), Math.cos(relative));
                    double relativeDegrees = Math.toDegrees(relative);
                    double lead = 0.0;
                    if (TurretAimController.TURRET_MOVING_LEAD_ENABLED) {
                        double limit = Math.max(0.0, TurretAimController.MAX_TURRET_LEAD_DEGREES);
                        lead = drivetrain.getTangentialVelocityMps(-relativeDegrees)
                                * TurretAimController.TURRET_MOVING_LEAD_GAIN_DEG_PER_MPS;
                        lead = Math.max(-limit, Math.min(limit, lead));
                    }
                    double target = TurretAimController.SERVO_CENTER
                            + (relativeDegrees + lead) * TurretAimController.SERVO_PER_DEGREE;
                    double min = Math.max(0.0, Math.min(1.0, TurretAimController.SERVO_MIN));
                    double max = Math.max(min, Math.min(1.0, TurretAimController.SERVO_MAX));
                    actuator.turretServo.setPosition(Math.max(min, Math.min(max, target)));
                } else if (odometryAimEnabled && aimLocalizer != null && isRedAlliance()
                        && Double.isFinite(hiveX) && Double.isFinite(hiveY)) {
                    Pose2d pose = aimLocalizer.getPose();
                    double bearing = Math.atan2(hiveY - pose.position.y, hiveX - pose.position.x);
                    double relative = Math.atan2(Math.sin(bearing - pose.heading.toDouble()),
                            Math.cos(bearing - pose.heading.toDouble()));
                    double relativeDegrees = Math.toDegrees(relative);
                    double lead = 0.0;
                    if (TurretAimController.TURRET_MOVING_LEAD_ENABLED) {
                        double limit = Math.max(0.0, TurretAimController.MAX_TURRET_LEAD_DEGREES);
                        lead = drivetrain.getTangentialVelocityMps(-relativeDegrees)
                                * TurretAimController.TURRET_MOVING_LEAD_GAIN_DEG_PER_MPS;
                        lead = Math.max(-limit, Math.min(limit, lead));
                    }
                    double target = TurretAimController.SERVO_CENTER
                            + (relativeDegrees + lead) * TurretAimController.SERVO_PER_DEGREE;
                    double min = Math.max(0.0, TurretAimController.SERVO_MIN);
                    double max = Math.min(1.0, TurretAimController.SERVO_MAX);
                    actuator.turretServo.setPosition(Math.max(min, Math.min(max, target)));
                    telemetry.addData("Odometry pose", "%.1f, %.1f, %.1f deg", pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
                } else if (!odometryAimEnabled && turretTarget != null) {
                    actuator.turretServo.setPosition(turretTarget);
                }
                telemetry.addData("Odometry aim", !odometryAimEnabled ? "OFF"
                        : aimLocalizer == null ? "No TeleOp pose"
                        : !isRedAlliance() ? "Red coordinates only"
                        : selectedVisionTarget != null ? (aimRightHive ? "Red right: Limelight" : "Red left: Limelight")
                        : Double.isFinite(observedHiveX[hiveIndex]) ? "Estimated hive position (odometry)"
                        : !Double.isFinite(hiveX) || !Double.isFinite(hiveY) ? "No selected tag; set right hive coordinates"
                        : aimRightHive ? "Red right: odometry" : "Red left: odometry");
                launch();

                // Y is the operator's immediate launcher STOP / RESET command.
                // Give it priority over right bumper, including when both are held.
                // Require a NEW bumper press after Y before another volley starts.
                if (gamepad2.y) {
                    launcher.cancel(); // Stop all feeders, lower kicker, return to IDLE.
                    launchBumperWasPressed = gamepad2.right_bumper;
                } else {
                    // The feed is not gated on launcherReady; wait for green.
                    if (gamepad2.right_bumper && !launchBumperWasPressed
                            && !launcher.isBusy()) {
                        launcher.start();
                    }
                    launchBumperWasPressed = gamepad2.right_bumper;
                    launcher.update();
                }

                launcherTelemetry();
                limelightTelemetry();
                telemetry.update();
            }
        }
        } finally {
            robot.shutdown();
        }
    }

    /** Translate driver joystick/D-pad inputs into mecanum motor commands. */
    public void drive() {
        drivetrain.drive(
                gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                gamepad1.right_stick_x,
                gamepad1.dpad_right,
                gamepad1.dpad_left,
                gamepad1.dpad_up,
                gamepad1.dpad_down
        );
        telemetry.addData("Heading (Degrees)", drivetrain.getHeadingDegrees());
    }

    /** Re-zero the driver's field-centric heading when START is pressed. */
    public void resetAngle() {
        if (gamepad1.start) {
            drivetrain.resetHeading();
        }
    }

    /** Right bumper toggles the flower ramp; release before pressing again. */
    public void flowerRamp() {
        boolean pressed = gamepad1.right_bumper;
        if (pressed && !flowerBumperWasPressed) {
            flowerRampDown = !flowerRampDown;
        }
        flowerBumperWasPressed = pressed;
        if (flowerRampDown) {
            intakeSubsystem.rampDown();
        } else {
            intakeSubsystem.rampUp();
        }
    }

    /** Left bumper toggles the defender's PIDF-controlled target position. */
    private void updateDefenderToggle() {
        boolean pressed = gamepad1.left_bumper;
        if (pressed && !defenderBumperWasPressed) {
            defenderExtended = !defenderExtended;
        }
        defenderBumperWasPressed = pressed;
        defender.update(defenderExtended);
    }

    /** Map either driver's A/B buttons to the intake subsystem. */
    public void intake() {
        intakeSubsystem.updateManualIntake(
                gamepad1.a || gamepad2.a,
                gamepad1.b || gamepad2.b,
                launcher.isBusy()
        );
    }
    /**
     * Gamepad 2 X starts the flywheel; Y stops it and cancels feeding.
     * setVelocity() uses encoder ticks/second and the PIDF motor controller.
     * Only alliance-matching, calibrated tags can adjust the target.
     */
    /** Child tuning modes may select a manual target without changing global settings. */
    protected double getLaunchTargetVelocity() {
        double targetVelocity = LauncherSubsystem.TARGET_VELOCITY;
        if (AprilTagVelocityController.ENABLED) {
            targetVelocity = visionVelocity.update(currentAprilTagFrame,
                    targetVelocity, launcher.isBusy());
        }

        // Keep the existing calibrated AprilTag and off-axis compensation.
        // The fixed Limelight reports target direction relative to the chassis.
        double angleDegrees = TurretAimController.getHorizontalAngleDegrees(
                currentAprilTagFrame, isRedAlliance());
        if (Math.abs(angleDegrees) < 0.5 && actuator != null && actuator.turretServo != null) {
            // Fall back to turret servo position if no fresh AprilTag frame is actively yielding an angle
            double servoAngle = TurretAimController.getAngleFromServoPosition(actuator.turretServo.getPosition());
            if (Math.abs(servoAngle) > 0.5) {
                angleDegrees = servoAngle;
            }
        }
        targetVelocity = TurretAimController.compensateLaunchVelocity(
                targetVelocity, angleDegrees);

        // Always measure chassis velocity toward target using drivetrain encoders.
        measuredTowardGoalVelocityMps = drivetrain.getVelocityTowardTargetMps(angleDegrees);

        // Estimate chassis velocity along the goal line. Freeze this adjustment
        // throughout a volley so the target does not change between fed balls.
        if (!launcher.isBusy()) {
            double desiredAdjustment = 0.0;
            if (MOVING_SHOT_COMPENSATION_ENABLED) {
                double limit = Math.max(0, MAX_MOVING_SHOT_ADJUSTMENT_TICKS);
                desiredAdjustment = -measuredTowardGoalVelocityMps
                        * MOVING_SHOT_GAIN_TICKS_PER_MPS;
                desiredAdjustment = Math.max(-limit, Math.min(limit, desiredAdjustment));
            }

            // Keep changes smooth while accelerating, but remove stale compensation
            // quickly when the robot slows, stops, or reverses direction.
            boolean releasingAdjustment = Math.abs(desiredAdjustment) < Math.abs(filteredMovingShotAdjustment)
                    || desiredAdjustment * filteredMovingShotAdjustment < 0.0;
            double smoothing = releasingAdjustment
                    ? MOVING_SHOT_RELEASE_SMOOTHING : MOVING_SHOT_SMOOTHING;
            double alpha = Math.max(0.01, Math.min(1.0, smoothing));
            filteredMovingShotAdjustment += alpha
                    * (desiredAdjustment - filteredMovingShotAdjustment);
        }

        return targetVelocity + filteredMovingShotAdjustment;
    }

    public void launch() {
        double targetVelocity = getLaunchTargetVelocity();
        if (gamepad2.y) {
            // STOP wins if X and Y are accidentally pressed together.
            flywheelEnabled = false;
            flywheelReadyRumbled = false;
        } else if (gamepad1.x || gamepad2.x) {
            if (!flywheelEnabled) flywheelReadyRumbled = false;
            flywheelEnabled = true;
        }
        // Reissue the commanded speed while enabled so Dashboard changes
        // take effect immediately; Y still stops the motor as before.
        if (flywheelEnabled) {
            launcher.setFlywheelVelocity(targetVelocity);
        } else if (gamepad2.y) {
            launcher.setFlywheelVelocity(0);
        }

        //Update actual velocity every loop
        currentVelocity = actuator.getLaunchVelocity();
        //Check whether launcher is ready
        launcherReady = actuator.isLaunchReady(targetVelocity);

        // A short one-time signal when the flywheel first reaches target speed.
        if (flywheelEnabled && launcherReady && !flywheelReadyRumbled) {
            gamepad2.rumble(600);
            flywheelReadyRumbled = true;
        }

        //Display launcher telemetry
        double angleDeg = TurretAimController.getHorizontalAngleDegrees(
                currentAprilTagFrame, isRedAlliance());
        double tangentialVelForTel = drivetrain.getTangentialVelocityMps(angleDeg);
        telemetry.addData("Moving Shot Toward Goal (m/s)",
                String.format(java.util.Locale.US, "%.2f", measuredTowardGoalVelocityMps));
        telemetry.addData("Moving Shot Cross Goal (m/s)",
                String.format(java.util.Locale.US, "%.2f", tangentialVelForTel));
        telemetry.addData("Moving Shot Velocity Adjustment",
                String.format(java.util.Locale.US, "%.1f ticks/s", filteredMovingShotAdjustment));
        telemetry.addData("Launcher Target Velocity", targetVelocity);
        telemetry.addData("Launcher Actual Velocity", currentVelocity);
        telemetry.addData("Vision Velocity", AprilTagVelocityController.ENABLED
                && visionVelocity.hasRecentCalibration() ? "Calibrated" : "Baseline / hold");

        // Ready means measured speed is within the tolerance in Actuators.
        // LED position numbers are device-specific PWM commands, not brightness.
        if (launcherReady) {
            // Flash green: 300ms ON, 150ms OFF
            if ((ledTimer.milliseconds() % 300) < 150) {
                actuator.indicatorGreen(); // Green on both LEDs
            } else {
                actuator.indicatorOff(); // OFF on both LEDs
            }
        } else {
            actuator.indicatorRed(); // Solid red on both LEDs
        }
    }
    /** Display the current state of the non-blocking four-ball sequence. */
    public void launcherTelemetry() {
        // Read the sensor every TeleOp loop, even when the launcher is idle.
        // This is telemetry-only; the launcher state machine still controls the kicker.
        telemetry.addData("kickerDistance", sensor.getDistance(DistanceUnit.CM));
        telemetry.addData("Launcher State", launcher.getState());
        telemetry.addData("Kicker Flywheel Ready", launcher.isFlywheelReady());
        telemetry.addData("Kicker Commanded Velocity", launcher.getCommandedFlywheelVelocity());
        telemetry.addData("Ball Detected This Volley", launcher.hasSeenBallThisVolley());
        telemetry.addData("Empty Detected", launcher.isDetectingEmpty());
        telemetry.addData("Empty Duration (s)", launcher.getEmptyDuration());
    }

    /** Let experimental child OpModes reuse the already-validated camera frame. */
    protected LLResult getTurretAprilTagFrame() { return currentAprilTagFrame; }

    /** One compact telemetry line for all fresh alliance AprilTags. */
    public void limelightTelemetry() {
        LLResult result = currentAprilTagFrame;
        int tagCount = 0;
        if (result != null) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                if (!visionVelocity.acceptsTag(tag.getFiducialId())) continue;
                telemetry.addData("AprilTag " + tag.getFiducialId(),
                        String.format(java.util.Locale.US,
                                "TX %.2f  TY %.2f",
                                tag.getTargetXDegrees(),
                                tag.getTargetYDegrees()));
                tagCount++;
            }
        }
        if (tagCount == 0) {
            telemetry.addLine("No fresh alliance AprilTag");
        }
    }
}
