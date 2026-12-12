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
    // Set any unmeasured hive coordinates in Dashboard before selecting that hive.
    public static double RED_RIGHT_HIVE_X = Double.NaN;
    public static double RED_RIGHT_HIVE_Y = Double.NaN;
    public static double BLUE_LEFT_HIVE_X = Double.NaN;
    public static double BLUE_LEFT_HIVE_Y = Double.NaN;
    public static double BLUE_RIGHT_HIVE_X = Double.NaN;
    public static double BLUE_RIGHT_HIVE_Y = Double.NaN;
    private PinpointLocalizer aimLocalizer;
    protected boolean odometryAimEnabled = false;
    private boolean aimLeftWasPressed = false;
    private boolean aimRightWasPressed = false;
    private boolean aimRightHive = false;
    // Approximate distance from robot to hive when seen, in inches; tune in Dashboard.
    public static double VISION_HIVE_DISTANCE_INCHES = 48.0;
    private final double[] observedHiveX = {Double.NaN, Double.NaN};
    private final double[] observedHiveY = {Double.NaN, Double.NaN};
    // During a volley, keep tracking one hive instead of switching between both.
    public static double VOLLEY_TARGET_LOSS_HOLD_SECONDS = 0.25;
    private int volleyHiveFirstTag = -1;
    private double lastVolleyTurretTarget = Double.NaN;
    private final ElapsedTime volleyTargetLossTimer = new ElapsedTime();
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
    public static boolean MOVING_SHOT_COMPENSATION_ENABLED = false;
    public static double MOVING_SHOT_GAIN_TICKS_PER_MPS = 35.0;
    public static double MAX_MOVING_SHOT_ADJUSTMENT_TICKS = 75.0;
    // Field-tunable correction for slightly short or long shots at all distances.
    public static double SHOT_VELOCITY_TRIM_TICKS = 10.0;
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
                telemetry.addData("Robot Heading (deg)", "%.1f", drivetrain.getHeadingDegrees());
                intake();
                flowerRamp();
                updateDefenderToggle();
                // Read Limelight once per loop for both velocity and telemetry.
                currentAprilTagFrame = sensor.getFreshAprilTagResult();
                if (gamepad2.dpad_up && !aimLeftWasPressed) {
                    odometryAimEnabled = !(odometryAimEnabled && !aimRightHive);
                    aimRightHive = false;
                } else if (gamepad2.dpad_down && !aimRightWasPressed) {
                    odometryAimEnabled = !(odometryAimEnabled && aimRightHive);
                    aimRightHive = true;
                }
                aimLeftWasPressed = gamepad2.dpad_up;
                aimRightWasPressed = gamepad2.dpad_down;

                if (aimLocalizer != null) aimLocalizer.update();
                int driverSelectedFirstTag = isRedAlliance()
                        ? (aimRightHive ? 34 : 30)
                        : (aimRightHive ? 42 : 38);
                int activeFirstTag = volleyHiveFirstTag != -1
                        ? volleyHiveFirstTag : driverSelectedFirstTag;
                boolean activeRightHive = activeFirstTag == (isRedAlliance() ? 34 : 42);
                int hiveIndex = activeRightHive ? 1 : 0;
                double hiveX = isRedAlliance()
                        ? (activeRightHive ? RED_RIGHT_HIVE_X : RED_LEFT_HIVE_X)
                        : (activeRightHive ? BLUE_RIGHT_HIVE_X : BLUE_LEFT_HIVE_X);
                double hiveY = isRedAlliance()
                        ? (activeRightHive ? RED_RIGHT_HIVE_Y : RED_LEFT_HIVE_Y)
                        : (activeRightHive ? BLUE_RIGHT_HIVE_Y : BLUE_LEFT_HIVE_Y);

                Double selectedTx = TurretAimController.getAngleForTags(
                        currentAprilTagFrame, activeFirstTag, activeFirstTag + 3);
                double selectedCrossVelocity = selectedTx == null ? 0.0
                        : drivetrain.getTangentialVelocityMps(selectedTx);
                Double selectedVisionTarget = selectedTx == null ? null
                        : TurretAimController.calculateTurretServoPositionForTags(
                                currentAprilTagFrame, activeFirstTag, activeFirstTag + 3, selectedCrossVelocity);

                if (selectedVisionTarget != null) {
                    cacheObservedHivePosition(hiveIndex, selectedTx);
                    if (volleyHiveFirstTag != -1) {
                        lastVolleyTurretTarget = selectedVisionTarget;
                        volleyTargetLossTimer.reset();
                    }
                }
                boolean holdingLastVolleyAim = volleyHiveFirstTag != -1
                        && selectedVisionTarget == null
                        && Double.isFinite(lastVolleyTurretTarget)
                        && volleyTargetLossTimer.seconds()
                        <= Math.max(0.0, VOLLEY_TARGET_LOSS_HOLD_SECONDS);
                Double odometryTarget = calculateTurretTargetFromFieldPoint(
                        observedHiveX[hiveIndex], observedHiveY[hiveIndex]);
                if (odometryTarget == null) {
                    odometryTarget = calculateTurretTargetFromFieldPoint(hiveX, hiveY);
                }

                if (selectedVisionTarget != null && (odometryAimEnabled || volleyHiveFirstTag != -1)) {
                    actuator.turretServo.setPosition(selectedVisionTarget);
                } else if (holdingLastVolleyAim) {
                    actuator.turretServo.setPosition(lastVolleyTurretTarget);
                } else if ((odometryAimEnabled || volleyHiveFirstTag != -1) && odometryTarget != null) {
                    actuator.turretServo.setPosition(odometryTarget);
                    telemetry.addData("Odometry pose", "%.1f, %.1f, %.1f deg",
                            aimLocalizer.getPose().position.x, aimLocalizer.getPose().position.y,
                            Math.toDegrees(aimLocalizer.getPose().heading.toDouble()));
                } else if (!odometryAimEnabled) {
                    // Outside a volley, Limelight may use any valid tag from this alliance.
                    double angleDegrees = TurretAimController.getHorizontalAngleDegrees(
                            currentAprilTagFrame, isRedAlliance());
                    double tangentialVelMps = drivetrain.getTangentialVelocityMps(angleDegrees);
                    Double turretTarget = TurretAimController.calculateTurretServoPosition(
                            currentAprilTagFrame, isRedAlliance(), tangentialVelMps);
                    if (turretTarget != null) {
                        actuator.turretServo.setPosition(turretTarget);
                    }
                }
                String allianceName = isRedAlliance() ? "Red" : "Blue";
                telemetry.addData("Turret target", volleyHiveFirstTag == -1 ? "Free Limelight aim"
                        : activeRightHive ? allianceName + " right hive locked"
                        : allianceName + " left hive locked");
                telemetry.addData("Odometry aim", !odometryAimEnabled ? "OFF"
                        : aimLocalizer == null ? "No TeleOp pose"
                        : selectedVisionTarget != null ? allianceName + (activeRightHive ? " right: Limelight" : " left: Limelight")
                        : holdingLastVolleyAim ? "Holding last Limelight aim"
                        : odometryTarget != null ? allianceName + " hive: odometry"
                        : "No selected " + allianceName + " tag or hive coordinates");
                launch();

                // Driver 2 right bumper starts a volley; Y stops and resets it.
                boolean launchRequested = gamepad2.right_bumper;
                if (gamepad2.y) {
                    launcher.cancel(); // Stop all feeders, lower kicker, return to IDLE.
                    clearVolleyHiveLock();
                    launchBumperWasPressed = launchRequested;
                } else {
                    // Allow feeding once the measured flywheel speed exceeds 200 ticks/sec.
                    // Reuse the velocity already measured by launch(); no extra hardware read.
                    if (launchRequested && !launchBumperWasPressed && !launcher.isBusy()
                            && currentVelocity > 200.0) {
                        lockVolleyHive(driverSelectedFirstTag);
                        launcher.start();
                    }
                    launchBumperWasPressed = launchRequested;
                    launcher.update();
                    if (!launcher.isBusy()) {
                        clearVolleyHiveLock();
                    }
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

    /**
     * Cache the selected hive's field position whenever its camera target is valid.
     * This lets the turret keep tracking that same hive through a brief camera dropout.
     */
    private void cacheObservedHivePosition(int hiveIndex, double txDegrees) {
        if (aimLocalizer == null || !Double.isFinite(txDegrees)
                || !Double.isFinite(VISION_HIVE_DISTANCE_INCHES)
                || VISION_HIVE_DISTANCE_INCHES <= 0.0) {
            return;
        }
        Pose2d pose = aimLocalizer.getPose();
        double bearing = pose.heading.toDouble() - Math.toRadians(txDegrees);
        observedHiveX[hiveIndex] = pose.position.x
                + VISION_HIVE_DISTANCE_INCHES * Math.cos(bearing);
        observedHiveY[hiveIndex] = pose.position.y
                + VISION_HIVE_DISTANCE_INCHES * Math.sin(bearing);
    }

    /** Aim at a known field point while retaining the optional moving-shot lead. */
    private Double calculateTurretTargetFromFieldPoint(double targetX, double targetY) {
        if (aimLocalizer == null || !Double.isFinite(targetX) || !Double.isFinite(targetY)) {
            return null;
        }
        Pose2d pose = aimLocalizer.getPose();
        double bearing = Math.atan2(targetY - pose.position.y, targetX - pose.position.x);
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
        double min = Math.max(0.0, Math.min(1.0, TurretAimController.SERVO_MIN));
        double max = Math.max(min, Math.min(1.0, TurretAimController.SERVO_MAX));
        return Math.max(min, Math.min(max, target));
    }

    /** Pick one visible hive when a volley begins, then keep using only its tag group. */
    private void lockVolleyHive(int driverSelectedFirstTag) {
        int leftFirstTag = isRedAlliance() ? 30 : 38;
        int rightFirstTag = leftFirstTag + 4;
        if (odometryAimEnabled) {
            volleyHiveFirstTag = driverSelectedFirstTag;
        } else {
            Double leftTarget = getVisionTurretTargetForGroup(leftFirstTag);
            Double rightTarget = getVisionTurretTargetForGroup(rightFirstTag);
            double currentTurretPosition = actuator.turretServo.getPosition();
            if (leftTarget == null && rightTarget == null) {
                return;
            } else if (rightTarget == null || (leftTarget != null
                    && Math.abs(leftTarget - currentTurretPosition)
                    <= Math.abs(rightTarget - currentTurretPosition))) {
                volleyHiveFirstTag = leftFirstTag;
            } else {
                volleyHiveFirstTag = rightFirstTag;
            }
        }

        Double currentTarget = getVisionTurretTargetForGroup(volleyHiveFirstTag);
        if (currentTarget != null) {
            lastVolleyTurretTarget = currentTarget;
            volleyTargetLossTimer.reset();
        }
    }

    private Double getVisionTurretTargetForGroup(int firstTag) {
        Double tx = TurretAimController.getAngleForTags(
                currentAprilTagFrame, firstTag, firstTag + 3);
        if (tx == null) {
            return null;
        }
        return TurretAimController.calculateTurretServoPositionForTags(
                currentAprilTagFrame, firstTag, firstTag + 3,
                drivetrain.getTangentialVelocityMps(tx));
    }

    private void clearVolleyHiveLock() {
        volleyHiveFirstTag = -1;
        lastVolleyTurretTarget = Double.NaN;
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

        return Math.max(0.0, targetVelocity + filteredMovingShotAdjustment
                + SHOT_VELOCITY_TRIM_TICKS);
    }

    public void launch() {
        double targetVelocity = getLaunchTargetVelocity();
        if (gamepad2.y) {
            // STOP wins if X and Y are accidentally pressed together.
            flywheelEnabled = false;
            flywheelReadyRumbled = false;
        } else if (gamepad2.x) {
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

        telemetry.addData("Launcher", launcherReady ? "READY" : "SPINNING UP");
        telemetry.addData("Launcher Target", Math.round(targetVelocity));
        telemetry.addData("Launcher Actual", Math.round(currentVelocity));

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
        telemetry.addData("Kicker Distance (cm)",
                String.format(java.util.Locale.US, "%.1f", sensor.getDistance(DistanceUnit.CM)));
    }

    /** Let experimental child OpModes reuse the already-validated camera frame. */
    protected LLResult getTurretAprilTagFrame() { return currentAprilTagFrame; }

    /** Hook for alliance TeleOp modes that perform Limelight aiming. */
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
