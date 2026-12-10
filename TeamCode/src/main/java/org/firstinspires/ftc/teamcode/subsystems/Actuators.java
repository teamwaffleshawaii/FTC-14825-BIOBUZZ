package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * STUDENT GUIDE: Hardware access layer for motors and servos.
 * HardwareMap names MUST match the robot configuration exactly.
 * Higher-level subsystems decide WHEN and WHY to move each mechanism;
 * this class exposes the low-level hardware commands.
 */
public class Actuators {

    // Motors configured on this robot.
    public DcMotor leftFront;
    public DcMotor rightFront;
    public DcMotor leftBack;
    public DcMotor rightBack;
    public DcMotor intakeMotor;
    public DcMotorEx transferMotor;
    // DcMotorEx adds encoder velocity methods used by flywheel PIDF.
    public DcMotorEx launchMotor;

    public DcMotorEx defenderMotor;

    // Servos and continuous-rotation servos configured on this robot.
    public Servo kickerServo;
    public CRServo stepUpRight;
    public CRServo stepUpLeft;
    public Servo intakeServoLeft;
    public Servo intakeServoRight;
    public Servo turretServo;
    public Servo ledIndicator;
    public RevBlinkinLedDriver revLED;
    private RevBlinkinLedDriver.BlinkinPattern lastRevPattern;

    /** Called once from Robot before any mechanism is used. */
    public void init(HardwareMap hwMap) {
        // HardwareMap strings must exactly match the Driver Station configuration.
        leftFront = hwMap.get(DcMotor.class, "leftFront");
        rightFront = hwMap.get(DcMotor.class, "rightFront");
        leftBack = hwMap.get(DcMotor.class, "leftBack");
        rightBack = hwMap.get(DcMotor.class, "rightBack");
        intakeMotor = hwMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hwMap.get(DcMotorEx.class, "transferMotor");
        launchMotor = hwMap.get(DcMotorEx.class, "launchMotor");
        defenderMotor = hwMap.get(DcMotorEx.class, "defenderMotor");

        // Keep the encoder mode here; LauncherSubsystem and defenderSubsystem owns PIDF tuning.
        // Encoder feedback enables velocity control; LauncherSubsystem and defenderSubsystem set PIDF.
        // Configure power-based drivetrain mode once, not on every wheel command.
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        defenderMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Zero-power behavior for each motor. The selected values below are intentional;
    // BRAKE resists motion while FLOAT lets a mechanism coast.
        // BRAKE resists motion at zero power; FLOAT allows coasting.
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); 
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        defenderMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Calibrated motor directions; do not reverse these without physical testing.
        // Opposite sides of a drivetrain may need reversed directions
        // so a positive command moves the robot the intended way.
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE); 
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD); 
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        launchMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        defenderMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Servo hardware names must match the robot configuration.
        // Standard Servo uses a position (0.0-1.0); CRServo uses motor-like power.
        kickerServo = hwMap.get(Servo.class, "kickerServo");
        stepUpLeft = hwMap.get(CRServo.class, "stepUpLeft");
        stepUpRight = hwMap.get(CRServo.class, "stepUpRight");
        intakeServoRight = hwMap.get(Servo.class, "intakeServoRight");
        intakeServoLeft = hwMap.get(Servo.class, "intakeServoLeft");
        turretServo = hwMap.get(Servo.class, "turretServo");
        // Center the turret at initialization for TeleOp and all Robot-based autos.
        turretServo.setPosition(TurretAimController.SERVO_CENTER);
        ledIndicator = hwMap.get(Servo.class, "indicatorLED");
        revLED = hwMap.get(RevBlinkinLedDriver.class, "revLED");
        // Calibrated servo directions.
        stepUpLeft.setDirection(CRServo.Direction.REVERSE);
        stepUpRight.setDirection(CRServo.Direction.FORWARD);
        intakeServoRight.setDirection(Servo.Direction.FORWARD);
        intakeServoLeft.setDirection(Servo.Direction.REVERSE);
    }

    // Mirror the original indicator LED on the REV Blinkin without changing its timing.
    // Use built-in solid colors so no custom Blinkin configuration is required.
    private void setRevPattern(RevBlinkinLedDriver.BlinkinPattern pattern) {
        if (lastRevPattern != pattern) {
            revLED.setPattern(pattern);
            lastRevPattern = pattern;
        }
    }

    public void indicatorGreen() {
        ledIndicator.setPosition(0.50);
        setRevPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
    }

    public void indicatorRed() {
        ledIndicator.setPosition(0.28);
        setRevPattern(RevBlinkinLedDriver.BlinkinPattern.RED);
    }

    public void indicatorYellow() {
        ledIndicator.setPosition(0.388);
        setRevPattern(RevBlinkinLedDriver.BlinkinPattern.YELLOW);
    }

    public void indicatorOff() {
        ledIndicator.setPosition(0.0);
        setRevPattern(RevBlinkinLedDriver.BlinkinPattern.BLACK);
    }

    // Power-based wheel controls.
    // These four methods drive wheels with power rather than encoder velocity.
    // RUN_WITHOUT_ENCODER does not use built-in velocity PIDF.
    public void leftFront(double power) {
        leftFront.setPower(power);
    }
    public void rightFront(double power) {
        rightFront.setPower(power);
    }
    public void leftBack(double power) {
        leftBack.setPower(power);
    }
    public void rightBack(double power) {
        rightBack.setPower(power);
    }

    public void intakeMotor(double power) {
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setPower(power);
    }

    public void transferMotor(double power) {
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setPower(power);
    }

    /** Command flywheel speed in encoder ticks/second, not RPM. */
    public void launchMotor(double velocity) {
        launchMotor.setVelocity(velocity);
    }

    /** Read actual measured flywheel speed from the motor encoder. */
    public double getLaunchVelocity() {
        return launchMotor.getVelocity();
    }

    /** Ready means positive target and measured speed within 30 encoder ticks/s. */
    public boolean isLaunchReady(double targetVelocity) {
        final double tolerance = 25.0; // Encoder ticks per second, not RPM
        return targetVelocity > 0 &&
                Math.abs(getLaunchVelocity() - targetVelocity) <= tolerance;
    }

    // Continuous-rotation step-up controls.
    public void stepUpOn() {
        stepUpLeft.setPower(1);
        stepUpRight.setPower(1);
    }
    public void stepUpOff() {
        stepUpLeft.setPower(0);
        stepUpRight.setPower(0);
    }

    // Kicker positions are calibrated servo positions for this robot.
    public void kickerUp() {
        kickerServo.setPosition(0.03);
    }

    public void kickerDown() {
        kickerServo.setPosition(0.64);
    }

    // The left/right ramp servos move together to open or close the ramp.
    public void intakeRampDown() {
        intakeServoLeft.setPosition(0.6);
        intakeServoRight.setPosition(0.6);
    }

    public void intakeRampUp() {
        intakeServoLeft.setPosition(0.05);
        intakeServoRight.setPosition(0.05);
    }

}
