package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * STUDENT GUIDE: Controls the four-ball launch sequence in TeleOp and Auto.
 *
 * This is a NON-BLOCKING state machine: instead of sleeping for a long time,
 * update() checks timers each loop so the robot can keep doing other work.
 * The launcher uses encoder feedback and PIDF to maintain flywheel speed.
 *
 * TeleOp can request a calibrated AprilTag-based target velocity; autonomous
 * samples alliance AprilTags before each volley, falling back to the shared
 * TARGET_VELOCITY. This class controls PIDF
 * and ball feeding, not camera target selection.
 */
@Config
public class LauncherSubsystem {
    // PIDF is the motor controller's velocity feedback tuning:
    // P = respond to current speed error; I = accumulated error;
    // D = change in error; F = feedforward estimate of motor effort.
    // Saved Java defaults; Dashboard edits are temporary and may differ from testing.
    // @Config exposes them in FTC Dashboard while the OpMode runs.
    // Dashboard edits are temporary until we save new defaults in Java.
    // Changes are applied to hardware only when a coefficient changes.
    public static double LAUNCH_P = 100.0;
    public static double LAUNCH_I = 0.0;
    public static double LAUNCH_D = 0.05;
    public static double LAUNCH_F = 22.5; //was 24

    // Shared TeleOp and Autonomous fallback flywheel target, in encoder ticks/second.
    // Dashboard edits apply to both; save tested values here for future runs.
    public static double TARGET_VELOCITY = 868.0;

    // Remember the values last sent to the motor controller.
    // NaN (not-a-number) guarantees the first applyPIDF() writes all values.
    private double appliedP = Double.NaN;
    private double appliedI = Double.NaN;
    private double appliedD = Double.NaN;
    private double appliedF = Double.NaN;
    // Each state represents one stage of the four-ball feeding sequence.
    // IDLE: waiting; FEEDING: moving balls; KICKER_UP: activating kicker;
    // RESETTING: lowering kicker before returning to IDLE.
    public enum State { IDLE, FEEDING, KICKER_UP, RESETTING }

    private final Actuators actuator;
    private final Sensors sensor;
    private final IntakeSubsystem intake;
    private final ElapsedTime distanceTimer = new ElapsedTime();
    private final ElapsedTime kickerTimer = new ElapsedTime();

    // Timing values are in SECONDS. Tune cautiously on the actual robot.
    public double emptyDelay = 0.02; // TeleOp: 20 ms confirmation delay
    public double emptyDelayAutoOnly = 0.025; // Autonomous: 25 ms confirmation delay
    public double kickerUpDelay = 0.45; // 450 ms smooth hold up
    public double kickerResetDelay = 0.20; // 200 ms reset down
    private State state = State.IDLE;
    private boolean detectingEmpty = false;
    // Enabled by default to protect launch accuracy and prevent dry kicking.
    public boolean requireBallBeforeKicker = true;
    private boolean sawBallThisVolley = false;
    private double activeEmptyDelay = emptyDelay;
    private boolean completed = false;
    private double lastDistanceCm = Double.NaN;
    // Last flywheel velocity requested by autonomous, including AprilTag adjustments.
    private double commandedFlywheelVelocity = 0.0;

    public LauncherSubsystem(Actuators actuator, Sensors sensor, IntakeSubsystem intake) {
        this.actuator = actuator;
        this.sensor = sensor;
        this.intake = intake;
        applyPIDF();
    }

    /** Apply Dashboard edits without rewriting unchanged coefficients every loop. */
    public void applyPIDF() {
        if (LAUNCH_P != appliedP || LAUNCH_I != appliedI ||
                LAUNCH_D != appliedD || LAUNCH_F != appliedF) {
            actuator.launchMotor.setVelocityPIDFCoefficients(
                    LAUNCH_P, LAUNCH_I, LAUNCH_D, LAUNCH_F);
            appliedP = LAUNCH_P;
            appliedI = LAUNCH_I;
            appliedD = LAUNCH_D;
            appliedF = LAUNCH_F;
        }
    }

    /** Begin a feeding sequence; ignore duplicate starts while busy. */
    public void start() {
        startWithEmptyDelay(emptyDelay);
    }

    /** Autonomous uses the same feed sequence with a longer empty confirmation. */
    public void startAuto() {
        startWithEmptyDelay(emptyDelayAutoOnly);
    }

    private void startWithEmptyDelay(double delaySeconds) {
        if (isBusy()) return;
        activeEmptyDelay = Math.max(0, delaySeconds);
        completed = false;
        detectingEmpty = false;
        sawBallThisVolley = false;
        distanceTimer.reset();
        intake.feedLauncher();
        state = State.FEEDING;
    }

    /**
     * Call frequently from the OpMode loop. Also checks FTC Dashboard PIDF
     * edits when no ball-feeding sequence is active.
     */
    public void update() {
        applyPIDF();
        if (!isBusy()) return;

        // Continue commanding the feed motors until the sequence finishes.
        intake.feedLauncher();
        switch (state) {
            case FEEDING:
                // The distance sensor checks whether balls are still present.
                // Require a brief continuous 'empty' reading before kicking.
                lastDistanceCm = sensor.getDistance(DistanceUnit.CM);
                // A ball must first be observed when this optional guard is on.
                // Otherwise an empty reading at launch start can raise the kicker
                // before any collected ball reaches the sensor.
                if (Double.isFinite(lastDistanceCm) && lastDistanceCm <= 10.0) {
                    sawBallThisVolley = true;
                }
                if (Double.isFinite(lastDistanceCm) && lastDistanceCm > 10.0
                        && (!requireBallBeforeKicker || sawBallThisVolley)) {
                    if (!detectingEmpty) {
                        detectingEmpty = true;
                        distanceTimer.reset();
                    }
                    if (distanceTimer.seconds() >= activeEmptyDelay && isFlywheelReady()) {
                        actuator.kickerUp();
                        kickerTimer.reset();
                        state = State.KICKER_UP;
                    }
                } else {
                    detectingEmpty = false;
                    distanceTimer.reset();
                }
                break;
            case KICKER_UP:
                // Hold the kicker up for the configured interval.
                if (kickerTimer.seconds() >= kickerUpDelay) {
                    actuator.kickerDown();
                    kickerTimer.reset();
                    state = State.RESETTING;
                }
                break;
            case RESETTING:
                // Return the kicker to its starting position, then stop feed.
                if (kickerTimer.seconds() >= kickerResetDelay) {
                    intake.stopFeeding();
                    detectingEmpty = false;
                    completed = true;
                    state = State.IDLE;
                }
                break;
            default:
                break;
        }
    }

    /** Safely stop the feeding sequence (does not turn off the flywheel). */
    public void cancel() {
        intake.stopFeeding();
        actuator.kickerDown();
        detectingEmpty = false;
        completed = false;
        state = State.IDLE;
    }

    /** Encoder-measured velocity in ticks/second for Dashboard telemetry. */
    public double getActualFlywheelVelocity() { return actuator.getLaunchVelocity(); }
    /** Actual requested target, rather than the fixed fallback TARGET_VELOCITY. */
    public double getCommandedFlywheelVelocity() { return commandedFlywheelVelocity; }
    public boolean isBusy() { return state != State.IDLE; }
    public boolean isComplete() { return completed; }
    public State getState() { return state; }
    public double getLastDistanceCm() { return lastDistanceCm; }
    public boolean hasSeenBallThisVolley() { return sawBallThisVolley; }
    public boolean isDetectingEmpty() { return detectingEmpty; }
    public double getEmptyDuration() {
        return detectingEmpty ? distanceTimer.seconds() : 0.0;
    }
    /** Request a motor speed in encoder ticks/second using the current PIDF. */
    public void setFlywheelVelocity(double velocity) {
        applyPIDF();
        actuator.launchMotor(velocity);
        commandedFlywheelVelocity = velocity;
    }
    /** True when actual flywheel speed is within the hardware readiness band. */
    public boolean isFlywheelReady() {
        double target = commandedFlywheelVelocity > 0 ? commandedFlywheelVelocity : TARGET_VELOCITY;
        return actuator.isLaunchReady(target);
    }
}
