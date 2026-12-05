package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.Arrays;

/**
 * TeleOp flywheel target from fresh alliance-specific AprilTags.
 * The four scoring areas reuse the same left-to-right tag-position calibration:
 * RED 30-33 / 34-37 and BLUE 38-41 / 42-45.
 * This assumes the camera mounting and tag geometry are equivalent at each area.
 * Never extrapolate outside the measured TY range.
 */
@Config
public class AprilTagVelocityController {
    public static boolean ENABLED = true;
    public static double SMOOTHING = 0.25; // 0..1, larger responds faster
    public static double LOST_TARGET_HOLD_SECONDS = 0.5;

    // Rows: tags 34, 35, 36, 37 (same positions in other tag groups).
    // Columns: TY measured at 880, 860, and 845 ticks/sec, respectively.
    // TY columns must remain ascending for piecewise interpolation.
    // Recalibrated after raising the Limelight mounting height.
    // TX is used for turret aiming elsewhere, not flywheel velocity.
    private static final double[][] TAG_POSITION_TY = {
            {-3.81, 0.53, 5.87}, // tag 34
            {-3.89, 0.53, 5.79}, // tag 35
            {-4.00, 0.52, 5.71}, // tag 36
            {-4.09, 0.50, 5.59}  // tag 37
    };
    // Highest speed represented by the TY interpolation table.
    public static final double MAX_LINEAR_INTERPOLATION_VELOCITY = 880.0;
    private static final double[] CALIBRATED_SPEEDS = {MAX_LINEAR_INTERPOLATION_VELOCITY, 868, 860, 880.0};

    private final boolean redAlliance;
    private final ElapsedTime sinceValid = new ElapsedTime();
    private double filteredVelocity = Double.NaN;
    private boolean hasValidMeasurement = false;
    private int calibratedTagsSeen = 0;

    public AprilTagVelocityController(boolean redAlliance) {
        this.redAlliance = redAlliance;
    }

    public boolean acceptsTag(int id) {
        return redAlliance ? (id >= 30 && id <= 37) : (id >= 38 && id <= 45);
    }

    /** Returns the smoothed target or baseline when no recent calibrated tag exists. */
    public double update(LLResult frame, double baseline, boolean freeze) {
        // Freeze the target during a volley so the flywheel does not chase
        // changing camera measurements while balls are entering it.
        if (freeze) return Double.isFinite(filteredVelocity) ? filteredVelocity : baseline;
        // Two scoring areas per alliance may both appear in one frame (up to 8 tags).
        double[] estimates = new double[8];
        int count = 0;
        if (frame != null) {
            for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
                int id = tag.getFiducialId();
                double ty = tag.getTargetYDegrees();
                if (acceptsTag(id) && Double.isFinite(ty) && count < estimates.length) {
                    // Each group of four IDs shares the same left-to-right calibration.
                    int tagPosition = (id - 30) % 4;
                    estimates[count++] = interpolate(TAG_POSITION_TY[tagPosition], ty);
                }
            }
        }
        calibratedTagsSeen = count;
        if (count > 0) {
            Arrays.sort(estimates, 0, count);
            double measured = count % 2 == 1 ? estimates[count / 2]
                    : (estimates[count / 2 - 1] + estimates[count / 2]) / 2.0;
            double alpha = Math.max(0, Math.min(1, SMOOTHING));
            filteredVelocity = Double.isFinite(filteredVelocity)
                    ? filteredVelocity + alpha * (measured - filteredVelocity) : measured;
            sinceValid.reset();
            hasValidMeasurement = true;
        } else if (!hasValidMeasurement ||
                sinceValid.seconds() > Math.max(0, LOST_TARGET_HOLD_SECONDS)) {
            // Do not keep using a stale distance indefinitely.
            filteredVelocity = baseline;
            hasValidMeasurement = false;
        }
        return filteredVelocity;
    }

    /** Piecewise linear TY interpolation, clamped to the measured endpoints. */
    private static double interpolate(double[] ty, double observed) {
        if (observed <= ty[0]) return CALIBRATED_SPEEDS[0];
        if (observed >= ty[2]) return CALIBRATED_SPEEDS[2];
        if (observed <= ty[1]) {
            double t = (observed - ty[0]) / (ty[1] - ty[0]);
            return CALIBRATED_SPEEDS[0] + t * (CALIBRATED_SPEEDS[1] - CALIBRATED_SPEEDS[0]);
        }
        double t = (observed - ty[1]) / (ty[2] - ty[1]);
        return CALIBRATED_SPEEDS[1] + t * (CALIBRATED_SPEEDS[2] - CALIBRATED_SPEEDS[1]);
    }

    public int getCalibratedTagsSeen() { return calibratedTagsSeen; }
    public boolean hasRecentCalibration() {
        return hasValidMeasurement &&
                sinceValid.seconds() <= Math.max(0, LOST_TARGET_HOLD_SECONDS);
    }
}
