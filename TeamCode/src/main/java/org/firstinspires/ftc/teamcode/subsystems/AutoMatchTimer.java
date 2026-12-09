package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Shared autonomous deadline that stops the active action and runs its registered park path. */
@Config
public final class AutoMatchTimer {
    public static double PARK_DEADLINE_SECONDS = 27.0;

    private static final ElapsedTime matchTimer = new ElapsedTime();
    private static Action parkAction;
    private static boolean active;
    private static boolean parked;

    private AutoMatchTimer() {}

    /** Start a new autonomous match timer and register its park route. */
    public static void start(Action action) {
        parkAction = action;
        active = true;
        parked = false;
        matchTimer.reset();
    }

    /** Run the registered park route once after the deadline. */
    public static boolean parkIfDue(LauncherSubsystem launcher) {
        if (!active || matchTimer.seconds() < PARK_DEADLINE_SECONDS) {
            return false;
        }

        if (!parked) {
            parked = true;
            launcher.cancel();
            launcher.setFlywheelVelocity(0);
            if (parkAction != null) {
                Actions.runBlocking(parkAction);
            }
        }
        return true;
    }
}
