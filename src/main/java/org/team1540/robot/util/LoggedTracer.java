package org.team1540.robot.util;

import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.Logger;

/**
 * Measures how long each part of the loop takes. Call {@link #reset()} at the start of a section and
 * {@link #record(String)} at the end; times are logged under "LoggedTracer/" in milliseconds.
 */
public class LoggedTracer {
    private LoggedTracer() {}

    private static double startTime = -1.0;

    /** Starts timing from now. */
    public static void reset() {
        startTime = Timer.getFPGATimestamp();
    }

    /** Logs the time since the last reset or record, then starts timing again. */
    public static void record(String epochName) {
        double now = Timer.getFPGATimestamp();
        Logger.recordOutput("LoggedTracer/" + epochName, (now - startTime) * 1000.0);
        startTime = now;
    }
}
