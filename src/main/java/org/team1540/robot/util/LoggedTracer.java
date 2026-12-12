package org.team1540.robot.util;

import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.Logger;

public class LoggedTracer {
    private LoggedTracer() {}

    private static double startTime = -1.0;

    public static void reset() {
        startTime = Timer.getFPGATimestamp();
    }

    public static void record(String epochName) {
        double now = Timer.getFPGATimestamp();
        Logger.recordOutput("LoggedTracer/" + epochName, (now - startTime) * 1000.0);
        startTime = now;
    }
}
