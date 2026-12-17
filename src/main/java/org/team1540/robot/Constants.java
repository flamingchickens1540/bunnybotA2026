package org.team1540.robot;

import edu.wpi.first.wpilibj.DriverStation;

public final class Constants {
    private static final Mode SIM_MODE = Mode.REAL;
    public static final Mode CURRENT_MODE = Robot.isReal() ? Mode.REAL : SIM_MODE;

    private static final boolean TUNING_MODE = true;

    public static boolean isTuningMode() {
        return !DriverStation.isFMSAttached() && TUNING_MODE;
    }

    public enum Mode {
        REAL,
        SIM,
        REPLAY
    }

    public static final double LOOP_PERIOD_SECS = 0.02;
}
