package org.team1540.robot;

import edu.wpi.first.wpilibj.DriverStation;

/** Robot-wide settings that are not tied to one subsystem. */
public final class Constants {
    /** Mode to run in when not on a real robot. Set to {@link Mode#REPLAY} to replay a log file. */
    private static final Mode SIM_MODE = Mode.SIM;
    /** The mode this program is running in, chosen at startup. */
    public static final Mode CURRENT_MODE = Robot.isReal() ? Mode.REAL : SIM_MODE;

    /** Master switch for live tuning. Set to false before competition. */
    private static final boolean TUNING_MODE = true;

    /**
     * Whether tunable values can be changed from the dashboard and the CANBridge server runs. Always
     * false when connected to the FMS, so a match can never run with tuning on.
     */
    public static boolean isTuningMode() {
        return !DriverStation.isFMSAttached() && TUNING_MODE;
    }

    /** How the code is being run. Picks which AdvantageKit log receivers are set up. */
    public enum Mode {
        /** On a real robot. Logs to a file and to NetworkTables. */
        REAL,
        /** In the simulator. Logs to NetworkTables only. */
        SIM,
        /** Replaying a saved log through the code. Writes a new log with an "_sim" suffix. */
        REPLAY
    }

    /** Main robot loop period in seconds (50 Hz). */
    public static final double LOOP_PERIOD_SECS = 0.02;
}
