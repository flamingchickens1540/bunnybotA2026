package org.team1540.robot.util;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.team1540.robot.Constants;

// NOTE this file is available at:
// https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/main/src/main/java/org/littletonrobotics/frc2025/util/LoggedTunableNumber.java

/**
 * A number that can be changed from the dashboard under "/Tuning" while tuning mode is on. With
 * tuning mode off it always returns its default, so values cannot change during a match.
 */
public class LoggedTunableNumber implements DoubleSupplier {
    private static final String tableKey = "/Tuning";

    private final String key;
    private boolean hasDefault = false;
    private double defaultValue;
    private LoggedNetworkNumber dashboardNumber;
    private final Map<Integer, Double> lastHasChangedValues = new HashMap<>();

    /** Creates a tunable number with no default. Call {@link #initDefault} before use. */
    public LoggedTunableNumber(String dashboardKey) {
        this.key = tableKey + "/" + dashboardKey;
    }

    /**
     * @param dashboardKey name under "/Tuning"
     * @param defaultValue starting value, and the value used when tuning is off
     */
    public LoggedTunableNumber(String dashboardKey, double defaultValue) {
        this(dashboardKey);
        initDefault(defaultValue);
    }

    /** Sets the default value. Only the first call has an effect. */
    public void initDefault(double defaultValue) {
        if (!hasDefault) {
            hasDefault = true;
            this.defaultValue = defaultValue;
            if (Constants.isTuningMode()) {
                dashboardNumber = new LoggedNetworkNumber(key, defaultValue);
            }
        }
    }

    /** @return the dashboard value in tuning mode, otherwise the default (0 if none set) */
    public double get() {
        if (!hasDefault) {
            return 0.0;
        } else {
            return Constants.isTuningMode() ? dashboardNumber.get() : defaultValue;
        }
    }

    /**
     * @param id a key for the caller, usually {@code hashCode()}, so several callers can track changes
     *     separately
     * @return true if the value changed since this caller last checked (and on the first check)
     */
    public boolean hasChanged(int id) {
        double currentValue = get();
        Double lastValue = lastHasChangedValues.get(id);
        if (lastValue == null || currentValue != lastValue) {
            lastHasChangedValues.put(id, currentValue);
            return true;
        }

        return false;
    }

    /** Runs {@code action} with the current values if any of the numbers changed since the last check. */
    public static void ifChanged(int id, Consumer<double[]> action, LoggedTunableNumber... tunableNumbers) {
        if (Arrays.stream(tunableNumbers).anyMatch(tunableNumber -> tunableNumber.hasChanged(id))) {
            action.accept(Arrays.stream(tunableNumbers)
                    .mapToDouble(LoggedTunableNumber::get)
                    .toArray());
        }
    }

    /** Runs {@code action} if any of the numbers changed since the last check. */
    public static void ifChanged(int id, Runnable action, LoggedTunableNumber... tunableNumbers) {
        ifChanged(id, values -> action.run(), tunableNumbers);
    }

    @Override
    public double getAsDouble() {
        return get();
    }
}
