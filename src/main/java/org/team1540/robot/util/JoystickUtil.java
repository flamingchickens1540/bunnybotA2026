package org.team1540.robot.util;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/** Helpers for cleaning up joystick input. */
public class JoystickUtil {
    /**
     * Applies a deadzone, then rescales so output still runs smoothly from 0 to 1 just outside it.
     *
     * @param rawInput stick value, -1 to 1
     * @param deadzone values smaller than this become 0
     */
    public static double smartDeadzone(double rawInput, double deadzone) {
        double scalar = 1 / (1 - deadzone);
        if (rawInput > deadzone) {
            return (rawInput - deadzone) * scalar;
        }
        if (rawInput < -deadzone) {
            return (rawInput + deadzone) * scalar;
        }
        return 0;
    }

    /** Like {@link #smartDeadzone} but squared (sign kept), for finer control at low speed. */
    public static double squaredSmartDeadzone(double rawInput, double deadzone) {
        double deadzonedInput = smartDeadzone(rawInput, deadzone);
        return Math.copySign(deadzonedInput * deadzonedInput, deadzonedInput);
    }

    /**
     * Applies {@link #smartDeadzone} to stick distance from center, keeping direction. This avoids the
     * square-shaped deadzone you get from handling x and y separately.
     */
    public static Translation2d deadzonedJoystickTranslation(double rawX, double rawY, double deadzone) {
        double linearMagnitude = JoystickUtil.smartDeadzone(Math.hypot(rawX, rawY), deadzone);
        if (linearMagnitude < 1e-6) return Translation2d.kZero;
        Rotation2d linearDirection = new Rotation2d(rawX, rawY);
        return new Translation2d(linearMagnitude, linearDirection);
    }

    /** Like {@link #deadzonedJoystickTranslation} but with the magnitude squared. */
    public static Translation2d squareDeadzonedJoystickTranslation(double rawX, double rawY, double deadzone) {
        double linearMagnitude = JoystickUtil.squaredSmartDeadzone(Math.hypot(rawX, rawY), deadzone);
        if (linearMagnitude < 1e-6) return Translation2d.kZero;
        Rotation2d linearDirection = new Rotation2d(rawX, rawY);
        return new Translation2d(linearMagnitude, linearDirection);
    }
}
