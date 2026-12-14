package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.geometry.Rotation2d;

/** CAN ID, travel limits, gearing, current limits, and control gains for the wrist. */
public class WristConstants {
    /** Lowest angle the wrist may be commanded to. */
    public static Rotation2d WRIST_MIN_ANGLE = Rotation2d.fromDegrees(-150);
    /** Highest angle the wrist may be commanded to. */
    public static Rotation2d WRIST_MAX_ANGLE = Rotation2d.fromDegrees(150);
    /** CAN ID of the wrist TalonFX. */
    public static int WRIST_MOTOR_ID = 15;

    /** Wrist angle when resting against its hard stop. Used by the zeroing routine. */
    public static Rotation2d ZERO_TO_CALCULATED_ZERO = Rotation2d.fromDegrees(-113);

    /** Proportional gain, volts per rotation of error. */
    public static double WRIST_KP = 30;
    /** Integral gain. */
    public static double WRIST_KI = 0;
    /** Derivative gain. */
    public static double WRIST_KD = 0.5;
    /** Volts needed to overcome static friction. */
    public static double WRIST_KS = 0.25;
    /** Volts per rotation per second. */
    public static double WRIST_KV = 2.5;
    /** Volts to hold the wrist level against gravity (scaled by cosine of angle). */
    public static double WRIST_KG = 0.25;

    /** Supply current limit, in amps. */
    public static double WRIST_SUPPLY_LIMIT_AMPS = 65;
    /** Supply current the limit drops to after WRIST_SUPPLY_LOWER_TIME_S at the limit. */
    public static double WRIST_SUPPLY_LOWER_LIMIT_AMPS = 0.1;
    /** Seconds at the supply limit before dropping to the lower limit. */
    public static double WRIST_SUPPLY_LOWER_TIME_S = 15;
    /** Motor rotations per wrist rotation. */
    public static double WRIST_GEAR_RATIO = ((double) 64 / 16) * ((double) 54 / 16) * ((double) 54 / 36);
    /** How much the wrist turns per unit of arm rotation, because it is geared through the arm. */
    public static double WRIST_GEAR_RATIO_TO_ARM = (double) 36 / 54;

    /** Motion Magic cruise velocity, wrist rotations per second. */
    public static double WRIST_CRUISE_VELOCITY_RPS = 4;
    /** Motion Magic acceleration, wrist rotations per second squared. */
    public static double WRIST_ACCELERATION_RPS2 = 5;

    /** How close counts as at the setpoint. */
    public static Rotation2d WRIST_ERROR_TOLERANCE = Rotation2d.fromDegrees(6);
}
