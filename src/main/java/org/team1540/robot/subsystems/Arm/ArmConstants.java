package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.geometry.Rotation2d;

/** CAN ID, travel limits, gearing, current limits, and control gains for the arm. */
public class ArmConstants {
    /** Lowest angle the arm may be commanded to. Also the reverse soft limit. */
    public static Rotation2d ARM_MIN_ANGLE = Rotation2d.fromDegrees(-45);
    /** Highest angle the arm may be commanded to. Also the forward soft limit. */
    public static Rotation2d ARM_MAX_ANGLE = Rotation2d.fromDegrees(115);
    /** CAN ID of the arm TalonFX. */
    public static int ARM_MOTOR_ID = 32;

    /** Arm angle when resting against the upper hard stop. Used by the zeroing routine. */
    public static Rotation2d ZERO_ACTUAL_VALUE = Rotation2d.fromDegrees(119);

    /** Proportional gain, volts per rotation of error. */
    public static double ARM_KP = 100;
    /** Integral gain. */
    public static double ARM_KI = 5;
    /** Derivative gain. */
    public static double ARM_KD = 8;
    /** Volts needed to overcome static friction. */
    public static double ARM_KS = 0.2;
    /** Volts per rotation per second. */
    public static double ARM_KV = 8.5;
    /** Volts to hold the arm level against gravity (scaled by cosine of angle). */
    public static double ARM_KG = 0.5;

    /** Supply current limit, in amps. */
    public static double ARM_SUPPLY_LIMIT_AMPS = 65;
    /** Supply current the limit drops to after ARM_SUPPLY_LOWER_TIME_S at the limit. */
    public static double ARM_SUPPLY_LOWER_LIMIT_AMPS = 0.1;
    /** Seconds at the supply limit before dropping to the lower limit. */
    public static double ARM_SUPPLY_LOWER_TIME_S = 15;
    /** Motor rotations per arm rotation. */
    public static double ARM_GEAR_RATIO = ((double) 72 / 11) * ((double) 72 / 16) * ((double) 36 / 15);

    /** Motion Magic cruise velocity, arm rotations per second. */
    public static double ARM_CRUISE_VELOCITY_RPS = 4;
    /** Motion Magic acceleration, arm rotations per second squared. */
    public static double ARM_ACCELERATION_RPS2 = 5;

    /** How close counts as at the setpoint. */
    public static Rotation2d ARM_ERROR_TOLERANCE = Rotation2d.fromDegrees(2);
}
