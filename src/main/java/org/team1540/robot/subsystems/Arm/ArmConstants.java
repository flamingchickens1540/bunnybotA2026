package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Hardware IDs, gains, limits and motion constraints for the {@link Arm}.
 *
 * <p>Angles and velocities are measured at the arm (mechanism side, after the gear reduction). The
 * PID and feedforward gains here are starting values; at runtime they can be overridden from the
 * dashboard.
 */
public class ArmConstants {
    /** Lowest allowed arm angle. Also used as the reverse soft limit. */
    public static Rotation2d ARM_MIN_ANGLE = Rotation2d.fromDegrees(0);
    /** Highest allowed arm angle. Also used as the forward soft limit. */
    public static Rotation2d ARM_MAX_ANGLE = Rotation2d.fromDegrees(190);
    /** CAN ID of the arm TalonFX. */
    public static int ARM_MOTOR_ID = 32;

    /** Proportional gain, in volts per rotation of error. */
    public static double ARM_KP = 100;
    /** Integral gain, in volts per (rotation × second) of error. */
    public static double ARM_KI = 5;
    /** Derivative gain, in volts per rotation/s of error. */
    public static double ARM_KD = 5;
    /** Static-friction feedforward, in volts. */
    public static double ARM_KS = 0.2;
    /** Velocity feedforward, in volts per rotation/s. */
    public static double ARM_KV = 8.5;
    /** Gravity feedforward at horizontal, in volts. Applied with cosine scaling. */
    public static double ARM_KG = 0.5;

    /** Supply current limit, in amps. */
    public static double ARM_SUPPLY_LIMIT_AMPS = 65;
    /** Supply current the motor drops to after running at the limit for too long, in amps. */
    public static double ARM_SUPPLY_LOWER_LIMIT_AMPS = 0.1;
    /** How long the motor may stay at the supply limit before dropping to the lower limit, in seconds. */
    public static double ARM_SUPPLY_LOWER_TIME_S = 15;
    /**
     * Motor rotations per arm rotation. Three stages: 72:11, then 72:16, then 36:15 (about 70.7:1
     * overall).
     */
    public static double ARM_GEAR_RATIO = ((double) 72 / 11) * ((double) 72 / 16) * ((double) 36 / 15);

    /** Motion Magic cruise velocity, in arm rotations/s. */
    public static double ARM_CRUISE_VELOCITY_RPS = 3;
    /** Motion Magic acceleration, in arm rotations/s². */
    public static double ARM_ACCELERATION_RPS2 = 3.5;

    /** How close the arm must be to its setpoint to count as there. */
    public static Rotation2d ARM_ERROR_TOLERANCE = Rotation2d.fromDegrees(.5);
}
