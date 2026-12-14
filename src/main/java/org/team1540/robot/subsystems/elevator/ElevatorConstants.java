package org.team1540.robot.subsystems.elevator;

/** CAN IDs, drum geometry, height limits, and control gains for the elevator. All lengths in meters. */
public class ElevatorConstants {
    /** CAN ID of the right motor, which is the leader. */
    public static final int RIGHT_MOTOR_CAN_ID = 16;
    /** CAN ID of the left motor, which follows the right one in the opposite direction. */
    public static final int LEFT_MOTOR_CAN_ID = 3;

    /** Motor rotations per drum rotation. */
    public static final double GEAR_RATIO = 3.0;
    /** Drum radius in meters (47.75 mm diameter). */
    public static final double DRUM_RADIUS = (47.75 / 2000.0);
    /** Drum circumference in meters. */
    public static final double DRUM_CIRCUM = DRUM_RADIUS * 2 * Math.PI;
    /** Motor rotations per meter of travel. Used as the sensor-to-mechanism ratio. */
    public static final double MOTOR_ROTS_PER_METER = GEAR_RATIO / DRUM_CIRCUM;

    /** Lowest height the elevator may be commanded to. */
    public static final double MIN_HEIGHT_METERS = 0;
    /** Highest height the elevator may be commanded to. */
    public static final double MAX_HEIGHT_METERS = 1;

    // Gains for a ~15 lb carriage counterbalanced by a constant force spring, 2x Kraken X60 (FOC), 3:1,
    // 47.75 mm drum. Units are volts per meter. kG is ~0 because the spring carries the weight.
    public static double KP = 80;
    public static double KI = 0;
    public static double KD = 1.5;
    public static double KG = 0.0;
    public static double KV = 2.5;
    public static double KS = 0.2;
    public static double KA = 0.04;
    /** Motion Magic cruise velocity, meters per second. */
    public static final double CRUISE_VELOCITY_MPS = 1.0;
    /** Motion Magic acceleration, meters per second squared. */
    public static final double MAXIMUM_ACCELERATION_MPS2 = 2.0;

    /** How close counts as at the setpoint (1 cm). */
    public static double POSITION_TOLERANCE_METERS = 1 / 100.0;
}
