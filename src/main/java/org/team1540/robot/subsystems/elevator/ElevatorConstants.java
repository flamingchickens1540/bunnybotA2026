package org.team1540.robot.subsystems.elevator;

/** Hardware IDs, geometry, limits, and control gains for the elevator. */
public class ElevatorConstants {
    public static final int RIGHT_MOTOR_CAN_ID = 16;
    public static final int LEFT_MOTOR_CAN_ID = 3;

    public static final double GEAR_RATIO = 3.0;
    public static final double DRUM_RADIUS = (47.75 / 2000.0);
    public static final double DRUM_CIRCUM = DRUM_RADIUS * 2 * Math.PI;
    public static final double MOTOR_ROTS_PER_METER = GEAR_RATIO / DRUM_CIRCUM;

    public static final double MIN_HEIGHT_METERS = 0;
    public static final double MAX_HEIGHT_METERS = 1;

    // Gains calculated for a 15 lb carriage, 2x Kraken X60 (FOC), 3:1, 47.75 mm drum. Units are volts per meter.
    public static double KP = 40;
    public static double KI = 0;
    public static double KD = 0.5;
    public static double KG = 0.35;
    public static double KV = 2.5;
    public static double KS = 0.15;
    public static double KA = 0.04;
    public static final double CRUISE_VELOCITY_MPS = 1.0;
    public static final double MAXIMUM_ACCELERATION_MPS2 = 2.0;

    public static double POSITION_TOLERANCE_METERS = 1 / 100.0;
}
