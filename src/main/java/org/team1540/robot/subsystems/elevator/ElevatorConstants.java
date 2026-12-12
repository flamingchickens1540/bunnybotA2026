package org.team1540.robot.subsystems.elevator;

public class ElevatorConstants {
    public static final int RIGHT_MOTOR_CAN_ID = 16;
    public static final int LEFT_MOTOR_CAN_ID = 3;

    public static final double GEAR_RATIO = 3.0;
    public static final double DRUM_RADIUS = (47.75 / 2000.0);
    public static final double DRUM_CIRCUM = DRUM_RADIUS * 2 * Math.PI;
    public static final double MOTOR_ROTS_PER_METER = GEAR_RATIO / DRUM_CIRCUM;

    public static final double MIN_HEIGHT_METERS = 0;
    public static final double MAX_HEIGHT_METERS = 1; // might need to change min and max height

    // Calculated for a 15 lb (6.8 kg) carriage, 2x Kraken X60 (FOC), 3:1, 47.75 mm drum.
    // Units are volts per meter (sensor ratio converts motor rots -> meters).
    public static double KP = 40; // proportional (V per meter of error)
    public static double KI = 0; // integral
    public static double KD = 0.5; // derivative (V per m/s of error)
    public static double KG = 0.35; // gravity (V to hold 15 lb, ~0.34 theoretical + friction)
    public static double KV = 2.5; // velocity (V per m/s)
    public static double KS = 0.15; // static friction (V)
    public static double KA = 0.04; // acceleration (V per m/s^2)
    public static final double CRUISE_VELOCITY_MPS = 1.0;
    public static final double MAXIMUM_ACCELERATION_MPS2 = 2.0;

    public static double POSITION_TOLERANCE_METERS = 1 / 100.0;
}
