package org.team1540.robot.subsystems.elevator;

public class ElevatorConstants {
    public static final int RIGHT_MOTOR_CAN_ID = 16;
    public static final int LEFT_MOTOR_CAN_ID = 3;

    public static final double GEAR_RATIO = 3.0;
    public static final double DRUM_RADIUS = 47.75 / 2000.0;

    public static final double MIN_HEIGHT_METERS = 0;
    public static final double MAX_HEIGHT_METERS = 1.0414; // might need to change min and max height

    public static double POSITION; // 1 = 360 degrees

    public static double KP = 40; // proportional
    public static double KD = 0; // integral
    public static double KI = 0.5; // derivative
    public static double KG = 4; // gravity
    public static double KV = 2; // velocity
    public static double KS = 0.25; // Static feedforward gain.
    public static double KA = 1; // acceleration
    public static final double CRUISE_VELOCITY_MPS = 3.0;
    public static final double MAXIMUM_ACCELERATION_MPS2 = 7.0;

    public static double POSITION_TOLERANCE_METERS = 1 / 100.0;
}
