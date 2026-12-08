package org.team1540.robot.subsystems.elevator;

public class ElevatorConstants {
    public static final int RIGHT_MOTOR_LEADER_CANID = 16;
    public static final int LEFT_MOTOR_FOLLOWER_CANID = 15;

    public static final double GEAR_RATIO = 3.0;
    public static final double DRUM_RADIUS = 47.75 / 2000.0;

    public static final double MIN_HEIGHT_METERS = 0;
    public static final double MAX_HEIGHT_METERS = 1.0414;
    public static double pickUpHeightMeters;

    public static double positionMeters; // in meters
    public static double kp = 40; // proportional
    public static double kd; // integral
    public static double ki; // derivative
    public static double kg; // gravity
    public static double kv; // velocity
    public static double ks; // Static feedforward gain.
    public static double ka; // acceleration
    public static double CRUISE_CONSTANT = 5;
    public static double MAGIC_ACCELERATION = 2500;
    public static double setpoint;
    public static double POSITION_TOLERANCE_METERS = 1 / 100.0;
}
