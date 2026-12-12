package org.team1540.robot.subsystems.Wrist;

import edu.wpi.first.math.geometry.Rotation2d;

/** Hardware IDs, limits, gearing, and control gains for the wrist. */
public class WristConstants {
    public static Rotation2d WRIST_MIN_ANGLE = Rotation2d.fromDegrees(-150);
    public static Rotation2d WRIST_MAX_ANGLE = Rotation2d.fromDegrees(150);
    public static int WRIST_MOTOR_ID = 15;

    public static Rotation2d ZERO_TO_CALCULATED_ZERO = Rotation2d.fromDegrees(-113);

    public static double WRIST_KP = 30;
    public static double WRIST_KI = 0;
    public static double WRIST_KD = 0.5;
    public static double WRIST_KS = 0.25;
    public static double WRIST_KV = 2.5;
    public static double WRIST_KG = 0.25;

    public static double WRIST_SUPPLY_LIMIT_AMPS = 65;
    public static double WRIST_SUPPLY_LOWER_LIMIT_AMPS = 0.1;
    public static double WRIST_SUPPLY_LOWER_TIME_S = 15;
    public static double WRIST_GEAR_RATIO = ((double) 64 / 16) * ((double) 54 / 16) * ((double) 54 / 36);
    public static double WRIST_GEAR_RATIO_TO_ARM = (double) 36 / 54;

    public static double WRIST_CRUISE_VELOCITY_RPS = 4;
    public static double WRIST_ACCELERATION_RPS2 = 5;

    public static Rotation2d WRIST_ERROR_TOLERANCE = Rotation2d.fromDegrees(6);
}
