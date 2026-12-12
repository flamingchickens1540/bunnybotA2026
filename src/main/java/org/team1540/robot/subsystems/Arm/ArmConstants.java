package org.team1540.robot.subsystems.Arm;

import edu.wpi.first.math.geometry.Rotation2d;

/** Hardware IDs, limits, gearing, and control gains for the arm. */
public class ArmConstants {
    public static Rotation2d ARM_MIN_ANGLE = Rotation2d.fromDegrees(-45);
    public static Rotation2d ARM_MAX_ANGLE = Rotation2d.fromDegrees(115);
    public static int ARM_MOTOR_ID = 32;

    public static Rotation2d ZERO_ACTUAL_VALUE = Rotation2d.fromDegrees(119);

    public static double ARM_KP = 100;
    public static double ARM_KI = 5;
    public static double ARM_KD = 8;
    public static double ARM_KS = 0.2;
    public static double ARM_KV = 8.5;
    public static double ARM_KG = 0.5;

    public static double ARM_SUPPLY_LIMIT_AMPS = 65;
    public static double ARM_SUPPLY_LOWER_LIMIT_AMPS = 0.1;
    public static double ARM_SUPPLY_LOWER_TIME_S = 15;
    public static double ARM_GEAR_RATIO = ((double) 72 / 11) * ((double) 72 / 16) * ((double) 36 / 15);

    public static double ARM_CRUISE_VELOCITY_RPS = 4;
    public static double ARM_ACCELERATION_RPS2 = 5;

    public static Rotation2d ARM_ERROR_TOLERANCE = Rotation2d.fromDegrees(2);
}
