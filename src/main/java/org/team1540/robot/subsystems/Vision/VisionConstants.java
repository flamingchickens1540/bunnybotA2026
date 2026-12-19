package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;

public class VisionConstants {
    public static final String L_CAMERA_NAME = "LeftCamera";

    public static final String R_CAMERA_NAME = "RightCamera";
    public static final String B_CAMERA_NAME = "BackCamera";

    public static final Transform3d L_CAMERA_TRANSFORM = new Transform3d(
            Units.inchesToMeters(9.604),
            Units.inchesToMeters(9.699),
            Units.inchesToMeters(7.581),
            new Rotation3d(0, Units.degreesToRadians(20), Units.degreesToRadians(17)));

    public static final Transform3d R_CAMERA_TRANSFORM = new Transform3d(
            Units.inchesToMeters(9.604),
            -1 * Units.inchesToMeters(9.699),
            Units.inchesToMeters(7.581),
            new Rotation3d(0, Units.degreesToRadians(20), -Units.degreesToRadians(17)));
    public static final Transform3d B_CAMERA_TRANSFORM = new Transform3d(
            -1 * Units.inchesToMeters(5.996),
            0,
            Units.inchesToMeters(33.816),
            new Rotation3d(0, Units.degreesToRadians(-20), 180));

    public static final double XY_STD_DEV_COEFF = 0.10;
    public static final double ROT_STD_DEV_COEFF = 0.25;

    public static final double MIN_ACCEPTED_NUM_TAGS = 1;
    public static final double MAX_AMBIGUITY = 0.2;
    public static final double MAX_OUTSIDE_OF_FIELD_TOLERANCE = 0.1;
    public static final double MAX_ROBOT_Z_TOLERANCE = 0.5;
}
