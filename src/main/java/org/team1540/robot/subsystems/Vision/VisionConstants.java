package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;

public class VisionConstants {
    public static final String L_CAMERA_NAME = "LeftCamera";

    public static final String R_CAMERA_NAME = "RightCamera";
    public static final String B_CAMERA_NAME = "BackCamera";

    // WPILib pitch is positive pointing DOWN (rotation about +Y turns +X toward the floor). The low front cameras
    // (7.6 in up) are tilted up toward the tags (11.75 in up), so their pitch is negative. The high back camera
    // (33.8 in up) is tilted down toward them, so its pitch is positive. These used to have the opposite signs,
    // which aimed the low cameras at the floor and the high one at the ceiling. If the "tilted" vision alert shows
    // up on the dashboard, check these signs against the real robot first.
    public static final Transform3d L_CAMERA_TRANSFORM = new Transform3d(
            Units.inchesToMeters(9.604),
            Units.inchesToMeters(9.699),
            Units.inchesToMeters(7.581),
            new Rotation3d(0, Units.degreesToRadians(-20), Units.degreesToRadians(17)));

    public static final Transform3d R_CAMERA_TRANSFORM = new Transform3d(
            Units.inchesToMeters(9.604),
            -1 * Units.inchesToMeters(9.699),
            Units.inchesToMeters(7.581),
            new Rotation3d(0, Units.degreesToRadians(-20), -Units.degreesToRadians(17)));
    public static final Transform3d B_CAMERA_TRANSFORM = new Transform3d(
            -1 * Units.inchesToMeters(5.996),
            0,
            Units.inchesToMeters(33.816),
            new Rotation3d(0, Units.degreesToRadians(20), 0));

    public static final double XY_STD_DEV_COEFF = 0.10;
    public static final double ROT_STD_DEV_COEFF = 0.25;

    public static final double MIN_ACCEPTED_NUM_TAGS = 1;
    public static final double MAX_AMBIGUITY = 0.2;
    public static final double MAX_OUTSIDE_OF_FIELD_TOLERANCE = 0.1;
    public static final double MAX_ROBOT_Z_TOLERANCE = 0.5;
}
