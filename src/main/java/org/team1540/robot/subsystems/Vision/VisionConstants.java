package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

/** Camera names and mounting positions, and the thresholds for trusting a vision estimate. */
public class VisionConstants {
    /** Camera names. Must match the names set in PhotonVision. */
    public static final String L_CAMERA_NAME = "LeftCamera";
    public static final String R_CAMERA_NAME = "RightCamera";
    public static final String B_CAMERA_NAME = "BackCamera";

    /** Where each camera sits relative to robot center (meters and radians). Placeholders: all zero for now. */
    public static final Transform3d L_CAMERA_TRANSFORM = new Transform3d(0, 0, 0, new Rotation3d(0, 0, 0));

    public static final Transform3d R_CAMERA_TRANSFORM = new Transform3d(0, 0, 0, new Rotation3d(0, 0, 0));
    public static final Transform3d B_CAMERA_TRANSFORM = new Transform3d(0, 0, 0, new Rotation3d(0, 0, 0));

    /** Scales how much x/y position from vision is trusted. Larger trusts it less. */
    public static final double XY_STD_DEV_COEFF = 0.10;
    /** Scales how much rotation from vision is trusted. Larger trusts it less. */
    public static final double ROT_STD_DEV_COEFF = 0.25;

    /** Fewest tags an estimate may use. */
    public static final double MIN_ACCEPTED_NUM_TAGS = 1;
    /** Highest ambiguity allowed for a single-tag estimate. */
    public static final double MAX_AMBIGUITY = 0.2;
    /** How far outside the field, in meters, an estimate may be. */
    public static final double MAX_OUTSIDE_OF_FIELD_TOLERANCE = 0.1;
    /** How far off the ground, in meters, an estimate may be. */
    public static final double MAX_ROBOT_Z_TOLERANCE = 0.5;
}
