package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class VisionConstants {
    public static final String L_CAMERA_NAME = "LeftCamera";
    public static final String R_CAMERA_NAME = "RightCamera";
    public static final String B_CAMERA_NAME = "BackCamera";


    public static final Transform3d L_CAMERA_TRANSFORM = new Transform3d(0, 0, 0, new Rotation3d(0, 0, 0));

    public static final Transform3d R_CAMERA_TRANSFORM = new Transform3d(0, 0, 0, new Rotation3d(0, 0, 0));
    public static final Transform3d B_CAMERA_TRANSFORM = new Transform3d(0, 0, 0, new Rotation3d(0, 0, 0));

    public static final double XY_STD_DEV_COEFF = 0.10;
    public static final double ROT_STD_DEV_COEFF = 0.25;

    public static final double MIN_ACCEPTED_NUM_TAGS = 1;
    public static final double MAX_AMBIGUITY = 0.2;
    public static final double MAX_OUTSIDE_OF_FIELD_TOLERANCE = 0.1;
    public static final double MAX_ROBOT_Z_TOLERANCE = 0.5;

}
