package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class VisionConstants {
    public static final String L_CAMERA_NAME = "LeftCamera";
    public static final String R_CAMERA_NAME = "RightCamera";
    public static final String B_CAMERA_NAME = "BackCamera";

    //measured from origin of cad
    public static final Transform3d R_CAMERA_TRANSFORM =
            new Transform3d(0.244, 0.216278, -0.145807, new Rotation3d(0.269336, 0.313529, 0.258));
    public static final Transform3d L_CAMERA_TRANSFORM =
            new Transform3d(-0.244, 0.216278, -0.145807, new Rotation3d(-0.269336, -0.313529, 0.258));
    public static final Transform3d B_CAMERA_TRANSFORM =
            new Transform3d(0, -0.160539, -0.811267, new Rotation3d(0, 0.261799, 0));
}
