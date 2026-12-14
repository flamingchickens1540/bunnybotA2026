package org.team1540.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;

/** Field dimensions and AprilTag layout. All distances are in meters. */
public class FieldConstants {
    /** AprilTag positions, loaded from WPILib's default field layout. */
    public static final AprilTagFieldLayout aprilTagLayout =
            AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    /** Field length along the x axis, in meters. */
    public static double fieldLength = 16.722;
    /** Field width along the y axis, in meters. */
    public static double fieldWidth = 8.026;
}
