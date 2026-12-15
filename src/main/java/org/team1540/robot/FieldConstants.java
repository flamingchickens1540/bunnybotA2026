package org.team1540.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import java.io.IOException;

public class FieldConstants {
    public static final AprilTagFieldLayout aprilTagLayout;

    static {
        try {
            aprilTagLayout = new AprilTagFieldLayout("apriltags.json");
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }
}
