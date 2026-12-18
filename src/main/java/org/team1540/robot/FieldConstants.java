package org.team1540.robot;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

public class FieldConstants {

    public static final int aprilTagCount = 12;

    public static final AprilTagFieldLayout aprilTagLayout = loadLayout();

    private static AprilTagFieldLayout loadLayout() {
        try {
            AprilTagFieldLayout originalLayout = new AprilTagFieldLayout(
                    Filesystem.getDeployDirectory().toPath().resolve("apriltags.json"));

                        double fieldLength = originalLayout.getFieldLength();
                        double fieldWidth = originalLayout.getFieldWidth();

                        List<AprilTag> shiftedTags = new ArrayList<>();

                        for (AprilTag tag : originalLayout.getTags()) {
                            Pose3d rotatedPose = tag.pose.rotateBy(new Rotation3d(0, 0, Math.PI / 2));

                            Pose3d shiftedPose = new Pose3d(
                                    rotatedPose.getX() + fieldLength / 2.0,
                                    rotatedPose.getY() + fieldWidth / 2.0,
                                    rotatedPose.getZ(),
                                    rotatedPose.getRotation());

                            shiftedTags.add(new AprilTag(tag.ID, shiftedPose));
                        }

                        return new AprilTagFieldLayout(shiftedTags, fieldLength, fieldWidth);

        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }

    public static double fieldLength = 16.722;
    public static double fieldWidth = 8.026;
}
