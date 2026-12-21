package org.team1540.robot;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

public class FieldConstants {
    // deploy/apriltags.json has its origin at the center of the field. The robot code works in a frame that is
    // rotated 90 degrees from that file and shifted so the field center sits at (length / 2, width / 2).
    // PhotonVision must use this same frame for multi-tag: upload photonvision-apriltags.json (repo root) to it, and
    // regenerate that file if apriltags.json or this transform ever changes.
    private static final Rotation3d LAYOUT_ROTATION = new Rotation3d(0, 0, Math.PI / 2);

    /** AprilTag layout in the robot code's field frame. */
    public static final AprilTagFieldLayout aprilTagLayout;

    /** Highest tag ID in the layout. */
    public static final int aprilTagCount;

    /** Center of the field, in the robot code's field frame. Alliance flipping rotates about this point. */
    public static final Translation2d fieldCenter;

    /**
     * Edges of the field in the robot code's field frame. These are not 0..length and 0..width: the rotation above
     * turns the field sideways, so they come from transforming the field's corners the same way as the tags.
     */
    public static final double fieldMinX, fieldMaxX, fieldMinY, fieldMaxY;

    static {
        AprilTagFieldLayout originalLayout;
        try {
            originalLayout = new AprilTagFieldLayout(
                    Filesystem.getDeployDirectory().toPath().resolve("apriltags.json"));
        } catch (IOException e) {
            throw new RuntimeException(e);
        }

        double fieldLength = originalLayout.getFieldLength();
        double fieldWidth = originalLayout.getFieldWidth();

        List<AprilTag> shiftedTags = new ArrayList<>();
        int maxId = 0;
        for (AprilTag tag : originalLayout.getTags()) {
            shiftedTags.add(new AprilTag(tag.ID, toFieldFrame(tag.pose, fieldLength, fieldWidth)));
            maxId = Math.max(maxId, tag.ID);
        }
        aprilTagLayout = new AprilTagFieldLayout(shiftedTags, fieldLength, fieldWidth);
        aprilTagCount = maxId;
        fieldCenter = new Translation2d(fieldLength / 2.0, fieldWidth / 2.0);

        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                Pose3d corner = toFieldFrame(
                        new Pose3d(sx * fieldLength / 2.0, sy * fieldWidth / 2.0, 0, Rotation3d.kZero),
                        fieldLength,
                        fieldWidth);
                minX = Math.min(minX, corner.getX());
                maxX = Math.max(maxX, corner.getX());
                minY = Math.min(minY, corner.getY());
                maxY = Math.max(maxY, corner.getY());
            }
        }
        fieldMinX = minX;
        fieldMaxX = maxX;
        fieldMinY = minY;
        fieldMaxY = maxY;
    }

    /** Converts a pose from apriltags.json's frame (origin at field center) to the robot code's field frame. */
    private static Pose3d toFieldFrame(Pose3d jsonPose, double fieldLength, double fieldWidth) {
        Pose3d rotatedPose = jsonPose.rotateBy(LAYOUT_ROTATION);
        return new Pose3d(
                rotatedPose.getTranslation().plus(new Translation3d(fieldLength / 2.0, fieldWidth / 2.0, 0)),
                rotatedPose.getRotation());
    }
}
