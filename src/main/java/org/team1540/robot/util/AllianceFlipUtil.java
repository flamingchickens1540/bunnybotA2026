package org.team1540.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import org.team1540.robot.FieldConstants;

/**
 * Converts blue-alliance field positions to red by rotating 180 degrees about the field center. Uses our own
 * field center instead of PathPlanner's FlippingUtil, whose field size is for a different field.
 */
public class AllianceFlipUtil {
    public static boolean shouldFlip() {
        return DriverStation.getAlliance().orElse(null) == DriverStation.Alliance.Red;
    }

    public static Pose2d apply(Pose2d pose) {
        if (shouldFlip()) return new Pose2d(flip(pose.getTranslation()), flip(pose.getRotation()));
        return pose;
    }

    public static Translation2d apply(Translation2d translation) {
        if (shouldFlip()) return flip(translation);
        return translation;
    }

    public static Rotation2d apply(Rotation2d rotation) {
        if (shouldFlip()) return flip(rotation);
        return rotation;
    }

    private static Translation2d flip(Translation2d translation) {
        return FieldConstants.fieldCenter.times(2).minus(translation);
    }

    private static Rotation2d flip(Rotation2d rotation) {
        return rotation.rotateBy(Rotation2d.kPi);
    }
}
