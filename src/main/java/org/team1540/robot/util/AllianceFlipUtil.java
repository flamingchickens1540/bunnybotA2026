package org.team1540.robot.util;

import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;

/** Mirrors field positions for the red alliance, so code can be written from the blue side only. */
public class AllianceFlipUtil {
    /** @return true when on the red alliance */
    public static boolean shouldFlip() {
        return DriverStation.getAlliance().orElse(null) == DriverStation.Alliance.Red;
    }

    /** @return the pose flipped to the red side if on red, otherwise unchanged */
    public static Pose2d apply(Pose2d pose) {
        if (shouldFlip()) return FlippingUtil.flipFieldPose(pose);
        return pose;
    }

    /** @return the position flipped to the red side if on red, otherwise unchanged */
    public static Translation2d apply(Translation2d translation) {
        if (shouldFlip()) return FlippingUtil.flipFieldPosition(translation);
        return translation;
    }

    /** @return the rotation flipped for red if on red, otherwise unchanged */
    public static Rotation2d apply(Rotation2d rotation) {
        if (shouldFlip()) return FlippingUtil.flipFieldRotation(rotation);
        return rotation;
    }
}
