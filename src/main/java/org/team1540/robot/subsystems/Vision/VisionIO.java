package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware layer for one camera. {@link #updateInputs} does nothing unless overridden. */
public abstract class VisionIO {

    /** Camera name, used in log keys and alerts. */
    public final String name;

    public VisionIO(String name) {
        this.name = name;
    }

    /** Camera results since last loop, refreshed and logged every loop. */
    @AutoLog
    public static class VisionIOInputs {
        public PoseObservation[] poseObs;
        public SingleTagObservation[] singleTagObs;
        public int[] seenTags;
    }

    /**
     * A robot pose estimated from one camera frame.
     *
     * @param poseMeters estimated robot pose on the field
     * @param numTagsSeen number of tags used
     * @param avgTagDistance average camera-to-tag distance, in meters
     * @param timeStampSecs when the frame was captured
     * @param ambiguity summed pose ambiguity of the tags used (0 is best)
     */
    public record PoseObservation(
            Pose3d poseMeters, int numTagsSeen, double avgTagDistance, double timeStampSecs, double ambiguity) {}

    /**
     * One tag seen in one frame.
     *
     * @param id tag ID
     * @param cameraPosition camera-to-tag transform
     * @param yaw horizontal angle to the tag
     * @param pitch vertical angle to the tag
     * @param distanceMeters camera-to-tag distance
     */
    public record SingleTagObservation(
            int id, Transform3d cameraPosition, Rotation2d yaw, Rotation2d pitch, double distanceMeters) {}

    /** Reads new camera results into {@code inputs}. */
    public void updateInputs(VisionIOInputs inputs) {}
}
