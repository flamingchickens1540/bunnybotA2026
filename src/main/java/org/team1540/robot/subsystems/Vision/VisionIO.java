package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import org.littletonrobotics.junction.AutoLog;

public abstract class VisionIO {

    public final String name;

    public VisionIO(String name) {
        this.name = name;
    }

    @AutoLog
    public static class VisionIOInputs {
        public boolean connected = false;
        /** True when PhotonVision's multi-tag result doesn't agree with our tag layout (it has a different layout). */
        public boolean layoutMismatch = false;

        public PoseObservation[] poseObs = new PoseObservation[0];
        public SingleTagObservation[] singleTagObs = new SingleTagObservation[0];
        public int[] seenTags = new int[0];
    }

    /**
     * A full robot pose from one camera frame.
     *
     * @param numTagsSeen tags used to make this pose: 1 for a single-tag estimate, 2+ for multi-tag
     * @param ambiguity pose ambiguity of the tag used (single-tag only; 0 for multi-tag)
     */
    public record PoseObservation(
            Pose3d poseMeters, int numTagsSeen, double avgTagDistance, double timeStampSecs, double ambiguity) {}

    /**
     * Where one tag was seen in one camera frame.
     *
     * @param robotToCamera where the camera that saw the tag is mounted on the robot
     * @param yaw tag's yaw in the image, positive right (PhotonVision convention)
     * @param pitch tag's pitch in the image, positive up
     * @param distanceMeters straight-line distance from camera to tag
     */
    public record SingleTagObservation(
            int id,
            Transform3d robotToCamera,
            Rotation2d yaw,
            Rotation2d pitch,
            double distanceMeters,
            double timeStampSecs) {}

    public void updateInputs(VisionIOInputs inputs) {}
}
