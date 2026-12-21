package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.*;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.team1540.robot.FieldConstants;

public class VisionIOPhoton extends VisionIO {
    /**
     * PhotonVision computes multi-tag poses on the coprocessor using whatever tag layout was uploaded to it, not
     * ours. If a tag in its answer lands farther than this from where our layout puts that tag, the two layouts
     * disagree and the multi-tag pose is in the wrong frame, so we skip it. Grows with distance because a far tag's
     * own position solve gets worse; a real layout mismatch moves tags by several meters.
     */
    private static final double LAYOUT_MISMATCH_THRESHOLD_METERS = 1.0;

    private static final double LAYOUT_MISMATCH_THRESHOLD_PER_METER = 0.25;

    private final PhotonCamera camera;
    private final Transform3d robotToCamera;
    private boolean layoutMismatch = false;

    public VisionIOPhoton(String name, Transform3d robotToCamera) {
        super(name);
        camera = new PhotonCamera(name);
        this.robotToCamera = robotToCamera;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        ArrayList<PoseObservation> poseObs = new ArrayList<>();
        ArrayList<SingleTagObservation> singleTagObs = new ArrayList<>();
        Set<Integer> seenTagIds = new HashSet<>();

        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
            if (!result.hasTargets() || result.getTimestampSeconds() < 0) continue;

            PoseObservation poseObservation = getMultiTagObservation(result);
            if (poseObservation == null) poseObservation = getSingleTagObservation(result);
            if (poseObservation != null) poseObs.add(poseObservation);

            for (PhotonTrackedTarget target : result.getTargets()) {
                singleTagObs.add(toSingleTagObservation(target, robotToCamera, result.getTimestampSeconds()));
                seenTagIds.add(target.getFiducialId());
            }
        }

        inputs.connected = camera.isConnected();
        inputs.layoutMismatch = layoutMismatch;
        inputs.poseObs = poseObs.toArray(new PoseObservation[0]);
        inputs.singleTagObs = singleTagObs.toArray(new SingleTagObservation[0]);
        inputs.seenTags = seenTagIds.stream().mapToInt(Integer::intValue).toArray();
    }

    /**
     * The angles come from the direction of the tag in PhotonVision's camera-to-tag solve instead of
     * target.getYaw()/getPitch(). Those are raw pixel angles: they ignore lens distortion, and RobotState treats them
     * as true angles, which is only right near the middle of the image. These reproduce the solve's tag position
     * exactly.
     */
    static SingleTagObservation toSingleTagObservation(
            PhotonTrackedTarget target, Transform3d robotToCamera, double timestampSecs) {
        Translation3d cameraToTag = target.getBestCameraToTarget().getTranslation();
        return new SingleTagObservation(
                target.getFiducialId(),
                robotToCamera,
                // Positive right, like PhotonVision's yaw
                Rotation2d.fromRadians(-Math.atan2(cameraToTag.getY(), cameraToTag.getX())),
                // Positive up, like PhotonVision's pitch
                Rotation2d.fromRadians(
                        Math.atan2(cameraToTag.getZ(), Math.hypot(cameraToTag.getX(), cameraToTag.getY()))),
                cameraToTag.getNorm(),
                timestampSecs);
    }

    /** Robot pose from PhotonVision's multi-tag solve, or null if there isn't a usable one. */
    private PoseObservation getMultiTagObservation(PhotonPipelineResult result) {
        Optional<MultiTargetPNPResult> multiTag = result.getMultiTagResult();
        if (multiTag.isEmpty()) return null;

        Pose3d fieldToCamera = Pose3d.kZero.plus(multiTag.get().estimatedPose.best);
        List<Short> idsUsed = multiTag.get().fiducialIDsUsed;

        double totalDistance = 0.0;
        int tagCount = 0;
        for (PhotonTrackedTarget target : result.getTargets()) {
            if (!idsUsed.contains((short) target.getFiducialId())) continue;

            double tagDistance = target.getBestCameraToTarget().getTranslation().getNorm();
            double threshold =
                    Math.max(LAYOUT_MISMATCH_THRESHOLD_METERS, LAYOUT_MISMATCH_THRESHOLD_PER_METER * tagDistance);
            Optional<Pose3d> layoutTagPose = FieldConstants.aprilTagLayout.getTagPose(target.getFiducialId());
            Translation3d tagSeenAt =
                    fieldToCamera.plus(target.getBestCameraToTarget()).getTranslation();
            if (layoutTagPose.isEmpty() || layoutTagPose.get().getTranslation().getDistance(tagSeenAt) > threshold) {
                layoutMismatch = true;
                return null;
            }

            totalDistance += tagDistance;
            tagCount++;
        }
        if (tagCount < 2) return null;

        layoutMismatch = false;
        return new PoseObservation(
                fieldToCamera.plus(robotToCamera.inverse()),
                tagCount,
                totalDistance / tagCount,
                result.getTimestampSeconds(),
                0.0);
    }

    /** Robot pose from the single least-ambiguous tag in the frame, or null if no known tag was seen. */
    private PoseObservation getSingleTagObservation(PhotonPipelineResult result) {
        PhotonTrackedTarget bestTarget = null;
        for (PhotonTrackedTarget target : result.getTargets()) {
            if (target.getPoseAmbiguity() < 0) continue; // not an AprilTag
            if (FieldConstants.aprilTagLayout.getTagPose(target.getFiducialId()).isEmpty()) continue;
            if (bestTarget == null || target.getPoseAmbiguity() < bestTarget.getPoseAmbiguity()) {
                bestTarget = target;
            }
        }
        if (bestTarget == null) return null;

        Pose3d tagPose = FieldConstants.aprilTagLayout
                .getTagPose(bestTarget.getFiducialId())
                .get();
        Pose3d robotPose = tagPose.transformBy(
                        bestTarget.getBestCameraToTarget().inverse())
                .transformBy(robotToCamera.inverse());
        return new PoseObservation(
                robotPose,
                1,
                bestTarget.getBestCameraToTarget().getTranslation().getNorm(),
                result.getTimestampSeconds(),
                bestTarget.getPoseAmbiguity());
    }
}
