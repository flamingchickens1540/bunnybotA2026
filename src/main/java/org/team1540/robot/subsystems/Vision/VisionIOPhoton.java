package org.team1540.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.*;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.team1540.robot.FieldConstants;

/** Vision IO for a PhotonVision camera, using multi-tag pose estimates computed on the coprocessor. */
public class VisionIOPhoton extends VisionIO {

    final PhotonCamera camera;
    final Transform3d cameraTransform;
    final PhotonPoseEstimator poseEstimator;

    private Set<Integer> lastSeenTagIds = new HashSet<>();

    /**
     * @param name camera name in PhotonVision
     * @param cameraTransform camera position relative to robot center
     */
    public VisionIOPhoton(String name, Transform3d cameraTransform) {
        super(name);
        camera = new PhotonCamera(name);
        this.cameraTransform = cameraTransform;
        poseEstimator = new PhotonPoseEstimator(FieldConstants.aprilTagLayout, cameraTransform);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        // Resetting lists and things
        ArrayList<PoseObservation> poseObs = new ArrayList<>();
        ArrayList<SingleTagObservation> singleTagObs = new ArrayList<>();
        lastSeenTagIds.clear();

        // Looping through all camera results and cataloguing info about pose and tags to inputs
        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {

            Optional<EstimatedRobotPose> estimatedResult = poseEstimator.estimateCoprocMultiTagPose(result);
            if (estimatedResult.isPresent()) {
                EstimatedRobotPose estimatedRobotPose = estimatedResult.get();

                double totalDist = 0;
                double totalAmbiguity = 0;
                List<PhotonTrackedTarget> targets = estimatedRobotPose.targetsUsed;

                for (PhotonTrackedTarget target : targets) {
                    totalDist += target.getBestCameraToTarget().getTranslation().getNorm();
                    totalAmbiguity += target.poseAmbiguity;
                }

                poseObs.add(new PoseObservation(
                        estimatedRobotPose.estimatedPose,
                        targets.size(),
                        totalDist / targets.size(),
                        estimatedRobotPose.timestampSeconds,
                        totalAmbiguity));
            }

            for (PhotonTrackedTarget target : result.getTargets()) {
                singleTagObs.add(new SingleTagObservation(
                        target.getFiducialId(),
                        target.getBestCameraToTarget(),
                        Rotation2d.fromDegrees(target.getYaw()),
                        Rotation2d.fromDegrees(target.getPitch()),
                        target.getBestCameraToTarget().getTranslation().getNorm()));
                lastSeenTagIds.add(target.getFiducialId());
            }
        }

        //        actually setting inputs
        inputs.singleTagObs = (SingleTagObservation[]) singleTagObs.toArray();
        inputs.poseObs = (PoseObservation[]) poseObs.toArray();
        inputs.seenTags = lastSeenTagIds.stream().mapToInt(Integer::intValue).toArray();
    }
}
