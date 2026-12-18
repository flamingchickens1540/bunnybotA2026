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

public class VisionIOPhoton extends VisionIO {

    final PhotonCamera camera;
    final Transform3d cameraTransform;
    final PhotonPoseEstimator poseEstimator;

    private final ArrayList<PoseObservation> poseObservationList = new ArrayList<>();

    private Set<Integer> lastSeenTagIds = new HashSet<>();

    public VisionIOPhoton(String name, Transform3d cameraTransform) {
        super(name);
        camera = new PhotonCamera(name);
        this.cameraTransform = cameraTransform;
        poseEstimator = new PhotonPoseEstimator(FieldConstants.aprilTagLayout, cameraTransform);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {

        System.out.println("called updateinputs");
        // Resetting lists and things
        ArrayList<PoseObservation> poseObs = new ArrayList<>();
        ArrayList<SingleTagObservation> singleTagObs = new ArrayList<>();
        lastSeenTagIds.clear();

        // Looping through all camera results and cataloguing info about pose and tags to inputs
        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {

            Optional<EstimatedRobotPose> estimatedResult = poseEstimator.estimateCoprocMultiTagPose(result);

            if (estimatedResult.isEmpty()) {
                estimatedResult = poseEstimator.estimateLowestAmbiguityPose(result);
            }

            if (estimatedResult.isPresent()) {
                EstimatedRobotPose estimatedRobotPose = estimatedResult.get();

                double totalDist = 0;
                double totalAmbiguity = 0;
                List<PhotonTrackedTarget> targets = estimatedRobotPose.targetsUsed;

                for (PhotonTrackedTarget target : targets) {
                    totalDist += target.getBestCameraToTarget().getTranslation().getNorm();
                    totalAmbiguity += target.poseAmbiguity;
                }

                System.out.println("should do stuff");

                poseObs.add(new PoseObservation(
                        estimatedRobotPose.estimatedPose,
                        targets.size(),
                        totalDist / targets.size(),
                        estimatedRobotPose.timestampSeconds,
                        totalAmbiguity));
            }

            for (PhotonTrackedTarget target : result.getTargets()) {
                System.out.println("added target observation");
                singleTagObs.add(new SingleTagObservation(
                        target.getFiducialId(),
                        target.getBestCameraToTarget(),
                        Rotation2d.fromDegrees(target.getYaw()),
                        Rotation2d.fromDegrees(target.getPitch()),
                        target.getBestCameraToTarget().getTranslation().getNorm(),
                        result.getTimestampSeconds()));
                lastSeenTagIds.add(target.getFiducialId());
            }
        }

        //        actually setting inputs

        inputs.singleTagObs = new SingleTagObservation[singleTagObs.size()];
        inputs.poseObs = new PoseObservation[poseObs.size()];
        inputs.seenTags = new int[lastSeenTagIds.size()];
        for (int i = 0; i < singleTagObs.size(); i++) {
            System.out.println("singletag added");
            inputs.singleTagObs[i] = singleTagObs.get(i);
        }
        inputs.seenTags = lastSeenTagIds.stream().mapToInt(Integer::intValue).toArray();

        for (int i = 0; i < poseObs.size(); i++) {
            System.out.println("poseObs added ");
            inputs.poseObs[i] = poseObs.get(i);
        }
    }
}
